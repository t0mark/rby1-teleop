"""노드 간 ROS 2 인터페이스: 토픽·서비스 이름, QoS, 메시지 변환 함수를 한곳에 모은다.

내부 손가락 값은 굽힘 0(펼침)-1(굽힘)이고, /robot/hand_target은 Inspire 각도 0-1000(1000 = 펼침),
하드웨어 손 토픽(/rby1/hand/command·joint_states)은 URDF 구동 관절 각도 [rad] (= 굽힘 × 관절 상한)이다.
"""

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3, WrenchStamped
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, JointState
from rby1_interfaces.msg import HandStatus, RobotStatus
from rby1_teleop_msgs.msg import OperatorPose

from rby1_control.utils.inputs import FINGER_COUNT, hand_fingers, hand_follow, hand_pose, head_pose

# 조작자 입력 토픽 (사람 인터페이스 → robot)
TOPIC_OPERATOR_POSE = "/operator/pose"
# 손별 키포인트 토픽 (glove → 외부·기록)
TOPIC_HAND_KEYPOINTS = {
    "left": "/operator/hand_keypoints/left",
    "right": "/operator/hand_keypoints/right",
}

# 제어 명령 서비스 (std_srvs/Trigger)
SRV_ROBOT_COMMANDS = {
    "start": "/robot/start",
    "ready": "/robot/ready",
    "stop": "/robot/stop",
    "home": "/robot/home",
}

# 로봇 제어 인터페이스: 팔 Cartesian 목표·관절 목표(팔·머리)·손 목표 (입력 쪽 → robot, header.stamp 필수)
TOPIC_ARM_TARGET = {side: f"/robot/{side}/arm_target" for side in ("left", "right")}
TOPIC_JOINT_TARGET = "/robot/joint_target"
TOPIC_HAND_TARGET = "/robot/hand_target"
# 팔 제어 모드 전환 서비스 (teleop_msgs/SetMode, mode = cartesian 또는 joint): 활성 모드가 아닌 팔 목표는 무시한다
SRV_ARM_CONTROL_MODE = {side: f"/robot/{side}/set_control_mode" for side in ("left", "right")}
ARM_CONTROL_MODES = ("cartesian", "joint")
# 로봇 제어 인터페이스: 현재 팔 포즈·제어 상태 (robot → 입력 쪽)
TOPIC_ARM_STATE = {side: f"/robot/{side}/arm_state" for side in ("left", "right")}
TOPIC_CONTROL_STATE = "/robot/control_state"
TOPIC_BASE_FOLLOW = "/robot/base_follow"
# 로봇 기하 (robot → 입력 쪽, 마지막 값 유지 JSON): flange(link_arm_6) → 손 TCP 고정 변환, 머리 (0, 0)의 카메라 시선
TOPIC_ROBOT_GEOMETRY = "/robot/geometry"
# 팔 목표·상태 포즈의 기준 프레임과 대상 링크
ARM_FRAME_ID = "base"
ARM_LINK_NAMES = {side: f"link_{side}_arm_6" for side in ("left", "right")}
# Inspire 손가락 각도 최대값 (1000 = 펼침)
HAND_ANGLE_FULL_SCALE = 1000.0

# 로봇 상태 토픽 (robot → 외부·학습 기록)
TOPIC_ROBOT_JOINT_STATES = "/robot/joint_states"
TOPIC_ROBOT_JOINT_COMMANDS = "/robot/joint_commands"
TOPIC_ROBOT_ARMED = "/robot/armed"
# 손목 FT 센서 (robot → 외부): 손별 힘(N)·토크(Nm)
TOPIC_FT_SENSOR = {side: f"/robot/{side}/ft_sensor" for side in ("left", "right")}
FT_SENSOR_FRAME_IDS = {"left": "FT_sensor_L", "right": "FT_sensor_R"}
# 로봇 하드웨어 상태 (robot → 외부, JSON): 전원·비상정지·준비·Control Manager·배터리
TOPIC_ROBOT_STATUS = "/robot/status"
# 제어 진단 (robot → 외부, JSON): 그룹별 모드·목표 수신·도달 범위 클램프·한계 도달 관절, 최근접 충돌 쌍
TOPIC_CONTROL_DIAGNOSTICS = "/robot/control_diagnostics"

# 카메라 토픽 (robot → vr·외부): JPEG 컬러 영상과 내부 파라미터
TOPIC_CAMERA_IMAGE = "/rby1/camera/color/image_raw/compressed"
TOPIC_CAMERA_INFO = "/rby1/camera/color/camera_info"

# 하드웨어 인터페이스 (control ↔ 로봇 드라이버·시뮬): 몸 관절 명령·측정값·상태·손목 FT 센서
TOPIC_HW_CMD_VEL = "/rby1/cmd_vel"
TOPIC_HW_JOINT_COMMAND = "/rby1/joint_command"
TOPIC_HW_JOINT_STATES = "/rby1/joint_states"
# 하드웨어 상태 (rby1_interfaces/RobotStatus)·배터리 (sensor_msgs/BatteryState)
TOPIC_HW_STATUS = "/rby1/status"
TOPIC_HW_BATTERY_STATE = "/rby1/battery_state"
TOPIC_HW_FT_SENSOR = {side: f"/rby1/{side}/ft_sensor" for side in ("left", "right")}
# 하드웨어 제어 준비·명령 스트림 열기·닫기 서비스 (std_srvs/Trigger)
SRV_HW_PREPARE_CONTROL = "/rby1/prepare_control"
SRV_HW_START_STREAM = "/rby1/start_stream"
SRV_HW_STOP_STREAM = "/rby1/stop_stream"

# 손 토픽 (control ↔ 손 드라이버·시뮬): URDF 구동 관절 목표·측정 [rad]
TOPIC_HAND_COMMAND = "/rby1/hand/command"
TOPIC_HAND_JOINT_STATES = "/rby1/hand/joint_states"
# 손 상태 (hand → 외부, rby1_interfaces/HandStatus): 손별 준비·응답 정지·에러·온도·구동기 힘
TOPIC_HAND_STATUS = "/rby1/hand/status"

# 연속 스트림 QoS: 최신 값 1개만 유지
STREAM_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# 마지막 값 유지 QoS: 늦게 접속한 구독자도 마지막 값 1개를 받는다
LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 큐 QoS: 최근 값 10개까지 큐에 유지
QUEUED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# 손 구분과 손가락 이름 (공통 형식 순서)
SIDES = ("left", "right")
FINGER_NAMES = ("little", "ring", "middle", "index", "thumb_bend", "thumb_rotate")

# 하드웨어 손 구동 관절 이름 접미사와 관절 상한 [rad] (FINGER_NAMES 순서, robot 브랜치 inspire_driver config.HAND_JOINTS와 같음)
HW_HAND_JOINTS = (
    ("little_1_joint", 1.4381),
    ("ring_1_joint", 1.4381),
    ("middle_1_joint", 1.4381),
    ("index_1_joint", 1.4381),
    ("thumb_2_joint", 0.5864),
    ("thumb_1_joint", 1.1641),
)
HW_HAND_JOINT_NAMES = {side: [f"{side}_{suffix}" for suffix, _ in HW_HAND_JOINTS] for side in SIDES}
HW_HAND_JOINT_UPPER_RAD = [upper for _, upper in HW_HAND_JOINTS]

# 구동기 힘 단위 변환 (N → g)
NEWTON_TO_GRAM = 1.0 / 9.80665e-3


def fingers_to_joint_state(fingers: dict[str, list[float]], stamp, forces: dict[str, list[float]] | None = None) -> JointState:
    """손가락 굽힘 {left/right: [6]}를 JointState로 변환해 반환한다 (없는 손은 싣지 않는다).

    forces: 손별 손가락 힘 {left/right: [6]}(g). 실으면 굽힘이 있는 모든 손에 effort를 채운다 (힘이 없는 손은 0).
    """
    message = JointState()
    message.header.stamp = stamp

    # 손별 이름 "{side}_{손가락}"과 굽힘 값(·힘) 추가
    for side in SIDES:
        values = fingers.get(side)
        if values is None or len(values) != FINGER_COUNT:
            continue
        message.name.extend(f"{side}_{finger}" for finger in FINGER_NAMES)
        message.position.extend(float(value) for value in values)
        if forces is not None:
            side_forces = forces.get(side) or [0.0] * FINGER_COUNT
            message.effort.extend(float(value) for value in side_forces)
    return message


def fingers_to_hw_hand_command(fingers: dict[str, list[float]], stamp) -> JointState:
    """손가락 굽힘 {left/right: [6] 0-1}를 하드웨어 손 목표 JointState(URDF 구동 관절 rad)로 변환해 반환한다."""
    message = JointState()
    message.header.stamp = stamp

    # 손별 URDF 관절 이름과 각도 (굽힘 × 상한) 추가
    for side in SIDES:
        values = fingers.get(side)
        if values is None or len(values) != FINGER_COUNT:
            continue
        message.name.extend(HW_HAND_JOINT_NAMES[side])
        message.position.extend(float(value) * upper for value, upper in zip(values, HW_HAND_JOINT_UPPER_RAD))
    return message


def hw_hand_state_to_fingers(message: JointState) -> dict[str, list[float]]:
    """하드웨어 손 JointState(URDF 구동 관절 rad)에서 손가락 굽힘 {left/right: [6] 0-1}를 꺼내 반환한다 (6개가 모두 있는 손만)."""
    values_by_name = dict(zip(message.name, message.position))

    # 손별로 관절 6개가 모두 있으면 각도 / 상한으로 굽힘 계산
    fingers = {}
    for side in SIDES:
        names = HW_HAND_JOINT_NAMES[side]
        if all(name in values_by_name for name in names):
            fingers[side] = [
                min(max(float(values_by_name[name]) / upper, 0.0), 1.0)
                for name, upper in zip(names, HW_HAND_JOINT_UPPER_RAD)
            ]
    return fingers


def robot_status_to_dict(message: RobotStatus) -> dict:
    """하드웨어 상태 메시지를 {connected, streaming, mobility_streaming, power, emo_pressed, ready, control_manager}로 변환해 반환한다."""
    return {
        "connected": message.connected,
        "streaming": message.streaming,
        "mobility_streaming": message.mobility_streaming,
        "power": message.power,
        "emo_pressed": message.emo_pressed,
        "ready": message.ready,
        "control_manager": message.control_manager,
    }


def battery_state_to_dict(message: BatteryState) -> dict:
    """배터리 상태 메시지를 {voltage [V], level_percent [%]}로 변환해 반환한다."""
    return {"voltage": float(message.voltage), "level_percent": float(message.percentage) * 100.0}


def hand_status_to_dict(message: HandStatus) -> dict[str, dict]:
    """손 상태 메시지를 {left/right: {ready, frozen, errors, temperature, forces}}로 변환해 반환한다 (forces는 g)."""
    return {
        hand.side: {
            "ready": hand.ready,
            "frozen": hand.frozen,
            "errors": list(hand.error) or None,
            "temperature": list(hand.temperature) or None,
            "forces": [float(value) * NEWTON_TO_GRAM for value in hand.actuator_force] or None,
        }
        for hand in message.hands
    }


def stamp_to_sec(stamp) -> float:
    """builtin_interfaces/Time을 초(float)로 변환해 반환한다."""
    return stamp.sec + stamp.nanosec * 1e-9


def wrench_stamped(force, torque, stamp, frame_id: str) -> WrenchStamped:
    """힘(3)·토크(3)를 WrenchStamped로 변환해 반환한다."""
    message = WrenchStamped()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.wrench.force = Vector3(x=float(force[0]), y=float(force[1]), z=float(force[2]))
    message.wrench.torque = Vector3(x=float(torque[0]), y=float(torque[1]), z=float(torque[2]))
    return message


def pose_to_msg(pos, quat) -> Pose:
    """위치(3)·쿼터니언(x,y,z,w)을 geometry_msgs/Pose로 변환해 반환한다."""
    return Pose(
        position=Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2])),
        orientation=Quaternion(x=float(quat[0]), y=float(quat[1]), z=float(quat[2]), w=float(quat[3])),
    )


def msg_to_pose(pose: Pose) -> dict:
    """geometry_msgs/Pose를 샘플 포즈 항목 {pos[3], quat[x,y,z,w]}으로 변환해 반환한다."""
    return {
        "pos": [pose.position.x, pose.position.y, pose.position.z],
        "quat": [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
    }


def sample_to_operator_pose(sample: dict, stamp) -> OperatorPose:
    """로봇 좌표계 공통 샘플(teleop/utils/inputs.py)을 OperatorPose로 변환해 반환한다 (명령 필드는 싣지 않는다)."""
    message = OperatorPose()
    message.header.stamp = stamp

    # 머리 포즈
    head = head_pose(sample)
    message.head_tracked = head is not None
    if head is not None:
        message.head = pose_to_msg(*head)

    # 손별 손목 포즈·추종 여부·굽힘 직접 입력
    for side in SIDES:
        wrist = hand_pose(sample, side)
        fingers = hand_fingers(sample, side)
        setattr(message, f"{side}_tracked", wrist is not None)
        setattr(message, f"{side}_follow", hand_follow(sample, side))
        if wrist is not None:
            setattr(message, f"{side}_wrist", pose_to_msg(*wrist))
        if fingers is not None:
            setattr(message, f"{side}_finger_curl", [float(value) for value in fingers])

    # 몸 관절 포즈
    joints = ((sample.get("body") or {}).get("joints")) or {}
    message.body_joint_names = list(joints.keys())
    message.body_joint_poses = [pose_to_msg(joint["pos"], joint["quat"]) for joint in joints.values()]
    return message


def joint_state_to_fingers(message: JointState) -> dict[str, list[float]]:
    """JointState에서 손가락 굽힘 {left/right: [6]}를 꺼내 반환한다 (6개가 모두 있는 손만 담는다)."""
    values_by_name = dict(zip(message.name, message.position))

    # 손별로 6개 손가락 값이 모두 있으면 공통 형식 순서로 모은다
    fingers = {}
    for side in SIDES:
        names = [f"{side}_{finger}" for finger in FINGER_NAMES]
        if all(name in values_by_name for name in names):
            fingers[side] = [float(values_by_name[name]) for name in names]
    return fingers


def pose_stamped(pos, quat, stamp, frame_id: str = ARM_FRAME_ID) -> PoseStamped:
    """위치·쿼터니언(x,y,z,w)을 PoseStamped로 변환해 반환한다."""
    # 헤더와 포즈 설정
    message = PoseStamped()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.pose = pose_to_msg(pos, quat)
    return message


def fingers_to_hand_target(fingers: dict[str, list[float]], stamp) -> JointState:
    """손가락 굽힘 {left/right: [6] 0-1}를 손 목표 JointState(Inspire 각도 0-1000)로 변환해 반환한다."""
    angles = {side: [HAND_ANGLE_FULL_SCALE * (1.0 - float(value)) for value in values] for side, values in fingers.items()}
    return fingers_to_joint_state(angles, stamp)


def hand_target_to_fingers(message: JointState) -> dict[str, list[float]]:
    """손 목표 JointState(Inspire 각도 0-1000)에서 손가락 굽힘 {left/right: [6] 0-1}를 꺼내 반환한다."""
    return {
        side: [min(max(1.0 - angle / HAND_ANGLE_FULL_SCALE, 0.0), 1.0) for angle in angles]
        for side, angles in joint_state_to_fingers(message).items()
    }
