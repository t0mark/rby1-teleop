"""vision 리타게팅 노드: 추정된 사람 포즈(/pose/bodies, /pose/hands)를 RBY1 로봇 제어 입력으로 바꿔 발행한다.

  팔:  FAB 어깨 기준 손목 위치(팔 길이 비율) + FAH 손목 회전(손이 안 잡히면 FAB 손가락 뿌리로 계산) → 해석적 IK
       → /robot/joint_target (팔 14관절, 팔 제어 모드 joint)
  머리: FAB 얼굴 관절(코·귀) 방향 변화량 → /robot/joint_target (head_0, head_1, 팔과 같은 메시지)
  손:  FAH 21점 → 절대 핀치 거리 최적화 → /robot/hand_target (JointState, Inspire 0~1000)
팔은 매 프레임 사람 자세만으로 관절각을 정한다 (동기화 기준·변화량 누적 없음). 팔·머리 모두 필터 없이 매 프레임 값을 그대로 쓴다.
로봇 팔 제어 모드가 joint 가 아니면 /robot/{side}/set_control_mode 로 joint 를 요청한다.
팔/머리는 로봇이 following 상태일 때만 사람 포즈로 보내고, sync_epoch 가 바뀌거나 사람을 놓쳤다 다시 찾으면 머리 기준을 다시 잡는다.
손은 사람(전신) 검출과 무관하게 보낸다. 로봇이 following 이 아니거나 사람이 안 보이면 팔/머리는 로봇 측정 관절값을
목표로 계속 보내(제자리 유지, 제어 중이면 마지막 관절 명령값) 제어 시작 직후·추종 중 목표 끊김으로 제어가 해제되지 않게 한다
(로봇은 제어 중일 때만 손 명령을 손에 전달).
following 중 대상 사람이 처음 잡히거나 바뀌거나(track_id 변경) 화면에서 사라졌다 다시 잡히면 /robot/ready 를 호출해 로봇을 ready 자세로 돌리고,
ready 복귀 후 home_pause_duration 동안 제자리 유지한 뒤 추종을 다시 시작한다 (start 복귀 중 처음 잡힌 대상도 같음).
following 중 추종하던 사람이 human_lost_timeout 넘게 안 보이면 /robot/ready 를 호출해 ready 자세로 돌린다 (정지 시간 없음).
hand_only 이면 팔/머리는 항상 제자리 유지 목표만 보내고(로봇 제어 유지용) 손만 사람을 따른다.
"""
import json
import os
import time
from functools import partial

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger

from rby1_teleop_msgs.msg import BodyPoseArray, HandPoseArray
from rby1_teleop_msgs.srv import SetMode
from arm_retarget.arm_ik import RobotArmIk
from arm_retarget.vision_arm_retargeter import ArmRetargeter
from arm_retarget.body_frame import compute_torso_frame
from hand_retarget.hand_retargeter import InspireHandRetargeter, hand_parameters
from vision_retarget.head_retargeter import HeadRetargeter, compute_head_angles

# 로봇 인터페이스 QoS
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
QUEUE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=10)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

ARM_SIDES = ('left', 'right')
ARM_JOINT_NAMES = tuple(f'{side}_arm_{index}' for side in ARM_SIDES for index in range(7))
HEAD_JOINT_NAMES = ('head_0', 'head_1')
FOLLOWING_MODE = 'following'
ARM_JOINT_CONTROL_MODE = 'joint'


class RetargetNode(Node):
    """사람 포즈 → 로봇 팔/머리/손 목표 리타게팅 및 발행."""

    def __init__(self):
        super().__init__('retarget_node')

        # 파라미터 선언
        default_robot_urdf_dir = os.path.join(get_package_share_directory('rby1_description'), 'urdf')
        default_robot_urdf = os.path.join(default_robot_urdf_dir, 'rby1_inspire.urdf')
        self.declare_parameter('body_topic', '/pose/bodies')
        self.declare_parameter('hand_topic', '/pose/hands')
        self.declare_parameter('enable_arm', True)
        self.declare_parameter('enable_head', True)
        self.declare_parameter('enable_hand', True)
        self.declare_parameter('hand_only', False)
        hand_options = {key: self.declare_parameter(key, value).value for key, value in hand_parameters().items()}
        self.declare_parameter('robot_urdf_path', default_robot_urdf)
        self.declare_parameter('arm_straight_elbow_bend_range', [5.0, 30.0])
        wrist_defaults = dict(tau=0.12, jump_deg=25.0, confirm_s=0.12,
                              consistency_deg=10.0, hold_deg=2.0, release_deg=4.0)
        for name, value in wrist_defaults.items():
            self.declare_parameter(f'wrist_filter_{name}', value)
        self.declare_parameter('head_yaw_sign', 1.0)
        self.declare_parameter('head_pitch_sign', 1.0)
        self.declare_parameter('head_yaw_limits', [-0.5, 0.5])
        self.declare_parameter('head_pitch_limits', [-0.3, 0.8])
        self.declare_parameter('human_lost_timeout', 0.5)
        self.declare_parameter('robot_state_timeout', 0.5)
        self.declare_parameter('hold_rate', 30.0)
        self.declare_parameter('home_pause_duration', 10.0)
        self.declare_parameter('log_interval', 5.0)

        self._enable_arm = self.get_parameter('enable_arm').value
        self._enable_head = self.get_parameter('enable_head').value
        self._enable_hand = self.get_parameter('enable_hand').value
        self._hand_only = self.get_parameter('hand_only').value
        self._human_lost_timeout = self.get_parameter('human_lost_timeout').value
        self._home_pause_duration = self.get_parameter('home_pause_duration').value
        self._robot_state_timeout = self.get_parameter('robot_state_timeout').value
        self._log_interval = self.get_parameter('log_interval').value

        # 손 리타게터 (dex-retargeting, Inspire)
        self._hand_retargeter = None
        if self._enable_hand:
            self._hand_retargeter = InspireHandRetargeter.from_parameters(hand_options, self.get_logger())

        # 팔 해석적 IK 와 팔 리타게터
        self._arm_ik = RobotArmIk(
            self.get_parameter('robot_urdf_path').value,
            straight_elbow_bend_range=tuple(self.get_parameter('arm_straight_elbow_bend_range').value),
            logger=self.get_logger())
        wrist_options = {name: self.get_parameter(f'wrist_filter_{name}').value for name in wrist_defaults}
        position_defaults = dict(static_accel_std=0.3, motion_accel_std=5.0, static_velocity_tau=0.05,
                                 static_to_motion=1.0, motion_to_static=2.0,
                                 elbow_std_mm=8.0, wrist_std_mm=12.0,
                                 length_std_mm=6.0, dof=12.0)
        position_options = {
            name: self.declare_parameter(f'arm_position_filter_{name}', value).value
            for name, value in position_defaults.items()}
        self._arm_retargeters = {
            side: ArmRetargeter(side, self._arm_ik, wrist_options, position_options) for side in ARM_SIDES}
        self.get_logger().info(f'팔 위치 IMM-EKF: {position_options}')
        self.get_logger().info(f'손목 회전 필터: {wrist_options}')

        # 머리 리타게터
        self._head_retargeter = HeadRetargeter(
            yaw_sign=self.get_parameter('head_yaw_sign').value,
            pitch_sign=self.get_parameter('head_pitch_sign').value,
            yaw_limits=self.get_parameter('head_yaw_limits').value,
            pitch_limits=self.get_parameter('head_pitch_limits').value,
            logger=self.get_logger())

        # 로봇 상태 (제어 모드, 동기화 번호, 팔·머리 측정값/명령값과 수신 시각, joint 모드 요청 중인 팔)
        self._control_mode = None
        self._sync_epoch = None
        self._robot_joint_state = None
        self._robot_joint_command = None
        self._arm_mode_pending = set()

        # 사람 상태 (마지막 전신 수신 시각)
        self._last_body_time = 0.0

        # FAH 손목 회전 {side: (카메라 좌표 회전 행렬, 수신 시각)} (팔 손 회전용)
        self._fah_wrist_rotations = {}

        # 마지막으로 추종한 대상 사람 ID (바뀌면 로봇을 ready 자세로)
        self._followed_track_id = None

        # 사람 놓침으로 ready 복귀를 이미 요청했는지 (다시 잡히면 해제)
        self._lost_ready_requested = False

        # 대상 변경 후 ready 자세 정지: following 진입 시 정지 시작 예약 여부, 정지 종료 시각
        self._home_pause_pending = False
        self._home_pause_until = 0.0

        # 기준 재설정이 필요한 대상 (머리 기준각, 처음과 동기화 변경 시)
        self._resync_pending = {'head'}

        # 발행 개수 통계 (상태 로그용, hold = 제자리 유지 목표)
        self._publish_counts = {'arm': 0, 'head': 0, 'hand': 0, 'hold': 0}
        self._last_log_time = time.time()

        # 로봇 입력 발행 (팔·머리 관절 목표, 손 목표)
        self._joint_target_publisher = self.create_publisher(JointState, '/robot/joint_target', STREAM_QOS)
        self._base_follow = self.create_publisher(Header, "/robot/base_follow", QUEUE_QOS)
        self._hand_target_publisher = self.create_publisher(JointState, '/robot/hand_target', QUEUE_QOS)

        # 로봇 ready 복귀 서비스 (대상 사람 변경 시 호출), 팔 제어 모드 전환 서비스
        self._ready_client = self.create_client(Trigger, '/robot/ready')
        self._arm_mode_clients = {
            side: self.create_client(SetMode, f'/robot/{side}/set_control_mode') for side in ARM_SIDES}

        # 로봇 출력 구독
        self.create_subscription(String, '/robot/control_state', self.control_state_callback, LATCHED_QOS)
        self.create_subscription(JointState, '/robot/joint_states', self.joint_state_callback, QUEUE_QOS)
        self.create_subscription(JointState, '/robot/joint_commands', self.joint_command_callback, QUEUE_QOS)

        # 사람 포즈 구독
        body_topic = self.get_parameter('body_topic').value
        hand_topic = self.get_parameter('hand_topic').value
        self.create_subscription(BodyPoseArray, body_topic, self.body_callback, 10)
        self.create_subscription(HandPoseArray, hand_topic, self.hand_callback, 10)

        # 사람 놓침 확인 + 사람이 안 보일 때 제자리 유지 목표 발행 주기
        self.create_timer(1.0 / self.get_parameter('hold_rate').value, self.publish_hold_targets)

        self.get_logger().info(
            f'구독: {body_topic}, {hand_topic} → 발행: 팔 {self._enable_arm}(joint 모드), 머리 {self._enable_head}, '
            f'손 {self._enable_hand}'
            + (' | 핸드 전용: 팔/머리 제자리 유지' if self._hand_only else ''))

    def control_state_callback(self, state_msg):
        """제어 상태(JSON)를 갱신하고, following 진입 또는 sync_epoch 변경 시 기준 재설정을 예약한다 (팔 모드가 joint 가 아니면 요청)."""
        try:
            control_state = json.loads(state_msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'control_state JSON 해석 실패: {state_msg.data}')
            return

        control_mode = control_state.get('mode')
        sync_epoch = control_state.get('sync_epoch')
        if control_mode != self._control_mode or sync_epoch != self._sync_epoch:
            self.get_logger().info(f'제어 상태: {control_mode} (sync_epoch {sync_epoch})')
            self._resync_pending = {'head'}
            for retargeter in self._arm_retargeters.values():
                retargeter.reset_filters()
        # 대상 변경으로 ready 복귀 후 following 진입하면 정지 시작
        if control_mode == FOLLOWING_MODE and self._control_mode != FOLLOWING_MODE and self._home_pause_pending:
            self._home_pause_pending = False
            self._home_pause_until = time.time() + self._home_pause_duration
            self.get_logger().info(f'ready 자세 정지 {self._home_pause_duration:.1f}초 후 추종 시작')
        self._control_mode = control_mode
        self._sync_epoch = sync_epoch

        # 팔 제어 모드 확인
        if self._enable_arm:
            self.request_joint_arm_mode(control_state.get('arm_modes') or {})

    def request_joint_arm_mode(self, arm_modes):
        """joint 모드가 아닌 팔에 /robot/{side}/set_control_mode(joint) 를 비동기 요청한다 (응답 전 중복 요청 안 함)."""
        for side in ARM_SIDES:
            if arm_modes.get(side) == ARM_JOINT_CONTROL_MODE or side in self._arm_mode_pending:
                continue
            arm_mode_client = self._arm_mode_clients[side]
            if not arm_mode_client.service_is_ready():
                self.get_logger().warn(f'/robot/{side}/set_control_mode 서비스 없음 → joint 모드 대기',
                                       throttle_duration_sec=5.0)
                continue
            self.get_logger().info(f'[{side}] 팔 제어 모드 {arm_modes.get(side)} → joint 요청')
            self._arm_mode_pending.add(side)
            mode_future = arm_mode_client.call_async(SetMode.Request(mode=ARM_JOINT_CONTROL_MODE))
            mode_future.add_done_callback(partial(self.arm_mode_response_callback, side))

    def arm_mode_response_callback(self, side, mode_future):
        """팔 제어 모드 전환 응답을 로그로 남기고 요청 중 표시를 지운다."""
        self._arm_mode_pending.discard(side)
        try:
            response = mode_future.result()
        except Exception as error:
            self.get_logger().error(f'[{side}] 팔 제어 모드 전환 호출 실패: {error}')
            return
        self.get_logger().info(f'[{side}] 팔 제어 모드 응답: success={response.success}, message="{response.message}"')

    def joint_state_callback(self, joint_state_msg):
        """로봇 관절 측정값 중 팔·머리 관절과 수신 시각을 저장한다 (제자리 유지·머리 기준용)."""
        joint_positions = dict(zip(joint_state_msg.name, joint_state_msg.position))
        if all(joint_name in joint_positions for joint_name in ARM_JOINT_NAMES + HEAD_JOINT_NAMES):
            self._robot_joint_state = (
                {joint_name: joint_positions[joint_name] for joint_name in ARM_JOINT_NAMES + HEAD_JOINT_NAMES},
                time.time())

    def joint_command_callback(self, joint_command_msg):
        """로봇이 보낸 관절 명령값 중 팔·머리 관절과 수신 시각을 저장한다 (제어 중 제자리 유지용)."""
        joint_commands = dict(zip(joint_command_msg.name, joint_command_msg.position))
        if all(joint_name in joint_commands for joint_name in ARM_JOINT_NAMES + HEAD_JOINT_NAMES):
            self._robot_joint_command = (
                {joint_name: joint_commands[joint_name] for joint_name in ARM_JOINT_NAMES + HEAD_JOINT_NAMES},
                time.time())

    def hand_callback(self, hand_array_msg):
        """FAH 손목 회전을 손별로 저장하고(팔 손 회전용), 보이는 손만 Inspire 명령으로 리타게팅해 발행한다."""
        # 손별 FAH 손목 회전 저장
        receive_time = time.time()
        for hand_pose in hand_array_msg.hands:
            orientation = hand_pose.wrist_pose.orientation
            self._fah_wrist_rotations[hand_pose.side] = (
                Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w]).as_matrix(),
                receive_time)

        if not self._hand_retargeter:
            return

        # 손별 6개 명령 (이름: {side}_{관절})
        joint_names = []
        joint_positions = []
        for hand_pose in hand_array_msg.hands:
            keypoints_3d = np.array([[point.x, point.y, point.z] for point in hand_pose.keypoints_3d])
            try:
                commands = self._hand_retargeter.retarget(hand_pose.side, keypoints_3d)
            except (ValueError, RuntimeError) as error:
                self.get_logger().warn(f'[{hand_pose.side}] 손 목표 거부: {error}', throttle_duration_sec=2.0)
                continue
            joint_names += [f'{hand_pose.side}_{name}' for name in self._hand_retargeter.actuator_names]
            joint_positions += [float(command) for command in commands]

        if not joint_names:
            return

        # 손 목표 발행 (stamp 는 입력 영상 시각)
        hand_target_msg = JointState()
        hand_target_msg.header.stamp = hand_array_msg.header.stamp
        hand_target_msg.name = joint_names
        hand_target_msg.position = joint_positions
        self._hand_target_publisher.publish(hand_target_msg)
        self._publish_counts['hand'] += 1
        self.log_status()

    def body_callback(self, body_array_msg):
        """대상 전신으로 팔/머리 관절 목표를 계산해 발행한다 (로봇 following 상태일 때만)."""
        receive_time = time.time()
        if not body_array_msg.bodies or self._hand_only:
            self.log_status()
            return

        # 사람을 놓쳤다가 다시 찾으면 기준 재설정 (로봇은 그동안 현재 자세 유지)
        is_reacquired = receive_time - self._last_body_time > self._human_lost_timeout
        if is_reacquired:
            self.get_logger().info('사람 추적 재개 → 기준 재설정 예약')
            self._resync_pending = {'head'}
        self._last_body_time = receive_time
        self._lost_ready_requested = False

        # 대상 사람이 처음 잡히거나 바뀌거나 다시 잡히면 로봇 ready 복귀 요청 (이번 프레임은 건너뜀)
        body_pose = body_array_msg.bodies[0]
        if self.check_target_change(body_pose.track_id, is_reacquired):
            self._resync_pending = {'head'}
            self.log_status()
            return

        # following 이 아니거나 ready 자세 정지 중이면 보내지 않음 (다시 추종할 때 기준 재설정)
        if self._control_mode != FOLLOWING_MODE or self.is_home_paused:
            self._resync_pending = {'head'}
            self.log_status()
            return

        self.publish_joint_targets(body_array_msg.header.stamp, body_pose, receive_time)
        self.log_status()

    def check_target_change(self, track_id, is_reacquired):
        """following 중 대상 ID 가 바뀌었거나 다시 잡히면 /robot/ready 를 호출하고 True 를 반환한다 (returning 중엔 기록만)."""
        is_new_target = track_id != self._followed_track_id or is_reacquired
        if is_new_target:
            for retargeter in self._arm_retargeters.values():
                retargeter.reset_filters()

        # 로봇이 ready 로 가는 중에 새 대상이 잡히면 기록만 하고 복귀 후 정지 예약
        if self._control_mode == 'returning':
            if is_new_target:
                self.get_logger().info(f'ready 복귀 중 대상 사람: ID {self._followed_track_id} → {track_id}')
                self._followed_track_id = track_id
                self._home_pause_pending = True
            return False

        # following 이 아니거나 계속 보이던 같은 대상이면 무시 (대기 중 ready 는 로봇이 무시함)
        if self._control_mode != FOLLOWING_MODE or not is_new_target:
            return False

        # 대상 변경 기록 후 ready 복귀 요청
        change_reason = '다시 잡힘' if track_id == self._followed_track_id else '변경'
        self.get_logger().info(f'대상 사람 {change_reason}: ID {self._followed_track_id} → {track_id} → /robot/ready 호출')
        self._followed_track_id = track_id
        self.request_ready(use_home_pause=True)
        return True

    def check_human_lost(self):
        """following 중 추종하던 사람이 human_lost_timeout 넘게 안 보이면 /robot/ready 를 한 번 호출한다 (정지 시간 없음)."""
        if self._control_mode != FOLLOWING_MODE or self._hand_only or self._lost_ready_requested:
            return
        if self._last_body_time == 0.0 or time.time() - self._last_body_time <= self._human_lost_timeout:
            return

        self.get_logger().info(f'대상 사람 놓침: ID {self._followed_track_id} → /robot/ready 호출')
        self._lost_ready_requested = True
        self.request_ready(use_home_pause=False)

    def request_ready(self, use_home_pause):
        """/robot/ready 를 비동기 호출한다 (use_home_pause 면 복귀 후 following 진입 시 정지 예약)."""
        if not self._ready_client.service_is_ready():
            self.get_logger().warn('/robot/ready 서비스 없음 → ready 복귀 생략')
            return
        self._home_pause_pending = use_home_pause
        ready_future = self._ready_client.call_async(Trigger.Request())
        ready_future.add_done_callback(self.ready_response_callback)

    def ready_response_callback(self, ready_future):
        """/robot/ready 응답을 로그로 남긴다."""
        try:
            response = ready_future.result()
        except Exception as error:
            self.get_logger().error(f'/robot/ready 호출 실패: {error}')
            self._home_pause_pending = False
            return
        self.get_logger().info(f'/robot/ready 응답: success={response.success}, message="{response.message}"')
        if not response.success:
            self._home_pause_pending = False

    @property
    def is_home_paused(self):
        """대상 변경 후 ready 자세 정지 중이면 True."""
        return time.time() < self._home_pause_until

    def publish_joint_targets(self, stamp, body_pose, receive_time):
        """사람 전신 → 좌/우 팔 7관절(해석적 IK)과 머리 관절 목표를 한 메시지로 발행한다."""
        joints_3d = np.array([[point.x, point.y, point.z] for point in body_pose.keypoints_3d])
        _, torso_rotation = compute_torso_frame(joints_3d)
        joint_names = []
        joint_positions = []

        # 팔: 사람 자세 + FAH 손목 회전(최근 값만) → 팔 관절각
        if self._enable_arm:
            for side in ARM_SIDES:
                wrist_rotation = self.recent_fah_wrist_rotation(side, receive_time)
                joint_angles = self._arm_retargeters[side].compute_joint_angles(
                    joints_3d, torso_rotation, wrist_rotation, frame_time=stamp.sec + stamp.nanosec * 1e-9)
                joint_names += self._arm_ik.arm_joint_names(side)
                joint_positions += [float(angle) for angle in joint_angles]
            self._publish_counts['arm'] += 1

        # 머리: 기준이 잡혔을 때만
        if self._enable_head:
            head_angles = self.compute_head_target(joints_3d, receive_time)
            if head_angles is not None:
                joint_names += list(HEAD_JOINT_NAMES)
                joint_positions += [float(angle) for angle in head_angles]
                self._publish_counts['head'] += 1

        if not joint_names:
            return

        # 관절 목표 발행 (stamp 는 입력 영상 시각)
        joint_target_msg = JointState()
        joint_target_msg.header.stamp = stamp
        joint_target_msg.name = joint_names
        joint_target_msg.position = joint_positions
        self._joint_target_publisher.publish(joint_target_msg)
        if self._enable_arm:
            self._base_follow.publish(Header(stamp=stamp))

    def recent_fah_wrist_rotation(self, side, receive_time):
        """human_lost_timeout 안에 받은 FAH 손목 회전(카메라 좌표), 없으면 None."""
        wrist_rotation = self._fah_wrist_rotations.get(side)
        if wrist_rotation is None or receive_time - wrist_rotation[1] > self._human_lost_timeout:
            return None
        return wrist_rotation[0]

    def compute_head_target(self, joints_3d, receive_time):
        """FAB 얼굴 관절 머리 방향 → 로봇 head_0(yaw), head_1(pitch) 목표 (머리 기준을 아직 못 잡았으면 None)."""
        human_head_angles = compute_head_angles(joints_3d)

        # 기준 재설정 (최근 로봇 머리 관절값이 있어야 함)
        if 'head' in self._resync_pending:
            if self._robot_joint_state is None or receive_time - self._robot_joint_state[1] > self._robot_state_timeout:
                self.get_logger().warn('로봇 joint_states 대기 중', throttle_duration_sec=2.0)
                return None
            robot_head_angles = np.array([self._robot_joint_state[0][joint_name] for joint_name in HEAD_JOINT_NAMES])
            self._head_retargeter.reset_reference(robot_head_angles, human_head_angles)
            self._resync_pending.discard('head')

        return self._head_retargeter.compute_target(human_head_angles)

    def publish_hold_targets(self):
        """사람 포즈로 목표를 못 보내는 동안(대기·복귀·ready 정지 중, 사람 미검출) 로봇 팔/머리 현재 관절값을 목표로 보낸다 (제자리 유지)."""
        # 사람 놓침이면 ready 복귀 요청
        self.check_human_lost()

        now = time.time()
        is_body_tracked = now - self._last_body_time <= self._human_lost_timeout
        if self._control_mode == FOLLOWING_MODE and is_body_tracked and not self.is_home_paused and not self._hand_only:
            return

        # 마지막 관절 명령값(제어 중, 중력 처짐 누적 방지), 없으면 측정값을 그대로 목표로 (팔·머리 중 켜진 것만)
        hold_source = self._robot_joint_state
        if self._robot_joint_command is not None and now - self._robot_joint_command[1] <= self._robot_state_timeout:
            hold_source = self._robot_joint_command
        if hold_source is not None:
            hold_joint_names = ((ARM_JOINT_NAMES if self._enable_arm else ())
                                + (HEAD_JOINT_NAMES if self._enable_head else ()))
            if hold_joint_names:
                joint_target_msg = JointState()
                joint_target_msg.header.stamp = self.get_clock().now().to_msg()
                joint_target_msg.name = list(hold_joint_names)
                joint_target_msg.position = [float(hold_source[0][joint_name]) for joint_name in hold_joint_names]
                self._joint_target_publisher.publish(joint_target_msg)

        # 사람이 다시 보이면 머리 기준을 새로
        self._resync_pending = {'head'}
        self._publish_counts['hold'] += 1
        self.log_status()

    def log_status(self):
        """일정 주기로 제어 상태, 목표별 발행 주기, 팔 자세 오차를 로그로 남긴다."""
        elapsed = time.time() - self._last_log_time
        if elapsed < self._log_interval:
            return

        # 팔별 마지막 자세 오차 (로봇 FK 대 목표: 손목 위치 [cm], 방향 [deg]) 와 손 회전 출처
        pose_error_texts = []
        for side in ARM_SIDES:
            arm_retargeter = self._arm_retargeters[side]
            pose_error = arm_retargeter.last_pose_error
            if pose_error is not None:
                pose_error_texts.append(
                    f'{side}({arm_retargeter.hand_rotation_source}, 회전 보류 {arm_retargeter.wrist_rejected_count}회) 손목 {pose_error["hand_position"] * 100:.1f}cm '
                    f'손가락 {np.rad2deg(pose_error["finger"]):.0f}° 손바닥 {np.rad2deg(pose_error["palm"]):.0f}° '
                    f'상완 {np.rad2deg(pose_error["upper_arm"]):.0f}° 전완 {np.rad2deg(pose_error["forearm"]):.0f}°')

        rates = {name: count / elapsed for name, count in self._publish_counts.items()}
        self.get_logger().info(
            f'[리타게팅] 상태 {self._control_mode} (sync_epoch {self._sync_epoch}) | 발행 Hz: '
            f'팔 {rates["arm"]:.1f}, 머리 {rates["head"]:.1f}, 손 {rates["hand"]:.1f}, 제자리 유지 {rates["hold"]:.1f}'
            + (f' | 팔 오차: {", ".join(pose_error_texts)}' if pose_error_texts else ''))
        self._publish_counts = {name: 0 for name in self._publish_counts}
        self._last_log_time = time.time()


def main(args=None):
    rclpy.init(args=args)
    retarget_node = RetargetNode()
    try:
        rclpy.spin(retarget_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        retarget_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
