"""텔레옵 리타게팅 노드: 추정된 사람 포즈(/pose/bodies, /pose/hands)를 RBY1 로봇 제어 입력으로 바꿔 발행한다.

  팔:  FAB 손목 위치 + FAH 손 회전(몸통 기준) 변화량 → /robot/{left,right}/arm_target (PoseStamped, base)
  머리: FAB 얼굴 관절(코·귀) 방향 변화량 → /robot/joint_target (JointState head_0, head_1)
  손:  FAH 21점 → dex-retargeting → /robot/hand_target (JointState, Inspire 0~1000)
손목 위치·손 회전·머리각은 속도 적응형 필터로 거르고, 팔 위치는 손목이 느릴수록 작은 배율로 따라간다.
손가락을 쥐거나 펴는 동안에는 그쪽 팔 목표를 고정한다.
팔/머리는 로봇이 following 상태일 때만 사람 포즈로 보내고, sync_epoch 가 바뀌거나 사람을 놓쳤다 다시 찾으면 그때의 로봇 상태를 새 기준으로 잡는다.
손은 사람(전신) 검출과 무관하게 보낸다. 로봇이 following 이 아니거나 사람이 안 보이면 팔/머리는 로봇 현재 자세를
목표로 계속 보내(제자리 유지) 제어 시작 직후·추종 중 팔 목표 끊김으로 제어가 해제되지 않게 한다 (로봇은 제어 중일 때만 손 명령을 손에 전달).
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
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from pose_msgs.msg import BodyPoseArray, HandPoseArray
from teleop_retarget.arm_retargeter import MHR70_WRIST, ArmRetargeter, compute_hand_rotation, compute_torso_frame
from teleop_retarget.hand_retargeter import InspireHandRetargeter
from teleop_retarget.head_retargeter import HeadRetargeter, compute_head_angles
from teleop_retarget.motion_filter import RotationMotionFilter, VectorMotionFilter

# 로봇 인터페이스 QoS
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
QUEUE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=10)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

ARM_SIDES = ('left', 'right')
HEAD_JOINT_NAMES = ('head_0', 'head_1')
FOLLOWING_MODE = 'following'


def stamp_to_seconds(stamp):
    """ROS Time 메시지 → 초 단위 실수."""
    return stamp.sec + stamp.nanosec * 1e-9


class TeleopNode(Node):
    """사람 포즈 → 로봇 팔/머리/손 목표 리타게팅 및 발행."""

    def __init__(self):
        super().__init__('teleop_node')

        # 파라미터 선언
        default_hand_config = os.path.join(
            get_package_share_directory('teleop_retarget'), 'config', 'inspire_hand_right_mcp.yml')
        self.declare_parameter('body_topic', '/pose/bodies')
        self.declare_parameter('hand_topic', '/pose/hands')
        self.declare_parameter('enable_arm', True)
        self.declare_parameter('enable_head', True)
        self.declare_parameter('enable_hand', True)
        self.declare_parameter('hand_only', False)
        self.declare_parameter('hand_config_path', default_hand_config)
        self.declare_parameter('hand_urdf_dir', os.environ.get('DEX_URDF_DIR', ''))
        self.declare_parameter('flip_left_thumb_rotate', False)
        self.declare_parameter('arm_position_scale', 1.0)
        self.declare_parameter('arm_precision_scale', 0.3)
        self.declare_parameter('arm_slow_speed', 0.08)
        self.declare_parameter('arm_fast_speed', 0.4)
        self.declare_parameter('arm_max_offset', 0.4)
        self.declare_parameter('arm_position_min_cutoff', 1.0)
        self.declare_parameter('arm_position_beta', 6.0)
        self.declare_parameter('hand_rotation_min_cutoff', 0.5)
        self.declare_parameter('hand_rotation_beta', 1.0)
        self.declare_parameter('head_angle_min_cutoff', 1.0)
        self.declare_parameter('head_angle_beta', 1.0)
        self.declare_parameter('filter_derivative_cutoff', 1.0)
        self.declare_parameter('grasp_closure_min_cutoff', 3.0)
        self.declare_parameter('grasp_speed_threshold', 0.8)
        self.declare_parameter('grasp_hold_duration', 0.3)
        self.declare_parameter('head_yaw_sign', 1.0)
        self.declare_parameter('head_pitch_sign', 1.0)
        self.declare_parameter('head_yaw_limits', [-0.5, 0.5])
        self.declare_parameter('head_pitch_limits', [-0.3, 0.8])
        self.declare_parameter('hand_timeout', 0.3)
        self.declare_parameter('human_lost_timeout', 0.5)
        self.declare_parameter('robot_state_timeout', 0.5)
        self.declare_parameter('hold_rate', 30.0)
        self.declare_parameter('home_pause_duration', 10.0)
        self.declare_parameter('log_interval', 5.0)

        self._enable_arm = self.get_parameter('enable_arm').value
        self._enable_head = self.get_parameter('enable_head').value
        self._enable_hand = self.get_parameter('enable_hand').value
        self._hand_only = self.get_parameter('hand_only').value
        self._hand_timeout = self.get_parameter('hand_timeout').value
        self._human_lost_timeout = self.get_parameter('human_lost_timeout').value
        self._home_pause_duration = self.get_parameter('home_pause_duration').value
        self._robot_state_timeout = self.get_parameter('robot_state_timeout').value
        self._log_interval = self.get_parameter('log_interval').value

        # 손 리타게터 (dex-retargeting, Inspire)
        self._hand_retargeter = None
        if self._enable_hand:
            self._hand_retargeter = InspireHandRetargeter(
                config_path=self.get_parameter('hand_config_path').value,
                urdf_dir=self.get_parameter('hand_urdf_dir').value,
                flip_left_thumb_rotate=self.get_parameter('flip_left_thumb_rotate').value,
                logger=self.get_logger())

        # 팔 리타게터 (팔마다 동기화 기준과 필터 분리)
        derivative_cutoff = self.get_parameter('filter_derivative_cutoff').value
        self._arm_retargeters = {
            side: ArmRetargeter(
                side,
                position_filter=VectorMotionFilter(
                    self.get_parameter('arm_position_min_cutoff').value,
                    self.get_parameter('arm_position_beta').value, derivative_cutoff),
                rotation_filter=RotationMotionFilter(
                    self.get_parameter('hand_rotation_min_cutoff').value,
                    self.get_parameter('hand_rotation_beta').value, derivative_cutoff),
                closure_filter=VectorMotionFilter(
                    self.get_parameter('grasp_closure_min_cutoff').value, 0.0, derivative_cutoff),
                position_scale=self.get_parameter('arm_position_scale').value,
                precision_scale=self.get_parameter('arm_precision_scale').value,
                slow_speed=self.get_parameter('arm_slow_speed').value,
                fast_speed=self.get_parameter('arm_fast_speed').value,
                max_offset=self.get_parameter('arm_max_offset').value,
                grasp_speed_threshold=self.get_parameter('grasp_speed_threshold').value,
                grasp_hold_duration=self.get_parameter('grasp_hold_duration').value,
                logger=self.get_logger())
            for side in ARM_SIDES}

        # 머리 리타게터
        self._head_retargeter = HeadRetargeter(
            angle_filter=VectorMotionFilter(
                self.get_parameter('head_angle_min_cutoff').value,
                self.get_parameter('head_angle_beta').value, derivative_cutoff),
            yaw_sign=self.get_parameter('head_yaw_sign').value,
            pitch_sign=self.get_parameter('head_pitch_sign').value,
            yaw_limits=self.get_parameter('head_yaw_limits').value,
            pitch_limits=self.get_parameter('head_pitch_limits').value,
            logger=self.get_logger())

        # 로봇 상태 (제어 모드, 동기화 번호, 팔/머리 현재값과 수신 시각)
        self._control_mode = None
        self._sync_epoch = None
        self._robot_arm_states = {side: None for side in ARM_SIDES}
        self._robot_head_state = None

        # 사람 상태 (최신 손 키포인트와 수신 시각, 마지막 전신 수신 시각)
        self._latest_hands = {}
        self._last_body_time = 0.0

        # 마지막으로 추종한 대상 사람 ID (바뀌면 로봇을 ready 자세로)
        self._followed_track_id = None

        # 사람 놓침으로 ready 복귀를 이미 요청했는지 (다시 잡히면 해제)
        self._lost_ready_requested = False

        # 대상 변경 후 ready 자세 정지: following 진입 시 정지 시작 예약 여부, 정지 종료 시각
        self._home_pause_pending = False
        self._home_pause_until = 0.0

        # 기준 재설정이 필요한 대상 (처음과 동기화 변경 시 전부)
        self._resync_pending = set(ARM_SIDES) | {'head'}

        # 발행 개수 통계 (상태 로그용, hold = 제자리 유지 목표)
        self._publish_counts = {'arm': 0, 'head': 0, 'hand': 0, 'hold': 0}
        self._last_log_time = time.time()

        # 로봇 입력 발행
        self._arm_target_publishers = {
            side: self.create_publisher(PoseStamped, f'/robot/{side}/arm_target', STREAM_QOS) for side in ARM_SIDES}
        self._joint_target_publisher = self.create_publisher(JointState, '/robot/joint_target', STREAM_QOS)
        self._hand_target_publisher = self.create_publisher(JointState, '/robot/hand_target', QUEUE_QOS)

        # 로봇 ready 복귀 서비스 (대상 사람 변경 시 호출)
        self._ready_client = self.create_client(Trigger, '/robot/ready')

        # 로봇 출력 구독
        for side in ARM_SIDES:
            self.create_subscription(
                PoseStamped, f'/robot/{side}/arm_state', partial(self.arm_state_callback, side), STREAM_QOS)
        self.create_subscription(String, '/robot/control_state', self.control_state_callback, LATCHED_QOS)
        self.create_subscription(JointState, '/robot/joint_states', self.joint_state_callback, QUEUE_QOS)

        # 사람 포즈 구독
        body_topic = self.get_parameter('body_topic').value
        hand_topic = self.get_parameter('hand_topic').value
        self.create_subscription(BodyPoseArray, body_topic, self.body_callback, 10)
        self.create_subscription(HandPoseArray, hand_topic, self.hand_callback, 10)

        # 사람 놓침 확인 + 사람이 안 보일 때 제자리 유지 목표 발행 주기
        self.create_timer(1.0 / self.get_parameter('hold_rate').value, self.publish_hold_targets)

        self.get_logger().info(
            f'구독: {body_topic}, {hand_topic} → 발행: 팔 {self._enable_arm}, 머리 {self._enable_head}, '
            f'손 {self._enable_hand}'
            + (' | 핸드 전용: 팔/머리 제자리 유지' if self._hand_only else ''))

    def control_state_callback(self, state_msg):
        """제어 상태(JSON)를 갱신하고, following 진입 또는 sync_epoch 변경 시 기준 재설정을 예약한다."""
        try:
            control_state = json.loads(state_msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'control_state JSON 해석 실패: {state_msg.data}')
            return

        control_mode = control_state.get('mode')
        sync_epoch = control_state.get('sync_epoch')
        if control_mode != self._control_mode or sync_epoch != self._sync_epoch:
            self.get_logger().info(f'제어 상태: {control_mode} (sync_epoch {sync_epoch})')
            self._resync_pending = set(ARM_SIDES) | {'head'}
        # 대상 변경으로 ready 복귀 후 following 진입하면 정지 시작
        if control_mode == FOLLOWING_MODE and self._control_mode != FOLLOWING_MODE and self._home_pause_pending:
            self._home_pause_pending = False
            self._home_pause_until = time.time() + self._home_pause_duration
            self.get_logger().info(f'ready 자세 정지 {self._home_pause_duration:.1f}초 후 추종 시작')
        self._control_mode = control_mode
        self._sync_epoch = sync_epoch

    def arm_state_callback(self, side, pose_msg):
        """로봇 팔 끝단 현재 포즈(base 기준)와 수신 시각을 저장한다."""
        position = pose_msg.pose.position
        orientation = pose_msg.pose.orientation
        self._robot_arm_states[side] = (
            np.array([position.x, position.y, position.z]),
            np.array([orientation.x, orientation.y, orientation.z, orientation.w]),
            time.time())

    def joint_state_callback(self, joint_state_msg):
        """로봇 관절 측정값 중 머리 관절(head_0, head_1)과 수신 시각을 저장한다."""
        joint_positions = dict(zip(joint_state_msg.name, joint_state_msg.position))
        if all(joint_name in joint_positions for joint_name in HEAD_JOINT_NAMES):
            self._robot_head_state = (
                np.array([joint_positions[joint_name] for joint_name in HEAD_JOINT_NAMES]), time.time())

    def hand_callback(self, hand_array_msg):
        """손 키포인트를 저장하고(팔 회전용), 보이는 손만 Inspire 명령으로 리타게팅해 발행한다 (쥠 정도는 팔 고정 판단에 전달)."""
        receive_time = time.time()
        stamp_seconds = stamp_to_seconds(hand_array_msg.header.stamp)
        joint_names = []
        joint_positions = []
        for hand_pose in hand_array_msg.hands:
            keypoints_3d = np.array([[point.x, point.y, point.z] for point in hand_pose.keypoints_3d])
            self._latest_hands[hand_pose.side] = (keypoints_3d, receive_time)

            # 손별 6개 명령 (이름: {side}_{관절})
            if self._hand_retargeter:
                commands = self._hand_retargeter.retarget(hand_pose.side, keypoints_3d)
                if hand_pose.side in self._arm_retargeters:
                    self._arm_retargeters[hand_pose.side].update_grasp_state(
                        self._hand_retargeter.compute_closure(commands), stamp_seconds)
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
        """대상 전신으로 팔/머리 목표를 계산해 발행한다 (로봇 following 상태일 때만)."""
        receive_time = time.time()
        if not body_array_msg.bodies or self._hand_only:
            self.log_status()
            return

        # 사람을 놓쳤다가 다시 찾으면 기준 재설정 (로봇은 그동안 현재 자세 유지)
        is_reacquired = receive_time - self._last_body_time > self._human_lost_timeout
        if is_reacquired:
            self.get_logger().info('사람 추적 재개 → 기준 재설정 예약')
            self._resync_pending = set(ARM_SIDES) | {'head'}
        self._last_body_time = receive_time
        self._lost_ready_requested = False

        # 대상 사람이 처음 잡히거나 바뀌거나 다시 잡히면 로봇 ready 복귀 요청 (이전 기준으로 목표를 내지 않도록 이번 프레임은 건너뜀)
        body_pose = body_array_msg.bodies[0]
        if self.check_target_change(body_pose.track_id, is_reacquired):
            self._resync_pending = set(ARM_SIDES) | {'head'}
            self.log_status()
            return

        # following 이 아니거나 ready 자세 정지 중이면 보내지 않음 (다시 추종할 때 기준 재설정)
        if self._control_mode != FOLLOWING_MODE or self.is_home_paused:
            self._resync_pending = set(ARM_SIDES) | {'head'}
            self.log_status()
            return

        if self._enable_arm:
            self.publish_arm_targets(body_array_msg.header.stamp, body_pose, receive_time)
        if self._enable_head:
            self.publish_head_target(body_array_msg.header.stamp, body_pose, receive_time)
        self.log_status()

    def check_target_change(self, track_id, is_reacquired):
        """following 중 대상 ID 가 바뀌었거나 다시 잡히면 /robot/ready 를 호출하고 True 를 반환한다 (returning 중엔 기록만)."""
        is_new_target = track_id != self._followed_track_id or is_reacquired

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

    def publish_arm_targets(self, stamp, body_pose, receive_time):
        """몸통 기준 손목 위치/손 회전 → 좌/우 팔 끝단 목표 포즈를 발행한다."""
        stamp_seconds = stamp_to_seconds(stamp)
        joints_3d = np.array([[point.x, point.y, point.z] for point in body_pose.keypoints_3d])
        torso_origin, torso_rotation = compute_torso_frame(joints_3d)

        for side in ARM_SIDES:
            arm_retargeter = self._arm_retargeters[side]

            # 사람 손목 위치 (몸통 기준)
            wrist_position = torso_rotation.T @ (joints_3d[MHR70_WRIST[side]] - torso_origin)

            # 손 회전 (몸통 기준, 최근 손 검출이 없으면 None → 회전 기준 비움)
            hand_rotation = None
            latest_hand = self._latest_hands.get(side)
            if latest_hand and receive_time - latest_hand[1] < self._hand_timeout:
                hand_rotation = torso_rotation.T @ compute_hand_rotation(latest_hand[0])
            else:
                arm_retargeter.clear_rotation_reference()

            # 기준 재설정 (최근 로봇 팔 상태가 있어야 함)
            if side in self._resync_pending:
                arm_state = self._robot_arm_states[side]
                if arm_state is None or receive_time - arm_state[2] > self._robot_state_timeout:
                    self.get_logger().warn(f'[{side}] 로봇 arm_state 대기 중', throttle_duration_sec=2.0)
                    continue
                arm_retargeter.reset_reference(arm_state[0], arm_state[1], wrist_position, stamp_seconds)
                self._resync_pending.discard(side)

            # 팔 목표 발행 (base 기준)
            target_position, target_quaternion = arm_retargeter.compute_target(
                wrist_position, hand_rotation, stamp_seconds)
            arm_target_msg = PoseStamped()
            arm_target_msg.header.stamp = stamp
            arm_target_msg.header.frame_id = 'base'
            arm_target_msg.pose.position.x, arm_target_msg.pose.position.y, arm_target_msg.pose.position.z = \
                (float(value) for value in target_position)
            (arm_target_msg.pose.orientation.x, arm_target_msg.pose.orientation.y,
             arm_target_msg.pose.orientation.z, arm_target_msg.pose.orientation.w) = \
                (float(value) for value in target_quaternion)
            self._arm_target_publishers[side].publish(arm_target_msg)
            self._publish_counts['arm'] += 1

    def publish_head_target(self, stamp, body_pose, receive_time):
        """FAB 얼굴 관절 머리 방향 → 로봇 head_0(yaw), head_1(pitch) 목표를 발행한다."""
        stamp_seconds = stamp_to_seconds(stamp)
        joints_3d = np.array([[point.x, point.y, point.z] for point in body_pose.keypoints_3d])
        human_head_angles = compute_head_angles(joints_3d)

        # 기준 재설정 (최근 로봇 머리 관절값이 있어야 함)
        if 'head' in self._resync_pending:
            if self._robot_head_state is None or receive_time - self._robot_head_state[1] > self._robot_state_timeout:
                self.get_logger().warn('로봇 머리 joint_states 대기 중', throttle_duration_sec=2.0)
                return
            self._head_retargeter.reset_reference(self._robot_head_state[0], human_head_angles, stamp_seconds)
            self._resync_pending.discard('head')

        # 머리 목표 발행
        head_angles = self._head_retargeter.compute_target(human_head_angles, stamp_seconds)
        head_target_msg = JointState()
        head_target_msg.header.stamp = stamp
        head_target_msg.name = list(HEAD_JOINT_NAMES)
        head_target_msg.position = [float(angle) for angle in head_angles]
        self._joint_target_publisher.publish(head_target_msg)
        self._publish_counts['head'] += 1

    def publish_hold_targets(self):
        """사람 포즈로 목표를 못 보내는 동안(대기·복귀·ready 정지 중, 사람 미검출) 로봇 현재 팔/머리 자세를 목표로 보낸다 (제자리 유지)."""
        # 사람 놓침이면 ready 복귀 요청
        self.check_human_lost()

        now = time.time()
        is_body_tracked = now - self._last_body_time <= self._human_lost_timeout
        if self._control_mode == FOLLOWING_MODE and is_body_tracked and not self.is_home_paused and not self._hand_only:
            return

        # 팔: 마지막 arm_state 를 그대로 목표로 (로봇 제어 준비 중 상태 발행이 멈춰도 계속 보냄)
        stamp = self.get_clock().now().to_msg()
        if self._enable_arm:
            for side in ARM_SIDES:
                arm_state = self._robot_arm_states[side]
                if arm_state is None:
                    continue
                arm_target_msg = PoseStamped()
                arm_target_msg.header.stamp = stamp
                arm_target_msg.header.frame_id = 'base'
                arm_target_msg.pose.position.x, arm_target_msg.pose.position.y, arm_target_msg.pose.position.z = \
                    (float(value) for value in arm_state[0])
                (arm_target_msg.pose.orientation.x, arm_target_msg.pose.orientation.y,
                 arm_target_msg.pose.orientation.z, arm_target_msg.pose.orientation.w) = \
                    (float(value) for value in arm_state[1])
                self._arm_target_publishers[side].publish(arm_target_msg)

        # 머리: 마지막 머리 관절 측정값을 그대로 목표로
        if self._enable_head and self._robot_head_state is not None:
            head_target_msg = JointState()
            head_target_msg.header.stamp = stamp
            head_target_msg.name = list(HEAD_JOINT_NAMES)
            head_target_msg.position = [float(angle) for angle in self._robot_head_state[0]]
            self._joint_target_publisher.publish(head_target_msg)

        # 사람이 다시 보이면 그때 로봇 자세를 새 기준으로
        self._resync_pending = set(ARM_SIDES) | {'head'}
        self._publish_counts['hold'] += 1
        self.log_status()

    def log_status(self):
        """일정 주기로 제어 상태와 목표별 발행 주기를 로그로 남긴다."""
        elapsed = time.time() - self._last_log_time
        if elapsed < self._log_interval:
            return

        rates = {name: count / elapsed for name, count in self._publish_counts.items()}
        self.get_logger().info(
            f'[텔레옵] 상태 {self._control_mode} (sync_epoch {self._sync_epoch}) | 발행 Hz: '
            f'팔 {rates["arm"] / len(ARM_SIDES):.1f}, 머리 {rates["head"]:.1f}, 손 {rates["hand"]:.1f}, '
            f'제자리 유지 {rates["hold"]:.1f}')
        self._publish_counts = {name: 0 for name in self._publish_counts}
        self._last_log_time = time.time()


def main(args=None):
    rclpy.init(args=args)
    teleop_node = TeleopNode()
    try:
        rclpy.spin(teleop_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        teleop_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
