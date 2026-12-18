"""MuJoCo 시뮬레이션 노드: 실제 로봇 드라이버(robot 브랜치)와 같은 하드웨어 ROS 인터페이스를 MuJoCo 로 제공한다.

로봇 본체 (/rby1/*)
  구독  joint_command (JointState)   몸 관절 목표 [rad], 스트림이 열려 있을 때만 서보에 반영
  발행  joint_states (JointState)    몸 관절 측정 위치·속도·토크
        status (rby1_interfaces/RobotStatus, 마지막 값 유지)  connected, streaming, power, emo_pressed, ready, control_manager
        battery_state (BatteryState)  배터리 전압·잔량 (항상 정상)
        {left,right}/ft_sensor (WrenchStamped) 손목 힘·토크
  서비스 prepare_control / start_stream / stop_stream (Trigger)  제어 준비(전원·서보·제어 관리자), 스트림 열기·닫기
손 (/rby1/hand/*)
  구독  command (JointState)         URDF 구동 관절 목표 [rad] (한 손의 관절 6개가 모두 있는 손만)
  발행  joint_states (JointState)    URDF 구동 관절 측정 [rad] (position만)
        status (rby1_interfaces/HandStatus, 마지막 값 유지)  손별 준비·오류·구동기 힘 [N]
구동 관절: {side}_{little,ring,middle,index}_1_joint, {side}_thumb_2_joint(엄지 굽힘), {side}_thumb_1_joint(엄지 회전).
rad = 굽힘(0 펼침 ~ 1 굽힘) × 관절 상한 (robot 브랜치 inspire_driver 와 같은 변환).
머리 카메라 (/rby1/camera/color/*, 실제 로봇 d455_camera 와 같은 토픽)
  발행  image_raw/compressed (CompressedImage, JPEG)  MuJoCo head_camera 렌더링, camera_rate 주기
        camera_info (CameraInfo, 마지막 값 유지)       시작 시 1회
장면 (/sim/*)
  서비스 reset_scene (Trigger)        블록을 처음 위치로
베이스 (/rby1/cmd_vel): Twist.linear.x 전후진 속도 [m/s]
스트림이 열린 뒤 command_timeout 동안 몸 관절 목표가 없으면 스트림을 닫고 제자리에 선다.
물리는 메인 스레드에서 실시간으로 진행하고, ROS 콜백은 별도 스레드에서 돈다.
"""
import array
import io
import math
import os
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, WrenchStamped
from PIL import Image
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, JointState
from std_srvs.srv import Trigger

from rby1_interfaces.msg import HandSideStatus, HandStatus, RobotStatus

from rby1_sim.mujoco_world import BODY_JOINT_NAMES, FINGER_NAMES, HAND_SIDES, MujocoWorld

# 하드웨어 인터페이스 QoS (연속 스트림 / 마지막 값 유지)
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

# 손 구동 관절 이름 접미사와 관절 상한 [rad] (FINGER_NAMES 순서, robot 브랜치 inspire_driver config.HAND_JOINTS 와 같음)
HAND_JOINTS = (
    ('little_1_joint', 1.4381),
    ('ring_1_joint', 1.4381),
    ('middle_1_joint', 1.4381),
    ('index_1_joint', 1.4381),
    ('thumb_2_joint', 0.5864),
    ('thumb_1_joint', 1.1641),
)
HAND_JOINT_NAMES = {side: [f'{side}_{suffix}' for suffix, _ in HAND_JOINTS] for side in HAND_SIDES}
HAND_JOINT_UPPER_RAD = [upper for _, upper in HAND_JOINTS]

# 구동기 힘 단위 변환 (g → N)
GRAM_FORCE_N = 9.80665e-3

# 시뮬 배터리 상태 (항상 정상)
SIM_BATTERY_VOLTAGE = 48.0

# 손목 힘 센서 좌표계 이름
FT_SENSOR_FRAMES = {'right': 'FT_sensor_R', 'left': 'FT_sensor_L'}

# 머리 카메라 영상 좌표계 이름 (컬러 광학 프레임: x 우, y 하, z 전방)
CAMERA_FRAME_ID = 'camera_color_optical_frame'

# 물리 진행: 한 번에 따라잡을 최대 지연 [s] (넘으면 실시간 기준을 다시 잡음)
MAX_PHYSICS_LAG = 0.1


class SimNode(Node):
    """하드웨어 인터페이스(로봇 본체·손·장면)를 MujocoWorld 에 연결한다."""

    def __init__(self):
        super().__init__('sim_node')

        # 파라미터 선언
        default_scene = os.path.join(get_package_share_directory('rby1_sim'), 'mjcf', 'scene.xml')
        self.declare_parameter('scene_file', default_scene)
        self.declare_parameter('initial_body_positions', [0.0] * len(BODY_JOINT_NAMES))
        self.declare_parameter('joint_state_rate', 100.0)
        self.declare_parameter('hand_state_rate', 30.0)
        self.declare_parameter('status_rate', 10.0)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('show_viewer', True)
        self.declare_parameter('viewer_rate', 60.0)
        self.declare_parameter('log_interval', 5.0)
        self.declare_parameter('initial_base_position', -0.40)
        self.declare_parameter('camera_enabled', True)
        self.declare_parameter('camera_name', 'head_camera')
        self.declare_parameter('camera_width', 640)
        self.declare_parameter('camera_height', 480)
        self.declare_parameter('camera_rate', 30.0)
        self.declare_parameter('camera_jpeg_quality', 80)

        self._command_timeout = self.get_parameter('command_timeout').value
        self._show_viewer = self.get_parameter('show_viewer').value
        self._viewer_rate = self.get_parameter('viewer_rate').value
        self._log_interval = self.get_parameter('log_interval').value
        self._camera_enabled = self.get_parameter('camera_enabled').value
        self._camera_name = self.get_parameter('camera_name').value
        self._camera_width = self.get_parameter('camera_width').value
        self._camera_height = self.get_parameter('camera_height').value
        self._camera_rate = self.get_parameter('camera_rate').value
        self._camera_jpeg_quality = self.get_parameter('camera_jpeg_quality').value
        # MuJoCo 장면 (베이스는 물러난 위치에서 시작)
        self._world = MujocoWorld(
            self.get_parameter('scene_file').value,
            np.array(self.get_parameter('initial_body_positions').value, dtype=float),
            self.get_parameter('initial_base_position').value,
            self.get_logger())

        self._last_velocity_time = float("-inf")

        # 로봇 본체 상태: 제어 준비(제어 관리자 활성), 스트림 열림, 마지막 몸 관절 목표 수신 시각
        self._control_prepared = False
        self._streaming = False
        self._last_command_time = 0.0
        self._state_lock = threading.Lock()

        # 통계 (상태 로그용): 몸·손 목표 수신 수, 무시한 몸 목표 수, 물리 스텝 수
        self._statistics = {'body_command': 0, 'ignored_command': 0, 'hand_command': 0, 'physics_step': 0,
                            'camera_frame': 0}
        self._last_log_time = time.monotonic()
        self._last_log_sim_time = 0.0

        # 로봇 본체 발행·구독·서비스
        self._joint_state_publisher = self.create_publisher(JointState, '/rby1/joint_states', STREAM_QOS)
        self._status_publisher = self.create_publisher(RobotStatus, '/rby1/status', LATCHED_QOS)
        self._battery_publisher = self.create_publisher(BatteryState, '/rby1/battery_state', STREAM_QOS)
        self._ft_sensor_publishers = {
            side: self.create_publisher(WrenchStamped, f'/rby1/{side}/ft_sensor', STREAM_QOS)
            for side in HAND_SIDES}
        self.create_subscription(JointState, '/rby1/joint_command', self.joint_command_callback, STREAM_QOS)
        self.create_service(Trigger, '/rby1/prepare_control', self.prepare_control_callback)
        self.create_service(Trigger, '/rby1/start_stream', self.start_stream_callback)
        self.create_service(Trigger, '/rby1/stop_stream', self.stop_stream_callback)

        # 손 발행·구독
        self._hand_state_publisher = self.create_publisher(JointState, '/rby1/hand/joint_states', STREAM_QOS)
        self._hand_status_publisher = self.create_publisher(HandStatus, '/rby1/hand/status', LATCHED_QOS)
        self.create_subscription(JointState, '/rby1/hand/command', self.hand_command_callback, STREAM_QOS)

        # 장면 초기화 서비스
        self.create_service(Trigger, '/sim/reset_scene', self.reset_scene_callback)

        self.create_subscription(Twist, '/rby1/cmd_vel', self.velocity_callback, STREAM_QOS)

        # 머리 카메라 영상·내부 파라미터 발행 (렌더링은 물리 스레드에서 camera_rate 주기)
        if self._camera_enabled:
            self._image_publisher = self.create_publisher(
                CompressedImage, '/rby1/camera/color/image_raw/compressed', STREAM_QOS)
            self._camera_info_publisher = self.create_publisher(CameraInfo, '/rby1/camera/color/camera_info', LATCHED_QOS)
            self._camera_info_publisher.publish(self.make_camera_info())

        # 발행·감시 주기
        self.create_timer(1.0 / self.get_parameter('joint_state_rate').value, self.publish_robot_state)
        self.create_timer(1.0 / self.get_parameter('hand_state_rate').value, self.publish_hand_state)
        self.create_timer(1.0 / self.get_parameter('status_rate').value, self.publish_status)
        self.create_timer(0.02, self.check_command_timeout)

        self.get_logger().info(
            f'시뮬 노드 준비: /rby1/* (몸 {len(BODY_JOINT_NAMES)}관절), /rby1/hand/* (손 {len(HAND_SIDES)}개), '
            f'/sim/reset_scene, 명령 끊김 {self._command_timeout:.2f}s, 뷰어 {self._show_viewer}, '
            f'베이스 초기 위치 {self._world.base_position():+.2f} m, '
            f'카메라 {self._camera_name if self._camera_enabled else "끔"} '
            f'{self._camera_width}x{self._camera_height}@{self._camera_rate:.0f}Hz')

    @property
    def world(self):
        return self._world

    @property
    def show_viewer(self):
        return self._show_viewer

    @property
    def viewer_rate(self):
        return self._viewer_rate

    @property
    def camera_enabled(self):
        return self._camera_enabled

    @property
    def camera_name(self):
        return self._camera_name

    @property
    def camera_width(self):
        return self._camera_width

    @property
    def camera_height(self):
        return self._camera_height

    @property
    def camera_rate(self):
        return self._camera_rate

    def make_camera_info(self):
        """MuJoCo 카메라 세로 화각으로 핀홀 내부 파라미터(정사각 픽셀, 주점 = 영상 중심, 왜곡 없음) CameraInfo 를 만든다."""
        fovy_rad = math.radians(self._world.model.cam_fovy[self._world.model.camera(self._camera_name).id])
        focal_px = self._camera_height / 2.0 / math.tan(fovy_rad / 2.0)
        center_x, center_y = self._camera_width / 2.0, self._camera_height / 2.0

        info_msg = CameraInfo()
        info_msg.header.stamp = self.get_clock().now().to_msg()
        info_msg.header.frame_id = CAMERA_FRAME_ID
        info_msg.width = self._camera_width
        info_msg.height = self._camera_height
        info_msg.distortion_model = 'plumb_bob'
        info_msg.d = [0.0] * 5
        info_msg.k = [focal_px, 0.0, center_x, 0.0, focal_px, center_y, 0.0, 0.0, 1.0]
        info_msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info_msg.p = [focal_px, 0.0, center_x, 0.0, 0.0, focal_px, center_y, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.get_logger().info(f'카메라 내부 파라미터: f={focal_px:.1f} px, c=({center_x:.1f}, {center_y:.1f})')
        return info_msg

    def publish_camera_frame(self, pixels, stamp):
        """렌더링한 RGB 영상 (H, W, 3) 을 JPEG 로 압축해 렌더링 시각을 붙여 발행한다."""
        buffer = io.BytesIO()
        Image.fromarray(pixels).save(buffer, format='JPEG', quality=self._camera_jpeg_quality)

        image_msg = CompressedImage()
        image_msg.header.stamp = stamp.to_msg()
        image_msg.header.frame_id = CAMERA_FRAME_ID
        image_msg.format = 'jpeg'
        image_msg.data = array.array('B', buffer.getvalue())
        self._image_publisher.publish(image_msg)
        self._statistics['camera_frame'] += 1

    def count_physics_step(self):
        """물리 스텝 수를 센다 (상태 로그용)."""
        self._statistics['physics_step'] += 1

    def prepare_control_callback(self, request, response):
        """제어 준비(전원·서보·제어 관리자 활성)를 흉내 낸다 (항상 성공)."""
        with self._state_lock:
            self._control_prepared = True
        response.success = True
        response.message = '시뮬 제어 준비 완료 (전원·서보·제어 관리자)'
        self.get_logger().info(response.message)
        return response

    def start_stream_callback(self, request, response):
        """명령 스트림을 연다 (제어 준비 전이면 실패). 열 때 서보 목표는 현재 자세."""
        with self._state_lock:
            if not self._control_prepared:
                response.success = False
                response.message = '제어 준비 전 (prepare_control 먼저)'
                self.get_logger().warn(response.message)
                return response
            self._world.set_base_velocity(0.0)
            self._world.hold_body_pose()
            self._streaming = True
            self._last_command_time = time.monotonic()
        response.success = True
        response.message = '명령 스트림 열림'
        self.get_logger().info(response.message)
        return response

    def stop_stream_callback(self, request, response):
        """명령 스트림을 닫고 현재 자세로 선다."""
        self.close_stream('stop_stream 요청')
        response.success = True
        response.message = '명령 스트림 닫힘 (현재 자세 유지)'
        return response

    def close_stream(self, reason):
        """스트림이 열려 있으면 닫고 서보 목표를 현재 자세로 맞춘다."""
        with self._state_lock:
            if not self._streaming:
                return
            self._streaming = False
            self._world.set_base_velocity(0.0)
            self._world.hold_body_pose()
        self.get_logger().info(f'명령 스트림 닫힘 ({reason}) — 현재 자세 유지')

    def check_command_timeout(self):
        """스트림이 열린 채 command_timeout 동안 몸 관절 목표가 없으면 스트림을 닫는다."""
        with self._state_lock:
            if time.monotonic() - self._last_velocity_time > self._command_timeout:
                self._world.set_base_velocity(0.0)
            is_timed_out = self._streaming and time.monotonic() - self._last_command_time > self._command_timeout
        if is_timed_out:
            self.close_stream(f'목표 {self._command_timeout:.2f}s 끊김')

    def joint_command_callback(self, command_msg):
        """몸 관절 목표를 스트림이 열려 있을 때만 서보에 반영한다."""
        with self._state_lock:
            if not self._streaming:
                self._statistics['ignored_command'] += 1
                return
            self._last_command_time = time.monotonic()
        self._world.set_body_targets(command_msg.name, command_msg.position)
        self._statistics['body_command'] += 1

    def hand_command_callback(self, command_msg):
        """손 구동 관절 목표 [rad] 를 굽힘(0~1)으로 바꿔 손별 서보 목표로 반영한다 (관절 6개가 다 있는 손만)."""
        commands = dict(zip(command_msg.name, command_msg.position))
        for side in HAND_SIDES:
            if all(joint in commands for joint in HAND_JOINT_NAMES[side]):
                self._world.set_hand_bends(side, [
                    float(commands[joint]) / upper for joint, upper in zip(HAND_JOINT_NAMES[side], HAND_JOINT_UPPER_RAD)])
        self._statistics['hand_command'] += 1

    def velocity_callback(self, message):
        with self._state_lock:
            if self._control_prepared:
                self._last_velocity_time = time.monotonic()
                self._world.set_base_velocity(message.linear.x)

    def reset_scene_callback(self, request, response):
        """블록을 처음 위치로 되돌린다."""
        self._world.reset_scene()
        response.success = True
        response.message = '장면 초기화 완료'
        return response

    def publish_robot_state(self):
        """몸 관절 측정값과 손목 힘 센서를 발행한다."""
        stamp = self.get_clock().now().to_msg()

        # 몸 관절 위치·속도·토크
        positions, velocities, efforts = self._world.body_joint_state()
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = stamp
        angle, rate = self._world.wheel_state()
        joint_state_msg.name = list(BODY_JOINT_NAMES) + ['left_wheel', 'right_wheel']
        joint_state_msg.position = positions.tolist() + [angle] * 2
        joint_state_msg.velocity = velocities.tolist() + [rate] * 2
        joint_state_msg.effort = efforts.tolist() + [0.0] * 2
        self._joint_state_publisher.publish(joint_state_msg)

        # 손목 힘·토크
        for side in HAND_SIDES:
            force, torque = self._world.ft_sensor(side)
            wrench_msg = WrenchStamped()
            wrench_msg.header.stamp = stamp
            wrench_msg.header.frame_id = FT_SENSOR_FRAMES[side]
            wrench_msg.wrench.force.x, wrench_msg.wrench.force.y, wrench_msg.wrench.force.z = force.tolist()
            wrench_msg.wrench.torque.x, wrench_msg.wrench.torque.y, wrench_msg.wrench.torque.z = torque.tolist()
            self._ft_sensor_publishers[side].publish(wrench_msg)

    def publish_hand_state(self):
        """손별 구동 관절 측정 [rad] (굽힘 × 상한) 을 발행한다."""
        # 손별 관절 이름·각도 수집
        joint_names = []
        joint_positions = []
        for side in HAND_SIDES:
            bends, _ = self._world.hand_state(side)
            joint_names += HAND_JOINT_NAMES[side]
            joint_positions += [float(bend) * upper for bend, upper in zip(bends, HAND_JOINT_UPPER_RAD)]

        # 손 측정값 메시지 발행
        hand_state_msg = JointState()
        hand_state_msg.header.stamp = self.get_clock().now().to_msg()
        hand_state_msg.name = joint_names
        hand_state_msg.position = joint_positions
        self._hand_state_publisher.publish(hand_state_msg)

    def publish_status(self):
        """로봇 본체·손 상태를 발행하고 주기적으로 상태 로그를 남긴다."""
        with self._state_lock:
            control_prepared = self._control_prepared
            streaming = self._streaming

        stamp = self.get_clock().now().to_msg()

        # 로봇 본체 상태 (전원·비상정지는 항상 정상)
        robot_status_msg = RobotStatus()
        robot_status_msg.header.stamp = stamp
        robot_status_msg.connected = True
        robot_status_msg.streaming = streaming
        robot_status_msg.mobility_streaming = time.monotonic() - self._last_velocity_time <= self._command_timeout
        robot_status_msg.power = True
        robot_status_msg.emo_pressed = False
        robot_status_msg.ready = True
        robot_status_msg.control_manager = 'Enabled' if control_prepared else 'Idle'
        self._status_publisher.publish(robot_status_msg)

        # 배터리 상태 (항상 가득)
        battery_msg = BatteryState()
        battery_msg.header.stamp = stamp
        battery_msg.voltage = SIM_BATTERY_VOLTAGE
        battery_msg.percentage = 1.0
        battery_msg.present = True
        self._battery_publisher.publish(battery_msg)

        # 손 상태 (항상 준비, 구동기 힘은 시뮬 측정값 [N], 온도는 없음)
        hand_status_msg = HandStatus()
        hand_status_msg.header.stamp = stamp
        for side in HAND_SIDES:
            _, forces = self._world.hand_state(side)
            hand_status_msg.hands.append(HandSideStatus(
                side=side, ready=True, frozen=False, joint_names=HAND_JOINT_NAMES[side],
                error=[0] * len(FINGER_NAMES), temperature=[],
                actuator_force=[float(force) * GRAM_FORCE_N for force in forces]))
        self._hand_status_publisher.publish(hand_status_msg)

        self.log_status(streaming)

    def log_status(self, streaming):
        """log_interval 마다 실시간 비율, 목표 수신 주기, 스트림 상태를 로그로 남긴다."""
        now = time.monotonic()
        elapsed = now - self._last_log_time
        if elapsed < self._log_interval:
            return

        sim_time = self._world.sim_time
        real_time_factor = (sim_time - self._last_log_sim_time) / elapsed
        rates = {name: count / elapsed for name, count in self._statistics.items()}
        self.get_logger().info(
            f'[시뮬] 실시간 비율 {real_time_factor:.2f} (물리 {rates["physics_step"]:.0f} Hz) | 스트림 {streaming} | '
            f'목표 Hz: 몸 {rates["body_command"]:.1f} (무시 {rates["ignored_command"]:.1f}), 손 {rates["hand_command"]:.1f} | '
            f'카메라 {rates["camera_frame"]:.1f} Hz | '
            f'베이스 {self._world.base_position():+.2f} m')
        self._statistics = {name: 0 for name in self._statistics}
        self._last_log_time = now
        self._last_log_sim_time = sim_time


def run_physics(sim_node):
    """물리를 실시간으로 진행하고 뷰어 갱신·카메라 렌더링을 한다 (ROS 가 종료되거나 뷰어 창이 닫히면 끝)."""
    world = sim_node.world
    viewer = None
    if sim_node.show_viewer:
        viewer = mujoco.viewer.launch_passive(
            world.model, world.data, show_left_ui=False, show_right_ui=False)

    # 머리 카메라 오프스크린 렌더러 (OpenGL 문맥이 이 스레드에 묶임)
    renderer = None
    if sim_node.camera_enabled:
        renderer = mujoco.Renderer(world.model, sim_node.camera_height, sim_node.camera_width)

    try:
        # 실시간 기준: 벽시계 경과만큼 물리 스텝 진행
        start_time = time.monotonic()
        start_sim_time = world.sim_time
        last_viewer_sync = 0.0
        viewer_period = 1.0 / sim_node.viewer_rate
        last_camera_render = 0.0
        camera_period = 1.0 / sim_node.camera_rate
        while rclpy.ok():
            if viewer is not None and not viewer.is_running():
                sim_node.get_logger().info('뷰어 창 닫힘 → 시뮬 종료')
                break

            # 뒤처진 만큼 스텝 진행 (너무 밀리면 기준 재설정)
            target_sim_time = start_sim_time + (time.monotonic() - start_time)
            if target_sim_time - world.sim_time > MAX_PHYSICS_LAG:
                start_time = time.monotonic()
                start_sim_time = world.sim_time
                target_sim_time = start_sim_time
            while world.sim_time < target_sim_time:
                world.step()
                sim_node.count_physics_step()

            # 뷰어 갱신
            now = time.monotonic()
            if viewer is not None and now - last_viewer_sync >= viewer_period:
                with world.lock:
                    viewer.sync()
                last_viewer_sync = now

            # 카메라 렌더링·발행 (장면 복사만 락 안에서)
            if renderer is not None and now - last_camera_render >= camera_period:
                with world.lock:
                    renderer.update_scene(world.data, camera=sim_node.camera_name)
                    stamp = sim_node.get_clock().now()
                sim_node.publish_camera_frame(renderer.render(), stamp)
                last_camera_render = now

            time.sleep(world.timestep / 2)

    finally:
        if renderer is not None:
            renderer.close()
        if viewer is not None:
            viewer.close()


def main(args=None):
    rclpy.init(args=args)
    sim_node = SimNode()

    # ROS 콜백은 별도 스레드, 물리·뷰어는 메인 스레드
    executor = SingleThreadedExecutor()
    executor.add_node(sim_node)
    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    executor_thread = threading.Thread(target=spin, daemon=True)
    executor_thread.start()
    try:
        run_physics(sim_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        executor_thread.join()
        sim_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
