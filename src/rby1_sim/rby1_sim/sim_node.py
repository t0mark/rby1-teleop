"""MuJoCo 시뮬레이션 노드: 실제 로봇 드라이버(robot 브랜치)와 같은 하드웨어 ROS 인터페이스를 MuJoCo 로 제공한다.

로봇 본체 (/robot/hw/*)
  구독  joint_command (JointState)   몸 관절 목표 [rad], 스트림이 열려 있을 때만 서보에 반영
  발행  joint_states (JointState)    몸 관절 측정 위치·속도·토크
        status (String JSON)        {connected, streaming, power, emo_pressed, ready, control_manager, battery}
        {left,right}/ft_sensor (WrenchStamped) 손목 힘·토크
  서비스 prepare_control / start_stream / stop_stream (Trigger)  제어 준비(전원·서보·제어 관리자), 스트림 열기·닫기
손 (/hand/*)
  구독  command (JointState)         {side}_{손가락} 굽힘 0~1
  발행  joint_states (JointState)    측정 굽힘 0~1, effort = 손가락 힘 [g]
        status (String JSON)        {device, hands: {left, right: {ready, frozen, errors, temperature}}}
장면 (/sim/*)
  서비스 reset_scene (Trigger)        블록을 처음 위치로
베이스 (control 노드 /robot/control_state 구독)
  following 이면 테이블 앞(base_follow_position), 그 외(대기·ready 복귀)면 base_retreat_distance 만큼 뒤로 물러나
  ready 복귀 경로가 테이블에 닿지 않게 한다
스트림이 열린 뒤 command_timeout 동안 몸 관절 목표가 없으면 스트림을 닫고 제자리에 선다.
물리는 메인 스레드에서 실시간으로 진행하고, ROS 콜백은 별도 스레드에서 돈다.
"""
import json
import os
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rby1_sim.mujoco_world import BODY_JOINT_NAMES, FINGER_NAMES, HAND_SIDES, MujocoWorld

# 하드웨어 인터페이스 QoS (연속 스트림 / 마지막 값 유지)
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

# 손목 힘 센서 좌표계 이름
FT_SENSOR_FRAMES = {'right': 'FT_sensor_R', 'left': 'FT_sensor_L'}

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
        self.declare_parameter('base_follow_position', 0.0)
        self.declare_parameter('base_retreat_distance', 0.4)

        self._command_timeout = self.get_parameter('command_timeout').value
        self._show_viewer = self.get_parameter('show_viewer').value
        self._viewer_rate = self.get_parameter('viewer_rate').value
        self._log_interval = self.get_parameter('log_interval').value
        self._base_follow_position = self.get_parameter('base_follow_position').value
        self._base_retreat_position = self._base_follow_position - self.get_parameter('base_retreat_distance').value

        # MuJoCo 장면 (베이스는 물러난 위치에서 시작)
        self._world = MujocoWorld(
            self.get_parameter('scene_file').value,
            np.array(self.get_parameter('initial_body_positions').value, dtype=float),
            self._base_retreat_position,
            self.get_logger())

        # 마지막으로 받은 제어 상태 (베이스 이동 판단용, 받기 전 None)
        self._control_mode = None

        # 로봇 본체 상태: 제어 준비(제어 관리자 활성), 스트림 열림, 마지막 몸 관절 목표 수신 시각
        self._control_prepared = False
        self._streaming = False
        self._last_command_time = 0.0
        self._state_lock = threading.Lock()

        # 통계 (상태 로그용): 몸·손 목표 수신 수, 무시한 몸 목표 수, 물리 스텝 수
        self._statistics = {'body_command': 0, 'ignored_command': 0, 'hand_command': 0, 'physics_step': 0}
        self._last_log_time = time.monotonic()
        self._last_log_sim_time = 0.0

        # 로봇 본체 발행·구독·서비스
        self._joint_state_publisher = self.create_publisher(JointState, '/robot/hw/joint_states', STREAM_QOS)
        self._status_publisher = self.create_publisher(String, '/robot/hw/status', LATCHED_QOS)
        self._ft_sensor_publishers = {
            side: self.create_publisher(WrenchStamped, f'/robot/hw/{side}/ft_sensor', STREAM_QOS)
            for side in HAND_SIDES}
        self.create_subscription(JointState, '/robot/hw/joint_command', self.joint_command_callback, STREAM_QOS)
        self.create_service(Trigger, '/robot/hw/prepare_control', self.prepare_control_callback)
        self.create_service(Trigger, '/robot/hw/start_stream', self.start_stream_callback)
        self.create_service(Trigger, '/robot/hw/stop_stream', self.stop_stream_callback)

        # 손 발행·구독
        self._hand_state_publisher = self.create_publisher(JointState, '/hand/joint_states', STREAM_QOS)
        self._hand_status_publisher = self.create_publisher(String, '/hand/status', LATCHED_QOS)
        self.create_subscription(JointState, '/hand/command', self.hand_command_callback, STREAM_QOS)

        # 장면 초기화 서비스
        self.create_service(Trigger, '/sim/reset_scene', self.reset_scene_callback)

        # 제어 상태 구독 (베이스 앞뒤 이동)
        self.create_subscription(String, '/robot/control_state', self.control_state_callback, LATCHED_QOS)

        # 발행·감시 주기
        self.create_timer(1.0 / self.get_parameter('joint_state_rate').value, self.publish_robot_state)
        self.create_timer(1.0 / self.get_parameter('hand_state_rate').value, self.publish_hand_state)
        self.create_timer(1.0 / self.get_parameter('status_rate').value, self.publish_status)
        self.create_timer(0.02, self.check_command_timeout)

        self.get_logger().info(
            f'시뮬 노드 준비: /robot/hw/* (몸 {len(BODY_JOINT_NAMES)}관절), /hand/* (손 {len(HAND_SIDES)}개), '
            f'/sim/reset_scene, 명령 끊김 {self._command_timeout:.2f}s, 뷰어 {self._show_viewer}, '
            f'베이스 following {self._base_follow_position:+.2f} m / 그 외 {self._base_retreat_position:+.2f} m')

    @property
    def world(self):
        return self._world

    @property
    def show_viewer(self):
        return self._show_viewer

    @property
    def viewer_rate(self):
        return self._viewer_rate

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
            self._world.hold_body_pose()
        self.get_logger().info(f'명령 스트림 닫힘 ({reason}) — 현재 자세 유지')

    def check_command_timeout(self):
        """스트림이 열린 채 command_timeout 동안 몸 관절 목표가 없으면 스트림을 닫는다."""
        with self._state_lock:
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
        """손가락 굽힘 목표 ({side}_{손가락}) 를 손별 서보 목표로 반영한다 (6개가 다 있는 손만)."""
        commands = dict(zip(command_msg.name, command_msg.position))
        for side in HAND_SIDES:
            finger_keys = [f'{side}_{finger}' for finger in FINGER_NAMES]
            if all(key in commands for key in finger_keys):
                self._world.set_hand_bends(side, [commands[key] for key in finger_keys])
        self._statistics['hand_command'] += 1

    def control_state_callback(self, state_msg):
        """제어 상태가 바뀌면 베이스 목표를 바꾼다 (following: 테이블 앞, 그 외: 뒤로 물러남)."""
        try:
            control_mode = json.loads(state_msg.data).get('mode')
        except (json.JSONDecodeError, AttributeError):
            self.get_logger().warn(f'제어 상태 해석 실패: {state_msg.data!r}')
            return
        if control_mode == self._control_mode:
            return
        self._control_mode = control_mode

        # 베이스 목표 전환
        base_target = self._base_follow_position if control_mode == 'following' else self._base_retreat_position
        self._world.set_base_target(base_target)
        self.get_logger().info(f'제어 상태 {control_mode} → 베이스 {base_target:+.2f} m 로 이동')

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
        joint_state_msg.name = list(BODY_JOINT_NAMES)
        joint_state_msg.position = positions.tolist()
        joint_state_msg.velocity = velocities.tolist()
        joint_state_msg.effort = efforts.tolist()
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
        """손별 측정 굽힘과 손가락 힘을 발행한다."""
        # 손별 굽힘·힘 수집
        finger_names = []
        finger_bends = []
        finger_forces = []
        for side in HAND_SIDES:
            bends, forces = self._world.hand_state(side)
            finger_names += [f'{side}_{finger}' for finger in FINGER_NAMES]
            finger_bends += bends.tolist()
            finger_forces += forces.tolist()

        # 손 측정값 메시지 발행
        hand_state_msg = JointState()
        hand_state_msg.header.stamp = self.get_clock().now().to_msg()
        hand_state_msg.name = finger_names
        hand_state_msg.position = finger_bends
        hand_state_msg.effort = finger_forces
        self._hand_state_publisher.publish(hand_state_msg)

    def publish_status(self):
        """로봇 본체·손 상태를 발행하고 주기적으로 상태 로그를 남긴다."""
        with self._state_lock:
            control_prepared = self._control_prepared
            streaming = self._streaming

        # 로봇 본체 상태 (하드웨어 종류 sim, 전원·비상정지·배터리는 항상 정상)
        robot_status = {
            'device': 'sim', 'connected': True, 'streaming': streaming, 'power': True, 'emo_pressed': False, 'ready': True,
            'control_manager': 'Enabled' if control_prepared else 'Idle',
            'battery': {'voltage': 48.0, 'level_percent': 100.0}}
        self._status_publisher.publish(String(data=json.dumps(robot_status)))

        # 손 상태 (항상 준비)
        hand_status = {'device': 'sim', 'hands': {
            side: {'ready': True, 'frozen': False, 'errors': [0] * len(FINGER_NAMES), 'temperature': None}
            for side in HAND_SIDES}}
        self._hand_status_publisher.publish(String(data=json.dumps(hand_status)))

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
            f'베이스 {self._world.base_position():+.2f} m')
        self._statistics = {name: 0 for name in self._statistics}
        self._last_log_time = now
        self._last_log_sim_time = sim_time


def run_physics(sim_node):
    """물리를 실시간으로 진행하고 뷰어를 갱신한다 (ROS 가 종료되거나 뷰어 창이 닫히면 끝)."""
    world = sim_node.world
    viewer = None
    if sim_node.show_viewer:
        viewer = mujoco.viewer.launch_passive(world.model, world.data, show_left_ui=False, show_right_ui=False)

    # 실시간 기준: 벽시계 경과만큼 물리 스텝 진행
    start_time = time.monotonic()
    start_sim_time = world.sim_time
    last_viewer_sync = 0.0
    viewer_period = 1.0 / sim_node.viewer_rate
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

        time.sleep(world.timestep / 2)

    if viewer is not None:
        viewer.close()


def main(args=None):
    rclpy.init(args=args)
    sim_node = SimNode()

    # ROS 콜백은 별도 스레드, 물리·뷰어는 메인 스레드
    executor = SingleThreadedExecutor()
    executor.add_node(sim_node)
    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()
    try:
        run_physics(sim_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        sim_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
