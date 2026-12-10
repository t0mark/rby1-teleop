"""RB-Y1 드라이버 노드: rby1-sdk(gRPC) 로봇을 하드웨어 ROS 인터페이스(/robot/hw/*)로 감싼다.

  구독  joint_command (JointState)   몸 관절 목표 [rad] (position), 관절 속도 상한 [rad/s] (velocity, 선택)
                                     스트림이 열려 있을 때만 로봇에 보낸다
  발행  joint_states (JointState)    관절 측정 위치·속도·토크
        status (String JSON)        {device, connected, streaming, power, emo_pressed, ready, control_manager, battery}
        {left,right}/ft_sensor (WrenchStamped) 손목 힘·토크
  서비스 prepare_control / start_stream / stop_stream (Trigger)  제어 준비(전원·서보·제어 관리자), 스트림 열기·닫기
스트림이 열린 뒤 COMMAND_TIMEOUT_S 동안 목표가 없으면 스트림을 닫는다 (로봇은 서보가 잡은 채 현재 자세 유지).
"""

import json
import logging
import threading
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rby1_driver import config
from rby1_driver.rby1_robot import COMMAND_JOINT_NAMES, Rby1Robot

logger = logging.getLogger("rby1_driver")

# 하드웨어 인터페이스 QoS (연속 스트림 / 마지막 값 유지)
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

# 손목 힘 센서 좌표계 이름
FT_SENSOR_FRAMES = {"right": "FT_sensor_R", "left": "FT_sensor_L"}

# 명령 감시 확인 주기(초)와 연결 확인 주기(초)
COMMAND_WATCHDOG_PERIOD_S = 0.02
CONNECT_CHECK_PERIOD_S = 1.0


class Rby1DriverNode(Node):
    """Rby1Robot 연결·명령 스트림과 하드웨어 인터페이스 토픽·서비스를 소유한다."""

    def __init__(self):
        super().__init__("rby1_driver")
        self._robot = Rby1Robot()

        # 스트림 열기·전송·닫기 직렬화 락과 마지막 목표 수신 시각(monotonic)
        self._stream_lock = threading.Lock()
        self._last_command_time = 0.0
        # 마지막 연결 시도 시각(monotonic, 시도 전에는 -inf)
        self._last_connect_attempt = float("-inf")

        # 로봇에 적용한 관절 속도 상한과 관절 누락 경고 여부
        self._velocity_limits: dict[str, float] = {}
        self._missing_joint_logged = False

        # 통계: 목표 전송·무시·전송 실패·측정 발행 횟수와 통계 시작 시각
        self._statistics = {"command": 0, "ignored_command": 0, "send_failure": 0, "joint_state": 0}
        self._last_log_time = time.monotonic()

        # 측정·상태 발행자
        self._joint_state_publisher = self.create_publisher(JointState, "/robot/hw/joint_states", STREAM_QOS)
        self._status_publisher = self.create_publisher(String, "/robot/hw/status", LATCHED_QOS)
        self._ft_sensor_publishers = {
            side: self.create_publisher(WrenchStamped, f"/robot/hw/{side}/ft_sensor", STREAM_QOS)
            for side in FT_SENSOR_FRAMES
        }

        # 목표 구독
        self.create_subscription(JointState, "/robot/hw/joint_command", self.joint_command_callback, STREAM_QOS)

        # 제어 서비스 (블로킹 SDK 호출이 측정 발행·명령을 막지 않도록 별도 콜백 그룹)
        service_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, "/robot/hw/prepare_control", self.prepare_control_callback,
                            callback_group=service_group)
        self.create_service(Trigger, "/robot/hw/start_stream", self.start_stream_callback,
                            callback_group=service_group)
        self.create_service(Trigger, "/robot/hw/stop_stream", self.stop_stream_callback,
                            callback_group=service_group)

        # 측정 발행·상태 발행·명령 감시 타이머
        self.create_timer(1.0 / config.ROBOT_STATE_RATE_HZ, self.publish_robot_state)
        self.create_timer(1.0 / config.STATUS_RATE_HZ, self.publish_status)
        self.create_timer(COMMAND_WATCHDOG_PERIOD_S, self.check_command_timeout)

        # 연결·재시도 타이머 (연결 시도가 블로킹이라 별도 콜백 그룹)
        self.create_timer(CONNECT_CHECK_PERIOD_S, self.connect_robot, callback_group=MutuallyExclusiveCallbackGroup())

        logger.info(
            f"rby1 드라이버 시작: {config.ROBOT_ADDRESS}, 측정 발행 {config.ROBOT_STATE_RATE_HZ:.0f} Hz, "
            f"명령 끊김 {config.COMMAND_TIMEOUT_S:.2f}s"
        )

    # ── 연결 ────────────────────────────────────────────────────────────────

    def connect_robot(self):
        """로봇에 연결돼 있지 않으면 ROBOT_RECONNECT_S 간격으로 연결을 시도한다. 반환값 없음."""
        now = time.monotonic()
        if self._robot.connected or now - self._last_connect_attempt < config.ROBOT_RECONNECT_S:
            return
        self._last_connect_attempt = now
        if not self._robot.connect():
            logger.warning(f"로봇 연결 실패 — {config.ROBOT_RECONNECT_S:.0f}초 뒤 재시도")
        self.publish_status()

    def shutdown_robot(self):
        """스트림을 닫고 로봇 연결을 끊는다 (서보·Control Manager는 유지). 반환값 없음."""
        with self._stream_lock:
            self._robot.disconnect()

    # ── 서비스 ──────────────────────────────────────────────────────────────

    def prepare_control_callback(self, request, response):
        """전원·서보·Control Manager를 명령 수신 가능 상태로 만든다 (블로킹)."""
        if not self._robot.connected:
            response.success = False
            response.message = "로봇 미연결"
        else:
            response.success = self._robot.prepare_control()
            response.message = "제어 준비 완료" if response.success else "제어 준비 실패 (로그 확인)"
        self.log_service_result("prepare_control", response)
        self.publish_status()
        return response

    def start_stream_callback(self, request, response):
        """명령 스트림을 연다 (블로킹, 제어 준비 대기 포함)."""
        if not self._robot.connected:
            response.success = False
            response.message = "로봇 미연결"
        else:
            with self._stream_lock:
                response.success = self._robot.start_stream()
                self._last_command_time = time.monotonic()
            response.message = "명령 스트림 열림" if response.success else "명령 스트림 열기 실패 (로그 확인)"
        self.log_service_result("start_stream", response)
        self.publish_status()
        return response

    def stop_stream_callback(self, request, response):
        """명령 스트림을 닫는다 (로봇은 현재 자세 유지)."""
        self.close_stream("stop_stream 요청")
        response.success = True
        response.message = "명령 스트림 닫힘 (현재 자세 유지)"
        return response

    def log_service_result(self, service_name: str, response):
        """서비스 처리 결과를 성공이면 info, 실패면 warning으로 남긴다. 반환값 없음."""
        if response.success:
            logger.info(f"{service_name}: {response.message}")
        else:
            logger.warning(f"{service_name}: {response.message}")

    # ── 명령 ────────────────────────────────────────────────────────────────

    def close_stream(self, reason: str):
        """스트림이 열려 있으면 닫고 상태를 발행한다. 반환값 없음."""
        with self._stream_lock:
            if not self._robot.streaming:
                return
            self._robot.stop_stream()
        logger.info(f"명령 스트림 닫힘 ({reason}) — 현재 자세 유지")
        self.publish_status()

    def check_command_timeout(self):
        """스트림이 열린 채 COMMAND_TIMEOUT_S 동안 목표가 없으면 스트림을 닫는다. 반환값 없음."""
        is_timed_out = (
            self._robot.streaming and time.monotonic() - self._last_command_time > config.COMMAND_TIMEOUT_S
        )
        if is_timed_out:
            self.close_stream(f"목표 {config.COMMAND_TIMEOUT_S:.2f}s 끊김")

    def joint_command_callback(self, command_msg: JointState):
        """몸 관절 목표(와 속도 상한)를 스트림이 열려 있을 때만 로봇에 보낸다. 반환값 없음."""
        if not self._robot.streaming:
            self._statistics["ignored_command"] += 1
            return

        # 명령 관절이 모두 있는 목표만 보낸다 (누락 경고는 1회)
        targets = dict(zip(command_msg.name, command_msg.position))
        missing_joints = [joint for joint in COMMAND_JOINT_NAMES if joint not in targets]
        if missing_joints:
            if not self._missing_joint_logged:
                logger.warning(f"목표에 명령 관절 누락 — 무시: {missing_joints}")
                self._missing_joint_logged = True
            self._statistics["ignored_command"] += 1
            return
        self._missing_joint_logged = False

        # 속도 상한이 실려 있고 바뀌었으면 로봇 명령에 반영
        if len(command_msg.velocity) == len(command_msg.name):
            velocity_limits = dict(zip(command_msg.name, command_msg.velocity))
            if velocity_limits != self._velocity_limits:
                self._robot.set_velocity_limits(velocity_limits)
                self._velocity_limits = velocity_limits

        # 목표 전송 (실패하면 Rby1Robot이 스트림을 닫는다)
        with self._stream_lock:
            self._last_command_time = time.monotonic()
            is_sent = self._robot.send_targets(targets, config.COMMAND_PERIOD_S)
        if is_sent:
            self._statistics["command"] += 1
            return
        self._statistics["send_failure"] += 1
        self.publish_status()

    # ── 발행 ────────────────────────────────────────────────────────────────

    def publish_robot_state(self):
        """관절 측정값과 손목 힘 센서를 발행한다 (측정값이 없거나 오래됐으면 건너뜀). 반환값 없음."""
        measurements = self._robot.joint_measurements()
        if measurements is None:
            return
        stamp = self.get_clock().now().to_msg()

        # 관절 위치·속도·토크
        joint_names = list(measurements["position"])
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = stamp
        joint_state_msg.name = joint_names
        joint_state_msg.position = [measurements["position"][joint] for joint in joint_names]
        joint_state_msg.velocity = [measurements["velocity"].get(joint, 0.0) for joint in joint_names]
        joint_state_msg.effort = [measurements["torque"].get(joint, 0.0) for joint in joint_names]
        self._joint_state_publisher.publish(joint_state_msg)
        self._statistics["joint_state"] += 1

        # 손목 힘·토크
        ft_sensors = self._robot.ft_sensors() or {}
        for side, (force, torque) in ft_sensors.items():
            wrench_msg = WrenchStamped()
            wrench_msg.header.stamp = stamp
            wrench_msg.header.frame_id = FT_SENSOR_FRAMES[side]
            wrench_msg.wrench.force.x, wrench_msg.wrench.force.y, wrench_msg.wrench.force.z = force
            wrench_msg.wrench.torque.x, wrench_msg.wrench.torque.y, wrench_msg.wrench.torque.z = torque
            self._ft_sensor_publishers[side].publish(wrench_msg)

    def publish_status(self):
        """하드웨어 상태를 발행하고 주기적으로 상태 로그를 남긴다 (ROS 종료 후면 건너뜀). 반환값 없음."""
        if not self.context.ok():
            return
        robot_status = {"device": "rby1", **self._robot.status()}
        self._status_publisher.publish(String(data=json.dumps(robot_status)))
        self.log_status(robot_status)

    def log_status(self, robot_status: dict):
        """STATS_INTERVAL_S마다 연결·스트림·제어 관리자 상태와 목표·측정 주기를 로그로 남긴다. 반환값 없음."""
        now = time.monotonic()
        elapsed = now - self._last_log_time
        if elapsed < config.STATS_INTERVAL_S:
            return

        # 주기 계산과 상태 로그
        rates = {name: count / elapsed for name, count in self._statistics.items()}
        battery = robot_status.get("battery", {})
        logger.info(
            f"[rby1] 연결 {robot_status['connected']} | 스트림 {robot_status['streaming']} | "
            f"제어 관리자 {robot_status.get('control_manager', '-')} | 비상정지 {robot_status.get('emo_pressed', '-')} | "
            f"배터리 {battery.get('level_percent', float('nan')):.0f}% | "
            f"목표 {rates['command']:.1f} Hz (무시 {rates['ignored_command']:.1f}, 실패 {rates['send_failure']:.1f}) | "
            f"측정 발행 {rates['joint_state']:.1f} Hz"
        )
        self._statistics = {name: 0 for name in self._statistics}
        self._last_log_time = now


def main(args=None):
    """로깅을 초기화하고 드라이버 노드를 종료 신호까지 실행한다."""
    logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)-8s - %(name)s - %(message)s")
    rclpy.init(args=args)
    driver_node = Rby1DriverNode()

    # 서비스·연결·나머지 콜백 그룹을 나눠 처리하는 실행기
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(driver_node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        logger.info("종료 신호 수신")
    finally:
        driver_node.shutdown_robot()
        executor.shutdown()
        driver_node.destroy_node()
        rclpy.try_shutdown()
        logger.info("rby1 드라이버 종료")


if __name__ == "__main__":
    main()
