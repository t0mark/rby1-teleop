"""ROS 로봇 백엔드: RobotBackend 계약을 하드웨어 ROS 인터페이스(/rby1/*)로 구현한다.

같은 인터페이스를 실제 로봇 드라이버(robot 브랜치)와 MuJoCo 시뮬(sim 브랜치)이 제공하므로 제어기는 둘을 구분하지 않는다.

    prepare_control() → /rby1/prepare_control 서비스 (전원·서보·제어 관리자 준비)
    start_stream()    → /rby1/start_stream 서비스
    send_targets()    → /rby1/joint_command 발행 (position = 목표 rad, velocity = 관절별 속도 상한 rad/s)
    stop_stream()     → /rby1/stop_stream 서비스
    측정값            ← /rby1/joint_states, /rby1/{left,right}/ft_sensor, /rby1/status(RobotStatus), /rby1/battery_state

측정값은 ROS 실행기 스레드의 구독 콜백과 공유하므로 락으로 보호한다.
서비스 호출은 블로킹이며, ROS 실행기 스레드가 돌고 있어야 응답을 받는다 (RosNodeRunner.start 이후 호출).
"""

import functools
import logging
import threading
import time

from geometry_msgs.msg import Twist, WrenchStamped
from sensor_msgs.msg import BatteryState, JointState
from std_srvs.srv import Trigger

from rby1_interfaces.msg import RobotStatus

from rby1_control.robot.robot_interface import HandBackend, RobotBackend
from rby1_control.ros import interfaces
from rby1_control.utils import config

logger = logging.getLogger("ros_robot")

# 몸 명령 관절 (토르소·오른팔·왼팔·머리)
COMMAND_JOINT_NAMES = (
    [f"torso_{i}" for i in range(6)]
    + [f"right_arm_{i}" for i in range(7)]
    + [f"left_arm_{i}" for i in range(7)]
    + [f"head_{i}" for i in range(2)]
)


class RosRobotBackend(RobotBackend):
    """하드웨어 인터페이스 발행·구독·서비스 클라이언트와 최신 측정값, 스트림 상태를 소유한다."""

    def __init__(self, node, hand: HandBackend | None = None):
        """node: rclpy 노드 (실행기 스레드가 돌고 있어야 한다). hand: 측정 손가락 굽힘을 제공할 손 백엔드."""
        self._node = node
        self._hand = hand

        # 발행·구독·서비스 클라이언트 (connect에서 생성, disconnect에서 정리)
        self._command_publisher = None
        self._subscriptions = []
        self._service_clients: dict[str, object] = {}

        # 최신 측정값과 수신 시각 (락으로 보호)
        self._lock = threading.Lock()
        self._positions: dict[str, float] | None = None
        self._velocities: dict[str, float] = {}
        self._torques: dict[str, float] = {}
        self._ft_sensors: dict[str, tuple[list[float], list[float]]] = {}
        self._hardware_status: dict = {}
        self._battery: dict | None = None
        self._status_time = 0.0
        self._state_rx_mono = 0.0
        self._state_stale_logged = False

        # 연결·스트림 상태와 명령에 실을 관절별 속도 상한
        self._connected = False
        self._streaming = False
        self._stream_open_mono = 0.0
        self._velocity_limits: dict[str, float] = {}

    # ── 속성 ────────────────────────────────────────────────────────────────

    @property
    def connected(self) -> bool:
        """하드웨어 측정값을 받아 연결된 상태면 True."""
        return self._connected

    @property
    def streaming(self) -> bool:
        """명령 스트림이 열려 있으면 True."""
        return self._streaming

    def set_velocity_limits(self, limits: dict[str, float]):
        """명령 velocity 필드에 실을 관절별 속도 상한 {관절명: rad/s}을 보관한다. 반환값 없음."""
        self._velocity_limits = dict(limits)

    # ── 연결 ────────────────────────────────────────────────────────────────

    def connect(self) -> bool:
        """발행·구독·서비스 클라이언트를 만들고 첫 관절 측정값을 기다린다. 반환: 연결 성공 여부 (블로킹)."""
        # 몸 관절 명령 발행자
        self._base_publisher = self._node.create_publisher(Twist, interfaces.TOPIC_HW_CMD_VEL, interfaces.STREAM_QOS)
        self._command_publisher = self._node.create_publisher(
            JointState, interfaces.TOPIC_HW_JOINT_COMMAND, interfaces.STREAM_QOS,
        )

        # 관절 측정값·손목 FT 센서·하드웨어 상태 구독
        self._subscriptions = [
            self._node.create_subscription(
                JointState, interfaces.TOPIC_HW_JOINT_STATES, self._on_joint_states, interfaces.STREAM_QOS,
            ),
            self._node.create_subscription(
                RobotStatus, interfaces.TOPIC_HW_STATUS, self._on_status, interfaces.LATCHED_QOS,
            ),
            self._node.create_subscription(
                BatteryState, interfaces.TOPIC_HW_BATTERY_STATE, self._on_battery_state, interfaces.STREAM_QOS,
            ),
        ]
        for side in interfaces.SIDES:
            self._subscriptions.append(self._node.create_subscription(
                WrenchStamped, interfaces.TOPIC_HW_FT_SENSOR[side],
                functools.partial(self._on_ft_sensor, side), interfaces.STREAM_QOS,
            ))

        # 제어 준비·스트림 서비스 클라이언트
        for service_name in (interfaces.SRV_HW_PREPARE_CONTROL, interfaces.SRV_HW_START_STREAM, interfaces.SRV_HW_STOP_STREAM):
            self._service_clients[service_name] = self._node.create_client(Trigger, service_name)

        # 첫 관절 측정값 대기
        logger.info(f"하드웨어 연결 대기: {interfaces.TOPIC_HW_JOINT_STATES} (최대 {config.HW_CONNECT_TIMEOUT_S:.0f}s)")
        deadline = time.monotonic() + config.HW_CONNECT_TIMEOUT_S
        while time.monotonic() < deadline:
            if self.joint_positions() is not None:
                self._connected = True
                logger.info(f"하드웨어 연결: 관절 {len(self._positions)}개 수신, 상태 {self._hardware_status or '수신 전'}")
                return True
            time.sleep(0.1)
        logger.error(f"하드웨어 연결 실패: {config.HW_CONNECT_TIMEOUT_S:.0f}s 동안 {interfaces.TOPIC_HW_JOINT_STATES} 수신 없음 (로봇 드라이버·시뮬 실행 확인)")
        return False

    def disconnect(self):
        """스트림을 닫고 발행·구독·서비스 클라이언트를 정리한다. 반환값 없음."""
        self.stop_stream()

        # 발행·구독·클라이언트 정리
        if self._command_publisher is not None:
            self._node.destroy_publisher(self._command_publisher)
            self._node.destroy_publisher(self._base_publisher)
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        for client in self._service_clients.values():
            self._node.destroy_client(client)
        self._command_publisher = None
        self._subscriptions = []
        self._service_clients = {}
        self._connected = False
        logger.info("하드웨어 연결 종료")

    # ── 측정값 ──────────────────────────────────────────────────────────────

    def joint_positions(self) -> dict[str, float] | None:
        """최신 관절값 스냅샷을 반환한다 (수신 전이거나 ROBOT_STATE_STALE_S 넘게 갱신이 없으면 None)."""
        with self._lock:
            if self._positions is None:
                return None
            age = time.monotonic() - self._state_rx_mono
            stale = age > config.ROBOT_STATE_STALE_S

            # 두절 시작·회복 시 한 번씩 로그
            if stale and not self._state_stale_logged:
                logger.warning(f"하드웨어 관절 측정값 두절: {age:.2f}s 동안 갱신 없음")
                self._state_stale_logged = True
            elif not stale and self._state_stale_logged:
                logger.info("하드웨어 관절 측정값 수신 회복")
                self._state_stale_logged = False
            return None if stale else dict(self._positions)

    def joint_measurements(self) -> dict[str, dict[str, float]] | None:
        """최신 관절 측정값 {position/velocity/torque: {관절명: 값}}을 반환한다 (값이 없거나 오래됐으면 None)."""
        positions = self.joint_positions()
        if positions is None:
            return None
        with self._lock:
            return {"position": positions, "velocity": dict(self._velocities), "torque": dict(self._torques)}

    def ft_sensors(self) -> dict[str, tuple[list[float], list[float]]] | None:
        """손목 FT 센서 {left/right: (힘[3] N, 토크[3] Nm)}를 반환한다 (관절 측정값이 없거나 FT 수신 전이면 None)."""
        if self.joint_positions() is None:
            return None
        with self._lock:
            return dict(self._ft_sensors) if self._ft_sensors else None

    def status(self) -> dict:
        """하드웨어 상태 {connected, streaming, power, emo_pressed, ready, control_manager, battery}를 반환한다."""
        with self._lock:
            hardware_status = dict(self._hardware_status)
            hardware_status["battery"] = self._battery
            hardware_status["motion_ready"] = (
                time.monotonic() - self._status_time < 0.5 and self._streaming
                and all(hardware_status.get(k) for k in ("connected", "streaming", "ready"))
                and hardware_status.get("control_manager") == "Enabled"
                and hardware_status.get("emo_pressed") is False
            )
        hardware_status.pop("streaming", None)
        hardware_status.pop("connected", None)
        return {"connected": self._connected, "streaming": self._streaming, **hardware_status}

    def hand_fingers(self) -> dict[str, list[float]] | None:
        """손 백엔드의 손가락 측정 굽힘을 반환한다 (손 백엔드가 없거나 준비 전이면 None)."""
        if self._hand is None:
            return None
        return self._hand.fingers()

    # ── 제어 ────────────────────────────────────────────────────────────────

    def prepare_control(self) -> bool:
        """하드웨어 제어 준비 서비스를 호출한다. 반환: 성공 여부 (블로킹)."""
        return self._call_trigger(interfaces.SRV_HW_PREPARE_CONTROL)

    def start_stream(self) -> bool:
        """명령 스트림 열기 서비스를 호출한다. 반환: 성공 여부 (블로킹)."""
        if not self._call_trigger(interfaces.SRV_HW_START_STREAM):
            return False
        self._stream_open_mono = time.monotonic()
        self._streaming = True
        return True

    def send_targets(self, named: dict[str, float], dt: float) -> bool:
        """한 주기의 몸 관절 목표를 발행한다 (dt는 하드웨어 쪽이 명령 간격으로 쓰므로 싣지 않는다). 반환: 성공 여부."""
        if not self._streaming or self._command_publisher is None:
            return False

        # 목표 관절 위치와 속도 상한(모든 관절에 있을 때만)을 JointState로 발행
        joint_names = [name for name in COMMAND_JOINT_NAMES if name in named]
        command = JointState()
        command.header.stamp = self._node.get_clock().now().to_msg()
        command.name = joint_names
        command.position = [float(named[name]) for name in joint_names]
        if all(name in self._velocity_limits for name in joint_names):
            command.velocity = [float(self._velocity_limits[name]) for name in joint_names]
        self._command_publisher.publish(command)
        return True

    def send_base_velocity(self, speed: float):
        msg = Twist()
        msg.linear.x = float(speed) if self._streaming else 0.0
        self._base_publisher.publish(msg)

    def stop_stream(self):
        """명령 스트림 닫기 서비스를 호출한다 (열려 있지 않으면 무시). 반환값 없음."""
        if not self._streaming:
            return
        self._streaming = False
        self._call_trigger(interfaces.SRV_HW_STOP_STREAM)

    def _call_trigger(self, service_name: str) -> bool:
        """Trigger 서비스를 호출하고 응답을 기다린다. 반환: 응답 success (서비스 없음·시간 초과면 False)."""
        client = self._service_clients.get(service_name)
        if client is None:
            logger.error(f"{service_name} 호출 실패: 연결 전")
            return False

        # 서비스 대기
        if not client.wait_for_service(timeout_sec=config.HW_SERVICE_TIMEOUT_S):
            logger.error(f"{service_name} 서비스 없음 ({config.HW_SERVICE_TIMEOUT_S:.0f}s 대기)")
            return False

        # 비동기 호출 후 응답 대기 (응답은 실행기 스레드가 처리)
        response_event = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(functools.partial(self._on_service_response, response_event))
        if not response_event.wait(config.HW_SERVICE_TIMEOUT_S):
            logger.error(f"{service_name} 응답 시간 초과 ({config.HW_SERVICE_TIMEOUT_S:.0f}s)")
            return False

        # 응답 로그
        response = future.result()
        log = logger.info if response.success else logger.error
        log(f"{service_name}: {'성공' if response.success else '실패'} \"{response.message}\"")
        return bool(response.success)

    def _on_service_response(self, response_event: threading.Event, future):
        """서비스 응답 도착 콜백: 대기 중인 호출을 깨운다. 반환값 없음."""
        response_event.set()

    # ── 구독 콜백 ────────────────────────────────────────────────────────────

    def _on_joint_states(self, message: JointState):
        """관절 측정값 수신 콜백: 위치·속도·토크와 수신 시각을 보관한다. 반환값 없음."""
        positions = dict(zip(message.name, map(float, message.position)))
        velocities = dict(zip(message.name, map(float, message.velocity)))
        torques = dict(zip(message.name, map(float, message.effort)))
        with self._lock:
            self._positions = positions
            self._velocities = velocities
            self._torques = torques
            self._state_rx_mono = time.monotonic()

    def _on_ft_sensor(self, side: str, message: WrenchStamped):
        """손목 FT 센서 수신 콜백: 손별 (힘, 토크)를 보관한다. 반환값 없음."""
        force = [message.wrench.force.x, message.wrench.force.y, message.wrench.force.z]
        torque = [message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z]
        with self._lock:
            self._ft_sensors[side] = (force, torque)

    def _on_battery_state(self, message: BatteryState):
        """배터리 상태 수신 콜백: {voltage, level_percent}를 보관한다. 반환값 없음."""
        battery = interfaces.battery_state_to_dict(message)
        with self._lock:
            self._battery = battery

    def _on_status(self, message: RobotStatus):
        """하드웨어 상태 수신 콜백: 상태를 보관하고, 하드웨어가 스트림을 닫았으면 스트림 상태를 내린다. 반환값 없음."""
        hardware_status = interfaces.robot_status_to_dict(message)
        with self._lock:
            self._hardware_status = hardware_status
            self._status_time = time.monotonic()

        # 스트림을 연 직후의 이전 상태는 무시하고, 그 뒤 하드웨어가 닫았으면 스트림 상태를 내림
        stream_age = time.monotonic() - self._stream_open_mono
        if self._streaming and not hardware_status.get("streaming", True) and stream_age > config.HW_STREAM_STATUS_GRACE_S:
            logger.warning("하드웨어가 명령 스트림을 닫음 (명령 끊김 감시·비상 정지 등) — 다음 명령부터 전송 실패")
            self._streaming = False
