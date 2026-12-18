"""원격 손: 손 드라이버(실제 Inspire 손 또는 시뮬)를 HandBackend 계약으로 감싼 프록시.

- set_fingers()는 목표 굽힘을 URDF 구동 관절 각도[rad]로 바꿔 /rby1/hand/command로 발행한다 (제어 중 주기마다 호출된다)
- fingers()는 /rby1/hand/joint_states(rad)를 굽힘으로 바꾼 측정값 중 신선한(HAND_STATE_STALE_S 이내) 값을 반환한다
- forces()·status()는 /rby1/hand/status(HandStatus)로 받은 손별 구동기 힘·상태를 반환한다
- stop()은 발행·구독만 정리하고 손 드라이버에 정지를 알리지 않는다 (손 드라이버는 마지막 목표를 유지)

측정값은 ROS 실행기 스레드의 구독 콜백과 공유하므로 락으로 보호한다.
"""

import logging
import threading
import time

from sensor_msgs.msg import JointState

from rby1_interfaces.msg import HandStatus

from rby1_control.robot.robot_interface import HandBackend
from rby1_control.ros import interfaces
from rby1_control.utils import config

logger = logging.getLogger("remote_hand")


class RemoteHand(HandBackend):
    """목표 발행자·측정 구독과 최신 측정값을 소유한다."""

    def __init__(self, node):
        """node: rclpy 노드."""
        self._node = node

        # 발행·구독 (start에서 생성, stop에서 정리)
        self._command_publisher = None
        self._state_subscription = None

        # 최신 측정 굽힘과 수신 시각 (락으로 보호)
        self._lock = threading.Lock()
        self._measured: dict[str, list[float]] = {}
        self._measured_rx_mono = 0.0
        # 최신 손 상태 {left/right: {ready, frozen, errors, temperature, forces}}와 수신 시각 (/rby1/hand/status)
        self._hand_status: dict[str, dict] = {}
        self._status_rx_mono = 0.0
        self._status_subscription = None

    @property
    def ready(self) -> bool:
        """손 드라이버에서 신선한 측정값을 받고 있으면 True."""
        return self.fingers() is not None

    def start(self):
        """목표 발행자와 측정·상태 구독을 만든다. 반환값 없음."""
        # 목표 발행자와 측정 구독 생성
        self._command_publisher = self._node.create_publisher(
            JointState, interfaces.TOPIC_HAND_COMMAND, interfaces.STREAM_QOS,
        )
        self._state_subscription = self._node.create_subscription(
            JointState, interfaces.TOPIC_HAND_JOINT_STATES, self._on_state, interfaces.STREAM_QOS,
        )
        self._status_subscription = self._node.create_subscription(
            HandStatus, interfaces.TOPIC_HAND_STATUS, self._on_status, interfaces.LATCHED_QOS,
        )
        logger.info(f"원격 손 시작: 목표 {interfaces.TOPIC_HAND_COMMAND}, 측정 {interfaces.TOPIC_HAND_JOINT_STATES}")

    def stop(self):
        """발행·구독을 정리한다 (손 드라이버의 손 구동은 유지). 반환값 없음."""
        # 발행·구독 정리
        if self._command_publisher is not None:
            self._node.destroy_publisher(self._command_publisher)
        for subscription in (self._state_subscription, self._status_subscription):
            if subscription is not None:
                self._node.destroy_subscription(subscription)
        self._command_publisher = None
        self._state_subscription = None
        self._status_subscription = None
        logger.info("원격 손 정지")

    def set_fingers(self, fingers: dict[str, list[float]]):
        """목표 손가락 굽힘 {left/right: [6] 0-1}를 손 드라이버로 발행한다 (시작 전이면 무시). 반환값 없음."""
        if self._command_publisher is None or fingers is None:
            return

        # 목표 굽힘을 URDF 구동 관절 각도 JointState로 발행
        stamp = self._node.get_clock().now().to_msg()
        self._command_publisher.publish(interfaces.fingers_to_hw_hand_command(fingers, stamp))

    def fingers(self) -> dict[str, list[float]] | None:
        """신선한 측정 손가락 굽힘 {left/right: [6] 0-1}를 반환한다 (없거나 오래됐으면 None)."""
        # 신선도 확인 후 스냅샷 반환
        with self._lock:
            if not self._measured or time.monotonic() - self._measured_rx_mono > config.HAND_STATE_STALE_S:
                return None
            return {side: list(values) for side, values in self._measured.items()}

    def forces(self) -> dict[str, list[float]] | None:
        """신선한 구동기 힘 {left/right: [6] g}를 반환한다 (없거나 오래됐으면 None)."""
        with self._lock:
            if time.monotonic() - self._status_rx_mono > config.HAND_STATE_STALE_S:
                return None
            forces = {side: list(state["forces"]) for side, state in self._hand_status.items() if state.get("forces")}
            return forces or None

    def status(self) -> dict:
        """손 드라이버가 보낸 손별 상태 {left/right: {ready, frozen, errors, temperature, forces}}를 반환한다 (수신 전이면 빈 사전)."""
        with self._lock:
            return dict(self._hand_status)

    def _on_state(self, message: JointState):
        """측정 관절 각도 수신 콜백: 굽힘으로 바꿔 최신 값과 수신 시각을 기록한다. 반환값 없음."""
        measured = interfaces.hw_hand_state_to_fingers(message)
        with self._lock:
            self._measured = measured
            self._measured_rx_mono = time.monotonic()

    def _on_status(self, message: HandStatus):
        """손 상태 수신 콜백: 손별 상태(구동기 힘 포함)와 수신 시각을 보관한다. 반환값 없음."""
        hand_status = interfaces.hand_status_to_dict(message)
        with self._lock:
            self._hand_status = hand_status
            self._status_rx_mono = time.monotonic()
