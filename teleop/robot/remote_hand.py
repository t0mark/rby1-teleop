"""원격 손: hand 서비스를 HandBackend 계약으로 감싼 robot 쪽 프록시.

- start()에서 /hand/mode로 모드(dev/deploy)를 알린다 — hand 서비스가 시뮬 손 또는 Inspire 손을 띄운다
- set_fingers()는 /hand/command로 목표 굽힘을 발행한다 (제어 중 주기마다 호출된다)
- fingers()·forces()는 /hand/joint_states로 받은 측정 굽힘·힘 중 신선한(HAND_STATE_STALE_S 이내) 값을 반환한다
- status()는 /hand/status로 받은 손별 상태를 반환한다
- stop()은 발행·구독만 정리하고 hand 서비스에 정지를 알리지 않는다 (hand 서비스는 마지막 모드의 손을 계속 구동)

측정값은 ROS 실행기 스레드의 구독 콜백과 공유하므로 락으로 보호한다.
"""

import json
import logging
import threading
import time

from sensor_msgs.msg import JointState
from std_msgs.msg import String

from teleop.robot.robot_interface import HandBackend
from teleop.ros import interfaces
from teleop.utils import config

logger = logging.getLogger("remote_hand")


class RemoteHand(HandBackend):
    """모드 발행자·목표 발행자·측정 구독과 최신 측정값을 소유한다."""

    def __init__(self, node, mode: str):
        """node: rclpy 노드. mode: hand 서비스에 알릴 모드 (dev 또는 deploy)."""
        self._node = node
        self._mode = mode

        # 발행·구독 (start에서 생성, stop에서 정리)
        self._mode_publisher = None
        self._command_publisher = None
        self._state_subscription = None

        # 최신 측정 굽힘과 수신 시각 (락으로 보호)
        self._lock = threading.Lock()
        self._measured: dict[str, list[float]] = {}
        self._measured_forces: dict[str, list[float]] = {}
        self._measured_rx_mono = 0.0
        # 최신 손 상태 (/hand/status)
        self._hand_status: dict = {}
        self._status_subscription = None

    @property
    def ready(self) -> bool:
        """hand 서비스에서 신선한 측정값을 받고 있으면 True."""
        return self.fingers() is not None

    def start(self):
        """발행·구독을 만들고 hand 서비스에 모드를 알린다. 반환값 없음."""
        # 모드·목표 발행자와 측정 구독 생성
        self._mode_publisher = self._node.create_publisher(String, interfaces.TOPIC_HAND_MODE, interfaces.LATCHED_QOS)
        self._command_publisher = self._node.create_publisher(
            JointState, interfaces.TOPIC_HAND_COMMAND, interfaces.STREAM_QOS,
        )
        self._state_subscription = self._node.create_subscription(
            JointState, interfaces.TOPIC_HAND_JOINT_STATES, self._on_state, interfaces.STREAM_QOS,
        )
        self._status_subscription = self._node.create_subscription(
            String, interfaces.TOPIC_HAND_STATUS, self._on_status, interfaces.LATCHED_QOS,
        )

        # hand 서비스에 모드 알림
        self._mode_publisher.publish(String(data=self._mode))
        logger.info(f"원격 손 시작: hand 서비스에 {self._mode} 모드 알림")

    def stop(self):
        """발행·구독을 정리한다 (hand 서비스의 손 구동은 유지). 반환값 없음."""
        # 발행·구독 정리
        for publisher in (self._mode_publisher, self._command_publisher):
            if publisher is not None:
                self._node.destroy_publisher(publisher)
        for subscription in (self._state_subscription, self._status_subscription):
            if subscription is not None:
                self._node.destroy_subscription(subscription)
        self._mode_publisher = None
        self._command_publisher = None
        self._state_subscription = None
        self._status_subscription = None
        logger.info("원격 손 정지")

    def set_fingers(self, fingers: dict[str, list[float]]):
        """목표 손가락 굽힘 {left/right: [6] 0-1}를 hand 서비스로 발행한다 (시작 전이면 무시). 반환값 없음."""
        if self._command_publisher is None or fingers is None:
            return

        # 목표 굽힘을 JointState로 발행
        stamp = self._node.get_clock().now().to_msg()
        self._command_publisher.publish(interfaces.fingers_to_joint_state(fingers, stamp))

    def fingers(self) -> dict[str, list[float]] | None:
        """신선한 측정 손가락 굽힘 {left/right: [6] 0-1}를 반환한다 (없거나 오래됐으면 None)."""
        # 신선도 확인 후 스냅샷 반환
        with self._lock:
            if not self._measured or time.monotonic() - self._measured_rx_mono > config.HAND_STATE_STALE_S:
                return None
            return {side: list(values) for side, values in self._measured.items()}

    def forces(self) -> dict[str, list[float]] | None:
        """신선한 측정 손가락 힘 {left/right: [6] g}를 반환한다 (없거나 오래됐으면 None)."""
        with self._lock:
            if not self._measured_forces or time.monotonic() - self._measured_rx_mono > config.HAND_STATE_STALE_S:
                return None
            return {side: list(values) for side, values in self._measured_forces.items()}

    def status(self) -> dict:
        """hand 서비스가 보낸 손별 상태 {left/right: {ready, frozen, errors, temperature}}를 반환한다 (수신 전이면 빈 사전)."""
        with self._lock:
            return dict(self._hand_status.get("hands", {}))

    def _on_state(self, message: JointState):
        """측정 굽힘·힘 수신 콜백: 최신 값과 수신 시각을 기록한다. 반환값 없음."""
        # 굽힘 변환, 힘은 effort가 이름 수만큼 있을 때만 손별로 나눈다
        measured = interfaces.joint_state_to_fingers(message)
        forces = {}
        if len(message.effort) == len(message.name):
            effort_message = JointState(name=list(message.name), position=list(message.effort))
            forces = interfaces.joint_state_to_fingers(effort_message)

        # 수신 시각과 함께 보관
        with self._lock:
            self._measured = measured
            self._measured_forces = forces
            self._measured_rx_mono = time.monotonic()

    def _on_status(self, message: String):
        """손 상태 수신 콜백: 손별 상태를 보관한다. 반환값 없음."""
        hand_status = json.loads(message.data)
        with self._lock:
            self._hand_status = hand_status
