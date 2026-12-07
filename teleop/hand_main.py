"""hand 서비스 엔트리포인트: /hand/mode로 받은 모드(dev: 시뮬 손, deploy: Inspire 손)의 손을 구동하고 측정값·상태를 발행한다.

사용법 (컨테이너 내부):
    python -m teleop.hand_main
"""

import asyncio
import json
import logging
import signal
import threading
import time

from sensor_msgs.msg import JointState
from std_msgs.msg import String

from teleop.ros import interfaces
from teleop.ros.node_runner import RosNodeRunner
from teleop.utils import config
from teleop.utils.log import setup_logging

logger = logging.getLogger("hand_main")


class HandService:
    """현재 모드와 손 백엔드, 손 토픽 발행·구독, 통계 카운터를 소유한다."""

    def __init__(self, node):
        # 발행·구독을 만들 ROS 노드
        self._node = node

        # 현재 모드와 손 백엔드 (모드 수신 시 교체, 락으로 보호)
        self._lock = threading.Lock()
        self._mode: str | None = None
        self._hand = None

        # 측정값·상태 발행자 (start에서 생성)
        self._state_publisher = None
        self._status_publisher = None

        # 통계: 목표 수신·측정 발행 횟수와 통계 시작 시각
        self._command_count = 0
        self._state_count = 0
        self._stats_t = time.monotonic()

    def start(self):
        """모드·목표 구독, 측정 발행자, 발행·로그 타이머를 만든다. 반환값 없음."""
        # 모드·목표 구독과 측정 발행자
        self._node.create_subscription(String, interfaces.TOPIC_HAND_MODE, self._on_mode, interfaces.LATCHED_QOS)
        self._node.create_subscription(
            JointState, interfaces.TOPIC_HAND_COMMAND, self._on_command, interfaces.STREAM_QOS,
        )
        self._state_publisher = self._node.create_publisher(
            JointState, interfaces.TOPIC_HAND_JOINT_STATES, interfaces.STREAM_QOS,
        )
        self._status_publisher = self._node.create_publisher(String, interfaces.TOPIC_HAND_STATUS, interfaces.LATCHED_QOS)

        # 측정 발행·손 상태 발행·상태 로그 타이머
        self._node.create_timer(1.0 / config.HAND_STATE_RATE_HZ, self._publish_state)
        self._node.create_timer(1.0 / config.HAND_STATUS_RATE_HZ, self._publish_status)
        self._node.create_timer(config.ROS_STATS_INTERVAL_S, self._log_stats)
        logger.info(f"hand 서비스 시작: 측정 발행 {config.HAND_STATE_RATE_HZ:.0f} Hz, /hand/mode 대기")

    def stop(self):
        """현재 손을 해제한다. 반환값 없음."""
        with self._lock:
            self._release_hand()

    def _on_mode(self, message: String):
        """모드 수신 콜백: 모드가 바뀌면 기존 손을 해제하고 새 손을 띄운다. 반환값 없음."""
        mode = message.data

        # 모드 이름 검사와 같은 모드 무시
        if mode not in ("dev", "deploy"):
            logger.warning(f"알 수 없는 손 모드 무시: {mode!r}")
            return
        if mode == self._mode:
            logger.info(f"이미 {mode} 모드 손 구동 중")
            return

        # 기존 손 해제 후 새 손 시작
        with self._lock:
            logger.warning(f"손 모드 전환: {self._mode} → {mode}")
            self._release_hand()
            self._hand = self._build_hand(mode)
            self._hand.start()
            self._mode = mode

    def _build_hand(self, mode: str):
        """모드에 맞는 손 백엔드를 만들어 반환한다 (dev: 시뮬 손, deploy: Inspire 손)."""
        if mode == "dev":
            from teleop.robot.sim_hand import SimHand
            return SimHand()

        from teleop.robot.inspire_hand import InspireHand
        return InspireHand()

    def _release_hand(self):
        """현재 손을 정지하고 비운다 (락 보유 상태에서 호출, 실패해도 비운다). 반환값 없음."""
        if self._hand is None:
            return
        try:
            self._hand.stop()
        except Exception:
            logger.exception(f"{self._mode} 모드 손 해제 실패")
        self._hand = None
        self._mode = None

    def _on_command(self, message: JointState):
        """목표 수신 콜백: 손가락 목표를 현재 손에 전달한다 (손이 없으면 무시). 반환값 없음."""
        fingers = interfaces.joint_state_to_fingers(message)
        with self._lock:
            if self._hand is None:
                return
            self._hand.set_fingers(fingers)
        self._command_count += 1

    def _publish_state(self):
        """측정 발행 타이머: 준비된 손의 측정 굽힘(position)·힘(effort, g)을 발행한다 (측정값이 없으면 건너뜀). 반환값 없음."""
        with self._lock:
            fingers = self._hand.fingers() if self._hand is not None else None
            forces = self._hand.forces() if self._hand is not None else None
        if fingers is None:
            return

        # 측정 굽힘·힘 발행과 카운트
        stamp = self._node.get_clock().now().to_msg()
        self._state_publisher.publish(interfaces.fingers_to_joint_state(fingers, stamp, forces=forces or {}))
        self._state_count += 1

    def _publish_status(self):
        """손 상태 발행 타이머: 모드와 손별 상태 {ready, frozen, errors, temperature}를 발행한다. 반환값 없음."""
        with self._lock:
            hands = self._hand.status() if self._hand is not None else {}
            mode = self._mode
        self._status_publisher.publish(String(data=json.dumps({"mode": mode, "hands": hands})))

    def _log_stats(self):
        """상태 로그 타이머: 모드·목표 수신률·측정 발행률을 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        elapsed = max(now - self._stats_t, 1e-6)
        logger.info(
            f"손 모드 {self._mode or '없음'}, 목표 수신 {self._command_count / elapsed:.1f} Hz, "
            f"측정 발행 {self._state_count / elapsed:.1f} Hz"
        )
        self._command_count = 0
        self._state_count = 0
        self._stats_t = now


def request_shutdown(shutdown_event: asyncio.Event, received_signal: signal.Signals):
    """종료 시그널 수신을 기록하고 종료 이벤트를 세운다. 반환값 없음."""
    logger.warning(f"종료 시그널 수신: {received_signal.name}")
    shutdown_event.set()


async def run():
    """ROS 노드와 hand 서비스를 기동하고 종료 신호(SIGTERM·SIGINT)까지 대기한다. 반환값 없음."""
    # ROS 노드와 hand 서비스 생성
    runner = RosNodeRunner("hand")
    hand_service = HandService(runner.node)

    # SIGTERM·SIGINT 수신 시 종료 이벤트를 세워 정리 경로로 진입
    shutdown_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for shutdown_signal in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(shutdown_signal, request_shutdown, shutdown_event, shutdown_signal)

    # 기동 후 종료 시그널 대기, 종료 시 ROS 노드 → 손 순으로 정리
    try:
        hand_service.start()
        runner.start()
        await shutdown_event.wait()
    finally:
        await loop.run_in_executor(None, runner.stop)
        await loop.run_in_executor(None, hand_service.stop)
        logger.info("종료 정리 완료")


def main():
    """로깅을 초기화하고 asyncio 루프를 실행한다."""
    setup_logging(log_file=config.LOG_DIR / "hand.log")

    # 서비스 실행과 종료 사유 로그
    try:
        asyncio.run(run())
    except Exception:
        logger.exception("hand 서비스 비정상 종료")
        raise


if __name__ == "__main__":
    main()
