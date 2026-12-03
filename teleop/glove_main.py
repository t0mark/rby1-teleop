"""glove 서비스 엔트리포인트: Manus 장갑 키포인트를 발행하고 Inspire 손 목표로 리타게팅해 /robot/hand_target으로 발행한다.

사용법 (컨테이너 내부):
    python -m teleop.glove_main
"""

import asyncio
import logging
import signal
import threading
import time

import numpy as np
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from teleop_msgs.msg import HandKeypoints

from teleop.glove.finger_retarget import FingerRetarget
from teleop.glove.manus_glove import SIDES, ManusGlove
from teleop.ros import interfaces
from teleop.ros.node_runner import RosNodeRunner
from teleop.utils import config
from teleop.utils.log import setup_logging

logger = logging.getLogger("glove_main")

# 키포인트 메시지 좌표계 이름 (Manus SDK 좌표계)
_KEYPOINT_FRAME_ID = "manus"


class GlovePublisher:
    """손별 키포인트 발행자, 손 목표 발행자, 리타게팅 워커와 손별 발행 카운터를 소유한다."""

    def __init__(self, node):
        # 키포인트·손 목표 발행자와 리타게팅 워커
        self._node = node
        self._publishers = {
            side: node.create_publisher(HandKeypoints, interfaces.TOPIC_HAND_KEYPOINTS[side], interfaces.STREAM_QOS)
            for side in SIDES
        }
        self._hand_target_publisher = node.create_publisher(
            JointState, interfaces.TOPIC_HAND_TARGET, interfaces.WEB_STATE_QOS,
        )
        self._retarget = FingerRetarget(on_fingers=self.publish_fingers)

        # 손별 발행 횟수와 통계 시작 시각 (SDK 콜백 스레드·워커·ROS 타이머 공유, 락으로 보호)
        self._lock = threading.Lock()
        self._publish_counts = {side: 0 for side in SIDES}
        self._target_counts = {side: 0 for side in SIDES}
        self._stats_t = time.monotonic()

        # 발행률 로그 타이머
        node.create_timer(config.ROS_STATS_INTERVAL_S, self._log_stats)

    def start(self):
        """리타게팅 워커를 시작한다. 반환값 없음."""
        self._retarget.start()

    def stop(self):
        """리타게팅 워커를 멈춘다. 반환값 없음."""
        self._retarget.stop()

    def on_keypoints(self, side: str, keypoints: np.ndarray):
        """장갑 키포인트 수신 콜백 (장갑 SDK 콜백 스레드): 원본을 발행하고 리타게팅 워커에 넘긴다. 반환값 없음."""
        self.publish(side, keypoints)
        self._retarget.submit(side, keypoints)

    def publish_fingers(self, side: str, fingers: list[float]):
        """리타게팅 결과 굽힘 [6] 0-1을 손 목표(Inspire 각도 0-1000, 출처 glove)로 발행한다 (워커 스레드에서 호출). 반환값 없음."""
        # 손 목표 발행과 카운트
        stamp = self._node.get_clock().now().to_msg()
        self._hand_target_publisher.publish(interfaces.fingers_to_hand_target({side: fingers}, stamp, "glove"))
        with self._lock:
            self._target_counts[side] += 1

    def publish(self, side: str, keypoints: np.ndarray):
        """손 키포인트(21,3)를 발행한다 (장갑 SDK 콜백 스레드에서 호출). 반환값 없음."""
        # 메시지 구성: 시각·좌표계·손·키포인트
        message = HandKeypoints()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.header.frame_id = _KEYPOINT_FRAME_ID
        message.side = side
        message.keypoints = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in keypoints]

        # 손별 토픽으로 발행과 카운트
        self._publishers[side].publish(message)
        with self._lock:
            self._publish_counts[side] += 1

    def _log_stats(self):
        """발행률 로그 타이머: 손별 발행률을 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        with self._lock:
            elapsed = max(now - self._stats_t, 1e-6)
            rate_text = ", ".join(f"{side} {count / elapsed:.1f} Hz" for side, count in self._publish_counts.items())
            target_text = ", ".join(f"{side} {count / elapsed:.1f} Hz" for side, count in self._target_counts.items())
            self._publish_counts = {side: 0 for side in SIDES}
            self._target_counts = {side: 0 for side in SIDES}
            self._stats_t = now
        logger.info(f"키포인트 발행: {rate_text} | 손 목표 발행: {target_text}")


def request_shutdown(shutdown_event: asyncio.Event, received_signal: signal.Signals):
    """종료 시그널 수신을 기록하고 종료 이벤트를 세운다. 반환값 없음."""
    logger.warning(f"종료 시그널 수신: {received_signal.name}")
    shutdown_event.set()


async def run():
    """ROS 노드·키포인트 발행자·장갑을 기동하고 종료 신호(SIGTERM·SIGINT)까지 대기한다. 반환값 없음."""
    # ROS 노드, 발행자(리타게팅 워커 포함), 장갑(키포인트 수신 즉시 발행·리타게팅) 생성
    runner = RosNodeRunner("glove")
    glove_publisher = GlovePublisher(runner.node)
    glove = ManusGlove(on_keypoints=glove_publisher.on_keypoints)

    # SIGTERM·SIGINT 수신 시 종료 이벤트를 세워 정리 경로로 진입
    shutdown_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for shutdown_signal in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(shutdown_signal, request_shutdown, shutdown_event, shutdown_signal)

    # 기동 후 종료 시그널 대기, 종료 시 장갑 → 리타게팅 워커 → ROS 노드 순으로 정리
    try:
        runner.start()
        glove_publisher.start()
        glove.start()
        await shutdown_event.wait()
    finally:
        await loop.run_in_executor(None, glove.stop)
        await loop.run_in_executor(None, glove_publisher.stop)
        await loop.run_in_executor(None, runner.stop)
        logger.info("종료 정리 완료")


def main():
    """로깅을 초기화하고 asyncio 루프를 실행한다."""
    setup_logging(log_file=config.LOG_DIR / "glove.log")

    # 서비스 실행과 종료 사유 로그
    try:
        asyncio.run(run())
    except Exception:
        logger.exception("glove 서비스 비정상 종료")
        raise


if __name__ == "__main__":
    main()
