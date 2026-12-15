"""Inspire 손 드라이버 노드: 양손 Inspire RH56E2(Modbus TCP)를 손 ROS 인터페이스(/rby1/hand/*)로 감싼다.

  구독  command (JointState)         {side}_{손가락} 굽힘 0(펼침)~1(굽힘)
  발행  joint_states (JointState)    측정 굽힘 0~1, effort = 손가락 힘 [g]
        status (String JSON)        {device, hands: {left, right: {ready, frozen, errors, temperature}}}
손가락 순서: little, ring, middle, index, thumb_bend, thumb_rotate.
"""

import json
import logging
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from inspire_driver import config
from inspire_driver.inspire_hand import FINGER_NAMES, SIDES, InspireHand

logger = logging.getLogger("inspire_driver")

# 손 인터페이스 QoS (연속 스트림 / 마지막 값 유지)
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)


class InspireHandNode(Node):
    """InspireHand 구동과 손 인터페이스 토픽, 통계 카운터를 소유한다."""

    def __init__(self):
        super().__init__("inspire_driver")
        self._hand = InspireHand()

        # 통계: 목표 수신·측정 발행 횟수와 통계 시작 시각
        self._statistics = {"command": 0, "joint_state": 0}
        self._last_log_time = time.monotonic()

        # 측정·상태 발행자와 목표 구독
        self._state_publisher = self.create_publisher(JointState, "/rby1/hand/joint_states", STREAM_QOS)
        self._status_publisher = self.create_publisher(String, "/rby1/hand/status", LATCHED_QOS)
        self.create_subscription(JointState, "/rby1/hand/command", self.hand_command_callback, STREAM_QOS)

        # 측정 발행·상태 발행 타이머
        self.create_timer(1.0 / config.HAND_STATE_RATE_HZ, self.publish_hand_state)
        self.create_timer(1.0 / config.HAND_STATUS_RATE_HZ, self.publish_status)

        # 손별 접속·구동 스레드 시작 (접속 실패해도 스레드가 재시도)
        self._hand.start()
        logger.info(f"Inspire 손 드라이버 시작: 측정 발행 {config.HAND_STATE_RATE_HZ:.0f} Hz")

    def stop_hand(self):
        """손 구동 스레드를 멈추고 접속을 닫는다. 반환값 없음."""
        self._hand.stop()

    def hand_command_callback(self, command_msg: JointState):
        """손가락 굽힘 목표를 6개가 다 있는 손만 모아 손에 전달한다. 반환값 없음."""
        commands = dict(zip(command_msg.name, command_msg.position))
        fingers = {}
        for side in SIDES:
            finger_keys = [f"{side}_{finger}" for finger in FINGER_NAMES]
            if all(key in commands for key in finger_keys):
                fingers[side] = [float(commands[key]) for key in finger_keys]
        self._hand.set_fingers(fingers)
        self._statistics["command"] += 1

    def publish_hand_state(self):
        """준비된 손의 측정 굽힘(position)·힘(effort, g)을 발행한다 (준비된 손이 없으면 건너뜀). 반환값 없음."""
        fingers = self._hand.fingers()
        if fingers is None:
            return
        forces = self._hand.forces() or {}

        # 손별 이름·굽힘·힘 수집 (힘을 아직 못 읽은 손은 0)
        hand_state_msg = JointState()
        hand_state_msg.header.stamp = self.get_clock().now().to_msg()
        for side, bends in fingers.items():
            hand_state_msg.name.extend(f"{side}_{finger}" for finger in FINGER_NAMES)
            hand_state_msg.position.extend(float(value) for value in bends)
            hand_state_msg.effort.extend(forces.get(side, [0.0] * len(FINGER_NAMES)))
        self._state_publisher.publish(hand_state_msg)
        self._statistics["joint_state"] += 1

    def publish_status(self):
        """손별 상태를 발행하고 주기적으로 상태 로그를 남긴다. 반환값 없음."""
        hand_status = {"device": "inspire", "hands": self._hand.status()}
        self._status_publisher.publish(String(data=json.dumps(hand_status)))
        self.log_status(hand_status["hands"])

    def log_status(self, hands: dict):
        """HAND_STATS_INTERVAL_S마다 손별 준비 상태와 목표·측정 주기를 로그로 남긴다. 반환값 없음."""
        now = time.monotonic()
        elapsed = now - self._last_log_time
        if elapsed < config.HAND_STATS_INTERVAL_S:
            return

        # 주기 계산과 상태 로그
        rates = {name: count / elapsed for name, count in self._statistics.items()}
        ready_text = ", ".join(f"{side} {'준비' if state['ready'] else '대기'}" for side, state in hands.items())
        logger.info(
            f"[손] {ready_text} | 목표 수신 {rates['command']:.1f} Hz | 측정 발행 {rates['joint_state']:.1f} Hz"
        )
        self._statistics = {name: 0 for name in self._statistics}
        self._last_log_time = now


def main(args=None):
    """로깅을 초기화하고 손 드라이버 노드를 종료 신호까지 실행한다."""
    logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)-8s - %(name)s - %(message)s")
    rclpy.init(args=args)
    hand_node = InspireHandNode()
    try:
        rclpy.spin(hand_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        logger.info("종료 신호 수신")
    finally:
        hand_node.stop_hand()
        hand_node.destroy_node()
        rclpy.try_shutdown()
        logger.info("Inspire 손 드라이버 종료")


if __name__ == "__main__":
    main()
