"""Inspire 손 드라이버 노드: 양손 Inspire RH56E2(Modbus TCP)를 손 ROS 인터페이스로 감싼다.

이름은 모두 상대 이름이다 (launch에서 namespace rby1을 주면 /rby1/hand/joint_states 등).
  구독  hand/command (JointState)        URDF 구동 관절 목표 [rad] (position). 한 손의 관절 6개가 모두 있는 손만 반영
  발행  hand/joint_states (JointState)   URDF 구동 관절 측정 [rad] (position만)
        hand/status (rby1_interfaces/HandStatus, 마지막 값 유지)  손별 준비·응답 정지·오류·온도·구동기 힘 [N]
        hand/{left,right}/tactile (rby1_interfaces/Tactile)    택타일 구역별 원시값 (새 프레임만)
구동 관절: {side}_{little,ring,middle,index}_1_joint, {side}_thumb_2_joint(엄지 굽힘), {side}_thumb_1_joint(엄지 회전).
mimic 관절(*_2_joint 등)은 URDF가 정의하므로 발행하지 않는다 (robot_state_publisher가 계산).
"""

import logging
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from inspire_driver import config
from inspire_driver.inspire_hand import SIDES, TACTILE_SECTIONS, InspireHand
from rby1_interfaces.msg import HandSideStatus, HandStatus, Tactile, TactileSection

logger = logging.getLogger("inspire_driver")

# 손 인터페이스 QoS (연속 스트림 / 마지막 값 유지)
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

# 구동기 힘 센서 단위 변환 (g → N)
GRAM_FORCE_N = 9.80665e-3
# 관절 상한(rad), 손별 관절 이름 (구동기 순서)
JOINT_UPPER_RAD = [upper for _, upper in config.HAND_JOINTS]
JOINT_NAMES = {side: [f"{side}_{suffix}" for suffix, _ in config.HAND_JOINTS] for side in SIDES}
# 택타일 메시지 좌표계 (URDF 손 기준 링크)
TACTILE_FRAMES = {side: f"{side}_base_link" for side in SIDES}


def tactile_section_slices() -> list[tuple[str, int, int, list[int]]]:
    """택타일 구역별 (이름, 행, 열, 행 우선 순서의 원시 배열 인덱스 목록)을 반환한다.

    손가락 구역은 원시 순서가 이미 행 우선이고, 손바닥(palm)은 원시 순서가 열 우선·아래 행부터
    (k → 행 rows-1 - k % rows, 열 k // rows)라 행 우선으로 재배열한다.
    """
    slices = []
    first_address = TACTILE_SECTIONS[0][1]
    for name, address, rows, cols in TACTILE_SECTIONS:
        offset = (address - first_address) // 2
        if name == "palm":
            row_major = [0] * (rows * cols)
            for k in range(rows * cols):
                row, col = rows - 1 - k % rows, k // rows
                row_major[row * cols + col] = offset + k
        else:
            row_major = list(range(offset, offset + rows * cols))
        slices.append((name, rows, cols, row_major))
    return slices


class InspireHandNode(Node):
    """InspireHand 구동과 손 인터페이스 토픽, 통계 카운터를 소유한다."""

    def __init__(self):
        super().__init__("inspire_driver")
        self._hand = InspireHand()

        # 통계: 목표 수신·측정 발행·택타일 발행 횟수와 통계 시작 시각
        self._statistics = {"command": 0, "joint_state": 0, "tactile": 0}
        self._last_log_time = time.monotonic()

        # 측정·상태 발행자와 목표 구독
        self._state_publisher = self.create_publisher(JointState, "hand/joint_states", STREAM_QOS)
        self._status_publisher = self.create_publisher(HandStatus, "hand/status", LATCHED_QOS)
        self.create_subscription(JointState, "hand/command", self.hand_command_callback, STREAM_QOS)

        # 측정 발행·상태 발행 타이머
        self.create_timer(1.0 / config.HAND_STATE_RATE_HZ, self.publish_hand_state)
        self.create_timer(1.0 / config.HAND_STATUS_RATE_HZ, self.publish_status)

        # 택타일: 손별 발행자, 구역 배치, 새 프레임 확인 타이머(읽기 주기의 2배로 확인해 지연을 줄인다)
        self._tactile_publishers = {}
        self._tactile_sent_seq = {side: 0 for side in SIDES}
        self._tactile_slices = tactile_section_slices()
        if config.HAND_TACTILE_RATE_HZ > 0:
            for side in SIDES:
                self._tactile_publishers[side] = self.create_publisher(Tactile, f"hand/{side}/tactile", STREAM_QOS)
            self.create_timer(0.5 / config.HAND_TACTILE_RATE_HZ, self.publish_tactile)

        # 손별 접속·구동 스레드 시작 (접속 실패해도 스레드가 재시도)
        self._hand.start()
        logger.info(f"Inspire 손 드라이버 시작: 측정 발행 {config.HAND_STATE_RATE_HZ:.0f} Hz")

    def stop_hand(self):
        """손 구동 스레드를 멈추고 접속을 닫는다. 반환값 없음."""
        self._hand.stop()

    def hand_command_callback(self, command_msg: JointState):
        """관절 목표[rad]를 관절 6개가 다 있는 손만 모아 굽힘(0-1)으로 바꿔 손에 전달한다. 반환값 없음."""
        commands = dict(zip(command_msg.name, command_msg.position))
        fingers = {}
        for side in SIDES:
            if all(joint in commands for joint in JOINT_NAMES[side]):
                fingers[side] = [
                    float(commands[joint]) / upper for joint, upper in zip(JOINT_NAMES[side], JOINT_UPPER_RAD)
                ]
        self._hand.set_fingers(fingers)
        self._statistics["command"] += 1

    def publish_hand_state(self):
        """준비된 손의 관절 측정[rad]을 발행한다 (준비된 손이 없으면 건너뜀). 반환값 없음."""
        fingers = self._hand.fingers()
        if fingers is None:
            return

        # 손별 관절 이름과 측정 각도 (굽힘 × 상한)
        hand_state_msg = JointState()
        hand_state_msg.header.stamp = self.get_clock().now().to_msg()
        for side, bends in fingers.items():
            hand_state_msg.name.extend(JOINT_NAMES[side])
            hand_state_msg.position.extend(float(bend) * upper for bend, upper in zip(bends, JOINT_UPPER_RAD))
        self._state_publisher.publish(hand_state_msg)
        self._statistics["joint_state"] += 1

    def publish_tactile(self):
        """손별 택타일 프레임 중 새로 읽은 것만 구역별 행 우선 배열로 발행한다. 반환값 없음."""
        for side, (seq, values) in self._hand.tactile_frames().items():
            if seq == self._tactile_sent_seq[side]:
                continue
            self._tactile_sent_seq[side] = seq

            # 구역별 원시값 (손바닥은 행 우선으로 재배열)
            tactile_msg = Tactile()
            tactile_msg.header.stamp = self.get_clock().now().to_msg()
            tactile_msg.header.frame_id = TACTILE_FRAMES[side]
            tactile_msg.sections = [
                TactileSection(name=name, rows=rows, cols=cols, values=[values[index] for index in indices])
                for name, rows, cols, indices in self._tactile_slices
            ]
            self._tactile_publishers[side].publish(tactile_msg)
            self._statistics["tactile"] += 1

    def publish_status(self):
        """손별 상태(준비·응답 정지·오류·온도·구동기 힘[N])를 발행하고 주기적으로 상태 로그를 남긴다. 반환값 없음."""
        hands = self._hand.status()
        forces = self._hand.forces() or {}

        status_msg = HandStatus()
        status_msg.header.stamp = self.get_clock().now().to_msg()
        for side, state in hands.items():
            status_msg.hands.append(HandSideStatus(
                side=side,
                ready=state["ready"],
                frozen=state["frozen"],
                joint_names=JOINT_NAMES[side],
                error=list(state["errors"] or []),
                temperature=list(state["temperature"] or []),
                actuator_force=[value * GRAM_FORCE_N for value in forces.get(side, [])],
            ))
        self._status_publisher.publish(status_msg)
        self.log_status(hands)

    def log_status(self, hands: dict):
        """HAND_STATS_INTERVAL_S마다 손별 준비 상태와 목표·측정·택타일 주기를 로그로 남긴다. 반환값 없음."""
        now = time.monotonic()
        elapsed = now - self._last_log_time
        if elapsed < config.HAND_STATS_INTERVAL_S:
            return

        # 주기 계산과 상태 로그
        rates = {name: count / elapsed for name, count in self._statistics.items()}
        ready_text = ", ".join(f"{side} {'준비' if state['ready'] else '대기'}" for side, state in hands.items())
        logger.info(
            f"[손] {ready_text} | 목표 수신 {rates['command']:.1f} Hz | 측정 발행 {rates['joint_state']:.1f} Hz"
            f" | 택타일 발행 {rates['tactile']:.1f} Hz (양손 합)"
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
