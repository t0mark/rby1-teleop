"""RBY1 시각화용 관절 상태 노드: 로봇 몸 관절과 Inspire 손가락 측정값을 URDF 관절 하나의 JointState 로 합쳐 발행한다.

  /robot/joint_states (몸 관절 rad) + /rby1/hand/joint_states (Inspire URDF 구동 관절 rad, 굽힘 = 각도 / 상한)
  → /rby1/viz/joint_states (URDF 전체 가동 관절, robot_state_publisher 입력)
손가락 굽힘 → 손 모델 관절각 변환은 vr-teleop robot_model.hand_joint_positions 와 같다.
로봇 상태가 없거나 끊기면 마지막 값(처음에는 0 자세)을 계속 발행해 모델이 RViz 에 보이도록 한다.
"""
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

# URDF 몸 가동 관절 (손 관절 제외)
BODY_JOINT_NAMES = (
    ['right_wheel', 'left_wheel']
    + [f'torso_{index}' for index in range(6)]
    + [f'right_arm_{index}' for index in range(7)]
    + [f'left_arm_{index}' for index in range(7)]
    + ['head_0', 'head_1'])

# 손가락 굽힘 → 손 관절각 변환 상수 (vr-teleop config: 네 손가락 최대각, 엄지 (기준 굽힘, 범위 deg))
HAND_SIDES = ('left', 'right')
HAND_FINGERS = ('little', 'ring', 'middle', 'index')
HAND_FINGER_MAX_DEG = 80.0
HAND_THUMB_ROTATE = (0.7, 75.0)
HAND_THUMB_BEND = (0.45, 83.0)

# 하드웨어 손 구동 관절 이름 접미사와 관절 상한 [rad] (굽힘 순서 [little, ring, middle, index, thumb_bend, thumb_rotate],
# robot 브랜치 inspire_driver config.HAND_JOINTS 와 같음)
HW_HAND_JOINTS = (
    ('little_1_joint', 1.4381),
    ('ring_1_joint', 1.4381),
    ('middle_1_joint', 1.4381),
    ('index_1_joint', 1.4381),
    ('thumb_2_joint', 0.5864),
    ('thumb_1_joint', 1.1641),
)

# 로봇 측 토픽 QoS (QUEUE = RELIABLE · VOLATILE · KEEP_LAST 10)
QUEUE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=10)


def compute_hand_joint_positions(side, curls):
    """한 손 굽힘 6개 [little, ring, middle, index, thumb_bend, thumb_rotate] (0~1) → {URDF 손 관절: rad}."""
    curls = np.clip(np.asarray(curls, dtype=float), 0.0, 1.0)
    joint_positions = {}

    # 네 손가락: 근위·원위 마디를 같은 각으로
    finger_max = np.radians(HAND_FINGER_MAX_DEG)
    for finger_index, finger in enumerate(HAND_FINGERS):
        angle = float(finger_max * curls[finger_index])
        joint_positions[f'{side}_{finger}_proximal_joint'] = angle
        joint_positions[f'{side}_{finger}_distal_joint'] = angle

    # 엄지: 기준 굽힘에서의 차이 × 범위
    rotate_reference, rotate_span = HAND_THUMB_ROTATE
    bend_reference, bend_span = HAND_THUMB_BEND
    joint_positions[f'{side}_thumb_yaw_joint'] = float(np.radians(rotate_span) * (curls[5] - rotate_reference))
    joint_positions[f'{side}_thumb_distal_joint'] = float(np.radians(bend_span) * (curls[4] - bend_reference))
    return joint_positions


class RobotJointStateNode(Node):
    """로봇 몸/손 측정값을 URDF 관절 상태로 합쳐 일정 주기로 발행한다."""

    def __init__(self):
        super().__init__('robot_joint_state_node')

        # 파라미터 선언
        self.declare_parameter('robot_joint_state_topic', '/robot/joint_states')
        self.declare_parameter('hand_joint_state_topic', '/rby1/hand/joint_states')
        self.declare_parameter('output_topic', '/rby1/viz/joint_states')
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('state_timeout', 1.0)
        self.declare_parameter('log_interval', 5.0)

        self._state_timeout = self.get_parameter('state_timeout').value
        self._log_interval = self.get_parameter('log_interval').value

        # URDF 관절 현재값 (처음에는 0 자세, 손은 굽힘 0 = 펼침)
        self._joint_positions = {joint_name: 0.0 for joint_name in BODY_JOINT_NAMES}
        for side in HAND_SIDES:
            self._joint_positions.update(compute_hand_joint_positions(side, [0.0] * 6))

        # 마지막 수신 시각과 수신 개수 (상태 로그용)
        self._last_receive_times = {'body': 0.0, 'hand': 0.0}
        self._receive_counts = {'body': 0, 'hand': 0}
        self._last_log_time = time.time()

        # 통신 설정
        robot_joint_state_topic = self.get_parameter('robot_joint_state_topic').value
        hand_joint_state_topic = self.get_parameter('hand_joint_state_topic').value
        output_topic = self.get_parameter('output_topic').value
        self._joint_state_publisher = self.create_publisher(JointState, output_topic, 10)
        self.create_subscription(JointState, robot_joint_state_topic, self.robot_joint_state_callback, QUEUE_QOS)
        self.create_subscription(JointState, hand_joint_state_topic, self.hand_joint_state_callback, QUEUE_QOS)
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self.publish_joint_states)
        self.get_logger().info(f'구독: {robot_joint_state_topic}, {hand_joint_state_topic} → 발행: {output_topic}')

    def robot_joint_state_callback(self, joint_state_msg):
        """로봇 몸 관절 측정값 중 URDF 에 있는 관절만 갱신한다."""
        for joint_name, position in zip(joint_state_msg.name, joint_state_msg.position):
            if joint_name in self._joint_positions:
                self._joint_positions[joint_name] = float(position)
        self._last_receive_times['body'] = time.time()
        self._receive_counts['body'] += 1

    def hand_joint_state_callback(self, joint_state_msg):
        """손 구동 관절 측정값({side}_{관절}, rad)을 손별로 굽힘(각도 / 상한)으로 바꿔 손 관절각으로 갱신한다."""
        angles_by_name = dict(zip(joint_state_msg.name, joint_state_msg.position))
        for side in HAND_SIDES:
            joint_names = [f'{side}_{suffix}' for suffix, _ in HW_HAND_JOINTS]
            if all(joint_name in angles_by_name for joint_name in joint_names):
                curls = [angles_by_name[joint_name] / upper for joint_name, (_, upper) in zip(joint_names, HW_HAND_JOINTS)]
                self._joint_positions.update(compute_hand_joint_positions(side, curls))
        self._last_receive_times['hand'] = time.time()
        self._receive_counts['hand'] += 1

    def publish_joint_states(self):
        """URDF 전체 가동 관절 상태를 발행하고, 주기적으로 수신 상태를 로그로 남긴다."""
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        joint_state_msg.name = list(self._joint_positions.keys())
        joint_state_msg.position = list(self._joint_positions.values())
        self._joint_state_publisher.publish(joint_state_msg)

        # 수신 상태 로그 (끊긴 입력은 마지막 값 유지 중임을 표시)
        elapsed = time.time() - self._last_log_time
        if elapsed < self._log_interval:
            return
        status_texts = []
        for source, label in (('body', '몸'), ('hand', '손')):
            is_fresh = time.time() - self._last_receive_times[source] < self._state_timeout
            rate = self._receive_counts[source] / elapsed
            status_texts.append(f'{label} {rate:.1f} Hz' + ('' if is_fresh else ' (수신 없음, 마지막 값 유지)'))
        self.get_logger().info(f'[로봇 상태] {", ".join(status_texts)}')
        self._receive_counts = {source: 0 for source in self._receive_counts}
        self._last_log_time = time.time()


def main(args=None):
    rclpy.init(args=args)
    robot_joint_state_node = RobotJointStateNode()
    try:
        rclpy.spin(robot_joint_state_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        robot_joint_state_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
