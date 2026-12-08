"""포즈 추정 노드: 사람 ID 를 추적해 고정된 대상 한 명의 전신(FAB)과 좌/우 손(FAH)을 추정·발행한다.

전신은 FAB 로 영상의 사람을 검출하고, 추적기로 고른 대상 한 명의 박스만 추정한다 (MHR70 관절, 카메라 좌표 [m]).
손은 FAH 로 영상의 손을 검출·추정한 뒤 좌/우 하나씩 고른다 (대상 손목에 가장 가까운 손, 없으면 신뢰도가 가장 높은 손).
두 모델 모두 CUDA 그래프를 입력 크기(사람·손 개수)별로 처음 나올 때 캡처하므로, 캡처가 다른 스레드의 GPU 작업과
겹치지 않도록 한 스레드(영상 콜백)에서 전신 → 손 순서로 실행한다.
"""
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from pose_estimation.body_estimator import FabBodyEstimator
from pose_estimation.hand_estimator import FahHandEstimator
from pose_estimation.person_tracker import PersonTracker
from pose_msgs.msg import BodyPoseArray, HandPoseArray

# MHR70 손목 관절 인덱스 (사람 기준 좌/우)
BODY_WRIST_INDEX = {'left': 62, 'right': 41}


class PoseNode(Node):
    """[전신] FAB 사람 검출 → ID 추적 → 대상 1명 추정 / [손] FAH 손 추정 → 좌/우 선택 (한 스레드 순차)."""

    def __init__(self):
        super().__init__('pose_node')

        # 파라미터 선언
        self.declare_parameter('image_topic', '/pose/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/pose/camera/color/camera_info')
        self.declare_parameter('hand_topic', '/pose/hands')
        self.declare_parameter('body_topic', '/pose/bodies')
        self.declare_parameter('enable_hand', True)
        self.declare_parameter('device', 'cuda')
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('body_model', 'fab-l')
        self.declare_parameter('body_det_conf', 0.6)
        self.declare_parameter('hand_model', 'fah')
        self.declare_parameter('hand_mode', 'image')
        self.declare_parameter('track_iou_threshold', 0.3)
        self.declare_parameter('track_max_missing_frames', 30)
        self.declare_parameter('max_rate', 30.0)
        self.declare_parameter('log_interval', 5.0)

        self._log_interval = self.get_parameter('log_interval').value
        image_width = self.get_parameter('image_width').value
        image_height = self.get_parameter('image_height').value

        # 처리 최소 간격 (카메라 프레임 간격 오차를 고려해 주기의 90 %)
        self._min_interval = 0.9 / self.get_parameter('max_rate').value
        self._last_start_time = 0.0

        # 원본 영상 카메라 내부 파라미터 K (첫 camera_info 로 설정, 손 추정 입력)
        self._camera_matrix = None

        # 전신 추정기 로드 + 컴파일·CUDA 그래프 캡처 (1명)
        self._body_estimator = FabBodyEstimator(
            model_name=self.get_parameter('body_model').value,
            det_conf=self.get_parameter('body_det_conf').value,
            device=self.get_parameter('device').value,
            logger=self.get_logger())
        self._body_estimator.warm_up(image_width, image_height)

        # 손 추정기 로드 + 초기화
        self._hand_estimator = None
        if self.get_parameter('enable_hand').value:
            self._hand_estimator = FahHandEstimator(
                model_name=self.get_parameter('hand_model').value,
                mode=self.get_parameter('hand_mode').value,
                logger=self.get_logger())
            dummy_camera_matrix = np.array([[image_width, 0.0, image_width / 2], [0.0, image_width, image_height / 2],
                                            [0.0, 0.0, 1.0]], dtype=np.float32)
            self._hand_estimator.warm_up(image_width, image_height, dummy_camera_matrix)

        # 사람 ID 추적기
        self._tracker = PersonTracker(
            iou_threshold=self.get_parameter('track_iou_threshold').value,
            max_missing_frames=self.get_parameter('track_max_missing_frames').value,
            logger=self.get_logger())

        # 통신 설정 (추론이 카메라보다 느려도 항상 최신 프레임만 처리하도록 대기열 1칸)
        self._bridge = CvBridge()
        latest_frame_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        image_topic = self.get_parameter('image_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        hand_topic = self.get_parameter('hand_topic').value
        body_topic = self.get_parameter('body_topic').value
        self._hand_publisher = self.create_publisher(HandPoseArray, hand_topic, 10)
        self._body_publisher = self.create_publisher(BodyPoseArray, body_topic, 10)
        self._subscription = self.create_subscription(Image, image_topic, self.image_callback, latest_frame_qos)
        self._camera_info_subscription = self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_callback, latest_frame_qos)
        self.get_logger().info(f'구독: {image_topic}, {camera_info_topic} → 발행: {hand_topic}, {body_topic}')

        # 단계별 상태 로그용 통계
        self._stage_stats = {
            stage: {'frame_count': 0, 'time_sum': 0.0, 'last_log_time': time.time()} for stage in ('몸', '손')}

        self.get_logger().info('포즈 추정 준비 완료 → 추론 시작')

    def camera_info_callback(self, camera_info_msg):
        """첫 camera_info 의 내부 파라미터를 저장한다 (FAB/FAH 는 K 로 카메라 좌표 절대 위치 [m] 를 추정)."""
        if self._body_estimator.has_camera_intrinsics:
            return
        fx, _, cx, _, fy, cy = camera_info_msg.k[:6]
        self._body_estimator.set_camera_intrinsics(fx, fy, cx, cy)
        self._camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float32)

    def image_callback(self, image_msg):
        """max_rate 이하 주기로 대상 한 명의 전신과 좌/우 손을 추정해 발행한다."""
        # 카메라 내부 파라미터를 받기 전에는 건너뜀
        if not self._body_estimator.has_camera_intrinsics:
            self.get_logger().warn('camera_info 대기 중', throttle_duration_sec=2.0)
            return

        # max_rate 이하로만 실행
        start_time = time.time()
        if start_time - self._last_start_time < self._min_interval:
            return
        self._last_start_time = start_time

        image_bgr = self._bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
        image_rgb = np.ascontiguousarray(image_bgr[..., ::-1])

        # [전신] 사람 검출 → ID 추적 → 대상 1명 추정
        boxes, scores = self._body_estimator.detect(image_rgb)
        target_index = self._tracker.update(boxes)
        body_poses = []
        if target_index is not None:
            person = self._body_estimator.estimate(image_rgb, boxes[target_index])
            if person is not None:
                body_poses = [self._body_estimator.build_body_pose(
                    self._tracker.target_id, scores[target_index], person)]
        body_end_time = time.time()

        body_array_msg = BodyPoseArray()
        body_array_msg.header = image_msg.header
        body_array_msg.bodies = body_poses
        self._body_publisher.publish(body_array_msg)
        self.log_stage_status('몸', body_end_time - start_time, f'검출 {len(boxes)}명, 대상 ID {self._tracker.target_id}')

        if not self._hand_estimator:
            return

        # [손] 손 추정 → 대상 손목 기준 좌/우 선택
        target_wrists_2d = None
        if body_poses:
            target_wrists_2d = {
                side: np.array([body_poses[0].keypoints_2d[joint_index].x, body_poses[0].keypoints_2d[joint_index].y])
                for side, joint_index in BODY_WRIST_INDEX.items()}
        hand_poses = self._hand_estimator.estimate(image_bgr, self._camera_matrix, target_wrists_2d)
        hand_time = time.time() - body_end_time

        hand_array_msg = HandPoseArray()
        hand_array_msg.header = image_msg.header
        hand_array_msg.hands = hand_poses
        self._hand_publisher.publish(hand_array_msg)
        self.log_stage_status('손', hand_time, f'{len(hand_poses)}개')

    def log_stage_status(self, stage, stage_time, detail_text):
        """일정 주기로 단계별 처리 FPS, 평균 처리 시간, 상세 정보를 로그로 남긴다."""
        stats = self._stage_stats[stage]
        stats['frame_count'] += 1
        stats['time_sum'] += stage_time

        elapsed = time.time() - stats['last_log_time']
        if elapsed < self._log_interval:
            return

        self.get_logger().info(
            f'[{stage}] FPS {stats["frame_count"] / elapsed:.1f} | '
            f'{stats["time_sum"] / stats["frame_count"] * 1000:.1f} ms ({detail_text})')
        stats['frame_count'] = 0
        stats['time_sum'] = 0.0
        stats['last_log_time'] = time.time()


def main(args=None):
    rclpy.init(args=args)
    pose_node = PoseNode()
    try:
        rclpy.spin(pose_node)
    except KeyboardInterrupt:
        pass
    finally:
        pose_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
