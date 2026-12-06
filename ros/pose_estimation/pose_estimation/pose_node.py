"""포즈 추정 노드: 사람 ID 를 추적해 고정된 대상 한 명의 전신(Multi-HMR)과 손(WiLoR)만 추정·발행한다.

전신은 Multi-HMR 이 영상 한 장에서 모든 사람을 검출·복원(SMPL-X)하고, 추적기로 대상 한 명만 고른다.
손은 사람 검출과 별개로 YOLO 로 검출해 좌/우 하나씩 WiLoR 로 추론한다 (대상이 있으면 대상 손 위치에 가장 가까운 손,
없거나 매칭 안 되면 그쪽 검출 신뢰도가 가장 높은 손).
몸 단계(영상 콜백)와 손 단계(별도 스레드)는 같은 최신 프레임을 받아 서로 다른 CUDA 스트림에서 동시에 실행된다.
손 단계는 대상 손 선택에 직전 프레임의 전신 결과를 사용해 몸 단계를 기다리지 않는다.
3D 는 Multi-HMR 출력(실제 카메라 내부 파라미터 기준)을 그대로 쓰고, 손(WiLoR 손목 기준 형상)은 대상의 같은 쪽 손목에 붙인다
(대상과 매칭 안 된 손은 손 크기로 추정한 깊이에 붙임).
"""
import os
import threading
import time

import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from pose_estimation.body_estimator import MultiHmrBodyEstimator
from pose_estimation.hand_estimator import WilorHandEstimator
from pose_estimation.person_tracker import PersonTracker
from pose_msgs.msg import BodyPoseArray, HandPoseArray

# SMPL-X 관절 중 좌/우 손 관절(손목, 손가락 15, 손끝 5)과 손목 인덱스 (사람 기준 좌/우)
BODY_HAND_INDICES = {
    'left': [20] + list(range(25, 40)) + list(range(66, 71)),
    'right': [21] + list(range(40, 55)) + list(range(71, 76)),
}
BODY_WRIST_INDEX = {'left': 20, 'right': 21}


class PoseNode(Node):
    """[몸 단계] Multi-HMR 전체 사람 추정 → ID 추적 → 대상 발행 / [손 단계] YOLO 손 검출 → 대상 손만 WiLoR (파이프라인 병렬)."""

    def __init__(self):
        super().__init__('pose_node')

        # 파라미터 선언
        multihmr_model_dir = os.environ.get('MULTIHMR_MODEL_DIR', '')
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('hand_topic', '/pose/hands')
        self.declare_parameter('body_topic', '/pose/bodies')
        self.declare_parameter('enable_hand', True)
        self.declare_parameter('device', 'cuda:0')
        self.declare_parameter('allow_tf32', True)
        self.declare_parameter('allow_fp16_accumulation', True)
        self.declare_parameter('hand_fp16', True)
        self.declare_parameter('hand_fp8', True)
        self.declare_parameter('hand_cuda_graph', True)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('wilor_dir', os.environ.get('WILOR_DIR', ''))
        self.declare_parameter('hand_rescale_factor', 2.0)
        self.declare_parameter('hand_det_conf', 0.3)
        self.declare_parameter('multihmr_dir', os.environ.get('MULTIHMR_DIR', ''))
        self.declare_parameter('body_checkpoint', os.path.join(multihmr_model_dir, 'multiHMR_672_S.pt'))
        self.declare_parameter('body_det_threshold', 0.3)
        self.declare_parameter('body_nms_kernel_size', 3)
        self.declare_parameter('body_fp16', True)
        self.declare_parameter('body_compile', True)
        self.declare_parameter('body_cuda_graph', True)
        self.declare_parameter('track_iou_threshold', 0.3)
        self.declare_parameter('track_max_missing_frames', 30)
        self.declare_parameter('body_max_rate', 30.0)
        self.declare_parameter('log_interval', 5.0)

        device = self.get_parameter('device').value
        self._log_interval = self.get_parameter('log_interval').value
        # 몸 단계 최소 실행 간격 (카메라 프레임 간격 오차를 고려해 주기의 90 %)
        self._body_min_interval = 0.9 / self.get_parameter('body_max_rate').value
        self._last_body_start_time = 0.0

        # TF32 행렬곱 허용 (FP32 모델 가속, 정확도 영향 미미)
        allow_tf32 = self.get_parameter('allow_tf32').value
        torch.backends.cuda.matmul.allow_tf32 = allow_tf32
        torch.backends.cudnn.allow_tf32 = allow_tf32
        self.get_logger().info(f'TF32 허용: {allow_tf32}')

        # FP16 행렬곱 누산을 FP16 으로 허용 (WiLoR FP16 백본 가속, 3D 관절 차이 1 mm 미만)
        allow_fp16_accumulation = self.get_parameter('allow_fp16_accumulation').value
        torch.backends.cuda.matmul.allow_fp16_accumulation = allow_fp16_accumulation
        self.get_logger().info(f'FP16 누산 허용: {allow_fp16_accumulation}')

        # 전신 추정기 로드 (Multi-HMR)
        self._body_estimator = MultiHmrBodyEstimator(
            multihmr_dir=self.get_parameter('multihmr_dir').value,
            checkpoint_path=self.get_parameter('body_checkpoint').value,
            det_threshold=self.get_parameter('body_det_threshold').value,
            nms_kernel_size=self.get_parameter('body_nms_kernel_size').value,
            use_fp16=self.get_parameter('body_fp16').value,
            use_compile=self.get_parameter('body_compile').value,
            use_cuda_graph=self.get_parameter('body_cuda_graph').value,
            device=device,
            logger=self.get_logger())

        # 전신 백본 컴파일 + CUDA 그래프 캡처 (손 스레드 시작 전, 이 스레드에서만 GPU 사용 중일 때)
        self._body_estimator.warm_up(self.get_parameter('image_width').value,
                                     self.get_parameter('image_height').value)

        # 손 추정기 로드
        self._hand_estimator = None
        if self.get_parameter('enable_hand').value:
            self._hand_estimator = WilorHandEstimator(
                wilor_dir=self.get_parameter('wilor_dir').value,
                device=device,
                det_conf=self.get_parameter('hand_det_conf').value,
                rescale_factor=self.get_parameter('hand_rescale_factor').value,
                use_fp16=self.get_parameter('hand_fp16').value,
                use_fp8=self.get_parameter('hand_fp8').value,
                use_cuda_graph=self.get_parameter('hand_cuda_graph').value,
                logger=self.get_logger())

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

        # 단계별 상태 로그용 통계 (각 단계 스레드만 자기 항목을 갱신)
        self._stage_stats = {
            stage: {'frame_count': 0, 'time_sum': 0.0, 'last_log_time': time.time()} for stage in ('몸', '손')}

        # 단계별 CUDA 스트림 (두 단계 GPU 작업을 겹쳐 실행, 손 단계에 높은 우선순위)
        self._body_stream = torch.cuda.Stream(device=device)
        self._hand_stream = torch.cuda.Stream(device=device, priority=-1)

        # 원본 영상 카메라 내부 파라미터 (fx, fy, cx, cy), 대상과 매칭 안 된 손의 3D 위치 추정용
        self._camera_intrinsics = None

        # 손 단계 스레드 (최신 프레임만 처리, 밀린 프레임은 버림)
        self._latest_target = None
        self._hand_ready = threading.Event()
        self._hand_job = None
        self._hand_job_condition = threading.Condition()
        self._is_running = True
        self._hand_thread = None
        if self._hand_estimator:
            self._hand_thread = threading.Thread(target=self.run_hand_stage, daemon=True)
            self._hand_thread.start()
            self.get_logger().info('손 단계 스레드 시작 (몸/손 파이프라인 병렬)')

    def camera_info_callback(self, camera_info_msg):
        """첫 camera_info 의 내부 파라미터를 전신 추정기에 설정한다 (Multi-HMR 은 K 로 실제 거리 [m] 를 추정)."""
        if self._body_estimator.has_camera_intrinsics:
            return
        fx, _, cx, _, fy, cy = camera_info_msg.k[:6]
        self._camera_intrinsics = (fx, fy, cx, cy)
        self._body_estimator.set_camera_intrinsics(fx, fy, cx, cy, camera_info_msg.width, camera_info_msg.height)

    def image_callback(self, image_msg):
        """[몸 단계] 매 프레임을 손 단계로 넘기고, body_max_rate 이하 주기로 대상 한 명의 전신을 추정해 발행한다."""
        # 손 단계 준비(CUDA 그래프 컴파일) 중에는 건너뜀 (torch.compile 은 다른 스레드 추론과 동시에 쓰면 안 됨)
        if self._hand_estimator and not self._hand_ready.is_set():
            return

        # 카메라 내부 파라미터를 받기 전에는 건너뜀
        if not self._body_estimator.has_camera_intrinsics:
            self.get_logger().warn('camera_info 대기 중', throttle_duration_sec=2.0)
            return

        image_bgr = self._bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')

        # 손 단계에 매 프레임 최신 영상과 직전 대상 전신 결과 전달 (처리 안 된 이전 프레임은 덮어씀)
        if self._hand_estimator:
            with self._hand_job_condition:
                self._hand_job = (image_msg.header, image_bgr, self._latest_target)
                self._hand_job_condition.notify()

        # 몸 단계는 body_max_rate 이하로만 실행 (남는 GPU 를 손 단계에 양보)
        body_start = time.time()
        if body_start - self._last_body_start_time < self._body_min_interval:
            return
        self._last_body_start_time = body_start

        # 전체 사람 전신 추정 → ID 추적 → 대상만 메시지로 변환
        with torch.cuda.stream(self._body_stream):
            people, boxes = self._body_estimator.estimate(image_bgr)
        target_index = self._tracker.update(boxes)
        body_poses = []
        if target_index is not None:
            body_poses = [self._body_estimator.build_body_pose(self._tracker.target_id, people[target_index])]
        body_time = time.time() - body_start
        self._latest_target = body_poses[0] if body_poses else None

        # 전신 결과 발행 (입력 영상 header 유지)
        body_array_msg = BodyPoseArray()
        body_array_msg.header = image_msg.header
        body_array_msg.bodies = body_poses
        self._body_publisher.publish(body_array_msg)

        self.log_stage_status('몸', body_time, f'검출 {len(boxes)}명, 대상 ID {self._tracker.target_id}')

    def run_hand_stage(self):
        """[손 단계] 최신 프레임에서 (직전 전신 결과 기준) 대상 손만 골라 WiLoR 로 추정하고 전신 손목에 붙여 발행한다."""
        # 이 스레드에서 손 1/2개 CUDA 그래프를 미리 컴파일한 뒤 몸 단계 시작 허용
        with torch.cuda.stream(self._hand_stream):
            self._hand_estimator.warm_up(self.get_parameter('image_width').value,
                                         self.get_parameter('image_height').value, max_hand_count=2)
        self._hand_ready.set()
        self.get_logger().info('손 단계 준비 완료 → 추론 시작')

        while True:
            # 새 프레임이 올 때까지 대기
            with self._hand_job_condition:
                while self._hand_job is None and self._is_running:
                    self._hand_job_condition.wait()
                if not self._is_running:
                    return
                header, image_bgr, target = self._hand_job
                self._hand_job = None

            # 손 검출 → 좌/우 하나씩 선택 → WiLoR 추론 (대상 손은 전신 손목에, 나머지는 손 크기 깊이에 붙임)
            hand_start = time.time()
            with torch.cuda.stream(self._hand_stream):
                hand_boxes, hand_is_right, hand_scores, wrist_positions = self.select_hands(
                    *self._hand_estimator.detect_hands(image_bgr), target)
                hand_poses = self._hand_estimator.estimate(image_bgr, hand_boxes, hand_is_right, hand_scores,
                                                           wrist_positions, self._camera_intrinsics)
            hand_time = time.time() - hand_start

            # 손 결과 발행 (해당 프레임 header 유지)
            hand_array_msg = HandPoseArray()
            hand_array_msg.header = header
            hand_array_msg.hands = hand_poses
            self._hand_publisher.publish(hand_array_msg)

            self.log_stage_status('손', hand_time, f'{len(hand_poses)}개')

    def select_hands(self, boxes, is_right, scores, target_body):
        """좌/우 손을 하나씩 고른다: 대상 손 위치에 가장 가까운 손(손목 = 대상 전신 손목), 없으면 신뢰도 최고 손(손목 = None)."""
        body_points = None
        if target_body is not None:
            body_points = np.array([[point.x, point.y] for point in target_body.j2d])

        selected_boxes = []
        selected_is_right = []
        selected_scores = []
        wrist_positions = []
        for side, hand_indices in BODY_HAND_INDICES.items():
            side_value = 1.0 if side == 'right' else 0.0
            side_indices = [hand_index for hand_index in range(len(boxes)) if is_right[hand_index] == side_value]
            if not side_indices:
                continue

            # 대상이 있으면 대상 손 위치(SMPL-X 손 관절 2D 평균)에서 bbox 크기 이내 가장 가까운 손
            best_index = None
            if body_points is not None:
                anchor = body_points[hand_indices].mean(axis=0)
                best_distance = None
                for hand_index in side_indices:
                    box = boxes[hand_index]
                    distance = np.linalg.norm((box[:2] + box[2:]) / 2 - anchor)
                    if distance > max(box[2] - box[0], box[3] - box[1]):
                        continue
                    if best_distance is None or distance < best_distance:
                        best_index = hand_index
                        best_distance = distance

            # 대상 손을 못 찾으면 그쪽 검출 신뢰도가 가장 높은 손 (3D 손목은 손 크기로 추정)
            if best_index is not None:
                wrist_positions.append(target_body.j3d[BODY_WRIST_INDEX[side]])
            else:
                best_index = side_indices[int(np.argmax([scores[hand_index] for hand_index in side_indices]))]
                wrist_positions.append(None)

            selected_boxes.append(boxes[best_index])
            selected_is_right.append(side_value)
            selected_scores.append(scores[best_index])

        return selected_boxes, selected_is_right, selected_scores, wrist_positions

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

    def destroy_node(self):
        """손 단계 스레드를 정리한 뒤 노드를 종료한다."""
        with self._hand_job_condition:
            self._is_running = False
            self._hand_job_condition.notify()
        if self._hand_thread:
            self._hand_thread.join(timeout=2.0)
        super().destroy_node()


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
