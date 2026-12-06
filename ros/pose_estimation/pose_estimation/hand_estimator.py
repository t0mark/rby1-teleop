"""WiLoR 손 포즈 추정기: YOLO 손 검출 + 손 bbox 별 WiLoR 추론 → HandPose 메시지 목록."""
import os
import time

import cv2
import numpy as np
import torch
from geometry_msgs.msg import Point
from torchao.quantization import Float8DynamicActivationFloat8WeightConfig, PerTensor, quantize_
from ultralytics import YOLO
from ultralytics.utils import ops
from vision_msgs.msg import BoundingBox2D
from wilor.datasets.vitdet_dataset import ViTDetDataset
from wilor.models import load_wilor
from wilor.utils import recursive_to

from pose_estimation.cuda_graph_forward import CudaGraphForward
from pose_msgs.msg import HandPose

# 손 검출 NMS IoU 기준 (ultralytics 기본값) / 검출기 입력 stride
HAND_DETECTOR_NMS_IOU = 0.7
HAND_DETECTOR_STRIDE = 32

# 손 크기 기반 깊이 추정에 쓰는 손바닥 뼈 (손목 → 검지/중지/약지/새끼 MCP)
PALM_BONE_INDICES = [5, 9, 13, 17]


class WilorHandEstimator:
    """WiLoR(YOLO 손 검출 + MANO 회귀)로 손 21점 2D/3D 키포인트를 추정한다."""

    def __init__(self, wilor_dir, device, det_conf, rescale_factor, use_fp16, use_fp8, use_cuda_graph, logger):
        self._device = torch.device(device)
        self._det_conf = det_conf
        self._rescale_factor = rescale_factor
        self._use_fp16 = use_fp16
        self._logger = logger

        # WiLoR 모델과 손 검출기 로드 (설정 파일의 MANO 경로가 상대 경로라 WiLoR 폴더 기준으로 로드)
        self._logger.info(f'WiLoR 로드 중: {wilor_dir}')
        working_dir = os.getcwd()
        os.chdir(wilor_dir)
        self._model, self._model_cfg = load_wilor(
            checkpoint_path='./pretrained_models/wilor_final.ckpt',
            cfg_path='./pretrained_models/model_config.yaml')
        self._model = self._model.to(self._device).eval()
        hand_detector = YOLO('./pretrained_models/detector.pt').to(self._device)
        os.chdir(working_dir)

        # 손 검출기는 ultralytics 예측기 대신 모델을 직접 추론 (conv+bn 융합, FP16, 학습 입력 크기 사용)
        self._detector_input_size = hand_detector.overrides.get('imgsz', 640)
        self._detector_class_count = len(hand_detector.model.names)
        self._detector_model = hand_detector.model.fuse(verbose=False).half().eval()
        self._detector_forward = self._detector_model.forward

        # FP16 추론 (ViT-H 백본 가속, FP32 대비 3D 관절 차이 약 2 mm)
        if self._use_fp16:
            self._model = self._model.half()

        # ViT-H 트랜스포머 블록 선형층 FP8 동적 양자화 (손 2개 약 1.3배 가속, 손 형상 차이 약 2 mm / 2D 약 2 px)
        self._use_fp8 = use_fp8
        if self._use_fp8:
            quantize_(self._model.backbone.blocks, Float8DynamicActivationFloat8WeightConfig(granularity=PerTensor()))

        # CUDA 그래프 컴파일 (커널 실행을 그래프 재생 하나로 묶어 CPU/GIL 점유 시간 감소, warm_up 에서 실제 컴파일)
        self._use_cuda_graph = use_cuda_graph
        if self._use_cuda_graph:
            self._model = torch.compile(self._model, mode='reduce-overhead', dynamic=False)
            self._detector_forward = CudaGraphForward(self._detector_forward, 'YOLO 손 검출', logger)
        self._logger.info(f'WiLoR 로드 완료 (device={self._device}, fp16={self._use_fp16}, fp8={self._use_fp8}, '
                          f'cuda_graph={self._use_cuda_graph})')

    def warm_up(self, image_width, image_height, max_hand_count):
        """손 개수(배치 크기)별로 미리 추론해 CUDA 그래프를 컴파일한다 (추론할 스레드에서 호출)."""
        if not self._use_cuda_graph:
            return
        dummy_image = np.zeros((image_height, image_width, 3), dtype=np.uint8)
        dummy_box = [image_width / 2 - 50, image_height / 2 - 50, image_width / 2 + 50, image_height / 2 + 50]
        self.detect_hands(dummy_image)
        for hand_count in range(1, max_hand_count + 1):
            start_time = time.time()
            for _ in range(3):
                self.estimate(dummy_image, [dummy_box] * hand_count, [index % 2 for index in range(hand_count)],
                              [1.0] * hand_count, [np.zeros(3)] * hand_count)
            torch.cuda.synchronize()
            self._logger.info(f'WiLoR CUDA 그래프 준비 완료 (손 {hand_count}개, {time.time() - start_time:.1f} s)')

    def detect_hands(self, image_bgr):
        """이미지에서 손 bbox(xyxy), 좌우(1 = 오른손, 0 = 왼손), 검출 신뢰도를 반환한다."""
        # 긴 변을 검출기 입력 크기로 축소 (ultralytics letterbox 와 같은 cv2 선형 보간)
        image_height, image_width = image_bgr.shape[:2]
        resize_ratio = min(self._detector_input_size / image_height, self._detector_input_size / image_width)
        resized_width = int(round(image_width * resize_ratio))
        resized_height = int(round(image_height * resize_ratio))
        resized_image = cv2.resize(image_bgr, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR)

        # BGR uint8 → RGB FP16 [1, 3, H, W], stride 배수로 오른쪽/아래 패딩 (패딩값 114)
        image_tensor = torch.from_numpy(resized_image).to(self._device).permute(2, 0, 1).flip(0).half().div(255.0)
        pad_height = (HAND_DETECTOR_STRIDE - resized_height % HAND_DETECTOR_STRIDE) % HAND_DETECTOR_STRIDE
        pad_width = (HAND_DETECTOR_STRIDE - resized_width % HAND_DETECTOR_STRIDE) % HAND_DETECTOR_STRIDE
        image_tensor = torch.nn.functional.pad(image_tensor, (0, pad_width, 0, pad_height), value=114 / 255.0)

        # 검출 → NMS (cls: 0 = 왼손, 1 = 오른손) → 원본 이미지 좌표로 복원
        with torch.no_grad():
            predictions = self._detector_forward(image_tensor.unsqueeze(0))[0]
        detections = ops.non_max_suppression(predictions, self._det_conf, HAND_DETECTOR_NMS_IOU,
                                             nc=self._detector_class_count)[0].float()
        boxes = (detections[:, :4] / resize_ratio).round().cpu().numpy()
        is_right = detections[:, 5].cpu().numpy()
        scores = detections[:, 4].cpu().numpy()
        return boxes, is_right, scores

    def estimate(self, image_bgr, boxes, is_right, scores, wrist_positions, camera_intrinsics=None):
        """손 bbox(xyxy) 마다 WiLoR 를 추론해 HandPose 메시지를 만든다 (is_right: 1 = 오른손, 0 = 왼손).

        3D 는 WiLoR 손 형상(손목 기준)을 손마다 주어진 손목 위치 wrist_positions (전신 손목) 에 붙인다.
        손목 위치가 None 인 손(전신과 매칭 안 됨)은 손 크기로 깊이를 추정해 2D 손목을 역투영한 위치에 붙인다
        (camera_intrinsics = (fx, fy, cx, cy), 없으면 그 손은 건너뜀).
        """
        if len(boxes) == 0:
            return []
        boxes = np.asarray(boxes, dtype=np.float32)
        is_right = np.asarray(is_right, dtype=np.float32)

        # 손 크롭 배치를 만들어 WiLoR 추론
        dataset = ViTDetDataset(self._model_cfg, image_bgr, boxes, is_right,
                                rescale_factor=self._rescale_factor, fp16=self._use_fp16)
        batch = next(iter(torch.utils.data.DataLoader(dataset, batch_size=len(boxes))))
        batch = recursive_to(batch, self._device)
        with torch.no_grad():
            output = self._model(batch)

        # 크롭 정보 (왼손은 좌우 반전된 크롭으로 추론되므로 복원용 부호)
        side_sign = (2 * batch['right'] - 1).float().cpu().numpy()
        box_center = batch['box_center'].float().cpu().numpy()
        box_size = batch['box_size'].float().cpu().numpy()

        hand_poses = []
        for hand_index in range(len(boxes)):
            sign = float(side_sign[hand_index])

            # 2D 키포인트: 정규화 크롭 좌표 → 이미지 픽셀
            keypoints_2d = output['pred_keypoints_2d'][hand_index].float().cpu().numpy()
            keypoints_2d[:, 0] = sign * keypoints_2d[:, 0]
            keypoints_2d = keypoints_2d * float(box_size[hand_index]) + box_center[hand_index]

            # 3D 키포인트: 손목 기준 형상 → 주어진 손목 위치로 이동
            hand_shape = output['pred_keypoints_3d'][hand_index].float().cpu().numpy()
            hand_shape[:, 0] = sign * hand_shape[:, 0]
            wrist_position = wrist_positions[hand_index]
            if wrist_position is None:
                if camera_intrinsics is None:
                    continue
                wrist_position = self.estimate_wrist_position(hand_shape, keypoints_2d, camera_intrinsics)
            elif hasattr(wrist_position, 'x'):
                wrist_position = np.array([wrist_position.x, wrist_position.y, wrist_position.z])
            keypoints_3d = hand_shape - hand_shape[0] + np.asarray(wrist_position, dtype=np.float64)

            hand_poses.append(self.build_hand_pose(
                'right' if is_right[hand_index] == 1 else 'left',
                scores[hand_index], boxes[hand_index], keypoints_2d, keypoints_3d))

        return hand_poses

    def estimate_wrist_position(self, hand_shape, keypoints_2d, camera_intrinsics):
        """손바닥 뼈 3D 길이 [m] / 2D 길이 [px] 비율로 깊이를 구해 2D 손목을 카메라 좌표 [m] 로 역투영한다."""
        fx, fy, cx, cy = camera_intrinsics
        bone_length_3d = np.linalg.norm(hand_shape[PALM_BONE_INDICES] - hand_shape[0], axis=1).sum()
        bone_length_2d = np.linalg.norm(keypoints_2d[PALM_BONE_INDICES] - keypoints_2d[0], axis=1).sum()
        depth = (fx + fy) / 2 * bone_length_3d / max(bone_length_2d, 1e-6)
        wrist_u, wrist_v = keypoints_2d[0]
        return np.array([(wrist_u - cx) / fx * depth, (wrist_v - cy) / fy * depth, depth])

    def build_hand_pose(self, side, score, box_xyxy, keypoints_2d, keypoints_3d):
        """추론 결과를 HandPose 메시지로 변환한다."""
        hand_pose = HandPose()
        hand_pose.side = side
        hand_pose.score = float(score)

        # bbox (xyxy → 중심 + 크기)
        hand_pose.bbox = BoundingBox2D()
        hand_pose.bbox.center.position.x = float((box_xyxy[0] + box_xyxy[2]) / 2)
        hand_pose.bbox.center.position.y = float((box_xyxy[1] + box_xyxy[3]) / 2)
        hand_pose.bbox.size_x = float(box_xyxy[2] - box_xyxy[0])
        hand_pose.bbox.size_y = float(box_xyxy[3] - box_xyxy[1])

        # 키포인트
        hand_pose.keypoints_2d = [Point(x=float(x), y=float(y), z=0.0) for x, y in keypoints_2d]
        hand_pose.keypoints_3d = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in keypoints_3d]
        return hand_pose
