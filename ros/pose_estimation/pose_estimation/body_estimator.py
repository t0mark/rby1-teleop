"""Multi-HMR 전신 포즈 추정기: BGR 이미지 → 사람별 SMPL-X 결과(Multi-HMR 출력 형식) 목록."""
import sys

import cv2
import numpy as np
import torch
from geometry_msgs.msg import Point

from pose_estimation.cuda_graph_forward import CudaGraphForward
from pose_msgs.msg import BodyPose

# 추적용 bbox 계산에 쓰는 SMPL-X 관절 (몸 0-24, 얼굴/발/손끝 55-75)
BBOX_JOINT_INDICES = list(range(0, 25)) + list(range(55, 76))

# Multi-HMR 입력 정규화 (ImageNet 평균/표준편차, RGB)
IMAGE_NORM_MEAN = [0.485, 0.456, 0.406]
IMAGE_NORM_STD = [0.229, 0.224, 0.225]


class MultiHmrBodyEstimator:
    """Multi-HMR(DINOv2 백본 + HPH 헤드 + SMPL-X)로 이미지 한 장에서 여러 사람의 전신을 한 번에 추정한다."""

    def __init__(self, multihmr_dir, checkpoint_path, det_threshold, nms_kernel_size,
                 use_fp16, use_compile, use_cuda_graph, device, logger):
        self._device = torch.device(device)
        self._det_threshold = det_threshold
        self._nms_kernel_size = nms_kernel_size
        self._logger = logger

        # Multi-HMR 패키지 경로 등록 후 로드 (모델 파일 경로는 환경변수 MULTIHMR_MODEL_DIR)
        if multihmr_dir not in sys.path:
            sys.path.insert(0, multihmr_dir)
        from model import Model

        self._logger.info(f'Multi-HMR 로드 중: {checkpoint_path}')
        checkpoint = torch.load(checkpoint_path, map_location='cpu', weights_only=False)
        model_kwargs = dict(vars(checkpoint['args']))
        model_kwargs['type'] = checkpoint['args'].train_return_type
        model_kwargs['img_size'] = checkpoint['args'].img_size[0]
        self._model = Model(**model_kwargs)
        self._model.load_state_dict(checkpoint['model_state_dict'], strict=False)
        self._model = self._model.to(self._device).eval()
        self._input_size = self._model.img_size

        # 입력 정규화 상수 (GPU)
        self._norm_mean = torch.tensor(IMAGE_NORM_MEAN, device=self._device).view(1, 3, 1, 1)
        self._norm_std = torch.tensor(IMAGE_NORM_STD, device=self._device).view(1, 3, 1, 1)

        # 카메라 내부 파라미터 (set_camera_intrinsics 로 설정, 입력 패딩 영상 기준 K 와 변환값)
        self._camera_matrix = None
        self._resize_scale = None
        self._resized_size = None
        self._pad_offset = None

        # 백본 FP16 (헤드/SMPL-X 는 원본 데모처럼 FP32 가중치 + autocast)
        self._use_fp16 = use_fp16
        backbone = self._model.backbone
        if self._use_fp16:
            backbone.half()
        self._backbone_forward = backbone.forward

        # 백본 원소 연산 융합 (torch.compile, CUDA 그래프는 아래에서 직접 캡처)
        self._use_compile = use_compile
        if self._use_compile:
            self._backbone_forward = torch.compile(
                self._backbone_forward, mode='max-autotune-no-cudagraphs', dynamic=False)

        # 백본을 CUDA 그래프로 실행 (warm_up 에서 캡처)
        self._use_cuda_graph = use_cuda_graph
        backbone_runner = CudaGraphForward(self.forward_backbone, 'Multi-HMR 백본', logger) \
            if self._use_cuda_graph else self.forward_backbone
        backbone.forward = backbone_runner

        # SMPL-X 바디 모델 forward 를 CUDA 그래프로 실행 (사람 1명 배치만 캡처, 그 외 인원 수는 원래 forward)
        smplx_model = self._model.smpl_layer[f'neutral_{self._model.num_betas}'].bm_x
        self._smplx_forward = smplx_model.forward
        self._smplx_runner = CudaGraphForward(self.forward_smplx, 'SMPL-X (1명)', logger) \
            if self._use_cuda_graph else self.forward_smplx
        smplx_model.forward = self.run_smplx

        # HPH 헤드의 cross-attention 디코더를 CUDA 그래프로 실행 (사람 1명 배치만 캡처)
        hph_transformer = self._model.x_attention_head.transformer
        self._hph_transformer_forward = hph_transformer.forward
        self._hph_transformer_runner = CudaGraphForward(self.forward_hph_transformer, 'HPH 디코더 (1명)', logger) \
            if self._use_cuda_graph else self.forward_hph_transformer
        hph_transformer.forward = self.run_hph_transformer

        self._logger.info(f'Multi-HMR 로드 완료 (입력 {self._input_size}, device={self._device}, fp16={use_fp16}, '
                          f'compile={use_compile}, cuda_graph={use_cuda_graph})')

    @property
    def has_camera_intrinsics(self):
        return self._camera_matrix is not None

    def forward_backbone(self, image_tensor):
        """정규화 입력을 백본 정밀도에 맞춰 DINOv2 특징(토큰)을 추출한다."""
        if self._use_fp16:
            image_tensor = image_tensor.half()
        return self._backbone_forward(image_tensor)

    def forward_smplx(self, smplx_inputs):
        """SMPL-X 입력 dict 로 원래 바디 모델 forward 를 실행한다."""
        return self._smplx_forward(**smplx_inputs)

    def run_smplx(self, **smplx_inputs):
        """Multi-HMR SMPL 레이어의 키워드 인자 호출을 CUDA 그래프 실행기로 넘긴다."""
        return self._smplx_runner(smplx_inputs)

    def forward_hph_transformer(self, query_token, context, mask):
        """원래 HPH 디코더 forward 를 실행한다."""
        return self._hph_transformer_forward(query_token, context=context, mask=mask)

    def run_hph_transformer(self, query_token, context=None, mask=None):
        """HPH 의 디코더 호출(키워드 인자)을 CUDA 그래프 실행기로 넘긴다."""
        return self._hph_transformer_runner(query_token, context, mask)

    def set_camera_intrinsics(self, fx, fy, cx, cy, image_width, image_height):
        """원본 영상 내부 파라미터를 Multi-HMR 입력(비율 유지 축소 + 가운데 패딩) 기준 K 로 변환해 저장한다."""
        self.set_resize_only(image_width, image_height)

        camera_matrix = torch.eye(3, device=self._device)
        camera_matrix[0, 0] = fx * self._resize_scale
        camera_matrix[1, 1] = fy * self._resize_scale
        camera_matrix[0, 2] = cx * self._resize_scale + self._pad_offset[0]
        camera_matrix[1, 2] = cy * self._resize_scale + self._pad_offset[1]
        self._camera_matrix = camera_matrix.unsqueeze(0)
        self._logger.info(f'카메라 내부 파라미터 설정: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} '
                          f'(입력 {image_width}x{image_height} → {self._resized_size[0]}x{self._resized_size[1]}, '
                          f'패딩 {self._pad_offset.tolist()})')

    def warm_up(self, image_width, image_height):
        """더미 영상으로 추론해 백본 컴파일과 CUDA 그래프 캡처를 끝낸다 (다른 스레드가 GPU 를 쓰지 않을 때 호출)."""
        if not (self._use_compile or self._use_cuda_graph):
            return
        dummy_image = np.zeros((image_height, image_width, 3), dtype=np.uint8)
        image_tensor = self.preprocess(dummy_image)
        self._model.backbone(image_tensor)

        # 영상 중앙 토큰에 사람 1명이 검출된 것으로 지정해 헤드/SMPL-X 까지 실행 (1명 그래프 캡처)
        token_count = self._input_size // self._model.patch_size
        center_token = torch.tensor([token_count // 2], device=self._device)
        zero_index = torch.zeros(1, dtype=torch.long, device=self._device)
        dummy_camera_matrix = torch.tensor([[[self._input_size, 0.0, self._input_size / 2],
                                             [0.0, self._input_size, self._input_size / 2],
                                             [0.0, 0.0, 1.0]]], device=self._device)
        with torch.no_grad(), torch.autocast('cuda', dtype=torch.float16, cache_enabled=False):
            self._model(image_tensor, idx=(zero_index, center_token, center_token, zero_index),
                        is_training=True, K=dummy_camera_matrix)
        torch.cuda.synchronize()
        self._logger.info('Multi-HMR 백본 / HPH 디코더 / SMPL-X 준비 완료')

    def preprocess(self, image_bgr):
        """BGR 영상을 비율 유지 축소 → 가운데 0 패딩 → 정규화한 입력 텐서 [1, 3, S, S] 로 만든다."""
        image_height, image_width = image_bgr.shape[:2]
        if self._resize_scale is None:
            self.set_resize_only(image_width, image_height)

        # 축소 후 정사각형 가운데에 배치 (원본 데모 ImageOps.contain + pad 와 같은 배치)
        resized_image = cv2.resize(image_bgr, self._resized_size, interpolation=cv2.INTER_LINEAR)
        padded_image = np.zeros((self._input_size, self._input_size, 3), dtype=np.uint8)
        pad_x, pad_y = int(self._pad_offset[0]), int(self._pad_offset[1])
        padded_image[pad_y:pad_y + self._resized_size[1], pad_x:pad_x + self._resized_size[0]] = resized_image

        # GPU 에서 RGB 변환 + 정규화
        image_tensor = torch.from_numpy(padded_image).to(self._device, non_blocking=True)
        image_tensor = image_tensor.flip(-1).permute(2, 0, 1).unsqueeze(0).float() / 255.0
        return (image_tensor - self._norm_mean) / self._norm_std

    def set_resize_only(self, image_width, image_height):
        """K 없이 축소/패딩 값만 계산한다 (warm_up 용)."""
        self._resize_scale = self._input_size / max(image_width, image_height)
        self._resized_size = (round(image_width * self._resize_scale), round(image_height * self._resize_scale))
        self._pad_offset = np.array([(self._input_size - self._resized_size[0]) // 2,
                                     (self._input_size - self._resized_size[1]) // 2], dtype=np.float32)

    @torch.no_grad()
    def estimate(self, image_bgr):
        """영상의 모든 사람을 추정해 (사람별 결과 dict 목록, 추적용 bbox xyxy 배열) 을 반환한다.

        결과 dict 는 Multi-HMR 출력 키(scores, loc, transl, transl_pelvis, rotvec, expression, shape, j3d, j2d)를
        numpy 로 담으며, 2D(loc, j2d)는 원본 영상 픽셀 좌표로 되돌린 값이다.
        """
        image_tensor = self.preprocess(image_bgr)

        # 원본 데모와 같은 autocast 추론 (CUDA 그래프와 함께 쓰기 위해 가중치 변환 캐시 끔)
        with torch.autocast('cuda', dtype=torch.float16, cache_enabled=False):
            humans = self._model(image_tensor, is_training=False, det_thresh=self._det_threshold,
                                 nms_kernel_size=self._nms_kernel_size, K=self._camera_matrix)

        people = []
        boxes = []
        for human in humans:
            person = {key: human[key].float().cpu().numpy()
                      for key in ('scores', 'loc', 'transl', 'transl_pelvis', 'rotvec', 'expression', 'shape',
                                  'j3d', 'j2d')}

            # 2D 를 패딩 입력 좌표 → 원본 영상 좌표로 변환
            person['loc'] = (person['loc'] - self._pad_offset) / self._resize_scale
            person['j2d'] = (person['j2d'] - self._pad_offset) / self._resize_scale
            people.append(person)

            # 추적용 bbox: 주요 관절 2D 범위
            bbox_points = person['j2d'][BBOX_JOINT_INDICES]
            boxes.append(np.concatenate([bbox_points.min(axis=0), bbox_points.max(axis=0)]))

        return people, np.asarray(boxes, dtype=np.float32).reshape(-1, 4)

    def build_body_pose(self, track_id, person):
        """사람 결과 dict 를 BodyPose 메시지로 변환한다."""
        body_pose = BodyPose()
        body_pose.track_id = int(track_id)
        body_pose.score = float(person['scores'])

        # 대표점(머리) 2D 위치와 3D 위치
        body_pose.loc = Point(x=float(person['loc'][0]), y=float(person['loc'][1]), z=0.0)
        body_pose.transl = Point(x=float(person['transl'][0]), y=float(person['transl'][1]),
                                 z=float(person['transl'][2]))
        pelvis = person['transl_pelvis'].reshape(3)
        body_pose.transl_pelvis = Point(x=float(pelvis[0]), y=float(pelvis[1]), z=float(pelvis[2]))

        # SMPL-X 파라미터
        body_pose.rotvec = person['rotvec'].reshape(-1).astype(np.float32).tolist()
        body_pose.expression = person['expression'].reshape(-1).astype(np.float32).tolist()
        body_pose.shape = person['shape'].reshape(-1).astype(np.float32).tolist()

        # SMPL-X 관절 3D(카메라 좌표계 [m]) / 2D(원본 영상 픽셀)
        body_pose.j3d = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in person['j3d']]
        body_pose.j2d = [Point(x=float(x), y=float(y), z=0.0) for x, y in person['j2d']]
        return body_pose
