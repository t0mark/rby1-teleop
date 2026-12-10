"""FAH 손 포즈 추정기: BGR 영상 → 손 검출 + 손별 21점 3D(카메라 좌표 [m])·2D·손목 회전 → HandPose 메시지 목록.

영상의 모든 손을 추정한 뒤 좌/우 하나씩 고른다 (대상 전신 손목 2D 에 가장 가까운 손, 없으면 그쪽 신뢰도가 가장 높은 손).
손목 회전은 고른 손에만 FAH 의 MHR 손 피팅(fah.mhr_fit.fit_mhr_hand)을 실행해 구한다 (FAB 손목 관절과 같은 MHR 규약).
FAH 의 mesh='mhr' 내부 경로는 torch 2.11 에서 TF32 API 혼용 에러가 나므로 문서의 standalone 피팅을 직접 호출한다.
피팅 결과는 FAH 기본값과 같이 2D 관절에 강체 정렬(PnP)한다 (OpenCV 4.x 에서는 third_party/patches/fah_place_2d.patch 필요).
"""
import time

import numpy as np
import torch
from geometry_msgs.msg import Point, Pose, Quaternion
from scipy.spatial.transform import Rotation
from vision_msgs.msg import BoundingBox2D

from rby1_teleop_msgs.msg import HandPose

# 대상 손목과 손 매칭 허용 거리 (손 bbox 긴 변 대비 배율)
HAND_MATCH_DISTANCE_RATIO = 1.0

# 왼손 손목 회전 복원: 왼손은 좌우 반전해 오른손 리그로 피팅되므로 (SAM 3D Body 와 같이) y·z 행 반전으로 왼손 규약으로 바꾼다
MIRRORED_LEFT_WRIST_CONVERSION = np.diag([1.0, -1.0, -1.0])

# 피팅 warm-up 손 개수 (손 개수별 CUDA 그래프를 미리 캡처), 더미 손 위치 [m]
FIT_WARM_UP_HAND_COUNTS = (1, 2)
FIT_WARM_UP_POSITION = np.array([0.0, 0.0, 0.5], dtype=np.float32)


class FahHandEstimator:
    """FAH(손 검출 + 21점 3D 회귀)로 좌/우 손 포즈를 추정한다."""

    def __init__(self, model_name, mode, logger):
        import fah
        from fah.mhr_fit import MHRHandFitter

        self._logger = logger

        # FAH 로드 (bf16 + CUDA 그래프, 내부 메시 피팅 끔) + MHR 손 피팅기 (손목 회전용)
        start_time = time.time()
        self._logger.info(f'FAH 로드 중: {model_name} (mode={mode})')
        self._model = fah.load(model_name, mode=mode, mesh='none')
        self._mhr_fitter = MHRHandFitter.from_model(
            self._model.method.est.model, device='cuda', iters=1, init_net=fah.mhr_fitter())
        self._logger.info(f'FAH 로드 완료 ({time.time() - start_time:.1f} s)')

    def warm_up(self, image_width, image_height, camera_matrix):
        """더미 영상으로 검출·추론을 실행해 초기화를 끝낸다 (손 개수별 CUDA 그래프는 처음 나올 때 캡처)."""
        start_time = time.time()
        dummy_image = np.zeros((image_height, image_width, 3), dtype=np.uint8)
        self._model(dummy_image, camera_matrix)

        # 손목 회전 피팅을 손 개수별로 미리 실행 (첫 실행 1~2 s)
        for hand_count in FIT_WARM_UP_HAND_COUNTS:
            dummy_hands = [{'verts3d_dense': np.zeros((778, 3), np.float32) + FIT_WARM_UP_POSITION,
                            'joints3d': np.zeros((21, 3), np.float32) + FIT_WARM_UP_POSITION,
                            'is_right': True} for _ in range(hand_count)]
            self.fit_wrist_rotations(dummy_hands, None)
        torch.cuda.synchronize()
        self._logger.info(f'FAH 준비 완료 ({time.time() - start_time:.1f} s)')

    def estimate(self, image_bgr, camera_matrix, target_wrists_2d):
        """영상의 손을 추정해 좌/우 하나씩 고른 HandPose 목록을 반환한다 (target_wrists_2d: {side: 손목 픽셀} 또는 None)."""
        hands = self._model(image_bgr, camera_matrix)

        # 좌/우 하나씩 선택
        selected_hands = {}
        for side in ('left', 'right'):
            selected_hand = self.select_hand(
                [hand for hand in hands if bool(hand['is_right']) == (side == 'right')],
                target_wrists_2d.get(side) if target_wrists_2d else None)
            if selected_hand is not None:
                selected_hands[side] = selected_hand

        # 고른 손만 손목 회전 피팅 → 메시지
        wrist_rotations = self.fit_wrist_rotations(list(selected_hands.values()), camera_matrix)
        return [self.build_hand_pose(side, hand, wrist_rotation)
                for (side, hand), wrist_rotation in zip(selected_hands.items(), wrist_rotations)]

    def fit_wrist_rotations(self, hands, camera_matrix):
        """손별 MHR 손 피팅(dense 표면 778점 + 21점, fp32, camera_matrix 가 있으면 2D 관절 정렬)으로 카메라 좌표계 손목 관절 회전 목록을 구한다."""
        from fah.mhr_fit import fit_mhr_hand

        if not hands:
            return []

        # Gauss-Newton 단계가 fp32 를 필요로 하므로 새 TF32 API 로만 정밀도 지정 (호출 후 복원)
        matmul = torch.backends.cuda.matmul
        previous_precision = matmul.fp32_precision
        matmul.fp32_precision = 'ieee'
        try:
            fit_results = fit_mhr_hand(
                self._mhr_fitter, np.stack([hand['verts3d_dense'] for hand in hands]),
                np.stack([hand['joints3d'] for hand in hands]), [bool(hand['is_right']) for hand in hands],
                K=camera_matrix,
                joints2d=np.stack([hand['joints2d'] for hand in hands]) if camera_matrix is not None else None)
        finally:
            matmul.fp32_precision = previous_precision

        # 오른손은 피팅 회전 그대로, 왼손은 반전 피팅 복원
        wrist_rotations = []
        for hand, fit_result in zip(hands, fit_results):
            wrist_rotation = np.asarray(fit_result['params']['global_rotmat'], dtype=np.float64)
            if fit_result['params']['mirrored']:
                wrist_rotation = MIRRORED_LEFT_WRIST_CONVERSION @ wrist_rotation
            wrist_rotations.append(wrist_rotation)
        return wrist_rotations

    def select_hand(self, side_hands, target_wrist_2d):
        """한쪽 손 후보 중 대상 손목 2D 에 가장 가까운 손(bbox 크기 이내), 없으면 신뢰도가 가장 높은 손을 고른다."""
        if not side_hands:
            return None

        # 대상 손목에 가장 가까운 손
        if target_wrist_2d is not None:
            best_hand = None
            best_distance = None
            for hand in side_hands:
                bbox = np.asarray(hand['bbox'], dtype=np.float64)
                distance = np.linalg.norm(np.asarray(hand['joints2d'])[0] - target_wrist_2d)
                if distance > HAND_MATCH_DISTANCE_RATIO * max(bbox[2] - bbox[0], bbox[3] - bbox[1]):
                    continue
                if best_distance is None or distance < best_distance:
                    best_hand = hand
                    best_distance = distance
            if best_hand is not None:
                return best_hand

        # 매칭 안 되면 신뢰도 최고 손
        return max(side_hands, key=lambda hand: float(hand['score']))

    def build_hand_pose(self, side, hand, wrist_rotation):
        """FAH 손 결과 dict 와 손목 회전을 HandPose 메시지로 변환한다."""
        hand_pose = HandPose()
        hand_pose.side = side
        hand_pose.score = float(hand['score'])

        # bbox (xyxy → 중심 + 크기)
        box_xyxy = np.asarray(hand['bbox'], dtype=np.float64)
        hand_pose.bbox = BoundingBox2D()
        hand_pose.bbox.center.position.x = float((box_xyxy[0] + box_xyxy[2]) / 2)
        hand_pose.bbox.center.position.y = float((box_xyxy[1] + box_xyxy[3]) / 2)
        hand_pose.bbox.size_x = float(box_xyxy[2] - box_xyxy[0])
        hand_pose.bbox.size_y = float(box_xyxy[3] - box_xyxy[1])

        # 21점 2D(픽셀) / 3D(카메라 좌표 [m])
        hand_pose.keypoints_2d = [Point(x=float(x), y=float(y), z=0.0) for x, y in hand['joints2d']]
        hand_pose.keypoints_3d = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in hand['joints3d']]

        # 손목 포즈 (위치 = 21점 손목, 회전 = MHR 손목 관절 로컬 축, 카메라 좌표)
        wrist_position = np.asarray(hand['joints3d'][0], dtype=np.float64)
        wrist_quaternion = Rotation.from_matrix(wrist_rotation).as_quat()
        hand_pose.wrist_pose = Pose(
            position=Point(x=float(wrist_position[0]), y=float(wrist_position[1]), z=float(wrist_position[2])),
            orientation=Quaternion(x=float(wrist_quaternion[0]), y=float(wrist_quaternion[1]),
                                   z=float(wrist_quaternion[2]), w=float(wrist_quaternion[3])))
        return hand_pose
