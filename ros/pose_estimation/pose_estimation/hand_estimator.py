"""FAH 손 포즈 추정기: BGR 영상 → 손 검출 + 손별 21점 3D(카메라 좌표 [m])·2D → HandPose 메시지 목록.

영상의 모든 손을 추정한 뒤 좌/우 하나씩 고른다 (대상 전신 손목 2D 에 가장 가까운 손, 없으면 그쪽 신뢰도가 가장 높은 손).
"""
import time

import numpy as np
import torch
from geometry_msgs.msg import Point
from vision_msgs.msg import BoundingBox2D

from pose_msgs.msg import HandPose

# 대상 손목과 손 매칭 허용 거리 (손 bbox 긴 변 대비 배율)
HAND_MATCH_DISTANCE_RATIO = 1.0


class FahHandEstimator:
    """FAH(손 검출 + 21점 3D 회귀)로 좌/우 손 포즈를 추정한다."""

    def __init__(self, model_name, mode, logger):
        import fah

        self._logger = logger

        # FAH 로드 (bf16 + CUDA 그래프, MANO 메시 피팅 끔)
        start_time = time.time()
        self._logger.info(f'FAH 로드 중: {model_name} (mode={mode})')
        self._model = fah.load(model_name, mode=mode, mesh='none')
        self._logger.info(f'FAH 로드 완료 ({time.time() - start_time:.1f} s)')

    def warm_up(self, image_width, image_height, camera_matrix):
        """더미 영상으로 검출·추론을 실행해 초기화를 끝낸다 (손 개수별 CUDA 그래프는 처음 나올 때 캡처)."""
        start_time = time.time()
        dummy_image = np.zeros((image_height, image_width, 3), dtype=np.uint8)
        self._model(dummy_image, camera_matrix)
        torch.cuda.synchronize()
        self._logger.info(f'FAH 준비 완료 ({time.time() - start_time:.1f} s)')

    def estimate(self, image_bgr, camera_matrix, target_wrists_2d):
        """영상의 손을 추정해 좌/우 하나씩 고른 HandPose 목록을 반환한다 (target_wrists_2d: {side: 손목 픽셀} 또는 None)."""
        hands = self._model(image_bgr, camera_matrix)

        hand_poses = []
        for side in ('left', 'right'):
            selected_hand = self.select_hand(
                [hand for hand in hands if bool(hand['is_right']) == (side == 'right')],
                target_wrists_2d.get(side) if target_wrists_2d else None)
            if selected_hand is not None:
                hand_poses.append(self.build_hand_pose(side, selected_hand))
        return hand_poses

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

    def build_hand_pose(self, side, hand):
        """FAH 손 결과 dict 를 HandPose 메시지로 변환한다."""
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
        return hand_pose
