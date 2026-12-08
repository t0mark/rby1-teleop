"""FAB 전신 포즈 추정기: RGB 영상 → 사람 검출 박스 목록 / 지정한 사람 한 명의 MHR70 관절 3D·2D (카메라 좌표 [m]).

검출과 추정을 나눠, 추적기로 고른 대상 한 명의 박스만 추정한다 (FAB 는 사람 수마다 컴파일·CUDA 그래프를 새로 만들므로
항상 1명으로 고정해 실행 중 재컴파일을 막는다).
"""
import time

import numpy as np
import torch
from geometry_msgs.msg import Point

from pose_msgs.msg import BodyPose


class FabBodyEstimator:
    """FAB(FABPredictor)로 사람을 검출하고, 대상 한 명의 전신 관절(MHR70 70점)을 추정한다."""

    def __init__(self, model_name, det_conf, device, logger):
        from fab.predictor import FABPredictor

        self._logger = logger
        self._camera_matrix = None

        # FAB 로드 (compile + CUDA 그래프, SMPL 피팅·부위 분할·G1 관절각 출력 끔)
        start_time = time.time()
        self._logger.info(f'FAB 로드 중: {model_name}')
        self._predictor = FABPredictor(model_name, det_conf=det_conf, device=device, fast=True,
                                       smpl_fitter='', parts=False, g1_head=False)
        self._logger.info(f'FAB 로드 완료 ({time.time() - start_time:.1f} s, det_conf={det_conf}, device={device})')

    @property
    def has_camera_intrinsics(self):
        return self._camera_matrix is not None

    def set_camera_intrinsics(self, fx, fy, cx, cy):
        """원본 영상 카메라 내부 파라미터로 K 를 만든다 (FAB 는 K 로 카메라 좌표 절대 위치 [m] 를 추정)."""
        self._camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float32)
        self._logger.info(f'카메라 내부 파라미터 설정: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f}')

    def warm_up(self, image_width, image_height):
        """더미 영상으로 검출과 1명 추정을 실행해 컴파일·CUDA 그래프 캡처를 끝낸다 (수십 초 소요)."""
        start_time = time.time()
        dummy_image = np.zeros((image_height, image_width, 3), dtype=np.uint8)
        dummy_box = [image_width * 0.3, image_height * 0.1, image_width * 0.7, image_height * 0.9]
        dummy_camera_matrix = self._camera_matrix if self._camera_matrix is not None else np.array(
            [[image_width, 0.0, image_width / 2], [0.0, image_width, image_height / 2], [0.0, 0.0, 1.0]], np.float32)
        self.detect(dummy_image)
        self._predictor.predict(dummy_image, K=dummy_camera_matrix, boxes=[dummy_box])
        torch.cuda.synchronize()
        self._logger.info(f'FAB 준비 완료 ({time.time() - start_time:.1f} s)')

    def detect(self, image_rgb):
        """영상의 사람 박스(xyxy, N x 4)와 검출 신뢰도(N)를 반환한다."""
        boxes, scores = self._predictor.detect_scored(image_rgb)
        return np.asarray(boxes, dtype=np.float32).reshape(-1, 4), np.asarray(scores, dtype=np.float32).reshape(-1)

    def estimate(self, image_rgb, box):
        """박스 하나의 사람 전신을 추정해 FAB 결과 dict(keypoints3d, keypoints2d, cam_t 등)를 반환한다 (실패 시 None)."""
        people = self._predictor.predict(image_rgb, K=self._camera_matrix, boxes=[box])
        return people[0] if people else None

    def build_body_pose(self, track_id, score, person):
        """FAB 결과 dict 를 BodyPose 메시지로 변환한다."""
        body_pose = BodyPose()
        body_pose.track_id = int(track_id)
        body_pose.score = float(score)

        # 사람 3D 위치 (카메라 좌표 [m])
        cam_t = np.asarray(person['cam_t'], dtype=np.float64).reshape(3)
        body_pose.cam_t = Point(x=float(cam_t[0]), y=float(cam_t[1]), z=float(cam_t[2]))

        # MHR70 관절 3D(카메라 좌표 [m]) / 2D(원본 영상 픽셀)
        body_pose.keypoints_3d = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in person['keypoints3d']]
        body_pose.keypoints_2d = [Point(x=float(x), y=float(y), z=0.0) for x, y in person['keypoints2d']]
        return body_pose
