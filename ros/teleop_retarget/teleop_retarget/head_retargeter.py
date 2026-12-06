"""SMPL-X 목·머리 회전을 로봇 머리 관절(head_0 = yaw, head_1 = pitch) 목표로 옮긴다.

사람 머리 방향은 몸통(spine3) 기준 목(12) × 머리(15) 지역 회전으로 구하고, 동기화 시점 대비 변화량만 더한다.
  목표 = 로봇 기준 관절각 + 부호 × (사람 현재 각 - 사람 기준 각), One Euro 필터로 떨림 제거
"""
import numpy as np
from scipy.spatial.transform import Rotation

from teleop_retarget.one_euro_filter import OneEuroFilter

# SMPL-X rotvec(53x3) 행 인덱스 (0 = global_orient, 1~21 = 몸 관절)
SMPLX_NECK_ROW = 12
SMPLX_HEAD_ROW = 15


def compute_head_angles(rotvec):
    """SMPL-X rotvec(평탄화 53x3) → 몸통 기준 머리 (yaw 왼쪽 +, pitch 아래 +) [rad]."""
    rotvec = np.asarray(rotvec, dtype=np.float64).reshape(-1, 3)
    head_rotation = Rotation.from_rotvec(rotvec[SMPLX_NECK_ROW]) * Rotation.from_rotvec(rotvec[SMPLX_HEAD_ROW])

    # SMPL-X 몸 좌표계(x 왼쪽, y 위, z 앞)에서 머리 정면 방향
    forward = head_rotation.apply([0.0, 0.0, 1.0])
    yaw = np.arctan2(forward[0], forward[2])
    pitch = np.arctan2(-forward[1], np.hypot(forward[0], forward[2]))
    return np.array([yaw, pitch])


class HeadRetargeter:
    """동기화 기준(로봇 관절각/사람 머리각)을 유지하며 사람 머리각 → 로봇 head_0, head_1 목표를 계산한다."""

    def __init__(self, yaw_sign=1.0, pitch_sign=1.0, yaw_limits=(-0.5, 0.5), pitch_limits=(-0.3, 0.8),
                 filter_params=(1.0, 0.0, 1.0), logger=None):
        """filter_params: One Euro (min_cutoff [Hz], beta, derivative_cutoff [Hz])."""
        self._angle_signs = np.array([yaw_sign, pitch_sign])
        self._lower_limits = np.array([yaw_limits[0], pitch_limits[0]])
        self._upper_limits = np.array([yaw_limits[1], pitch_limits[1]])
        self._angle_filter = OneEuroFilter(*filter_params)
        self._logger = logger

        # 동기화 기준과 마지막 목표
        self._robot_reference_angles = None
        self._human_reference_angles = None
        self._target_angles = None

    @property
    def has_reference(self):
        return self._robot_reference_angles is not None

    def reset_reference(self, robot_angles, human_angles, timestamp):
        """현재 로봇 머리 관절각과 사람 머리각을 새 기준으로 잡는다 (필터 = 로봇 관절각에서 시작, timestamp [s])."""
        self._robot_reference_angles = np.asarray(robot_angles, dtype=np.float64)
        self._human_reference_angles = np.asarray(human_angles, dtype=np.float64)
        self._target_angles = self._robot_reference_angles.copy()
        self._angle_filter.reset(self._target_angles, timestamp)
        self.log(f'머리 기준 재설정: 로봇 {np.round(self._robot_reference_angles, 3).tolist()}')

    def compute_target(self, human_angles, timestamp):
        """사람 머리각, 영상 시각 [s] → 로봇 [head_0, head_1] 목표 [rad] (관절 제한 적용, One Euro 필터)."""
        desired_angles = self._robot_reference_angles + self._angle_signs * (
            np.asarray(human_angles) - self._human_reference_angles)
        desired_angles = np.clip(desired_angles, self._lower_limits, self._upper_limits)

        self._target_angles = self._angle_filter.filter(desired_angles, timestamp)
        return self._target_angles.copy()

    def log(self, message):
        if self._logger:
            self._logger.info(message)
