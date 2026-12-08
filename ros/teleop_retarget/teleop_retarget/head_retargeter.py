"""MHR70 얼굴 관절(코·귀)로 구한 머리 방향을 로봇 머리 관절(head_0 = yaw, head_1 = pitch) 목표로 옮긴다.

사람 머리 정면 방향은 두 귀 중앙 → 코 벡터를 몸통 좌표계(x 앞, y 왼쪽, z 위)로 옮겨 구하고, 동기화 시점 대비 변화량만 더한다.
  목표 = 로봇 기준 관절각 + 부호 × (걸러진 사람 현재 각 - 사람 기준 각)
(귀 → 코 벡터는 원래 약간 아래를 향하지만 변화량만 쓰므로 상쇄된다.)
"""
import numpy as np

from teleop_retarget.arm_retargeter import compute_torso_frame

# MHR70 얼굴 관절 인덱스
MHR70_NOSE = 0
MHR70_EAR = {'left': 3, 'right': 4}


def compute_head_angles(joints_3d):
    """MHR70 관절(카메라 좌표) → 몸통 기준 머리 (yaw 왼쪽 +, pitch 아래 +) [rad]."""
    _, torso_rotation = compute_torso_frame(joints_3d)
    ear_center = (joints_3d[MHR70_EAR['left']] + joints_3d[MHR70_EAR['right']]) / 2

    # 몸통 좌표계에서 머리 정면 방향
    forward = torso_rotation.T @ (joints_3d[MHR70_NOSE] - ear_center)
    yaw = np.arctan2(forward[1], forward[0])
    pitch = np.arctan2(-forward[2], np.hypot(forward[0], forward[1]))
    return np.array([yaw, pitch])


class HeadRetargeter:
    """동기화 기준(로봇 관절각/사람 머리각)을 유지하며 사람 머리각 → 로봇 head_0, head_1 목표를 계산한다."""

    def __init__(self, angle_filter, yaw_sign=1.0, pitch_sign=1.0, yaw_limits=(-0.5, 0.5), pitch_limits=(-0.3, 0.8),
                 logger=None):
        # 사람 머리각 필터 (속도 적응형)
        self._angle_filter = angle_filter

        self._angle_signs = np.array([yaw_sign, pitch_sign])
        self._lower_limits = np.array([yaw_limits[0], pitch_limits[0]])
        self._upper_limits = np.array([yaw_limits[1], pitch_limits[1]])
        self._logger = logger

        # 동기화 기준과 마지막 목표
        self._robot_reference_angles = None
        self._human_reference_angles = None
        self._target_angles = None

    @property
    def has_reference(self):
        return self._robot_reference_angles is not None

    def reset_reference(self, robot_angles, human_angles, timestamp):
        """현재 로봇 머리 관절각과 사람 머리각을 새 기준으로 잡는다 (필터도 사람 머리각으로 초기화)."""
        self._robot_reference_angles = np.asarray(robot_angles, dtype=np.float64)
        self._angle_filter.reset()
        self._human_reference_angles = self._angle_filter.filter(human_angles, timestamp)
        self._target_angles = self._robot_reference_angles.copy()
        self.log(f'머리 기준 재설정: 로봇 {np.round(self._robot_reference_angles, 3).tolist()}')

    def compute_target(self, human_angles, timestamp):
        """사람 머리각, 영상 시각[s] → 로봇 [head_0, head_1] 목표 [rad] (필터링 후 관절 제한 적용)."""
        filtered_angles = self._angle_filter.filter(human_angles, timestamp)
        target_angles = self._robot_reference_angles + self._angle_signs * (
            filtered_angles - self._human_reference_angles)
        self._target_angles = np.clip(target_angles, self._lower_limits, self._upper_limits)
        return self._target_angles.copy()

    def log(self, message):
        if self._logger:
            self._logger.info(message)
