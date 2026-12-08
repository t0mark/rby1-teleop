"""속도 적응형 저역통과 필터(One Euro): 느릴 때는 강하게 걸러 떨림을 줄이고, 빠를 때는 약하게 걸러 지연을 줄인다.

  차단 주파수 = min_cutoff + beta × |속도|,  평활 계수 = 1 / (1 + 1 / (2π × 차단 주파수 × dt))
벡터(위치·관절각·쥠 정도)는 성분별로, 회전은 직전 결과 대비 회전 벡터 공간에서 같은 방식으로 거른다.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation


def compute_smoothing_factor(cutoff_frequency, time_step):
    """차단 주파수[Hz]와 시간 간격[s]으로 지수 평활 계수(0~1, 클수록 새 값 비중 큼)를 구한다."""
    time_constant = 1.0 / (2.0 * math.pi * cutoff_frequency)
    return 1.0 / (1.0 + time_constant / time_step)


class VectorMotionFilter:
    """벡터 값(위치 [m], 관절각 [rad], 쥠 정도 등)용 속도 적응형 필터."""

    def __init__(self, min_cutoff, beta, derivative_cutoff=1.0):
        self._min_cutoff = min_cutoff
        self._beta = beta
        self._derivative_cutoff = derivative_cutoff

        # 필터 상태 (걸러진 값, 걸러진 속도, 마지막 입력 시각)
        self._filtered_value = None
        self._filtered_velocity = None
        self._last_timestamp = None

    @property
    def speed(self):
        """걸러진 속도 크기 (값 단위/s, 첫 입력 전 0)."""
        if self._filtered_velocity is None:
            return 0.0
        return float(np.linalg.norm(self._filtered_velocity))

    def reset(self):
        """필터 상태를 비운다 (다음 입력이 그대로 초기값)."""
        self._filtered_value = None
        self._filtered_velocity = None
        self._last_timestamp = None

    def filter(self, value, timestamp):
        """새 입력 값과 시각[s] → 걸러진 값."""
        value = np.asarray(value, dtype=np.float64)

        # 첫 입력은 그대로 초기값
        if self._filtered_value is None:
            self._filtered_value = value.copy()
            self._filtered_velocity = np.zeros_like(value)
            self._last_timestamp = timestamp
            return self._filtered_value.copy()

        # 같은 시각(또는 역순) 입력은 이전 결과 유지
        time_step = timestamp - self._last_timestamp
        if time_step <= 0.0:
            return self._filtered_value.copy()
        self._last_timestamp = timestamp

        # 속도 추정 후 평활
        raw_velocity = (value - self._filtered_value) / time_step
        velocity_alpha = compute_smoothing_factor(self._derivative_cutoff, time_step)
        self._filtered_velocity = velocity_alpha * raw_velocity + (1.0 - velocity_alpha) * self._filtered_velocity

        # 속도에 비례해 차단 주파수를 올려 값 평활
        cutoff_frequency = self._min_cutoff + self._beta * np.linalg.norm(self._filtered_velocity)
        value_alpha = compute_smoothing_factor(cutoff_frequency, time_step)
        self._filtered_value = value_alpha * value + (1.0 - value_alpha) * self._filtered_value
        return self._filtered_value.copy()


class RotationMotionFilter:
    """회전(scipy Rotation)용 속도 적응형 필터 (각속도 [rad/s] 기준)."""

    def __init__(self, min_cutoff, beta, derivative_cutoff=1.0):
        self._min_cutoff = min_cutoff
        self._beta = beta
        self._derivative_cutoff = derivative_cutoff

        # 필터 상태 (걸러진 회전, 걸러진 각속도 벡터, 마지막 입력 시각)
        self._filtered_rotation = None
        self._filtered_angular_velocity = None
        self._last_timestamp = None

    def reset(self):
        """필터 상태를 비운다 (다음 입력이 그대로 초기값)."""
        self._filtered_rotation = None
        self._filtered_angular_velocity = None
        self._last_timestamp = None

    def filter(self, rotation, timestamp):
        """새 입력 회전과 시각[s] → 걸러진 회전."""
        # 첫 입력은 그대로 초기값
        if self._filtered_rotation is None:
            self._filtered_rotation = rotation
            self._filtered_angular_velocity = np.zeros(3)
            self._last_timestamp = timestamp
            return self._filtered_rotation

        # 같은 시각(또는 역순) 입력은 이전 결과 유지
        time_step = timestamp - self._last_timestamp
        if time_step <= 0.0:
            return self._filtered_rotation
        self._last_timestamp = timestamp

        # 직전 결과 → 입력 회전 차이(회전 벡터)로 각속도 추정 후 평활
        rotation_delta = (rotation * self._filtered_rotation.inv()).as_rotvec()
        raw_angular_velocity = rotation_delta / time_step
        velocity_alpha = compute_smoothing_factor(self._derivative_cutoff, time_step)
        self._filtered_angular_velocity = (
            velocity_alpha * raw_angular_velocity + (1.0 - velocity_alpha) * self._filtered_angular_velocity)

        # 각속도에 비례해 차단 주파수를 올려 회전 차이의 일부만 반영
        cutoff_frequency = self._min_cutoff + self._beta * np.linalg.norm(self._filtered_angular_velocity)
        value_alpha = compute_smoothing_factor(cutoff_frequency, time_step)
        self._filtered_rotation = Rotation.from_rotvec(value_alpha * rotation_delta) * self._filtered_rotation
        return self._filtered_rotation
