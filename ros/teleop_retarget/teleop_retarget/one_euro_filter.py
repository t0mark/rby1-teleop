"""One Euro 적응형 저역통과 필터: 느린 움직임은 강하게 거르고(떨림 제거), 빠른 움직임은 지연을 줄인다.

  차단 주파수 = min_cutoff + beta × |변화 속도(저역통과)|
벡터(위치·각도)와 회전(쿼터니언 xyzw, 부호 맞춤 후 정규화)을 지원한다. 시각은 입력 영상 시각 [s] 을 쓴다.
"""
import math

import numpy as np


def compute_smoothing_factor(cutoff_frequency, time_step):
    """차단 주파수 [Hz] 와 시간 간격 [s] 으로 1차 저역통과 계수(0~1)를 구한다."""
    time_constant = 1.0 / (2.0 * math.pi * cutoff_frequency)
    return 1.0 / (1.0 + time_constant / time_step)


class OneEuroFilter:
    """벡터 값 One Euro 필터 (속도 크기는 벡터 노름으로 계산)."""

    def __init__(self, min_cutoff=1.0, beta=0.0, derivative_cutoff=1.0):
        self._min_cutoff = min_cutoff
        self._beta = beta
        self._derivative_cutoff = derivative_cutoff

        # 필터 상태 (마지막 출력, 마지막 속도, 마지막 시각)
        self._filtered_value = None
        self._filtered_velocity = None
        self._last_time = None

    @property
    def filtered_value(self):
        return None if self._filtered_value is None else self._filtered_value.copy()

    def reset(self, initial_value=None, timestamp=None):
        """필터 상태를 비우거나 initial_value 에서 다시 시작한다."""
        self._filtered_value = None if initial_value is None else np.asarray(initial_value, dtype=np.float64).copy()
        self._filtered_velocity = None if initial_value is None else np.zeros_like(self._filtered_value)
        self._last_time = timestamp

    def filter(self, value, timestamp):
        """입력 값과 시각 [s] → 필터 출력 (첫 입력은 그대로 시작, 시간이 안 흘렀으면 직전 출력)."""
        value = np.asarray(value, dtype=np.float64)

        # 첫 입력이면 그 값에서 시작
        if self._filtered_value is None:
            self.reset(value, timestamp)
            return value.copy()

        # 시작 시각 없이 초기화됐으면 이번 시각을 기준으로만 잡음
        if self._last_time is None:
            self._last_time = timestamp
            return self._filtered_value.copy()

        # 같은 시각(또는 역행) 입력은 무시
        time_step = timestamp - self._last_time
        if time_step <= 0.0:
            return self._filtered_value.copy()

        # 변화 속도 저역통과
        raw_velocity = (value - self._filtered_value) / time_step
        velocity_factor = compute_smoothing_factor(self._derivative_cutoff, time_step)
        self._filtered_velocity = self._filtered_velocity + velocity_factor * (raw_velocity - self._filtered_velocity)

        # 속도에 따라 차단 주파수를 올려 값 저역통과
        cutoff_frequency = self._min_cutoff + self._beta * float(np.linalg.norm(self._filtered_velocity))
        value_factor = compute_smoothing_factor(cutoff_frequency, time_step)
        self._filtered_value = self._filtered_value + value_factor * (value - self._filtered_value)
        self._last_time = timestamp
        return self._filtered_value.copy()


class QuaternionOneEuroFilter:
    """회전(쿼터니언 xyzw) One Euro 필터: 직전 출력과 같은 반구로 부호를 맞춘 뒤 성분별로 거르고 정규화한다."""

    def __init__(self, min_cutoff=1.0, beta=0.0, derivative_cutoff=1.0):
        self._component_filter = OneEuroFilter(min_cutoff, beta, derivative_cutoff)

    def reset(self, initial_quaternion=None, timestamp=None):
        """필터 상태를 비우거나 initial_quaternion 에서 다시 시작한다."""
        if initial_quaternion is not None:
            initial_quaternion = np.asarray(initial_quaternion, dtype=np.float64)
            initial_quaternion = initial_quaternion / np.linalg.norm(initial_quaternion)
        self._component_filter.reset(initial_quaternion, timestamp)

    def filter(self, quaternion, timestamp):
        """입력 쿼터니언(xyzw)과 시각 [s] → 필터된 단위 쿼터니언."""
        quaternion = np.asarray(quaternion, dtype=np.float64)
        quaternion = quaternion / np.linalg.norm(quaternion)

        # 짧은 경로로 거르도록 직전 출력과 부호 맞춤
        previous_quaternion = self._component_filter.filtered_value
        if previous_quaternion is not None and np.dot(previous_quaternion, quaternion) < 0.0:
            quaternion = -quaternion

        filtered_quaternion = self._component_filter.filter(quaternion, timestamp)
        return filtered_quaternion / np.linalg.norm(filtered_quaternion)
