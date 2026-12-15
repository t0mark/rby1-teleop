"""어깨 기준 팔꿈치·손목의 강건 EKF. 상태 순서는 [팔꿈치, 손목, 두 점의 속도]."""
import time

import numpy as np


class ArmPositionFilter:
    """속도 감쇠를 포함한 등속 예측, 점별 Student-t 가중치, 팔 길이 가상 관측을 적용한다."""

    def __init__(self, accel_std=5.0, elbow_std_mm=8.0, wrist_std_mm=12.0,
                 length_std_mm=6.0, dof=12.0):
        values = (accel_std, elbow_std_mm, wrist_std_mm, length_std_mm, dof)
        if not all(np.isfinite(v) and v > 0 for v in values):
            raise ValueError('팔 위치 필터의 표준편차와 자유도는 유한한 양수여야 합니다')
        self._accel_var = accel_std ** 2
        self._variance = np.repeat((np.array([elbow_std_mm, wrist_std_mm]) / 1000) ** 2, 3)
        self._length_noise = np.eye(2) * (length_std_mm / 1000) ** 2
        self._dof = dof
        self._identity = np.eye(12)
        self.reset()

    def reset(self):
        self._time = None
        self._trend = np.zeros(6)
        self._length_samples = []
        self._lengths = None
        self._state = np.zeros(12)
        self._cov = np.diag(np.r_[self._variance, np.ones(6)])

    def _correct(self, innovation, jacobian, noise):
        # Joseph 형식으로 공분산의 대칭성과 양의 준정부호를 유지한다
        cross = self._cov @ jacobian.T
        gain = np.linalg.solve(jacobian @ cross + noise, cross.T).T
        self._state += gain @ innovation
        residual = self._identity - gain @ jacobian
        self._cov = residual @ self._cov @ residual.T + gain @ noise @ gain.T

    def _observe_positions(self, observation):
        innovation = observation - self._state[:6]
        noise = np.diag(self._variance)
        # 한 점의 이상치가 다른 관측까지 억제하지 않도록 3차원씩 가중한다
        for block in (slice(0, 3), slice(3, 6)):
            error = innovation[block]
            covariance = self._cov[block, block] + noise[block, block]
            squared = error @ np.linalg.solve(covariance, error)
            noise[block, block] *= (self._dof + squared) / (self._dof + 3)
        self._correct(innovation, self._identity[:6], noise)

    def _observe_lengths(self):
        # 길이 함수의 미분: 상완은 팔꿈치, 전완은 손목과 팔꿈치의 차에 의존
        upper = self._state[:3]
        forearm = self._state[3:6] - upper
        lengths = np.array([np.linalg.norm(upper), np.linalg.norm(forearm)])
        if np.min(lengths) < 1e-8:
            return
        jacobian = np.zeros((2, 12))
        jacobian[0, :3] = upper / lengths[0]
        jacobian[1, 3:6] = forearm / lengths[1]
        jacobian[1, :3] = -jacobian[1, 3:6]
        self._correct(self._lengths - lengths, jacobian, self._length_noise)

    def update(self, upper, forearm, now=None):
        """몸통 기준 상완·전완 벡터(m)와 영상 시각(s)을 받아 같은 형식으로 반환한다."""
        now = time.monotonic() if now is None else now
        observation = np.concatenate((upper, upper + forearm))
        if not np.isfinite(observation).all() or not np.isfinite(now):
            raise ValueError('팔 위치 또는 영상 시각이 유효하지 않습니다')
        if self._time is not None and now <= self._time:
            return self._state[:3].copy(), self._state[3:6] - self._state[:3]

        # 첫 15개 유효 표본의 중앙값으로 사람별 길이를 고정한다
        if self._lengths is None:
            lengths = [np.linalg.norm(upper), np.linalg.norm(forearm)]
            if min(lengths) > 1e-8:
                self._length_samples.append(lengths)
            if len(self._length_samples) == 15:
                self._lengths = np.median(self._length_samples, axis=0)

        if self._time is None:
            self._state[:6] = observation
        else:
            dt = now - self._time
            # 시간 평균한 표준화 잔차로 속도 감쇠와 가속도 분산을 연속 조절한다. 단발 이상치의 기여는 제한한다.
            residual = (observation - self._state[:6]) / np.sqrt(self._variance)
            self._trend += -np.expm1(-dt / 0.10) * (np.clip(residual, -6, 6) - self._trend)
            score = self._trend @ self._trend + np.sum(self._state[6:] ** 2) / 0.1 ** 2
            motion = score ** 2 / (score ** 2 + 9)
            transition = self._identity.copy()
            transition[6:, 6:] *= np.exp(-dt * (1 - motion) / 0.04)
            transition[:6, 6:] = np.eye(6) * dt
            # 프레임 내 일정한 무작위 가속도에 대한 Q = G σ² Gᵀ
            drive = np.vstack((np.eye(6) * (0.5 * dt ** 2), np.eye(6) * dt))
            self._state = transition @ self._state
            self._cov = transition @ self._cov @ transition.T + self._accel_var * (0.001 + 0.999 * motion ** 2) * (drive @ drive.T)
            self._observe_positions(observation)
            if self._lengths is not None:
                self._observe_lengths()
        self._time = now
        return self._state[:3].copy(), self._state[3:6] - self._state[:3]
