"""어깨 기준 팔꿈치·손목 위치와 속도를 추정하는 두 모델 IMM-EKF."""
import time

import numpy as np


class _ArmModel:
    def __init__(self, variance, length_noise, dof, accel_std, velocity_tau=None):
        self._variance = variance
        self._length_noise = length_noise
        self._dof = dof
        self._identity = np.eye(12)
        self._accel_var = accel_std ** 2
        self._tau = velocity_tau
        self.reset()

    def reset(self):
        self._state = np.zeros(12)
        self._cov = np.diag(np.r_[self._variance, np.ones(6)])

    def step(self, state, cov, dt, observation, lengths):
        # 감쇠 속도를 적분한 위치 변화량과 프레임 내 일정 가속도의 영향.
        decay, travel, displacement = 1.0, dt, 0.5 * dt ** 2
        if self._tau is not None:
            decay = np.exp(-dt / self._tau)
            travel = -self._tau * np.expm1(-dt / self._tau)
            displacement = self._tau * (dt - travel)
        transition = self._identity.copy()
        transition[6:, 6:] *= decay
        transition[:6, 6:] = np.eye(6) * travel
        drive = np.vstack((np.eye(6) * displacement, np.eye(6) * travel))
        self._state = transition @ state
        self._cov = transition @ cov @ transition.T + self._accel_var * (drive @ drive.T)
        likelihood = self._observe_positions(observation)
        if lengths is not None:
            self._observe_lengths(lengths)
        return likelihood

    def _correct(self, innovation, jacobian, noise):
        # Joseph 형식으로 공분산의 대칭성과 양의 준정부호를 유지한다
        cross = self._cov @ jacobian.T
        gain = np.linalg.solve(jacobian @ cross + noise, cross.T).T
        self._state += gain @ innovation
        residual = self._identity - gain @ jacobian
        self._cov = residual @ self._cov @ residual.T + gain @ noise @ gain.T

    def _observe_positions(self, observation):
        innovation = observation - self._state[:6]
        log_likelihood = 0.0
        noise = np.diag(self._variance)
        # 한 점의 이상치가 다른 관측까지 억제하지 않도록 3차원씩 가중한다
        for block in (slice(0, 3), slice(3, 6)):
            error = innovation[block]
            covariance = self._cov[block, block] + noise[block, block]
            squared = error @ np.linalg.solve(covariance, error)
            # 점별 Student-t 로그 우도. 두 모델에 공통인 정규화 상수는 생략한다.
            log_likelihood -= 0.5 * (np.linalg.slogdet(covariance)[1]
                                     + (self._dof + 3) * np.log1p(squared / self._dof))
            noise[block, block] *= (self._dof + squared) / (self._dof + 3)
        self._correct(innovation, self._identity[:6], noise)
        return log_likelihood

    def _observe_lengths(self, reference):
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
        self._correct(reference - lengths, jacobian, self._length_noise)


class ArmPositionFilter:
    """정지·등속 모델의 순서로 상태, 공분산, 모델 확률을 관리한다."""

    def __init__(self, static_accel_std=0.3, motion_accel_std=5.0, static_velocity_tau=0.05,
                 static_to_motion=1.0, motion_to_static=2.0, elbow_std_mm=8.0,
                 wrist_std_mm=12.0, length_std_mm=6.0, dof=12.0):
        values = (static_accel_std, motion_accel_std, static_velocity_tau, static_to_motion,
                  motion_to_static, elbow_std_mm, wrist_std_mm, length_std_mm, dof)
        if not all(np.isfinite(v) and v > 0 for v in values):
            raise ValueError('팔 위치 필터 설정은 유한한 양수여야 합니다')
        variance = np.repeat((np.array([elbow_std_mm, wrist_std_mm]) / 1000) ** 2, 3)
        length_noise = np.eye(2) * (length_std_mm / 1000) ** 2
        self._models = (
            _ArmModel(variance, length_noise, dof, static_accel_std, static_velocity_tau),
            _ArmModel(variance, length_noise, dof, motion_accel_std))
        self._rate = static_to_motion + motion_to_static
        self._stationary = np.array([motion_to_static, static_to_motion]) / self._rate
        self.reset()

    def reset(self):
        self._time = None
        self._length_samples = []
        self._lengths = None
        self._prob = self._stationary.copy()
        self._state = np.zeros(12)
        for model in self._models:
            model.reset()

    def _advance(self, dt, observation):
        # 연속시간 2상태 마르코프 과정의 정확한 전이 행렬 (행 = 이전, 열 = 다음).
        switch = -np.expm1(-self._rate * dt)
        transition = (1 - switch) * np.eye(2) + switch * self._stationary
        joint = self._prob[:, None] * transition
        prior = joint.sum(axis=0)
        weights = joint / prior
        states = np.stack([model._state for model in self._models])
        covs = np.stack([model._cov for model in self._models])
        log_prob = np.log(prior)
        for i, model in enumerate(self._models):
            w = weights[:, i]
            mean = w @ states
            delta = states - mean
            # 모델 평균 사이의 차이도 혼합 공분산에 포함한다.
            cov = w[0] * covs[0] + w[1] * covs[1] + delta.T @ (w[:, None] * delta)
            log_prob[i] += model.step(mean, cov, dt, observation, self._lengths)
        prob = np.exp(log_prob - log_prob.max())
        self._prob = prob / prob.sum()
        self._state = self._prob @ np.stack([model._state for model in self._models])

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
            for model in self._models:
                model._state[:6] = observation
        else:
            dt = now - self._time
            self._advance(dt, observation)
        self._time = now
        return self._state[:3].copy(), self._state[3:6] - self._state[:3]
