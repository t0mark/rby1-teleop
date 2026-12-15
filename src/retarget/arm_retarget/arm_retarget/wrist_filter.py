"""몸통 기준 손 회전의 일시적인 튐과 정지 떨림을 줄인다."""
import time

import numpy as np
from scipy.spatial.transform import Rotation


class WristRotationFilter:
    """큰 변화는 연속 일관성을 확인하고 회전 공간에서 평활화한다."""

    def __init__(self, tau=0.12, jump_deg=25.0, confirm_s=0.12,
                 consistency_deg=10.0, hold_deg=2.0, release_deg=4.0):
        values = (tau, jump_deg, confirm_s, consistency_deg, hold_deg, release_deg)
        if not all(np.isfinite(value) and value > 0 for value in values) or hold_deg >= release_deg:
            raise ValueError('손목 필터 설정은 양수이며 hold_deg < release_deg 여야 합니다')
        self._tau = tau
        self._jump = np.deg2rad(jump_deg)
        self._confirm_s = confirm_s
        self._consistency = np.deg2rad(consistency_deg)
        self._hold = np.deg2rad(hold_deg)
        self._release = np.deg2rad(release_deg)
        self.reset()

    def reset(self):
        """추종 기준 변경 시 이전 회전과 후보를 비운다."""
        self._accepted = self._output = self._candidate = None
        self._time = self._candidate_time = 0.0
        self._holding = True
        self._rejected = 0

    @property
    def rejected_count(self):
        return self._rejected

    def update(self, matrix, now=None):
        """회전 행렬을 받아 안정화한 행렬을 반환한다."""
        now = time.monotonic() if now is None else now
        incoming = Rotation.from_matrix(matrix)
        if self._output is None:
            self._accepted = self._output = incoming
            self._time = now
            return incoming.as_matrix()

        # 처리 공백 이후 한 번에 큰 보간이 일어나지 않도록 시간 간격을 제한한다
        dt = np.clip(now - self._time, 0.0, 0.1)
        self._time = now
        if (self._accepted.inv() * incoming).magnitude() > self._jump:
            # 후보 기준으로 일정 시간 비슷한 회전이 유지될 때만 큰 변화를 수용한다
            if self._candidate is None or (self._candidate.inv() * incoming).magnitude() > self._consistency:
                self._candidate = incoming
                self._candidate_time = now
            if now - self._candidate_time < self._confirm_s:
                self._rejected += 1
                return self._output.as_matrix()
        self._candidate = None
        self._accepted = incoming

        # 유지 자세에서 누적된 변화로 정지 해제를 판단한다
        delta = (self._output.inv() * incoming).as_rotvec()
        angle = np.linalg.norm(delta)
        if self._holding and angle <= self._release:
            return self._output.as_matrix()
        self._holding = angle <= self._hold
        if not self._holding:
            alpha = -np.expm1(-dt / self._tau)
            self._output = self._output * Rotation.from_rotvec(alpha * delta)
        return self._output.as_matrix()
