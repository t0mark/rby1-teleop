"""원본 엄지–네 손끝 절대 거리를 우선하는 손 관절 최적화."""
import numpy as np
from scipy.optimize import least_squares


def pinch_distances(points):
    """엄지·검지·중지·약지·새끼 순서의 손끝에서 네 거리(m)를 구한다."""
    return np.linalg.norm(points[1:] - points[0], axis=1)


class PinchOptimizer:
    """URDF 관절 한계와 mimic 연동을 적용해 거리·형태 오차를 최소화한다."""

    def __init__(self, retargeter, distance_weight=100.0, shape_weight=1.0):
        if not np.isfinite(distance_weight) or not np.isfinite(shape_weight) or distance_weight <= 0 or shape_weight < 0:
            raise ValueError('핀치 가중치는 양수, 형태 가중치는 0 이상이어야 합니다')
        self._sequence = retargeter
        self._optimizer = retargeter.optimizer
        self._robot = self._optimizer.robot
        self._links = [self._robot.get_link_index(name) for name in
                       ('base', 'thumb_tip', 'index_tip', 'middle_tip', 'ring_tip', 'pinky_tip')]
        self._distance_scale = np.sqrt(distance_weight / 4.0)
        self._shape_scale = np.sqrt(shape_weight / 15.0)
        self._pairs = [(i, j) for i in range(6) for j in range(i + 1, 6)]
        self._last_angles = np.mean(retargeter.joint_limits, axis=1)
        self._last_error = np.zeros(4)
        self._evaluations = 0

    def reset(self):
        """장갑 재접속 시 초기 관절각과 필터 이력을 초기화한다."""
        self._last_angles = np.mean(self._sequence.joint_limits, axis=1)
        self._sequence.reset()
        if self._sequence.filter is not None:
            self._sequence.filter.reset()
        self._last_error.fill(0)
        self._evaluations = 0

    @property
    def distance_error(self):
        return self._last_error.copy()

    @property
    def evaluations(self):
        return self._evaluations

    def joint_configuration(self, angles):
        """구동 관절각으로 mimic을 포함한 전체 관절각을 구성한다."""
        configuration = np.zeros(self._robot.dof)
        configuration[self._optimizer.idx_pin2target] = angles
        if self._optimizer.adaptor is not None:
            configuration = self._optimizer.adaptor.forward_qpos(configuration)
        return configuration

    def positions(self, angles):
        """구동 관절각에서 손목과 손끝 위치를 계산한다."""
        self._robot.compute_forward_kinematics(self.joint_configuration(angles))
        return np.array([self._robot.get_link_pose(link)[:3, 3].copy() for link in self._links])

    def residual(self, angles, distances, shape_points):
        """거리 항과 손목·손끝 간 벡터 형태 항을 반환한다 (시간 연속성 항 없음)."""
        points = self.positions(angles)
        distance_error = self._distance_scale * (pinch_distances(points[1:]) - distances)
        shape_error = np.array([(points[j] - points[i]) - (shape_points[j] - shape_points[i])
                                for i, j in self._pairs])
        return np.concatenate((distance_error, self._shape_scale * shape_error.ravel()))

    def solve(self, distances, shape_points):
        """절대 거리 목표와 보조 형태 목표로 풀고 기존 출력 필터를 적용한다."""
        distances = np.asarray(distances, dtype=float)
        shape_points = np.asarray(shape_points, dtype=float)
        if distances.shape != (4,) or shape_points.shape != (6, 3):
            raise ValueError('핀치 거리 4개와 손목·손끝 6점이 필요합니다')
        if not np.all(np.isfinite(distances)) or np.any(distances < 0) or not np.all(np.isfinite(shape_points)):
            raise ValueError('손 목표에 유효하지 않은 값이 있습니다')
        bounds = self._sequence.joint_limits
        # 이전 해는 초기값으로만 사용하고 목적함수에는 넣지 않는다
        result = least_squares(self.residual, np.clip(self._last_angles, bounds[:, 0], bounds[:, 1]),
                               bounds=(bounds[:, 0], bounds[:, 1]), args=(distances, shape_points),
                               max_nfev=80, ftol=1e-6, xtol=1e-6, gtol=1e-8)
        if not result.success or not np.all(np.isfinite(result.x)):
            raise RuntimeError(f'핀치 최적화 실패: {result.message}')
        self._last_angles = result.x.copy()
        self._evaluations = result.nfev
        configuration = self.joint_configuration(result.x)
        if self._sequence.filter is not None:
            configuration = self._sequence.filter.next(configuration)
        # 실제 출력 필터 이후의 거리 오차를 기록한다
        self._robot.compute_forward_kinematics(configuration)
        tips = np.array([self._robot.get_link_pose(link)[:3, 3].copy() for link in self._links[1:]])
        self._last_error = pinch_distances(tips) - distances
        return configuration
