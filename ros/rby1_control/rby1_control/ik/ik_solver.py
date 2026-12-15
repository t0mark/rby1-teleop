"""상체 IK 솔버: Pink(Pinocchio 기반 미분 IK)로 토르소·양팔 20관절의 관절 속도를 QP로 풀어 한 스텝 적분한다.

QP 구성
- 비용: Cartesian 팔의 손 TCP 작업(위치·자세) + 관절 목표 작업(관절별 가중치)
    관절 목표 작업은 관절마다 목표·가중치가 다르다:
    · Cartesian 팔 관절: ready 자세 쪽으로 약하게 (IK_POSTURE_COST, 팔당 남는 1자유도 안정용)
    · 관절 목표가 있는 관절(토르소·관절 모드 팔): 그 목표로 강하게 (IK_JOINT_TARGET_COST)
    · 그 밖의 관절(목표가 끊긴 팔·토르소): 이전 해로 강하게 (유지)
- 제약: 관절 위치(URDF)·속도 한계, 자기 충돌 barrier(최근접 IK_COLLISION_ACTIVE_PAIRS개 쌍, 최소 거리 IK_COLLISION_MIN_DISTANCE_M)
    IK_LOCK_TORSO면 토르소 관절 변위를 0으로 묶는 제약을 더한다
그래서 관절 목표로 움직이는 관절도 충돌 쪽으로는 움직이지 않는다.
"""

import logging
import time

import numpy as np
import pinocchio as pin
from pink import Configuration, solve_ik
from pink.barriers import SelfCollisionBarrier
from pink.limits import ConfigurationLimit, Limit, VelocityLimit
from pink.tasks import FrameTask, PostureTask

from rby1_control.ik.collision_model import build_collision_model, closest_pair
from rby1_control.robot.robot_model import TORSO_JOINT_NAMES, load_fixed_urdf_xml
from rby1_control.utils import config

logger = logging.getLogger("ik_solver")


class JointLockLimit(Limit):
    """지정한 관절의 IK 변위를 0으로 묶는 QP 등식 제약(부등식 한 쌍)을 만든다."""

    def __init__(self, model: pin.Model, joint_names: list[str]):
        """model: IK 모델. joint_names: 고정할 관절 이름 목록."""
        # 고정 관절의 속도 인덱스 → 선택 행렬
        locked_v_indices = [model.joints[model.getJointId(name)].idx_v for name in joint_names]
        self._selection = np.eye(model.nv)[locked_v_indices]

    def compute_qp_inequalities(self, configuration, dt: float):
        """0 <= Δq_locked <= 0 를 G Δq <= h 형식으로 반환한다."""
        G = np.vstack([self._selection, -self._selection])
        h = np.zeros(G.shape[0])
        return G, h


class ArmIkSolver:
    """IK 전용 축소 모델 사본(한계 적용)·충돌 모델과 Pink 작업·한계·barrier, solve 호출 상태(이전 해)를 소유한다."""

    def __init__(self, robot_model):
        """robot_model: IK 대상 로봇 모델(RobotModel). 이전 해를 ready 자세로 두고 IK를 구성한다."""
        self._robot_model = robot_model
        self._q_prev = robot_model.q_ready.copy()

        # 관절명 ↔ 축소 모델 q 인덱스, 팔별 q 인덱스 (Cartesian 팔 구분용)
        self._q_index_by_name = robot_model.ik_q_indices()
        self._joint_name_by_idx = {idx: name for name, idx in self._q_index_by_name.items()}
        self._side_q_indices = {
            side: np.array([idx for name, idx in self._q_index_by_name.items() if name.startswith(f"{side}_arm_")])
            for side in ("left", "right")
        }
        self._torso_q_indices = np.array([self._q_index_by_name[name] for name in TORSO_JOINT_NAMES])

        # 경고 종류별 누적 횟수와 마지막 경고 시각 (경고 요약용)
        self._warn_counts = {}
        self._warn_times = {}

        # 마지막 sync에서 IK 관절 한계 밖이던 관절명 (상태 변화 로그용)
        self._sync_out_of_bounds = ()

        # IK 모델·충돌 모델·작업·한계 구성
        self._build_ik()

    @property
    def vel_limit(self) -> np.ndarray:
        """축소 모델 q 순서의 관절 속도 상한(rad/s) 사본."""
        return self._vel_limit.copy()

    def _build_ik(self):
        """IK 전용 모델 사본에 한계를 적용하고 충돌 모델과 Pink 작업·한계·barrier를 구성한다. 반환값 없음."""
        # IK 전용 모델 사본: 위치 한계 = URDF, 속도 한계 = 팔 URDF × IK_VEL_FRACTION (상한 IK_MAX_JOINT_VEL), 토르소 URDF × CONTROL_BODY_VEL_FRACTION
        self._ik_model = pin.Model(self._robot_model.model)
        self._lb, self._ub = self._robot_model.joint_bounds()
        urdf_vel_limit = self._robot_model.velocity_limits()
        self._vel_limit = np.minimum(urdf_vel_limit * config.IK_VEL_FRACTION, config.IK_MAX_JOINT_VEL)
        for name in TORSO_JOINT_NAMES:
            index = self._q_index_by_name[name]
            self._vel_limit[index] = urdf_vel_limit[index] * config.CONTROL_BODY_VEL_FRACTION
        self._ik_model.lowerPositionLimit = self._lb.copy()
        self._ik_model.upperPositionLimit = self._ub.copy()
        self._ik_model.velocityLimit = self._vel_limit.copy()

        # 충돌 모델과 충돌 데이터를 실은 Pink 구성
        self._collision_model = build_collision_model(
            self._ik_model, load_fixed_urdf_xml(self._robot_model.urdf_path), self._robot_model.q_ready,
        )
        self._configuration = Configuration(
            self._ik_model, self._ik_model.createData(), self._q_prev,
            collision_model=self._collision_model, collision_data=pin.GeometryData(self._collision_model),
        )

        # 손 TCP 추종 작업 (팔별)
        self._hand_tasks = {
            side: FrameTask(
                frame_name,
                position_cost=config.IK_POSITION_COST,
                orientation_cost=config.IK_ORIENTATION_COST,
                lm_damping=config.IK_LM_DAMPING,
            )
            for side, frame_name in self._robot_model.tcp_frame_names.items()
        }

        # 관절 목표 작업: 관절별 목표·가중치는 solve마다 채운다
        self._joint_task = PostureTask(cost=config.IK_POSTURE_COST)

        # 관절 위치·속도 한계 (QP 제약)와 자기 충돌 barrier (안전 변위 비용 항은 끈다: 충돌과 무관한 추종까지 늦춘다)
        self._limits = [
            ConfigurationLimit(self._ik_model, config_limit_gain=config.IK_CONFIG_LIMIT_GAIN),
            VelocityLimit(self._ik_model),
        ]

        # 토르소 고정: 토르소 관절 변위를 0으로 묶는다
        if config.IK_LOCK_TORSO:
            self._limits.append(JointLockLimit(self._ik_model, TORSO_JOINT_NAMES))
        self._barriers = [
            SelfCollisionBarrier(
                n_collision_pairs=min(config.IK_COLLISION_ACTIVE_PAIRS, len(self._collision_model.collisionPairs)),
                gain=config.IK_COLLISION_BARRIER_GAIN,
                safe_displacement_gain=0.0,
                d_min=config.IK_COLLISION_MIN_DISTANCE_M,
            )
        ]
        logger.info(
            f"IK(Pink) 구성 완료: nq={self._ik_model.nq}, QP {config.IK_QP_SOLVER}, "
            f"비용 위치 {config.IK_POSITION_COST}·자세 {config.IK_ORIENTATION_COST}·관절 목표 {config.IK_JOINT_TARGET_COST}"
            f"·자세 유지 {config.IK_POSTURE_COST}, 충돌 쌍 {len(self._collision_model.collisionPairs)}개, "
            f"토르소 {'고정' if config.IK_LOCK_TORSO else '사용'}"
        )

    def solve(self, targets: dict, dt: float | None = None, joint_targets: dict[str, float] | None = None) -> np.ndarray:
        """손 TCP 목표와 관절 목표로 토르소·양팔 관절각을 한 스텝 계산해 반환한다.

        targets: Cartesian 팔의 로봇 base 프레임 손 TCP 목표 {side: {wrist_pos(3), wrist_quat(4)} | None}.
        dt: 이전 solve 후 경과 시간(초, 기본 IK 주기).
        joint_targets: 관절 목표 {관절명: rad}. Cartesian 목표도 관절 목표도 없는 관절은 이전 해로 유지한다.
        실패 시 이전 해를 유지한다.
        """
        # 목표 검사: 비정상 Cartesian 목표는 해당 팔 유지, 유한하지 않은 관절 목표는 무시
        targets = {side: self._validated_target(side, (targets or {}).get(side)) for side in ("left", "right")}
        joint_targets = self._validated_joint_targets(joint_targets or {})

        # 스텝 시간: 경과 시간을 IK 주기 × IK_MAX_DT_FACTOR 이하로 자른다
        ik_period = 1.0 / config.IK_RATE_HZ
        step_dt = ik_period if dt is None else min(dt, config.IK_MAX_DT_FACTOR * ik_period)
        if step_dt <= 0.0:
            return self._q_prev.copy()

        # 관절 목표 작업: 기본은 이전 해 유지(강한 가중치), 관절 목표는 그 값, Cartesian 팔 관절은 ready 쪽 약한 가중치
        joint_goal = self._q_prev.copy()
        joint_cost = np.full(self._ik_model.nv, config.IK_JOINT_TARGET_COST)
        for name, value in joint_targets.items():
            joint_goal[self._q_index_by_name[name]] = value
        for side, target in targets.items():
            if target is None:
                continue
            indices = self._side_q_indices[side]
            joint_goal[indices] = self._robot_model.q_ready[indices]
            joint_cost[indices] = config.IK_POSTURE_COST
        self._joint_task.cost = joint_cost
        self._joint_task.set_target(joint_goal)

        # 작업 구성: 관절 목표 작업 + Cartesian 팔의 손 TCP 작업
        tasks = [self._joint_task]
        for side, target in targets.items():
            if target is None:
                continue
            target_rotation = pin.Quaternion(
                target["wrist_quat"][3], target["wrist_quat"][0], target["wrist_quat"][1], target["wrist_quat"][2]
            ).normalized().toRotationMatrix()
            self._hand_tasks[side].set_target(pin.SE3(target_rotation, target["wrist_pos"]))
            tasks.append(self._hand_tasks[side])

        # 이전 해에서 관절 속도 QP 풀기 (실패 시 이전 해 유지)
        self._configuration.update(self._q_prev)
        try:
            velocity = solve_ik(
                self._configuration, tasks, step_dt,
                solver=config.IK_QP_SOLVER, damping=config.IK_DAMPING,
                limits=self._limits, barriers=self._barriers, safety_break=False,
            )
        except Exception as error:
            self._warn_throttled("solve_error", f"IK QP 실패, 이전 해 유지: {type(error).__name__}: {error}")
            return self._q_prev.copy()

        # 한 스텝 적분
        q_next = pin.integrate(self._ik_model, self._q_prev, velocity * step_dt)

        # 토르소 고정: QP 허용 오차만큼의 토르소 변위를 버린다
        if config.IK_LOCK_TORSO:
            q_next[self._torso_q_indices] = self._q_prev[self._torso_q_indices]

        # 비정상(NaN/inf) 결과는 버리고 이전 해 유지
        if not np.all(np.isfinite(q_next)):
            self._warn_throttled("solve_nonfinite", "IK 결과 비정상(NaN/inf), 이전 해 유지")
            return self._q_prev.copy()

        self._q_prev = q_next
        return q_next.copy()

    def closest_collision(self) -> tuple[str | None, float]:
        """마지막 solve 시작 자세에서 가장 가까운 충돌 검사 쌍 이름과 거리(m)를 반환한다."""
        return closest_pair(self._collision_model, self._configuration.collision_data)

    def _validated_target(self, side: str, target: dict | None) -> dict | None:
        """한 팔 목표의 형식·값을 검사해 정규화한 목표를 반환한다 (미체결·비정상이면 None)."""
        if target is None:
            return None

        # 손 TCP 목표: 위치(3)·쿼터니언(4) 배열 변환
        try:
            wrist_pos = np.asarray(target["wrist_pos"], dtype=float).reshape(3)
            wrist_quat = np.asarray(target["wrist_quat"], dtype=float).reshape(4)
        except (KeyError, TypeError, ValueError, IndexError):
            self._warn_throttled(f"target_format_{side}", f"IK 목표 형식 오류({side}), 해당 팔 유지")
            return None

        # 손 TCP 목표: 유한값·쿼터니언 노름 검사
        wrist_finite = np.all(np.isfinite(wrist_pos)) and np.all(np.isfinite(wrist_quat))
        if not wrist_finite or np.linalg.norm(wrist_quat) < 1e-6:
            self._warn_throttled(f"target_value_{side}", f"IK 목표 비정상(NaN/inf/영 쿼터니언, {side}), 해당 팔 유지")
            return None

        return {"wrist_pos": wrist_pos, "wrist_quat": wrist_quat}

    def _validated_joint_targets(self, joint_targets: dict[str, float]) -> dict[str, float]:
        """관절 목표 중 IK 관절이고 유한한 값만 골라 반환한다 (나머지는 경고 후 무시)."""
        valid = {}
        for name, value in joint_targets.items():
            if name not in self._q_index_by_name or not np.isfinite(value):
                self._warn_throttled("joint_target_value", f"IK 관절 목표 무시: {name}={value}")
                continue
            valid[name] = float(value)
        return valid

    def _warn_throttled(self, kind: str, message: str):
        """경고를 종류별로 세고 IK_WARN_INTERVAL_S마다 누적 횟수와 함께 로그로 남긴다. 반환값 없음."""
        self._warn_counts[kind] = self._warn_counts.get(kind, 0) + 1

        # 마지막 경고 후 요약 주기가 지났을 때만 출력하고 횟수를 초기화
        now = time.monotonic()
        if now - self._warn_times.get(kind, -np.inf) < config.IK_WARN_INTERVAL_S:
            return
        logger.warning(f"{message} (최근 {self._warn_counts[kind]}회)")
        self._warn_counts[kind] = 0
        self._warn_times[kind] = now

    def reset(self):
        """이전 해 상태를 ready pose로 되돌린다. 반환값 없음."""
        self._q_prev = self._robot_model.q_ready.copy()

    def sync(self, q: np.ndarray):
        """이전 해 상태를 외부 관절각으로 맞춘다 (ready 복귀 등 외부 궤적 후 호출). 반환값 없음."""
        self._q_prev = np.asarray(q, dtype=float).copy()

        # IK 관절 한계 밖 관절 검사: 목록이 바뀔 때만 로그
        out_of_bounds_idx = np.flatnonzero((self._q_prev < self._lb) | (self._q_prev > self._ub))
        out_of_bounds = tuple(self._joint_name_by_idx[int(idx)] for idx in out_of_bounds_idx)
        if out_of_bounds == self._sync_out_of_bounds:
            return
        self._sync_out_of_bounds = out_of_bounds

        # 한계 밖 관절이 있으면 관절별 값·한계를 경고, 없으면 복귀 로그
        if out_of_bounds:
            joints_text = ", ".join(
                f"{self._joint_name_by_idx[int(idx)]}={self._q_prev[idx]:.3f} "
                f"[{self._lb[idx]:.3f}, {self._ub[idx]:.3f}]"
                for idx in out_of_bounds_idx
            )
            logger.warning(f"동기화 관절각이 IK 한계 밖 — 체결 시 한계 안으로 이동: {joints_text}")
        else:
            logger.info("동기화 관절각이 IK 한계 안으로 복귀")
