"""로봇 제어기: 제어 인터페이스 목표(팔 link_arm_6 포즈·관절각·손가락)를 받아 IK·안전 검사 후 실로봇 명령으로 보낸다.

리타게팅(사람 → 로봇 단위 변환)은 입력 쪽(vr·glove·외부)이 하고, 이 제어기는 로봇 단위 목표만 받는다.

데이터 흐름 (고정 주기 CONTROL_RATE_HZ, 마감 시각 누적):
    팔 목표(link_arm_6 포즈, cartesian 모드 팔) → 시간 기준 필터(위치 lerp·회전 slerp, ARM_TARGET_FILTER_TAU_S)
        → 손 TCP 목표(flange → TCP 고정 변환)
    관절 목표(joint 모드 팔) → 시간 기준 필터(JOINT_TARGET_FILTER_TAU_S)
        → ArmIkSolver.solve(토르소·양팔 관절각, 자기 충돌 회피·관절 한계 포함)
        + 머리 관절 목표(시간 기준 필터, HEAD_TARGET_FILTER_TAU_S) → 안전 검사 → 전송 스레드에 최신 명령 넘김
    전송 스레드: 최신 명령 하나만 RobotBackend.send_targets() (블로킹 gRPC), 실패하면 다음 주기에 해제
    필터는 추종 시작·sync_epoch 변경·목표 두절 후 재개 시 현재 IK 자세에서 다시 출발한다.
    손가락 목표(/robot/hand_target) → 손 목표(_hand_targets) → HandBackend.set_fingers() (제어 중에만)
    매 주기 현재 link_arm_6 포즈(IK 상태)·제어 상태를, ROBOT_STATE_RATE_HZ로 관절 측정값·FT 센서를,
    CONTROL_DIAGNOSTICS_RATE_HZ로 제어 진단을, ROBOT_STATUS_RATE_HZ로 하드웨어 상태를 발행한다.

팔 제어 모드 (OperatorLink가 입력 쪽 서비스 요청으로 전환): cartesian은 팔 목표만, joint는 그 팔 관절 목표만 쓰고
반대쪽 목표는 무시(횟수 집계)한다. 모드가 바뀌면 sync_epoch를 올려 필터를 현재 IK 자세에서 다시 시작한다.
토르소는 ready 자세에 고정하고, 목표가 없는 관절은 현재 IK 자세를 유지한다.

제어 상태
- 대기(armed=False): 로봇을 움직이지 않고 IK 상태(_last_q·솔버 warm start)를 매 주기 실로봇 측정값에 시드한다.
- 제어(armed=True): "start"로 진입. 전원·서보·Control Manager 준비 → 스트림 열기 → ready pose로 속도 제한 보간
  → 목표 추종. 토르소는 고정, 팔은 IK, 머리는 머리 관절 목표(없으면 마지막 목표, ready 복귀 중이면 ready).
  제어 중 "start"·"ready"는 ready 복귀 후 추종 재개, "home"은 ready 복귀 후 해제(복귀 중엔 입력 두절 해제 없음).

mode: idle(대기) / returning(ready 복귀) / following(목표 추종).
sync_epoch: IK 상태가 목표와 무관하게 바뀔 때(제어 시작·ready 복귀 시작/완료) 증가한다.
명령: OperatorLink가 래치한 명령(start/ready/home/stop)을 이 루프가 한 주기에 하나씩 소비한다.

해제 조건 (스트림을 닫고 대기로, 서보는 켜진 채 그 자리에 멈춘다):
    "stop" / "home" 복귀 완료 / 팔·관절 목표 두절(CONTROL_INPUT_TIMEOUT_S) / 전송 실패 /
    로봇 상태 수신 두절 / 제어 주기 처리 예외
명령-측정 추적 오차가 CONTROL_MAX_TRACKING_ERR를 넘으면 명령·IK 상태를 측정 자세로 재동기화하고 같은 목표로 추종을 이어 간다.
팔 목표의 손목 중심(link_arm_6 원점)은 현재 IK 자세의 어깨 중심 기준 도달 범위(ARM_REACH_MARGIN_M 여유) 안으로 자른다.
목표가 stale인 팔은 마지막 자세를 유지하고, 명령 직전 관절별 변화량을 속도 상한·위치 한계로 클램프한다.
"""

import asyncio
import contextlib
import logging
import threading
import time

import numpy as np

from rby1_control.robot.base_motion import BaseMotion
from rby1_control.robot.robot_interface import HandBackend, RobotBackend
from rby1_control.utils import config
from rby1_control.utils.inputs import FINGER_COUNT
from rby1_control.utils.transforms import pose_to_se3, se3_to_pose

logger = logging.getLogger("robot_controller")

# 명령 관절 그룹
_TORSO = [f"torso_{i}" for i in range(6)]
_HEAD = ["head_0", "head_1"]
_TORSO_HEAD = _TORSO + _HEAD
_ARMS = [f"right_arm_{i}" for i in range(7)] + [f"left_arm_{i}" for i in range(7)]
_SIDE_ARMS = {side: [f"{side}_arm_{i}" for i in range(7)] for side in ("left", "right")}
# ready pose 도달 판정 허용 오차 (rad)
_READY_TOL_RAD = 0.01
# 관절 한계 도달 판정 여유 (rad)
_LIMIT_MARGIN_RAD = 0.02


def _slerp_quat(q0: np.ndarray, q1: np.ndarray, fraction: float) -> np.ndarray:
    """쿼터니언(x,y,z,w) q0에서 q1 쪽으로 fraction(0-1)만큼 구면 보간한 단위 쿼터니언을 반환한다."""
    q0 = q0 / np.linalg.norm(q0)
    q1 = q1 / np.linalg.norm(q1)

    # 짧은 경로로 보간 (부호가 반대면 뒤집는다)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1, dot = -q1, -dot

    # 거의 같은 방향이면 선형 보간 후 정규화
    if dot > 0.9995:
        result = q0 + fraction * (q1 - q0)
        return result / np.linalg.norm(result)
    theta = np.arccos(dot)
    return (np.sin((1.0 - fraction) * theta) * q0 + np.sin(fraction * theta) * q1) / np.sin(theta)


def _filter_alpha(dt: float, tau: float) -> float:
    """시간 상수 tau(초)의 1차 필터가 dt(초) 동안 목표 쪽으로 이동하는 비율을 반환한다 (tau ≤ 0이면 1 = 필터 없음)."""
    return 1.0 if tau <= 0.0 else float(1.0 - np.exp(-dt / tau))


def _log_task_exception(task: asyncio.Task):
    """루프 태스크가 예외로 끝나면 로그에 남긴다. 반환값 없음."""
    if task.cancelled() or task.exception() is None:
        return
    logger.error(f"로봇 제어 루프 종료: {task.exception()!r}", exc_info=task.exception())


class RobotController:
    """제어 상태(대기/제어), IK 상태(_last_q), 마지막 명령을 소유한다."""

    def __init__(self, rtc_hub, robot_model, solver, robot: RobotBackend,
                 hand: HandBackend | None = None, rate_hz: float = config.CONTROL_RATE_HZ):
        """rtc_hub: 조작자 링크(OperatorLink, 목표 조회·명령 소비·상태 발행), solver: robot_main이 넘기는 IK 계산기."""
        self._hub = rtc_hub
        self._rm = robot_model
        self._solver = solver
        self._robot = robot
        self._hand = hand
        self._period = 1.0 / rate_hz
        self._task: asyncio.Task | None = None

        # 제어 상태와 진행 중인 제어 준비(executor) 결과
        self._armed = False
        self._arm_requested = False
        self._arm_future: asyncio.Future | None = None
        # 주기 처리 예외의 마지막 로그 시각
        self._error_log_t = 0.0
        # 관절 측정값·제어 진단·하드웨어 상태 발행 주기와 마지막 발행 시각
        self._joint_state_period = 1.0 / config.ROBOT_STATE_RATE_HZ
        self._joint_state_t = 0.0
        self._diagnostics_period = 1.0 / config.CONTROL_DIAGNOSTICS_RATE_HZ
        self._diagnostics_t = 0.0
        self._robot_status_period = 1.0 / config.ROBOT_STATUS_RATE_HZ
        self._robot_status_t = 0.0
        # 마지막 제어 해제 사유 (해제된 적 없으면 None)
        self._disarm_reason: str | None = None

        # IK 상태: 축소 모델 관절각 (대기 중엔 측정값 시드, 제어 중엔 solve/ready 보간 결과)
        self._last_q = robot_model.q_ready.copy()
        # ready 보간에 쓰는 토르소·팔 관절 속도 상한 (IK 솔버와 같은 값, 축소 모델 q 순서)
        self._ik_vel_limit = solver.vel_limit
        # ready 복귀 모드: start/ready/home 명령마다(제어 시작 직후 포함) True
        self._base = BaseMotion()
        self._base_ready = False
        self._returning = False
        # 홈 복귀 후 해제 요청: ready 복귀가 끝나면 제어를 해제한다
        self._home_requested = False
        # 손가락 목표 굽힘(0=펼침, 1=굽힘): 손 명령·시각화 폴백
        self._hand_targets = {side: [0.0] * FINGER_COUNT for side in ("left", "right")}
        # 마지막으로 보낸 명령 (안전 클램프 기준, 제어 시작 시 측정값으로 초기화)
        self._last_cmd: dict[str, float] | None = None
        self._ready = robot_model.ready_positions()

        # 머리 목표 (기본 ready)와 팔별 제어 모드 (기본 cartesian, OperatorLink에서 매 주기 갱신)
        self._head_target = {joint: self._ready[joint] for joint in _HEAD}
        self._arm_modes = {side: "cartesian" for side in ("left", "right")}
        # 손별 flange(link_arm_6) → 손 TCP 고정 변환과 IK 상태 동기화 번호
        self._flange_to_tcp = robot_model.flange_to_tcp()
        self._sync_epoch = 0
        # 손별 손목 중심 도달 거리 범위 (팔 목표 범위 제한용, 어깨 중심은 현재 IK 자세에서 구한다)
        self._wrist_reach = robot_model.wrist_reach()

        # 관절별 명령 속도 상한 (팔: IK와 동일, 토르소·머리: URDF 대비 각 비율)
        urdf_vel_limits = robot_model.velocity_limits_named()
        self._vel = {
            **{joint: min(urdf_vel_limits[joint] * config.IK_VEL_FRACTION, config.IK_MAX_JOINT_VEL) for joint in _ARMS},
            **{joint: urdf_vel_limits[joint] * config.CONTROL_BODY_VEL_FRACTION for joint in _TORSO},
            **{joint: urdf_vel_limits[joint] * config.CONTROL_HEAD_VEL_FRACTION for joint in _HEAD},
        }
        robot.set_velocity_limits(self._vel)
        # 관절별 위치 한계 (전송 직전 명령을 이 범위로 자른다)
        self._pos_limits = robot_model.position_limits_named()

        # 시간 기준 필터 상태: 손별 필터된 팔 목표 (pos, quat), 관절별 필터된 관절 목표, 필터된 머리 목표,
        # 필터가 맞춰진 sync_epoch
        self._filtered_arm: dict[str, tuple | None] = {side: None for side in ("left", "right")}
        self._filtered_joints: dict[str, float] = {}
        self._filtered_head: dict[str, float] | None = None
        self._filter_epoch = -1
        # 마지막 주기의 목표 수신 상태 (진단용): 손별 팔 목표, 관절 목표를 받은 관절
        self._arm_target_fresh = {side: False for side in ("left", "right")}
        self._joint_target_fresh: list[str] = []

        # 전송 스레드: 최신 명령 슬롯·알림, 전송 실패 표시, 스트림 닫기와 전송이 겹치지 않게 하는 락
        self._send_thread: threading.Thread | None = None
        self._send_event = threading.Event()
        self._send_stop = threading.Event()
        self._send_lock = threading.Lock()
        self._pending_cmd: dict[str, float] | None = None
        self._send_failed = False

        # 통계 카운터: 제어 루프(주기 수·넘침·처리 시간·IK), 전송 스레드(전송 수·건너뜀·전송 시간)
        self._clamped = 0
        self._reach_clamped = 0
        self._resyncs = 0
        self._ignored_targets = {"arm_target": 0, "joint_target": 0}
        self._cycles = 0
        self._overruns = 0
        self._cycle_ms_acc = 0.0
        self._cycle_ms_max = 0.0
        self._solve_ms_acc = 0.0
        self._solve_count = 0
        self._sent = 0
        self._skipped = 0
        self._send_ms_acc = 0.0
        self._send_ms_max = 0.0
        self._stats_t = 0.0

    @property
    def armed(self) -> bool:
        """제어 중이면 True."""
        return self._armed

    def start(self):
        """전송 스레드와 제어 루프를 시작한다. 반환값 없음."""
        self._stats_t = time.monotonic()
        self._send_stop.clear()
        self._send_thread = threading.Thread(target=self._send_loop, name="robot-command-send", daemon=True)
        self._send_thread.start()
        self._task = asyncio.create_task(self._loop())
        self._task.add_done_callback(_log_task_exception)
        logger.info(
            f"로봇 제어기 시작: {1.0 / self._period:.0f} Hz "
            f"(start=제어 시작·ready 복귀(제어 중에도), ready=ready 복귀, home=ready 복귀 후 해제, stop=해제, "
            f"팔 목표 link_arm_6 포즈·관절 목표, 필터 τ 팔 {config.ARM_TARGET_FILTER_TAU_S * 1000:.0f} ms·관절 "
            f"{config.JOINT_TARGET_FILTER_TAU_S * 1000:.0f} ms·머리 {config.HEAD_TARGET_FILTER_TAU_S * 1000:.0f} ms, "
            f"손 백엔드 {'있음' if self._hand is not None else '없음'})"
        )
        logger.info(
            "손목 도달 범위 (현재 어깨 중심 기준): " + ", ".join(
                f"{side} {min_reach:.3f}~{max_reach:.3f} m" for side, (_, min_reach, max_reach) in self._wrist_reach.items()
            ) + f", 여유 {config.ARM_REACH_MARGIN_M * 100:.0f} cm"
        )

    async def stop(self):
        """제어를 해제하고 루프를 멈춘다. 반환값 없음."""
        # 루프 태스크 취소 후 종료까지 대기
        if self._task is not None:
            self._task.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await self._task
            self._task = None

        # 진행 중인 제어 준비가 있으면 끝날 때까지 기다린다
        if self._arm_future is not None:
            with contextlib.suppress(Exception):
                await self._arm_future
            self._arm_future = None

        # 제어 해제 후 전송 스레드 정지
        await self._disarm_in_executor("노드 종료")
        self._send_stop.set()
        self._send_event.set()
        if self._send_thread is not None:
            await asyncio.get_running_loop().run_in_executor(None, self._send_thread.join, 2.0)
            self._send_thread = None
        logger.info("로봇 제어기 정지")

    # ── 루프 ────────────────────────────────────────────────────────────────

    async def _loop(self):
        """마감 시각을 누적하는 고정 주기로 한 주기 처리를 반복한다 (예외는 제어 해제 후 계속)."""
        loop = asyncio.get_running_loop()
        last_t = time.monotonic()
        next_t = last_t
        while True:
            # 주기 경과 시간 (최대 0.2초)
            cycle_start = time.monotonic()
            dt = min(cycle_start - last_t, 0.2)
            last_t = cycle_start

            # 한 주기 처리: 예외가 나면 로그를 남기고 제어를 해제한다
            try:
                await self._run_cycle(loop, dt)
            except Exception as e:
                await self._handle_cycle_error(e)

            # 처리 시간 집계와 다음 마감 계산 (넘쳤으면 횟수 기록, 한 주기 이상 밀렸으면 마감 재설정)
            cycle_end = time.monotonic()
            cycle_ms = (cycle_end - cycle_start) * 1000
            self._cycles += 1
            self._cycle_ms_acc += cycle_ms
            self._cycle_ms_max = max(self._cycle_ms_max, cycle_ms)
            next_t += self._period
            if cycle_end > next_t:
                self._overruns += 1
                if cycle_end - next_t > self._period:
                    next_t = cycle_end
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))

    async def _run_cycle(self, loop, dt: float):
        """입력 처리 → (대기: IK 시드·제어 시작 / 제어: IK 계산·명령 전송)을 한 주기 수행한다. 반환값 없음."""
        # 측정값·명령·팔 제어 모드·손가락 목표 반영
        measured = self._robot.joint_positions()
        self._publish_measurements()
        await self._handle_command(self._hub.take_command(), measured)
        self._update_arm_modes()
        self._hand_targets.update(self._hub.hand_targets())

        if measured is None:
            # 측정값 두절: 제어 중이면 해제한다
            if self._armed:
                await self._disarm_in_executor("로봇 상태 수신 두절")
        elif not self._armed:
            # 대기: IK 상태를 실로봇 측정값에 맞춰 두고, 요청이 있으면 제어를 시작한다
            self._seed_from_measured(measured)
            if self._arm_requested:
                self._arm_requested = False
                await self._start_control(loop, measured)
        else:
            # 제어: IK 진행·명령 전송
            await self._control_step(loop, measured, dt)

        self._publish_state()
        self._publish_diagnostics()
        self._publish_robot_status()
        self._log_stats()

    async def _start_control(self, loop, measured: dict[str, float]):
        """제어 준비를 executor에서 실행하고, 성공하면 IK 상태를 첫 명령 자세에 맞춘 뒤 ready 복귀를 시작한다. 반환값 없음."""
        # 제어 준비(블로킹 SDK 호출)를 executor에서 실행하고 종료 시 기다릴 수 있게 보관
        self._arm_future = loop.run_in_executor(None, self._arm, measured)
        armed_ok = await asyncio.shield(self._arm_future)
        self._arm_future = None
        if not armed_ok:
            return

        # IK 상태를 첫 명령(스트림을 연 직후 측정 자세)에 맞추고 ready 복귀 시작
        self._sync_ik_to_measured(self._last_cmd)
        self._returning = True
        self._sync_epoch += 1
        logger.info("ready pose 복귀 시작")

    async def _handle_cycle_error(self, error: Exception):
        """주기 처리 예외를 주기 제한 로그로 남기고 제어 중이면 해제한다. 반환값 없음."""
        # 주기 제한 예외 로그
        now = time.monotonic()
        if now - self._error_log_t >= config.CONTROL_ERROR_LOG_INTERVAL_S:
            self._error_log_t = now
            logger.error(f"제어 주기 처리 예외: {error!r}", exc_info=error)

        # 제어 중이면 스트림을 닫고 대기로 돌아간다
        if self._armed:
            await self._disarm_in_executor(f"제어 주기 예외 {type(error).__name__}")

    def _update_arm_modes(self):
        """OperatorLink의 팔 제어 모드를 반영하고, 바뀌었으면 sync_epoch를 올려 필터를 다시 시작한다. 반환값 없음."""
        arm_modes = self._hub.arm_modes()
        if arm_modes == self._arm_modes:
            return
        logger.warning(f"팔 제어 모드 변경: {self._arm_modes} → {arm_modes} — 현재 IK 자세에서 필터 재시작")
        self._arm_modes = arm_modes
        self._sync_epoch += 1

    async def _handle_command(self, command: str | None, measured: dict[str, float] | None):
        """명령(start/ready/home/stop)을 제어 상태에 반영한다. 반환값 없음 (None이면 무시)."""
        if command is None:
            return
        logger.info(f"명령 수신: {command} ({'제어 중' if self._armed else '대기'})")

        # 대기 중 start: 측정값이 있을 때만 이번 주기에 제어 준비 시작
        if command == "start" and not self._armed:
            if measured is None:
                logger.warning("측정값 없음 — start 무시")
                return
            self._arm_requested = True
            return

        # 제어 중 start·ready: 추종을 멈추고 ready로 보간 복귀 (도달 후 클러치 추종 재개, 진행 중인 home 취소)
        if command in ("start", "ready"):
            if not self._armed:
                logger.warning("제어 대기 중 ready 명령 무시 — start로 제어를 시작해야 한다")
                return
            if self._home_requested:
                logger.info(f"{command} 명령: 진행 중이던 home(복귀 후 해제) 취소")
            self._home_requested = False
            self._returning = True
            self._sync_epoch += 1
            logger.info(f"{command} 명령: ready pose 복귀 시작")
            return

        # home: 제어 중이면 ready로 보간 복귀 후 해제, 대기 중이면 시작 요청만 취소
        if command == "home":
            if self._arm_requested:
                self._arm_requested = False
                logger.warning("home 명령: 대기 중이던 제어 시작 요청 취소")
            if not self._armed:
                return
            self._home_requested = True
            self._returning = True
            self._sync_epoch += 1
            logger.info("home 명령: ready pose 복귀 후 제어 해제")
            return

        # stop: 대기 중 시작 요청 취소 + 제어 해제
        if command == "stop":
            if self._arm_requested:
                self._arm_requested = False
                logger.warning("stop 명령: 대기 중이던 제어 시작 요청 취소")
            if self._armed:
                await self._disarm_in_executor("stop 명령")

    # ── IK 상태 관리 ─────────────────────────────────────────────────────────

    def _seed_from_measured(self, measured: dict[str, float]):
        """대기 중 IK 상태를 측정 관절값으로 맞추고 ready 복귀 모드를 끈다. 반환값 없음 (매 주기 호출)."""
        if self._sync_ik_to_measured(measured):
            self._returning = False

    def _sync_ik_to_measured(self, measured: dict[str, float]) -> bool:
        """IK 상태(_last_q·솔버 warm start)를 측정 관절값으로 맞춘다. 반환: 동기화 여부 (토르소·팔 관절 누락 시 False)."""
        # 측정 토르소·팔 관절값을 축소 모델 q에 채운다
        synced_q = self._last_q.copy()
        for name, q_index in self._rm.ik_q_indices().items():
            if name not in measured:
                return False
            synced_q[q_index] = measured[name]

        # IK 상태·솔버 warm start 갱신
        self._last_q = synced_q
        self._solver.sync(synced_q)
        return True

    def _resync_to_measured(self, measured: dict[str, float]):
        """제어 중 명령·IK 상태를 측정 자세로 재동기화한다 (추적 오차 초과 시, 제어 유지). 반환값 없음."""
        self._last_cmd = {joint: measured[joint] for joint in _TORSO_HEAD + _ARMS}
        if not self._returning:
            self._last_cmd.update({j: self._ready[j] for j in _TORSO})
        self._sync_ik_to_measured(self._last_cmd)
        self._resyncs += 1

    async def _update_ik_targets(self, loop, dt: float):
        """토르소·팔 IK 상태를 한 주기 진행시킨다 (ready 보간 / 목표 추종 solve / 유지). 반환값 없음."""
        if self._returning:
            # ready 복귀: 추종을 멈추고 관절 속도 제한으로 ready pose까지 보간
            self._step_toward_ready(dt)
            return

        # cartesian 팔: 팔 목표 → 필터 → 손 TCP 목표 (stale인 팔은 None = 유지), joint 팔: 팔 목표 무시
        self._reset_filters_if_resynced()
        targets = {}
        for side in ("left", "right"):
            if self._arm_modes[side] == "cartesian":
                targets[side] = self._tcp_target(side, dt)
                continue
            self._filtered_arm[side] = None
            self._arm_target_fresh[side] = False
            if self._hub.arm_target(side) is not None:
                self._ignored_targets["arm_target"] += 1

        # 관절 목표 → 필터 (joint 모드 팔만)
        joint_targets = self._filter_joint_targets(self._hub.joint_targets(), dt)
        if all(target is None for target in targets.values()) and not joint_targets:
            return

        # IK solve 실행과 소요 시간 집계
        solve_start = time.monotonic()
        self._last_q = self._solver.solve(targets, dt, joint_targets)
        self._solve_ms_acc += (time.monotonic() - solve_start) * 1000
        self._solve_count += 1

    def _filter_joint_targets(self, joint_targets: dict[str, float], dt: float) -> dict[str, float]:
        """joint 모드 팔의 관절 목표를 시간 기준 필터에 통과시켜 반환한다 (목표가 없는 관절은 필터를 비워 유지)."""
        # 이번 주기에 쓸 관절: joint 모드 팔 (cartesian 팔 관절 목표는 무시 집계, 머리는 따로 처리)
        active_joints = []
        for side in ("left", "right"):
            if self._arm_modes[side] == "joint":
                active_joints += _SIDE_ARMS[side]
            elif any(joint in joint_targets for joint in _SIDE_ARMS[side]):
                self._ignored_targets["joint_target"] += 1

        # 관절별 필터: 시작점은 현재 IK 자세, 목표가 없는 관절은 필터를 비운다
        alpha = _filter_alpha(dt, config.JOINT_TARGET_FILTER_TAU_S)
        ik_indices = self._rm.ik_q_indices()
        filtered = {}
        for joint in active_joints:
            if joint not in joint_targets:
                self._filtered_joints.pop(joint, None)
                continue
            start_value = self._filtered_joints.get(joint, float(self._last_q[ik_indices[joint]]))
            filtered[joint] = start_value + alpha * (joint_targets[joint] - start_value)
        self._filtered_joints = filtered
        self._joint_target_fresh = sorted(filtered) + sorted(joint for joint in _HEAD if joint in joint_targets)
        return dict(filtered)

    def _reset_filters_if_resynced(self):
        """sync_epoch가 바뀌었으면(추종 시작·재동기화) 필터를 비워 현재 IK 자세에서 다시 출발하게 한다. 반환값 없음."""
        if self._filter_epoch == self._sync_epoch:
            return
        self._filtered_arm = {side: None for side in ("left", "right")}
        self._filtered_joints = {}
        self._filtered_head = None
        self._filter_epoch = self._sync_epoch

    def _tcp_target(self, side: str, dt: float) -> dict | None:
        """손별 팔 목표(link_arm_6 포즈)를 필터에 통과시켜 IK 손 TCP 목표 {wrist_pos, wrist_quat}로 반환한다 (목표 없으면 None)."""
        # 목표가 없으면 필터를 비우고 유지
        target = self._hub.arm_target(side)
        self._arm_target_fresh[side] = target is not None
        if target is None:
            self._filtered_arm[side] = None
            return None

        # 필터 시작점: 비어 있으면 현재 IK 자세의 link_arm_6 포즈
        if self._filtered_arm[side] is None:
            flange_pos, flange_quat = self._rm.fk_frames(self._last_q)[side]["flange"]
            self._filtered_arm[side] = (np.asarray(flange_pos, dtype=float), np.asarray(flange_quat, dtype=float))

        # 목표 손목 중심을 도달 범위 안으로 제한
        target_pos = self._clamp_to_reach(side, np.asarray(target[0], dtype=float))

        # 최신 목표 쪽으로 α만큼 이동 (위치 lerp, 회전 slerp)
        alpha = _filter_alpha(dt, config.ARM_TARGET_FILTER_TAU_S)
        filtered_pos, filtered_quat = self._filtered_arm[side]
        filtered_pos = filtered_pos + alpha * (target_pos - filtered_pos)
        filtered_quat = _slerp_quat(filtered_quat, np.asarray(target[1], dtype=float), alpha)
        self._filtered_arm[side] = (filtered_pos, filtered_quat)

        # link_arm_6 → 손 TCP
        tcp_pos, tcp_quat = se3_to_pose(pose_to_se3(filtered_pos, filtered_quat) @ self._flange_to_tcp[side])
        return {"wrist_pos": tcp_pos, "wrist_quat": tcp_quat}

    def _clamp_to_reach(self, side: str, flange_pos: np.ndarray) -> np.ndarray:
        """손목 중심(link_arm_6 원점) 목표를 현재 IK 자세의 어깨 중심 기준 도달 거리 범위(여유 포함) 안으로 잘라 반환한다."""
        # 현재 어깨 중심(토르소 자세 반영)에서 목표까지 거리와 허용 범위
        _, min_reach, max_reach = self._wrist_reach[side]
        shoulder_pos = self._rm.fk_frames(self._last_q)[side]["shoulder"][0]
        offset = flange_pos - shoulder_pos
        distance = float(np.linalg.norm(offset))
        allowed_distance = float(np.clip(distance, min_reach + config.ARM_REACH_MARGIN_M, max_reach - config.ARM_REACH_MARGIN_M))

        # 범위 안이면 그대로, 밖이면 같은 방향으로 허용 거리까지 당긴다
        if distance < 1e-9 or allowed_distance == distance:
            return flange_pos
        self._reach_clamped += 1
        return shoulder_pos + offset * (allowed_distance / distance)

    def _filter_head_target(self, head_target: dict[str, float], dt: float) -> dict[str, float]:
        """머리 관절 목표를 시간 기준 필터에 통과시켜 반환한다 (필터가 비어 있으면 현재 머리 목표에서 출발, 목표 없는 관절은 유지)."""
        # 필터 시작점과 목표 쪽 α 이동
        if self._filtered_head is None:
            self._filtered_head = dict(self._head_target)
        alpha = _filter_alpha(dt, config.HEAD_TARGET_FILTER_TAU_S)
        self._filtered_head = {
            joint: self._filtered_head[joint] + alpha * (head_target.get(joint, self._filtered_head[joint]) - self._filtered_head[joint])
            for joint in _HEAD
        }
        return dict(self._filtered_head)

    def _step_toward_ready(self, dt: float):
        """관절 속도 제한 안에서 ready pose 쪽으로 한 스텝 이동하고, 명령까지 도달하면 복귀를 끝낸다. 반환값 없음."""
        # 스텝 시간: 경과 시간을 IK 주기 × IK_MAX_DT_FACTOR 이하로 자른다
        ik_period = 1.0 / config.IK_RATE_HZ
        step_dt = min(dt, config.IK_MAX_DT_FACTOR * ik_period)

        # 속도 제한: 상한을 넘는 관절이 있으면 dq 전체를 같은 비율로 축소해 ready 쪽으로 이동
        if step_dt > 0.0:
            dq = self._rm.q_ready - self._last_q
            step_ratio = float(np.max(np.abs(dq) / (self._ik_vel_limit * step_dt)))
            if step_ratio > 1.0:
                dq = dq / step_ratio
            self._last_q = self._last_q + dq

        # IK 상태가 ready에 도달하면 그 자리에 고정
        if np.max(np.abs(self._rm.q_ready - self._last_q)) >= _READY_TOL_RAD:
            return
        self._last_q = self._rm.q_ready.copy()

        # 실제 전송 명령(토르소·머리·팔)까지 ready에 도달해야 복귀 완료
        cmd_ready = all(
            abs(self._last_cmd[joint] - self._ready[joint]) < _READY_TOL_RAD for joint in _TORSO_HEAD + _ARMS
        )
        if not cmd_ready or not self._base_ready:
            return
        self._returning = False
        self._hub.clear_base_follow()
        self._solver.sync(self._last_q)
        self._sync_epoch += 1
        logger.info("ready pose 복귀 완료 — 목표 추종 시작")

    # ── 제어 시작·해제 ───────────────────────────────────────────────────────

    def _arm(self, measured: dict[str, float]) -> bool:
        """전원·서보·CM 준비 후 스트림을 열고 제어 상태로 들어간다. 반환: 성공 여부 (블로킹)."""
        # 전원·서보·Control Manager 준비와 스트림 열기
        logger.info("제어 시작 요청: 전원·서보·Control Manager 준비")
        if not self._robot.prepare_control():
            logger.error("제어 준비 실패 — 대기 유지")
            return False
        if not self._robot.start_stream():
            logger.error("스트림 열기 실패 — 대기 유지")
            return False

        # 첫 명령 기준을 스트림을 연 직후의 최신 측정 자세로 잡는다
        latest = self._robot.joint_positions()
        if latest is not None:
            measured = latest
        self._last_cmd = {joint: measured[joint] for joint in _TORSO_HEAD + _ARMS}

        # 제어 상태 진입 (이전 제어의 전송 실패 표시 초기화)
        with self._send_lock:
            self._send_failed = False
        self._clamped = 0
        self._home_requested = False
        self._disarm_reason = None
        self._motion_ready_deadline = time.monotonic() + config.HW_STREAM_STATUS_GRACE_S
        self._armed = True
        logger.info("제어 시작: ready pose로 이동 후 클러치 추종")
        return True

    def _disarm(self, reason: str):
        """스트림을 닫고 대기 상태로 돌아간다. 반환값 없음 (이미 대기면 무시)."""
        if not self._armed:
            return
        self._armed = False
        self._home_requested = False
        self._disarm_reason = reason

        # 대기 명령을 비우고, 진행 중인 전송이 끝난 뒤 스트림을 닫는다
        with self._send_lock:
            self._pending_cmd = None
            self._robot.send_base_velocity(0.0)
            self._base.reset_motion()
            self._robot.stop_stream()
            self._send_failed = False
        logger.warning(f"제어 해제 ({reason}) — 로봇은 현재 자세 유지")

    async def _disarm_in_executor(self, reason: str):
        """스트림 닫기(블로킹 gRPC)를 executor에서 실행해 제어를 해제한다. 반환값 없음 (이미 대기면 무시)."""
        await asyncio.get_running_loop().run_in_executor(None, self._disarm, reason)

    # ── 제어 한 주기 ─────────────────────────────────────────────────────────

    async def _control_step(self, loop, measured: dict, dt: float):
        """IK 진행 → 목표 조립 → 안전 검사 → 전송 → 손. 해제 조건을 만나면 해제한다. 반환값 없음."""
        # 전송 스레드 전송 실패 해제
        if self._send_failed:
            await self._disarm_in_executor("전송 실패")
            return

        # 입력 두절 해제 (home 복귀 중은 제외)
        if not self._home_requested and self._hub.input_age_s() > config.CONTROL_INPUT_TIMEOUT_S:
            await self._disarm_in_executor(f"팔·관절 목표 두절 {config.CONTROL_INPUT_TIMEOUT_S:.0f}초")
            return

        # 상태 수신이 스트림 열기보다 늦을 수 있어 시작 직후만 대기한다.
        now = time.monotonic()
        if not self._robot.status().get("motion_ready"):
            self._robot.send_base_velocity(0.0)
            self._base_ready = False
            if now > self._motion_ready_deadline:
                await self._disarm_in_executor("이동부 상태 두절 또는 제어 불가")
                return
        else:
            self._motion_ready_deadline = now
            if not self._returning and not self._hub.base_follow_active():
                self._base.reset_motion()
                self._robot.send_base_velocity(0.0)
            else:
                try:
                    speed = self._base.update(measured, self._returning, now)
                except ValueError as exc:
                    await self._disarm_in_executor(str(exc))
                    return
                if speed and not self._returning and self._hub.input_age_s() > config.POSE_STALE_S:
                    await self._disarm_in_executor("전진 중 목표 두절")
                    return
                self._robot.send_base_velocity(speed)
                self._base_ready = speed == 0.0

        # 추적 오차: 명령-측정 차이가 한계를 넘으면 명령을 측정 자세로 재동기화하고 추종을 이어 간다
        worst_joint, worst_error = self._worst_tracking_error(measured)
        if any(abs(self._last_cmd[j] - measured[j]) > config.CONTROL_MAX_TRACKING_ERR for j in _TORSO):
            await self._disarm_in_executor("토르소 추적 오차 초과")
            return
        if worst_error > config.CONTROL_MAX_TRACKING_ERR:
            logger.warning(
                f"추적 오차 {worst_error:.2f} rad 초과: {worst_joint} 명령 {self._last_cmd[worst_joint]:.3f}, "
                f"측정 {measured[worst_joint]:.3f} — 측정 자세로 재동기화 후 추종 계속"
            )
            self._resync_to_measured(measured)

        await self._update_ik_targets(loop, dt)

        # 머리: ready 복귀 중이면 ready, 머리 관절 목표가 신선하면 필터를 거친 값, 아니면 마지막 목표 유지
        head_target = {joint: value for joint, value in self._hub.joint_targets().items() if joint in _HEAD}
        if self._returning:
            self._head_target = {joint: self._ready[joint] for joint in _HEAD}
        elif head_target:
            self._head_target = self._filter_head_target(head_target, dt)

        # home 복귀 완료: 더 보내지 않고 해제
        if self._home_requested and not self._returning:
            await self._disarm_in_executor("home 복귀 완료")
            return

        # 목표 조립과 속도·위치 클램프
        target = self._compose_target()
        cmd = self._clamp_step(target, dt)

        # 명령을 전송 스레드에 넘긴다 (이전 명령이 아직 안 나갔으면 덮어쓰고 건너뜀으로 센다)
        with self._send_lock:
            if self._pending_cmd is not None:
                self._skipped += 1
            self._pending_cmd = cmd
        self._send_event.set()
        self._last_cmd = cmd

        # 보낸 관절 명령 발행 (외부·학습 기록용)
        self._hub.publish_joint_commands(cmd)

        # 손가락 목표 전달
        if self._hand is not None:
            self._hand.set_fingers(self._hand_targets)

    def _worst_tracking_error(self, measured: dict[str, float]) -> tuple[str, float]:
        """마지막 명령과 측정값 차이가 가장 큰 관절과 그 오차(rad)를 반환한다."""
        worst_joint = None
        worst_error = -1.0
        for joint in _TORSO_HEAD + _ARMS:
            error = abs(self._last_cmd[joint] - measured[joint])
            if error > worst_error:
                worst_joint, worst_error = joint, error
        return worst_joint, worst_error

    def _compose_target(self) -> dict[str, float]:
        """토르소는 고정, 팔은 IK 상태(_last_q), 머리는 머리 목표로 한 주기 목표 {관절명: rad}를 만든다."""
        target = self._rm.ik_positions(self._last_q)
        if not self._returning:
            target.update({j: self._ready[j] for j in _TORSO})
        for joint in _HEAD:
            target[joint] = self._head_target[joint]
        return target

    def _clamp_step(self, target: dict[str, float], dt: float) -> dict[str, float]:
        """이전 명령 대비 변화량을 관절별 속도 상한 × min(dt, 주기)로, 값을 위치 한계로 제한한 명령을 반환한다."""
        # 경과 시간은 한 주기로 자른다
        step_dt = min(dt, self._period)

        cmd = {}
        arm_clamped = False
        for joint, value in target.items():
            # 관절별 속도 상한 × 한 주기 이하 경과 시간으로 변화량 제한
            max_step = self._vel[joint] * step_dt
            delta = value - self._last_cmd[joint]
            if abs(delta) > max_step:
                delta = np.sign(delta) * max_step
                if joint in _ARMS:
                    arm_clamped = True

            # 관절 위치 한계 안으로 자르기
            lower, upper = self._pos_limits[joint]
            cmd[joint] = float(np.clip(self._last_cmd[joint] + delta, lower, upper))

        # 팔 클램프 횟수 집계
        if arm_clamped:
            self._clamped += 1
        return cmd

    # ── 전송 스레드 ──────────────────────────────────────────────────────────

    def _send_loop(self):
        """전송 스레드 본체: 새 명령이 오면 최신 것 하나를 로봇에 보낸다 (실패하면 표시해 제어 루프가 해제한다)."""
        while not self._send_stop.is_set():
            self._send_event.wait(timeout=0.5)
            self._send_event.clear()

            # 최신 명령을 꺼내 전송 (스트림 닫기와 겹치지 않게 락 안에서)
            with self._send_lock:
                cmd = self._pending_cmd
                self._pending_cmd = None
                if cmd is None or not self._armed:
                    continue
                send_start = time.monotonic()
                sent_ok = self._robot.send_targets(cmd, self._period)
                send_ms = (time.monotonic() - send_start) * 1000

                # 실패 표시 (해제 시 초기화와 겹치지 않게 락 안에서)
                if not sent_ok:
                    self._send_failed = True
                    continue

            # 전송 시간 집계
            self._sent += 1
            self._send_ms_acc += send_ms
            self._send_ms_max = max(self._send_ms_max, send_ms)

    # ── 상태 발행·통계·진단 ──────────────────────────────────────────────────

    def _publish_measurements(self):
        """관절 측정값(위치·속도·토크)과 손목 FT 센서를 ROBOT_STATE_RATE_HZ 주기로 발행한다 (값이 없으면 생략). 반환값 없음."""
        now = time.monotonic()
        if now - self._joint_state_t < self._joint_state_period:
            return
        self._joint_state_t = now

        # 관절 측정값·FT 센서
        measurements = self._robot.joint_measurements()
        if measurements is not None:
            self._hub.publish_joint_states(measurements)
        ft_sensors = self._robot.ft_sensors()
        if ft_sensors is not None:
            self._hub.publish_ft_sensors(ft_sensors)

    def _control_mode(self) -> str:
        """제어 모드 이름(idle / returning / following)을 반환한다."""
        return "idle" if not self._armed else ("returning" if self._returning else "following")

    def _publish_state(self):
        """현재 link_arm_6 포즈(IK 상태)와 제어 상태(mode, sync_epoch, 팔 제어 모드, 해제 사유)를 발행한다. 반환값 없음."""
        frames = self._rm.fk_frames(self._last_q)
        self._hub.publish_arm_state({side: frames[side]["flange"] for side in ("left", "right")})
        self._hub.publish_control_state({
            "mode": self._control_mode(),
            "sync_epoch": self._sync_epoch,
            "arm_modes": dict(self._arm_modes),
            "disarm_reason": self._disarm_reason,
        })

    def _publish_diagnostics(self):
        """CONTROL_DIAGNOSTICS_RATE_HZ 주기로 제어 진단(모드·목표 수신·클램프·한계 도달·최근접 충돌 쌍)을 발행한다. 반환값 없음."""
        now = time.monotonic()
        if now - self._diagnostics_t < self._diagnostics_period:
            return
        self._diagnostics_t = now

        # 최근접 충돌 쌍 (마지막 solve 시작 자세 기준)
        pair_name, pair_distance = self._solver.closest_collision()
        self._hub.publish_control_diagnostics({
            "mode": self._control_mode(),
            "arm_modes": dict(self._arm_modes),
            "arm_target_fresh": dict(self._arm_target_fresh),
            "joint_target_fresh": list(self._joint_target_fresh),
            "input_age_s": min(self._hub.input_age_s(), 1e9),
            "reach_clamped": self._reach_clamped,
            "speed_clamped": self._clamped,
            "ignored_targets": dict(self._ignored_targets),
            "joints_at_limit": self._joints_at_limit(),
            "closest_collision": {"pair": pair_name, "distance_m": min(pair_distance, 1e9)},
        })

    def _publish_robot_status(self):
        """ROBOT_STATUS_RATE_HZ 주기로 로봇 하드웨어 상태를 발행한다. 반환값 없음."""
        now = time.monotonic()
        if now - self._robot_status_t < self._robot_status_period:
            return
        self._robot_status_t = now
        self._hub.publish_robot_status(self._robot.status())

    def _log_stats(self):
        """주기적으로 제어 루프(주기·넘침·처리 시간·IK)·전송(전송률·전송 시간·건너뜀)·클램프 통계를 로그로 남긴다. 반환값 없음."""
        now = time.monotonic()
        if now - self._stats_t < config.POSE_STATS_INTERVAL_S:
            return
        elapsed = now - self._stats_t

        # 제어 루프 주기 통계 (제어 중·대기 공통)
        cycle_info = (
            f"루프 {self._cycles / elapsed:.1f} Hz (목표 {1.0 / self._period:.0f}), 넘침 {self._overruns}회, "
            f"처리 평균 {self._cycle_ms_acc / max(self._cycles, 1):.1f}·최대 {self._cycle_ms_max:.1f} ms"
        )

        # 제어 중이면 IK·전송·클램프·재동기화·머리 목표, 대기면 대기 상태
        if self._armed:
            solve_info = (
                f", IK 평균 {self._solve_ms_acc / self._solve_count:.1f} ms ({self._solve_count}회)"
                if self._solve_count > 0 else ""
            )
            send_info = (
                f"전송 {self._sent / elapsed:.1f} Hz (평균 {self._send_ms_acc / max(self._sent, 1):.1f}·"
                f"최대 {self._send_ms_max:.1f} ms, 건너뜀 {self._skipped}회)"
            )
            logger.info(
                f"제어 중: {cycle_info}{solve_info} | {send_info} | 팔 속도 클램프 {self._clamped}회, "
                f"도달 범위 클램프 {self._reach_clamped}회, "
                f"추적 오차 재동기화 {self._resyncs}회, 무시한 목표(모드 불일치) {self._ignored_targets}, "
                f"팔 제어 모드 {self._arm_modes}, 머리 목표 yaw {np.degrees(self._head_target['head_0']):+.1f}° "
                f"pitch {np.degrees(self._head_target['head_1']):+.1f}°"
            )
            self._log_diagnostics()
        else:
            logger.info(f"제어 대기 ({cycle_info}, IK를 실로봇 측정값에 시드 중, start 명령으로 시작)")

        # 통계 카운터 초기화
        self._cycles = 0
        self._overruns = 0
        self._cycle_ms_acc = 0.0
        self._cycle_ms_max = 0.0
        self._sent = 0
        self._skipped = 0
        self._send_ms_acc = 0.0
        self._send_ms_max = 0.0
        self._clamped = 0
        self._reach_clamped = 0
        self._resyncs = 0
        self._ignored_targets = {"arm_target": 0, "joint_target": 0}
        self._solve_ms_acc = 0.0
        self._solve_count = 0
        self._stats_t = now

    def _log_diagnostics(self):
        """IK 상태에서 관절 한계에 붙은 관절과 최근접 충돌 쌍을 로그로 남긴다. 반환값 없음."""
        pinned = self._joints_at_limit()
        if pinned:
            logger.info(f"관절 한계 도달: {pinned}")
        pair_name, pair_distance = self._solver.closest_collision()
        logger.info(f"최근접 충돌 쌍: {pair_name} {pair_distance * 100:.1f} cm")

    def _joints_at_limit(self) -> list[str]:
        """IK 상태에서 관절 한계 _LIMIT_MARGIN_RAD 안에 붙은 관절 이름 목록을 반환한다."""
        lower_bounds, upper_bounds = self._rm.joint_bounds()
        reduced_model = self._rm.model
        pinned = []
        for joint_id in range(1, reduced_model.njoints):
            q_index = reduced_model.joints[joint_id].idx_q
            joint_value = self._last_q[q_index]
            if min(joint_value - lower_bounds[q_index], upper_bounds[q_index] - joint_value) < _LIMIT_MARGIN_RAD:
                pinned.append(reduced_model.names[joint_id])
        return pinned
