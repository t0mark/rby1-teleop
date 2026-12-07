"""시뮬 로봇 백엔드: RobotBackend 계약을 하드웨어 없이 구현해 dev 모드에서 Rby1Backend 대신 쓴다.

명령 추종: 매 send_targets에서 관절 상태를 1차 지연으로 목표에 접근시킨다.
    state += (target − state) · (1 − exp(−dt/τ)),  τ = config.SIM_TRACKING_TAU
초기 자세는 전 관절 0이다. 관절 속도는 위치 변화량 / dt로 추정하고, 토크·FT 센서는 0이다.
"""

import logging
import math
import threading
import time

from teleop.robot.robot_interface import HandBackend, RobotBackend
from teleop.robot.rby1_robot import COMMAND_JOINT_NAMES
from teleop.utils import config

logger = logging.getLogger("sim_robot")


class SimRobotBackend(RobotBackend):
    """시뮬 관절 상태·스트림 상태를 소유한다."""

    def __init__(self, tau: float = config.SIM_TRACKING_TAU, hand: HandBackend | None = None):
        """tau: 명령 추종 1차 지연 시간 상수(초). hand: 측정 손가락 굽힘을 위임할 손 백엔드."""
        self._tau = tau
        self._hand = hand

        # 시뮬 관절 상태(executor 스레드와 공유)와 연결·스트림 상태
        self._lock = threading.Lock()
        self._positions: dict[str, float] = {name: 0.0 for name in COMMAND_JOINT_NAMES}
        self._velocities: dict[str, float] = {name: 0.0 for name in COMMAND_JOINT_NAMES}
        self._connected = False
        self._streaming = False
        self._velocity_limits: dict[str, float] = {}

        # 통계: 수신 명령 수·최대 추종 오차·통계 시작 시각
        self._sent = 0
        self._worst_err = 0.0
        self._stats_t = 0.0

    # ── 속성 ────────────────────────────────────────────────────────────────

    @property
    def connected(self) -> bool:
        """현재 연결 상태를 반환한다."""
        return self._connected

    @property
    def streaming(self) -> bool:
        """명령 스트림이 열려 있으면 True."""
        return self._streaming

    def set_velocity_limits(self, limits: dict[str, float]):
        """관절별 속도 상한을 보관한다 (동역학에는 미사용). 반환값 없음."""
        self._velocity_limits = dict(limits)

    # ── 연결·상태 ────────────────────────────────────────────────────────────

    def connect(self) -> bool:
        """시뮬 연결: 항상 성공한다. 반환: True."""
        self._connected = True
        self._stats_t = time.monotonic()
        logger.info(f"시뮬 로봇 연결 (dev 모드): 관절 {len(self._positions)}개, 추종 τ={self._tau:.2f}s, 초기 자세 0")
        return True

    def disconnect(self):
        """스트림을 닫고 연결 상태를 내린다. 반환값 없음."""
        self.stop_stream()
        self._connected = False
        logger.info("시뮬 로봇 연결 종료")

    def joint_positions(self) -> dict[str, float] | None:
        """시뮬 관절 상태 스냅샷 {관절명: rad}을 반환한다."""
        with self._lock:
            return dict(self._positions)

    def joint_measurements(self) -> dict[str, dict[str, float]] | None:
        """시뮬 관절 측정값 {position/velocity/torque: {관절명: 값}}을 반환한다 (토크는 0)."""
        with self._lock:
            return {
                "position": dict(self._positions),
                "velocity": dict(self._velocities),
                "torque": {name: 0.0 for name in self._positions},
            }

    def ft_sensors(self) -> dict[str, tuple[list[float], list[float]]] | None:
        """시뮬 FT 센서 {left/right: (힘 0, 토크 0)}를 반환한다."""
        return {side: ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]) for side in ("left", "right")}

    def status(self) -> dict:
        """시뮬 하드웨어 상태를 반환한다 (전원·준비 정상, 비상정지 해제, Control Manager는 스트림 여부로 흉내)."""
        return {
            "connected": self._connected,
            "streaming": self._streaming,
            "power": True,
            "emo_pressed": False,
            "ready": True,
            "control_manager": "Enabled" if self._streaming else "Idle",
            "battery": {"voltage": 0.0, "level_percent": 100.0},
        }

    def hand_fingers(self) -> dict[str, list[float]] | None:
        """손가락 측정 굽힘을 반환한다 (손 백엔드가 없거나 준비 전이면 None). 손 백엔드에 위임한다."""
        if self._hand is None:
            return None
        return self._hand.fingers()

    # ── 제어 준비·스트림 ─────────────────────────────────────────────────────

    def prepare_control(self) -> bool:
        """전원·서보·Control Manager 준비 흉내. 반환: True (짧게 블로킹한다)."""
        # 준비 소요 시간 흉내
        time.sleep(0.2)
        logger.info("시뮬 제어 준비 완료 (전원·서보·CM 흉내)")
        return True

    def start_stream(self) -> bool:
        """명령 스트림 열기 흉내. 반환: True."""
        self._streaming = True
        logger.info("시뮬 명령 스트림 열림")
        return True

    def send_targets(self, named: dict[str, float], dt: float) -> bool:
        """한 주기 목표 named {관절명: rad}를 1차 지연으로 반영한다. 반환: 성공 여부 (스트림 닫힘·누락 관절이면 False)."""
        # 스트림이 닫혀 있거나 누락 관절이 있으면 실패
        if not self._streaming:
            return False
        if any(name not in named for name in self._positions):
            logger.error("목표에 누락 관절이 있어 스트림을 닫음")
            self.stop_stream()
            return False

        # 1차 지연으로 관절 상태를 목표 쪽으로 진행하고 속도 추정·최대 추종 오차 기록
        alpha = 1.0 - math.exp(-dt / self._tau)
        with self._lock:
            worst_error = 0.0
            for name in self._positions:
                tracking_error = named[name] - self._positions[name]
                worst_error = max(worst_error, abs(tracking_error))
                self._positions[name] += tracking_error * alpha
                self._velocities[name] = tracking_error * alpha / dt if dt > 0.0 else 0.0
            self._worst_err = max(self._worst_err, worst_error)

        # 수신 통계
        self._sent += 1
        self._log_stats()
        return True

    def stop_stream(self):
        """명령 스트림을 닫는다 (열려 있지 않으면 무시). 반환값 없음."""
        # 스트림 상태 해제
        if not self._streaming:
            return
        self._streaming = False
        with self._lock:
            self._velocities = {name: 0.0 for name in self._positions}
        logger.info("시뮬 명령 스트림 닫힘 — 현재 자세 유지")

    def _log_stats(self):
        """주기적으로 수신 명령률·최대 추종 오차를 로그로 남긴다. 반환값 없음."""
        # 로그 주기 확인
        now = time.monotonic()
        if now - self._stats_t < config.POSE_STATS_INTERVAL_S:
            return
        elapsed = now - self._stats_t

        # 최대 추종 오차를 꺼내 초기화하고 로그
        with self._lock:
            worst_error = self._worst_err
            self._worst_err = 0.0
        logger.info(
            f"시뮬 명령 수신 {self._sent / elapsed:.1f} Hz, 최대 추종 오차 {worst_error:.3f} rad"
        )

        # 통계 초기화
        self._sent = 0
        self._stats_t = now
