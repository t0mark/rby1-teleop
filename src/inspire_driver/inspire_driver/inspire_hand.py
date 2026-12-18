"""Inspire RH56E2 다지 손: 양손을 각각 Modbus TCP(config.HAND_ADDRESSES)로 구동한다.

- 손마다 전용 스레드가 접속 → 초기화(HAND_ID·오류 확인, 속도·힘 임계값 1회 기록) → 구동 루프를 돈다
- 구동 루프(config.HAND_RATE_HZ): 목표가 바뀌었거나 재전송 주기가 지나면 ANGLE_SET을 쓰고, ANGLE_ACT를 읽는다
- 각도 규약: 레지스터 0-1000에서 1000 = 펼침 → ANGLE_SET = round(1000·(1 − 굽힘)), 굽힘 = 1 − ANGLE_ACT/1000
- 첫 목표가 오기 전(재접속 직후 포함)에는 ANGLE_SET을 쓰지 않는다
- 접속이 끊기면 그 손만 준비 해제 후 재접속을 반복한다 (팔 제어는 막지 않는다)
- 통신 외 처리 오류는 주기 제한 로그만 남긴다. ERROR는 비트 의미로, STATUS는 원시값 변화로 경고한다
- 응답 정지 감지: 실측 각도·힘이 HAND_FROZEN_S 동안 그대로이고 목표와 HAND_FROZEN_MIN_GAP 이상 차이 나면
  그 손을 준비 해제하고, 측정값이 다시 변하면 준비 상태로 되돌린다
- 택타일: 한 손 전체 읽기가 약 16 ms라 구동 루프(20 ms 주기)에 넣지 않고, 손마다 전용 접속·스레드가
  config.HAND_TACTILE_RATE_HZ로 읽는다 (구동 루프와 독립적으로 접속·재접속)

레지스터: 주소는 매뉴얼의 바이트 주소이고, 다중 읽기/쓰기는 바이트 2개를 묶은 워드(리틀 엔디언) 단위다.
short 6개 그룹은 count=6, 바이트 그룹(ERROR·STATUS·TEMP)은 워드 하나에 손가락 2개(하위 바이트 = 앞 손가락)다.
버스 접근은 손별 스레드에서만 하고, 외부와는 목표·측정값만 락으로 주고받는다.
"""

import logging
import threading
import time

import numpy as np
from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException

from inspire_driver import config

logger = logging.getLogger("inspire_hand")

# 레지스터 주소 (RH56E2 매뉴얼 2.6, 손가락 순서 little, ring, middle, index, thumb_bend, thumb_rotate)
REG_HAND_ID = 1000
REG_ANGLE_SET = 1486
REG_FORCE_SET = 1498
REG_SPEED_SET = 1522
REG_ANGLE_ACT = 1546
REG_FORCE_ACT = 1582
# ERROR(1606, 6바이트)·STATUS(1612, 6바이트)·TEMP(1618, 6바이트)를 연속 9워드로 한 번에 읽는다
REG_ERROR = 1606
BYTE_GROUP_WORDS = 9

# ANGLE 레지스터 최대값 (1000 = 펼침)
ANGLE_FULL_SCALE = 1000

# 택타일 센서 (매뉴얼 2.6.20): 바이트 주소 3000-5123, 측정점 하나 = 레지스터 하나(16비트, 0-4095)
REG_TACTILE = 3000
TACTILE_POINT_COUNT = 1062
# Modbus 요청 하나로 읽을 수 있는 최대 레지스터 수
MAX_READ_REGISTERS = 125
# 택타일 구역 (이름, 시작 바이트 주소, 행, 열). 손가락 구역은 행 우선(1행 1열, 1행 2열, …),
# 손바닥은 열 우선·아래 행부터(8행 1열, 7행 1열, …, 1행 1열, 8행 2열, …)
TACTILE_SECTIONS = (
    ("little_tip", 3000, 3, 3), ("little_nail", 3018, 12, 8), ("little_pad", 3210, 10, 8),
    ("ring_tip", 3370, 3, 3), ("ring_nail", 3388, 12, 8), ("ring_pad", 3580, 10, 8),
    ("middle_tip", 3740, 3, 3), ("middle_nail", 3758, 12, 8), ("middle_pad", 3950, 10, 8),
    ("index_tip", 4110, 3, 3), ("index_nail", 4128, 12, 8), ("index_pad", 4320, 10, 8),
    ("thumb_tip", 4480, 3, 3), ("thumb_nail", 4498, 12, 8), ("thumb_middle", 4690, 3, 3),
    ("thumb_pad", 4708, 12, 8),
    ("palm", 4900, 8, 14),
)

# 손 이름
SIDES = ("left", "right")

# ERROR 비트 의미 (RH56E2 매뉴얼 2.6.18)와 손가락 이름 (레지스터 순서)
ERROR_BIT_NAMES = ("구속", "과열", "과전류", "모터 이상", "통신 오류")
FINGER_NAMES = ("little", "ring", "middle", "index", "thumb_bend", "thumb_rotate")
FINGER_COUNT = len(FINGER_NAMES)


class HandCommError(Exception):
    """손 Modbus 요청이 오류 응답을 받았음을 나타낸다."""


# 재접속으로 처리할 통신 계열 예외
HAND_COMM_ERRORS = (HandCommError, ModbusException, OSError)


class InspireHand:
    """양손 Modbus 접속 스레드와 손가락 목표·측정 상태를 소유한다."""

    def __init__(self, addresses: dict = config.HAND_ADDRESSES, rate_hz: float = config.HAND_RATE_HZ):
        """addresses: {side: (IP, 포트)}. rate_hz: 손별 구동 루프 주기(Hz)."""
        # 손별 주소·루프 주기와 손별 스레드·정지 이벤트
        self._addresses = dict(addresses)
        self._period = 1.0 / rate_hz
        self._stop_event = threading.Event()
        self._threads: dict[str, threading.Thread] = {}

        # 목표·측정·준비 상태를 보호하는 락
        self._lock = threading.Lock()
        # 목표 굽힘(첫 목표 전에는 None)과 갱신 번호(스레드가 새 목표인지 판단)
        self._target: dict[str, np.ndarray | None] = {side: None for side in SIDES}
        self._target_seq = {side: 0 for side in SIDES}
        # 측정 굽힘·힘(g)과 손별 준비 상태
        self._measured: dict[str, np.ndarray | None] = {side: None for side in SIDES}
        self._force: dict[str, list[int] | None] = {side: None for side in SIDES}
        self._side_ready = {side: False for side in SIDES}
        # 손별 응답 정지 판정, 마지막으로 읽은 ERROR·온도(℃) (상태 보고용)
        self._side_frozen = {side: False for side in SIDES}
        self._errors: dict[str, list[int] | None] = {side: None for side in SIDES}
        self._temperatures: dict[str, list[int] | None] = {side: None for side in SIDES}
        # 목표 거부 경고(비유한 값·준비 전)의 손별 마지막 기록 시각(monotonic)
        self._reject_log_t = {side: 0.0 for side in SIDES}
        # 손 스레드 전용: 손별 마지막 STATUS 원시값 (변화 감지용)
        self._last_status: dict[str, list[int] | None] = {side: None for side in SIDES}
        # 손별 최신 택타일 프레임(접속 전·끊김 시 None)과 프레임 번호(발행 측이 새 프레임인지 판단)
        self._tactile: dict[str, list[int] | None] = {side: None for side in SIDES}
        self._tactile_seq = {side: 0 for side in SIDES}

    @property
    def ready(self) -> bool:
        """양손 모두 접속·초기화가 끝나 목표를 받을 수 있으면 True."""
        return all(self._side_ready[side] for side in self._addresses)

    # ── 외부 인터페이스 ──────────────────────────────────────────────────────

    def start(self):
        """손별 접속·구동 스레드와 택타일 스레드를 시작한다 (접속 실패해도 스레드가 재시도한다). 반환값 없음."""
        self._stop_event.clear()

        # 손별 (스레드 이름, 본체): 구동 스레드, 택타일 스레드(주기가 0이면 없음)
        workers = [(f"inspire-hand-{side}", self._run_side, side) for side in self._addresses]
        if config.HAND_TACTILE_RATE_HZ > 0:
            workers += [(f"inspire-tactile-{side}", self._run_tactile, side) for side in self._addresses]

        # 살아 있는 스레드가 없는 것만 새로 시작
        for name, target, side in workers:
            if name in self._threads and self._threads[name].is_alive():
                continue
            thread = threading.Thread(target=target, args=(side,), name=name, daemon=True)
            self._threads[name] = thread
            thread.start()
        logger.info(
            f"Inspire 손 시작: {self._addresses} ({1.0 / self._period:.0f} Hz, 택타일 {config.HAND_TACTILE_RATE_HZ:.0f} Hz)"
        )

    def stop(self):
        """구동 스레드를 멈추고 접속을 닫는다 (정지 시 동작 명령은 보내지 않는다). 반환값 없음."""
        # 정지 요청 후 스레드 종료 대기
        self._stop_event.set()
        for thread in self._threads.values():
            thread.join(timeout=2.0)
        self._threads = {}
        logger.info("Inspire 손 정지")

    def set_fingers(self, fingers: dict[str, list[float]]):
        """목표 손가락 굽힘 {left/right: [6] 0-1}를 설정한다 (준비 안 된 손·형식이 틀리거나 유한하지 않은 값은 무시). 반환값 없음."""
        if fingers is None:
            return
        now = time.monotonic()
        rejections = []
        with self._lock:
            for side in self._addresses:
                # 형식이 틀린 값은 무시
                values = fingers.get(side)
                if values is None or len(values) != FINGER_COUNT:
                    continue

                # 유한하지 않은 값·준비 전인 손의 목표는 버리고 거부 사유를 모은다
                curl = np.asarray(values, dtype=float)
                if not np.all(np.isfinite(curl)):
                    rejections.append((side, f"유한하지 않은 목표 {curl.tolist()}"))
                    continue
                if not self._side_ready[side]:
                    rejections.append((side, "손 준비 전"))
                    continue

                # 0-1로 자른 목표와 갱신 번호 기록
                self._target[side] = np.clip(curl, 0.0, 1.0)
                self._target_seq[side] += 1

        # 거부 사유를 손별로 주기 제한해 경고
        for side, reason in rejections:
            if now - self._reject_log_t[side] < config.HAND_REJECT_LOG_INTERVAL_S:
                continue
            self._reject_log_t[side] = now
            logger.warning(f"손 {side} 목표 무시: {reason}")

    def fingers(self) -> dict[str, list[float]] | None:
        """측정 손가락 굽힘 스냅샷을 반환한다 (준비된 손만 담고, 준비된 손이 없으면 None)."""
        with self._lock:
            snapshot = {
                side: self._measured[side].tolist()
                for side in self._addresses
                if self._side_ready[side] and self._measured[side] is not None
            }
        return snapshot or None

    def forces(self) -> dict[str, list[float]] | None:
        """측정 손가락 힘 {left/right: [6] g}를 반환한다 (준비된 손 중 힘을 읽은 손만 담고, 없으면 None)."""
        with self._lock:
            snapshot = {
                side: [float(value) for value in self._force[side]]
                for side in self._addresses
                if self._side_ready[side] and self._force[side] is not None
            }
        return snapshot or None

    def tactile_frames(self) -> dict[str, tuple[int, list[int]]]:
        """손별 최신 택타일 프레임 {left/right: (프레임 번호, [1062] 0-4095)}를 반환한다 (프레임이 없는 손은 빠진다)."""
        with self._lock:
            return {
                side: (self._tactile_seq[side], self._tactile[side])
                for side in self._addresses
                if self._tactile[side] is not None
            }

    def status(self) -> dict:
        """손별 상태 {left/right: {ready, frozen, errors, temperature}}를 반환한다 (에러·온도는 마지막으로 읽은 값)."""
        with self._lock:
            return {
                side: {
                    "ready": self._side_ready[side],
                    "frozen": self._side_frozen[side],
                    "errors": self._errors[side],
                    "temperature": self._temperatures[side],
                }
                for side in self._addresses
            }

    # ── 스레드 본체 ──────────────────────────────────────────────────────────

    def _run_side(self, side: str):
        """한 손의 접속 → 초기화 → 구동 루프를 정지 요청까지 반복한다 (끊기면 백오프 후 재접속)."""
        host, port = self._addresses[side]
        reconnect_s = config.HAND_RECONNECT_S
        while not self._stop_event.is_set():
            # Modbus TCP 클라이언트 생성
            client = ModbusTcpClient(host, port=port, timeout=config.HAND_TIMEOUT_S, retries=1)

            # 접속·초기화: 실패하면 대기 시간을 늘려 가며 재시도
            try:
                if not client.connect():
                    raise ConnectionError("TCP 접속 실패")
                self._initialize(side, client)
            except Exception as e:
                client.close()
                logger.warning(f"손 {side}({host}:{port}) 접속 실패, {reconnect_s:.1f}초 후 재시도: {e!r}")
                self._stop_event.wait(reconnect_s)
                reconnect_s = min(reconnect_s * 2.0, config.HAND_RECONNECT_MAX_S)
                continue
            reconnect_s = config.HAND_RECONNECT_S

            # 구동 루프: 끊기면 그 손만 준비 해제하고 재접속으로 돌아간다
            try:
                self._loop(side, client)
            except HAND_COMM_ERRORS as e:
                logger.error(f"손 {side}({host}:{port}) 통신 끊김, 재접속 시도: {e!r}")
            finally:
                with self._lock:
                    self._side_ready[side] = False
                client.close()

        logger.info(f"손 {side} 스레드 종료")

    def _initialize(self, side: str, client):
        """HAND_ID·오류를 1회 읽어 로그하고 속도·힘 임계값을 기록한 뒤 손을 준비 상태로 만든다. 반환값 없음."""
        # 장치 정보·오류·상태·온도·실측 각도 1회 읽기
        hand_id = self._read(client, REG_HAND_ID, 1)[0] & 0xFF
        errors, status, temps = self._read_byte_groups(client)
        angle_act = self._read(client, REG_ANGLE_ACT, FINGER_COUNT)
        logger.info(
            f"손 {side} 접속: HAND_ID {hand_id}, ANGLE_ACT {angle_act}, ERROR {errors}, STATUS {status}, TEMP {temps}"
        )
        self._warn_errors(side, errors)
        self._last_status[side] = status

        # 속도·힘 임계값 기록
        self._write(client, REG_SPEED_SET, [config.HAND_SPEED] * FINGER_COUNT)
        self._write(client, REG_FORCE_SET, [config.HAND_FORCE_LIMIT] * FINGER_COUNT)
        logger.info(f"손 {side} 속도 {config.HAND_SPEED}, 힘 임계값 {config.HAND_FORCE_LIMIT} g 설정")

        # 목표를 비우고 측정값을 채운 뒤 준비 상태로 전환
        with self._lock:
            self._target[side] = None
            self._measured[side] = self._angles_to_curl(angle_act)
            self._errors[side] = errors
            self._temperatures[side] = temps
            self._side_frozen[side] = False
            self._side_ready[side] = True
        logger.info(f"손 {side} 준비 완료 (첫 목표 전까지 명령 없음)")

    def _loop(self, side: str, client):
        """목표 기록·측정 읽기를 주기마다 반복한다 (정지 요청 시 반환, 통신 오류 시 예외)."""
        # 마지막 기록 목표, 주기 카운터, 통계·오류 로그 시각
        sent_seq = 0
        sent_angles: list[int] | None = None
        sent_t = 0.0
        cycle = 0
        stats_t = time.monotonic()
        stats_cycles = 0
        stats_writes = 0
        logic_error_log_t = 0.0
        # 응답 정지 감지: 마지막 (각도, 힘) 스냅샷, 그 값이 처음 관측된 시각, 정지 판정 상태
        last_snapshot = None
        unchanged_since = time.monotonic()
        frozen = False

        while not self._stop_event.is_set():
            # 주기 시작 시각
            cycle_start = time.monotonic()

            try:
                # 새 목표가 있거나 재전송 주기가 지났으면 ANGLE_SET 기록 (첫 목표 전에는 기록 없음)
                with self._lock:
                    target = self._target[side]
                    target_seq = self._target_seq[side]
                if target is not None:
                    angles = self._curl_to_angles(target)
                    if (target_seq != sent_seq and angles != sent_angles) or cycle_start - sent_t >= config.HAND_RESEND_S:
                        self._write(client, REG_ANGLE_SET, angles)
                        sent_angles = angles
                        sent_t = cycle_start
                        stats_writes += 1
                    sent_seq = target_seq

                # 실측 각도는 매 주기, 실측 힘은 분주해서 읽는다
                angle_act = self._read(client, REG_ANGLE_ACT, FINGER_COUNT)
                force_act = None
                if cycle % config.HAND_FORCE_READ_DIVIDER == 0:
                    force_act = self._read(client, REG_FORCE_ACT, FINGER_COUNT)

                # 측정 굽힘·힘 보관
                with self._lock:
                    self._measured[side] = self._angles_to_curl(angle_act)
                    if force_act is not None:
                        self._force[side] = force_act

                # 응답 정지 감지 (힘을 읽은 주기에만 각도·힘을 함께 비교)
                if force_act is not None:
                    snapshot = (tuple(angle_act), tuple(force_act))
                    if snapshot != last_snapshot:
                        last_snapshot = snapshot
                        unchanged_since = cycle_start
                    frozen = self._update_frozen(side, frozen, cycle_start - unchanged_since, sent_angles, angle_act)

                # 주기 카운터 증가
                cycle += 1
                stats_cycles += 1

                # 주기적으로 루프 주기·기록 횟수·오류·상태·온도·힘을 로그
                if cycle_start - stats_t >= config.HAND_STATS_INTERVAL_S:
                    errors, status, temps = self._read_byte_groups(client)
                    elapsed = cycle_start - stats_t
                    with self._lock:
                        force = self._force[side]
                        self._errors[side] = errors
                        self._temperatures[side] = temps
                    logger.info(
                        f"손 {side}: {stats_cycles / elapsed:.1f} Hz, ANGLE_SET 기록 {stats_writes}회, "
                        f"ANGLE_ACT {angle_act}, 목표 {sent_angles}, FORCE_ACT {force} g, "
                        f"ERROR {errors}, STATUS {status}, TEMP {temps}"
                    )
                    self._warn_errors(side, errors)
                    self._warn_status_change(side, status)
                    stats_t = cycle_start
                    stats_cycles = 0
                    stats_writes = 0

            # 통신 예외는 재접속하도록 올려 보낸다
            except HAND_COMM_ERRORS:
                raise

            # 통신 외 예외는 주기 제한 로그만 남기고 루프를 이어 간다
            except Exception as e:
                if cycle_start - logic_error_log_t >= config.HAND_REJECT_LOG_INTERVAL_S:
                    logic_error_log_t = cycle_start
                    logger.error(f"손 {side} 구동 루프 처리 오류 (재접속 없이 계속): {e!r}", exc_info=True)

            # 다음 주기까지 대기
            self._stop_event.wait(max(0.0, self._period - (time.monotonic() - cycle_start)))

    def _run_tactile(self, side: str):
        """한 손의 택타일 전용 접속 → 읽기 루프를 정지 요청까지 반복한다 (끊기면 백오프 후 재접속)."""
        host, port = self._addresses[side]
        reconnect_s = config.HAND_RECONNECT_S
        while not self._stop_event.is_set():
            # 구동 스레드와 별도의 Modbus TCP 접속: 실패하면 대기 시간을 늘려 가며 재시도
            client = ModbusTcpClient(host, port=port, timeout=config.HAND_TIMEOUT_S, retries=1)
            if not client.connect():
                client.close()
                logger.warning(f"손 {side}({host}:{port}) 택타일 접속 실패, {reconnect_s:.1f}초 후 재시도")
                self._stop_event.wait(reconnect_s)
                reconnect_s = min(reconnect_s * 2.0, config.HAND_RECONNECT_MAX_S)
                continue
            reconnect_s = config.HAND_RECONNECT_S
            logger.info(f"손 {side} 택타일 접속 ({config.HAND_TACTILE_RATE_HZ:.0f} Hz)")

            # 읽기 루프: 끊기거나 처리 오류가 나면 프레임을 비우고 재접속으로 돌아간다
            try:
                self._tactile_loop(side, client)
            except Exception as e:
                logger.error(f"손 {side}({host}:{port}) 택타일 읽기 중단, 재접속 시도: {e!r}",
                             exc_info=not isinstance(e, HAND_COMM_ERRORS))
                self._stop_event.wait(config.HAND_RECONNECT_S)
            finally:
                with self._lock:
                    self._tactile[side] = None
                client.close()

        logger.info(f"손 {side} 택타일 스레드 종료")

    def _tactile_loop(self, side: str, client):
        """택타일 전체를 주기마다 읽어 보관한다 (정지 요청 시 반환, 통신 오류 시 예외)."""
        period = 1.0 / config.HAND_TACTILE_RATE_HZ
        # 통계: 읽은 프레임 수, 읽기 시간 합·최대(초), 통계 시작 시각
        stats_t = time.monotonic()
        stats_frames = 0
        read_total_s = 0.0
        read_max_s = 0.0

        while not self._stop_event.is_set():
            # 전체 읽기와 소요 시간
            cycle_start = time.monotonic()
            values = self._read_tactile(client)
            read_s = time.monotonic() - cycle_start

            # 최신 프레임 교체
            with self._lock:
                self._tactile[side] = values
                self._tactile_seq[side] += 1

            # 주기적으로 읽기 주기·소요 시간·최대값을 로그
            stats_frames += 1
            read_total_s += read_s
            read_max_s = max(read_max_s, read_s)
            if cycle_start - stats_t >= config.HAND_STATS_INTERVAL_S:
                elapsed = cycle_start - stats_t
                logger.info(
                    f"손 {side} 택타일: {stats_frames / elapsed:.1f} Hz, 읽기 평균 {1000 * read_total_s / stats_frames:.1f} ms"
                    f"·최대 {1000 * read_max_s:.1f} ms, 최대값 {max(values)}"
                )
                stats_t = cycle_start
                stats_frames = 0
                read_total_s = 0.0
                read_max_s = 0.0

            # 다음 주기까지 대기
            self._stop_event.wait(max(0.0, period - (time.monotonic() - cycle_start)))

    # ── 상태 진단 ────────────────────────────────────────────────────────────

    def _update_frozen(self, side: str, frozen: bool, unchanged_s: float,
                       sent_angles: list[int] | None, angle_act: list[int]) -> bool:
        """응답 정지 판정을 갱신하고 상태가 바뀌면 준비 상태·로그를 바꾼다. 반환: 새 정지 판정."""
        # 목표와 실측의 최대 차이 (목표를 보낸 적이 없으면 판정하지 않는다)
        gap = max(abs(a - b) for a, b in zip(sent_angles, angle_act)) if sent_angles is not None else 0
        now_frozen = unchanged_s >= config.HAND_FROZEN_S and gap >= config.HAND_FROZEN_MIN_GAP
        recovered = frozen and unchanged_s < config.HAND_FROZEN_S

        # 정지 진입: 준비 해제 후 오류 로그
        if now_frozen and not frozen:
            with self._lock:
                self._side_ready[side] = False
                self._side_frozen[side] = True
            logger.error(
                f"손 {side} 응답 정지: 실측 각도·힘이 {unchanged_s:.1f}초째 변화 없음, 목표와 차이 {gap} "
                f"(ANGLE_ACT {angle_act}, 목표 {sent_angles}) — 손 24V 전원 재투입 필요, 준비 해제"
            )
            return True

        # 정지 해제: 측정값이 다시 변하면 준비 상태로 복귀
        if recovered:
            with self._lock:
                self._side_ready[side] = True
                self._side_frozen[side] = False
            logger.warning(f"손 {side} 측정값 갱신 재개 — 준비 상태로 복귀")
            return False
        return frozen or now_frozen

    def _warn_errors(self, side: str, errors: list[int]):
        """ERROR 바이트를 손가락별 오류 이름으로 해석해 경고한다 (오류가 없으면 무시). 반환값 없음."""
        # 오류가 있는 손가락의 비트를 이름으로 해석
        decoded = []
        for finger_name, error_code in zip(FINGER_NAMES, errors):
            if not error_code:
                continue
            names = [name for bit, name in enumerate(ERROR_BIT_NAMES) if error_code & (1 << bit)]
            decoded.append(f"{finger_name}=0x{error_code:02X}({', '.join(names) or '미정의 비트'})")

        # 오류 경고
        if decoded:
            logger.warning(f"손 {side} 구동기 오류: {'; '.join(decoded)}")

    def _warn_status_change(self, side: str, status: list[int]):
        """STATUS 원시값이 직전 값과 달라진 손가락을 경고한다. 반환값 없음."""
        # 직전 값 교체 (첫 값이면 비교 없음)
        previous = self._last_status[side]
        self._last_status[side] = status
        if previous is None:
            return

        # 바뀐 손가락 목록
        changed = [
            f"{finger_name} {old}→{new}"
            for finger_name, old, new in zip(FINGER_NAMES, previous, status)
            if old != new
        ]
        if changed:
            logger.warning(f"손 {side} STATUS 변화 (원시값): {', '.join(changed)}")

    # ── Modbus 입출력 ────────────────────────────────────────────────────────

    def _read(self, client, address: int, count: int, signed: bool = True) -> list[int]:
        """레지스터 count개를 읽어 반환한다 (signed면 부호 있는 short, 아니면 0-65535; 오류 응답이면 예외)."""
        # 레지스터 읽기
        response = client.read_holding_registers(address, count=count, device_id=config.HAND_DEVICE_ID)
        if response.isError():
            raise HandCommError(f"레지스터 {address} 읽기 오류: {response}")

        # 16비트 값을 부호 있는 short로 변환
        if not signed:
            return list(response.registers)
        return [value - 0x10000 if value > 0x7FFF else value for value in response.registers]

    def _read_tactile(self, client) -> list[int]:
        """택타일 전체(1062점)를 MAX_READ_REGISTERS씩 나눠 읽어 반환한다 (주소는 바이트 단위라 레지스터 수의 2배씩 진행)."""
        values = []
        for offset in range(0, TACTILE_POINT_COUNT, MAX_READ_REGISTERS):
            count = min(MAX_READ_REGISTERS, TACTILE_POINT_COUNT - offset)
            values.extend(self._read(client, REG_TACTILE + 2 * offset, count, signed=False))
        return values

    def _write(self, client, address: int, values: list[int]):
        """레지스터 여러 개(FC16)를 기록한다 (오류 응답이면 예외). 반환값 없음."""
        response = client.write_registers(
            address, [value & 0xFFFF for value in values], device_id=config.HAND_DEVICE_ID,
        )
        if response.isError():
            raise HandCommError(f"레지스터 {address} 쓰기 오류: {response}")

    def _read_byte_groups(self, client) -> tuple[list[int], list[int], list[int]]:
        """ERROR·STATUS·TEMP(손가락별 1바이트)를 읽어 (오류, 상태, 온도℃) 목록으로 반환한다."""
        # 연속 9워드 읽기
        words = self._read(client, REG_ERROR, BYTE_GROUP_WORDS)

        # 워드 하나에 손가락 2개: 하위 바이트가 앞 손가락
        byte_values = []
        for word in words:
            byte_values.extend([word & 0xFF, (word >> 8) & 0xFF])

        # 6바이트씩 오류·상태·온도로 나눈다
        return (
            byte_values[0:FINGER_COUNT],
            byte_values[FINGER_COUNT:2 * FINGER_COUNT],
            byte_values[2 * FINGER_COUNT:3 * FINGER_COUNT],
        )

    # ── 단위 변환 ────────────────────────────────────────────────────────────

    @staticmethod
    def _curl_to_angles(curl: np.ndarray) -> list[int]:
        """굽힘 [6] 0-1을 ANGLE_SET 값 [6] 0-1000(1000 = 펼침)으로 변환해 반환한다."""
        return [int(round(ANGLE_FULL_SCALE * (1.0 - value))) for value in curl]

    @staticmethod
    def _angles_to_curl(angles: list[int]) -> np.ndarray:
        """ANGLE_ACT 값 [6]을 굽힘 [6] 0-1로 변환해 반환한다."""
        return np.clip(1.0 - np.asarray(angles, dtype=float) / ANGLE_FULL_SCALE, 0.0, 1.0)
