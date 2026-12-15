"""손가락 리타게팅 워커: 손별 최신 키포인트를 워커 스레드에서 핀치 거리 리타게팅해 굽힘 6값(0-1)으로 넘긴다.

손별 주기 상한은 HAND_RETARGET_RATE_HZ이고, 결과는 on_fingers(side, 굽힘 [6]) 콜백으로 워커 스레드에서 전달한다.
"""

import logging
import threading
import time

import numpy as np

from hand_retarget.hand_retargeter import InspireHandRetargeter, hand_parameters
from rby1_control.utils import config

logger = logging.getLogger("finger_retarget")

SIDES = ("left", "right")

# 리타게팅 워커 스레드 종료 대기 시간(초)
_STOP_TIMEOUT_S = 2.0


class FingerRetarget:
    """손별 리타게터·워커 스레드, 처리 대기 키포인트·수신 시각, 통계 카운터를 소유한다."""

    def __init__(self, on_fingers):
        """on_fingers: 손별 리타게팅 결과 콜백 (side, 굽힘 [6] 0-1) — 워커 스레드에서 호출된다."""
        self._on_fingers = on_fingers
        self._period = 1.0 / config.HAND_RETARGET_RATE_HZ

        # 손별 리타게터와 다음 리타게팅 마감 시각 (워커 스레드 전용)
        self._retargeter = InspireHandRetargeter.from_parameters(hand_parameters(), logger)
        self._next_due_mono = {side: 0.0 for side in SIDES}

        # 워커 스레드, 새 키포인트 알림, 정지 요청
        self._worker: threading.Thread | None = None
        self._keypoints_event = threading.Event()
        self._stop_event = threading.Event()

        # 손별 처리 대기 키포인트·상태 초기화 요청·수신 시각, 통계 카운터 (락으로 보호)
        self._lock = threading.Lock()
        self._pending_keypoints: dict[str, np.ndarray | None] = {side: None for side in SIDES}
        self._reset_requested = {side: False for side in SIDES}
        self._rx_mono = {side: 0.0 for side in SIDES}
        self._rx_counts = {side: 0 for side in SIDES}
        self._retarget_counts = {side: 0 for side in SIDES}
        self._retarget_s_sum = 0.0
        self._last_fingers: dict[str, list[float] | None] = {side: None for side in SIDES}
        self._stats_t = time.monotonic()

    def start(self):
        """리타게팅 워커 스레드를 시작한다. 반환값 없음."""
        self._stop_event.clear()
        self._worker = threading.Thread(target=self._run_worker, name="finger-retarget", daemon=True)
        self._worker.start()
        logger.info(f"손가락 리타게팅 시작: 손별 최대 {config.HAND_RETARGET_RATE_HZ:.0f} Hz")

    def stop(self):
        """리타게팅 워커 스레드를 멈춘다. 반환값 없음."""
        # 정지 요청 후 워커 깨우기와 종료 대기
        self._stop_event.set()
        self._keypoints_event.set()
        if self._worker is not None:
            self._worker.join(timeout=_STOP_TIMEOUT_S)
            if self._worker.is_alive():
                logger.warning(f"리타게팅 워커가 {_STOP_TIMEOUT_S:.0f}초 안에 종료되지 않음")
            self._worker = None
        logger.info("손가락 리타게팅 정지")

    def submit(self, side: str, keypoints: np.ndarray):
        """손 키포인트(21,3)를 손별 최신 값으로 보관하고 워커를 깨운다 (형식이 틀리면 무시). 반환값 없음."""
        now = time.monotonic()
        if side not in SIDES or keypoints.shape != (21, 3) or not np.all(np.isfinite(keypoints)):
            return

        # 최신 키포인트·수신 시각 보관 (미수신 뒤 재개면 리타게팅 상태 초기화 요청)
        with self._lock:
            if now - self._rx_mono[side] >= config.HAND_RETARGET_STALE_S:
                self._reset_requested[side] = True
            self._pending_keypoints[side] = keypoints
            self._rx_mono[side] = now
            self._rx_counts[side] += 1
        self._keypoints_event.set()

    # ── 워커 스레드 ──────────────────────────────────────────────────────────

    def _run_worker(self):
        """워커 스레드 본체: 새 키포인트 또는 마감 시각까지 기다렸다가 마감된 손을 리타게팅한다."""
        wait_s = config.HAND_RETARGET_STALE_S
        while not self._stop_event.is_set():
            # 새 키포인트 또는 다음 마감 시각까지 대기
            self._keypoints_event.wait(timeout=wait_s)
            self._keypoints_event.clear()
            if self._stop_event.is_set():
                break

            # 마감된 손 리타게팅 후 다음 대기 시간 계산 (예외는 로그 후 계속)
            try:
                wait_s = self._retarget_due_sides()
            except Exception:
                logger.exception("손 리타게팅 오류")
                wait_s = self._period
            self._log_stats()

    def _retarget_due_sides(self) -> float:
        """처리 대기 키포인트가 있고 마감 시각이 지난 손을 리타게팅해 넘긴다. 반환: 다음 마감까지 대기 시간(초)."""
        wait_s = config.HAND_RETARGET_STALE_S
        for side in SIDES:
            now = time.monotonic()

            # 처리 대기 키포인트 확인 (마감 전이면 보관한 채 다음 마감까지 대기 시간만 줄인다)
            with self._lock:
                keypoints = self._pending_keypoints[side]
                if keypoints is None:
                    continue
                if now < self._next_due_mono[side]:
                    wait_s = min(wait_s, self._next_due_mono[side] - now)
                    continue
                self._pending_keypoints[side] = None
                reset_requested = self._reset_requested[side]
                self._reset_requested[side] = False

            # 미수신 뒤 재개면 리타게팅 상태 초기화 후 리타게팅
            if reset_requested:
                self._retargeter.reset(side)
                logger.info(f"손 {side} 키포인트 수신 시작 — 리타게팅 상태 초기화")
            retarget_start = time.monotonic()
            try:
                commands = self._retargeter.retarget(side, keypoints)
            except (ValueError, RuntimeError) as error:
                logger.warning(f"손 {side} 목표 거부: {error}")
                continue
            fingers = (1.0 - commands / 1000.0).tolist()
            retarget_end = time.monotonic()

            # 다음 마감 시각 누적 (밀렸으면 지금 기준으로 재설정)
            self._next_due_mono[side] = max(self._next_due_mono[side] + self._period, retarget_start)

            # 카운터 보관 후 결과 전달
            with self._lock:
                self._retarget_counts[side] += 1
                self._retarget_s_sum += retarget_end - retarget_start
                self._last_fingers[side] = fingers
            self._on_fingers(side, fingers)
        return wait_s

    def _log_stats(self):
        """HAND_RETARGET_STATS_INTERVAL_S마다 손별 수신률·리타게팅률·평균 계산 시간·굽힘을 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        if now - self._stats_t < config.HAND_RETARGET_STATS_INTERVAL_S:
            return

        # 카운터·결과 스냅샷 후 카운터 초기화
        with self._lock:
            elapsed = max(now - self._stats_t, 1e-6)
            rx_counts = dict(self._rx_counts)
            retarget_counts = dict(self._retarget_counts)
            retarget_ms = 1000.0 * self._retarget_s_sum / max(sum(retarget_counts.values()), 1)
            snapshot = {side: (self._last_fingers[side], now - self._rx_mono[side]) for side in SIDES}
            self._rx_counts = {side: 0 for side in SIDES}
            self._retarget_counts = {side: 0 for side in SIDES}
            self._retarget_s_sum = 0.0
            self._stats_t = now

        # 손별 수신률·리타게팅률·굽힘(0-1): little ring middle index thumb_bend thumb_rotate
        side_texts = []
        for side, (fingers, age_s) in snapshot.items():
            rate_text = f"수신 {rx_counts[side] / elapsed:.1f} Hz·리타게팅 {retarget_counts[side] / elapsed:.1f} Hz"
            if fingers is None or age_s >= config.HAND_RETARGET_STALE_S:
                side_texts.append(f"{side}: 미수신 ({rate_text})")
                continue
            side_texts.append(f"{side}: {rate_text} 굽힘[{' '.join(f'{finger:.2f}' for finger in fingers)}]")
        logger.info(f"리타게팅 평균 {retarget_ms:.1f} ms | " + " | ".join(side_texts))
