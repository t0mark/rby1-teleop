"""RGB-D 프레임 소스 추상 인터페이스: 캡처 구현(D455 등)과 소비자(영상 발행 ImagePublisher)를 분리한다."""

import threading
from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    """핀홀 카메라 내부 파라미터: 해상도·초점거리(fx, fy)·주점(ppx, ppy) (픽셀), 렌즈 왜곡 모델과 계수 5개."""

    width: int
    height: int
    fx: float
    fy: float
    ppx: float
    ppy: float
    distortion_model: str = "none"
    distortion_coeffs: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class RGBDFrame:
    """color에 정렬된 RGB-D 프레임 1장.

    depth: (H, W) float32, 단위 m (0 = 무효), config.CAMERA_DEPTH_ENABLED가 꺼져 있으면 None. color: (H, W, 3) uint8 RGB.
    seq: 캡처 일련번호(소비자가 중복 처리를 피할 때 사용).
    t_mono: 프레임셋 수신 직후 시각(monotonic, 초).
    """

    depth: np.ndarray | None
    color: np.ndarray
    seq: int
    t_mono: float


class FrameSource(ABC):
    """RGB-D 프레임 공급자 인터페이스: 구현체는 백그라운드에서 캡처하고, 최신 프레임 보관·latest()는 공통 구현을 쓴다."""

    def __init__(self):
        # 최신 프레임 보관용 락·프레임·일련번호
        self._lock = threading.Lock()
        self._latest: RGBDFrame | None = None
        self._seq = 0

    @property
    @abstractmethod
    def intrinsics(self) -> Intrinsics:
        """color(=정렬 기준) 스트림의 내부 파라미터."""

    @abstractmethod
    def start(self):
        """캡처를 시작한다. 반환값 없음."""

    @abstractmethod
    def stop(self):
        """캡처를 정지하고 장치를 해제한다. 반환값 없음."""

    def latest(self) -> RGBDFrame | None:
        """가장 최근 프레임을 반환한다 (아직 없으면 None). 호출자는 반환 배열을 수정하지 않는다."""
        with self._lock:
            return self._latest

    def _publish_frame(self, depth: np.ndarray | None, color: np.ndarray, t_mono: float):
        """일련번호를 붙인 새 프레임으로 최신 프레임을 교체한다. 반환값 없음."""
        self._seq += 1
        frame = RGBDFrame(depth=depth, color=color, seq=self._seq, t_mono=t_mono)
        with self._lock:
            self._latest = frame
