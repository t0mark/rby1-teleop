"""VR 클라이언트 대체 합성 포즈 송신기 (dev 모드용): 서버와 WebRTC로 협상해 공통 샘플 형식(WebXR 좌표)의 가짜 업링크 샘플을 보낸다.

시나리오 (1사이클, 초):
     0-2   대기 (손 rest 자세)
     2     command "start" (제어 시작 버튼) → 제어 시작 + ready 복귀
     2-8   ready 복귀 대기
     8-18  follow 켜고 양손 원운동 (클러치 추종)
    12-16  손가락 굽힘 삼각 램프 0→1→0 (수동 조작 트리거와 같은 매핑)
    18     command "stop" (제어 해제 버튼) → 제어 해제
    18-21  대기

사용법 (컨테이너 내부, 서버 기동 후):
    python tools/fake_vr_client.py [--host localhost] [--rate 50] [--cycles 1]
"""

import argparse
import asyncio
import json
import logging
import math
import ssl
import sys
import time
from pathlib import Path

# 저장소 루트를 모듈 탐색 경로에 추가 (teleop 패키지 import용)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import aiohttp
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription

from teleop.utils import config
from teleop.utils.log import setup_logging

logger = logging.getLogger("fake_vr_client")

# 시나리오 구간 경계(초): (이름, 시작, 끝)
_PHASES = [
    ("idle", 0.0, 2.0),
    ("press_A", 2.0, 2.4),
    ("wait_ready", 2.4, 8.0),
    ("clutch_motion", 8.0, 18.0),
    ("press_B", 18.0, 18.4),
    ("idle_end", 18.4, 21.0),
]
_CYCLE_S = _PHASES[-1][2]

# 사람 기하 (WebXR, m): 어깨선 높이, 손 rest 위치, 원운동 중심·반경(m)·각속도(rad/s)
_SHOULDER_Y = 1.40
_HAND_REST = {"right": (0.30, 1.00, -0.25), "left": (-0.30, 1.00, -0.25)}
_CIRCLE_CENTER = {"right": (0.30, 1.20, -0.40), "left": (-0.30, 1.20, -0.40)}
_CIRCLE_RADIUS = 0.15
_CIRCLE_OMEGA = 1.25
# 손가락 굽힘 램프 구간(초)과 엄지 회전 고정값
_CURL_RAMP = (12.0, 16.0)
_THUMB_ROTATE_FIXED = 1.0

# WebRTC 구성 (ICE 서버 없음)
_RTC_CONFIG = RTCConfiguration(iceServers=[])


def _phase_at(t: float) -> str:
    """사이클 내 시각 t(초)의 구간 이름을 반환한다."""
    for name, start, end in _PHASES:
        if start <= t < end:
            return name
    return "idle_end"


def _triangle(t: float, start: float, end: float) -> float:
    """[start, end] 구간에서 0→1→0으로 오르내리는 삼각파 값을 반환한다 (구간 밖은 0)."""
    if not (start <= t < end):
        return 0.0
    half = (end - start) / 2.0
    u = (t - start) / half
    return u if u <= 1.0 else 2.0 - u


class FakeVrClient:
    """시나리오 시각 → 공통 형식 업링크 샘플 생성을 담당한다 (송수신 통계 포함)."""

    def __init__(self, rate_hz: float, cycles: int):
        """rate_hz: 샘플 송신 주기(Hz). cycles: 시나리오 반복 횟수."""
        # 송신 설정
        self._rate_hz = rate_hz
        self._cycles = cycles

        # 송수신 개수 통계
        self._sent = 0
        self._rx_state = 0
        self._rx_image = 0
        self._rx_screen = 0

        # 마지막으로 로그한 구간, 명령 에지 검출용 직전 샘플 구간
        self._last_phase = ""
        self._command_phase = ""

    # ── 샘플 생성 ────────────────────────────────────────────────────────────

    def sample(self, t_cycle: float) -> dict:
        """사이클 내 시각 t(초)의 공통 형식 업링크 샘플(JSON dict)을 만들어 반환한다."""
        # 구간이 바뀌면 로그
        phase = _phase_at(t_cycle)
        if phase != self._last_phase:
            logger.info(f"시나리오 구간: {phase} (t={t_cycle:.1f}s)")
            self._last_phase = phase

        # 손별 위치·추종 여부·손가락 굽힘
        hands = {}
        for side in ("left", "right"):
            pos = self._hand_pos(side, t_cycle, phase)
            engaged = phase == "clutch_motion"
            curl = _triangle(t_cycle, *_CURL_RAMP) if engaged else 0.0
            hands[side] = {
                "pos": list(pos),
                "quat": [0.0, 0.0, 0.0, 1.0],
                "follow": engaged,
                "fingers": [curl] * 5 + [_THUMB_ROTATE_FIXED],
            }

        # body-tracking 조인트와 명령을 붙여 샘플 구성
        joints = self._body_joints(hands)
        return {
            "t": time.monotonic() * 1000.0,
            "hands": hands,
            "command": self._command(phase),
            "body": {"supported": True, "jointCount": len(joints), "joints": joints},
        }

    def _command(self, phase: str) -> str | None:
        """명령 구간(press_A/press_B)에 처음 들어선 샘플이면 start/stop을, 아니면 None을 반환한다."""
        command = {"press_A": "start", "press_B": "stop"}.get(phase)
        entered = phase != self._command_phase
        self._command_phase = phase
        if command is None or not entered:
            return None
        logger.info(f"명령 송신: {command}")
        return command

    def _hand_pos(self, side: str, t: float, phase: str) -> tuple[float, float, float]:
        """구간별 손목 위치를 반환한다 (클러치 구간은 원운동, 그 외 rest)."""
        if phase != "clutch_motion":
            return _HAND_REST[side]
        # 원운동 위치 (왼손은 반주기 위상차)
        theta = _CIRCLE_OMEGA * (t - 8.0) + (math.pi if side == "left" else 0.0)
        cx, cy, cz = _CIRCLE_CENTER[side]
        return (cx + _CIRCLE_RADIUS * math.cos(theta), cy + _CIRCLE_RADIUS * math.sin(theta), cz)

    def _body_joints(self, hands: dict) -> dict:
        """골반·머리·어깨·팔꿈치 body-tracking 조인트(Meta 이름 규약)를 손 위치에 맞춰 합성해 반환한다."""
        # 골반·머리 고정 조인트
        joints = {
            "hips": {"pos": [0.0, 1.0, 0.0], "quat": [0.0, 0.0, 0.0, 1.0]},
            "head": {"pos": [0.0, 1.62, 0.0], "quat": [0.0, 0.0, 0.0, 1.0]},
        }
        # 팔별 쇄골·어깨 볼·팔꿈치 (팔꿈치 = 어깨 볼과 손목 중점을 아래로 내린 근사)
        for side, sx in (("right", 1.0), ("left", -1.0)):
            shoulder = (sx * 0.18, _SHOULDER_Y, 0.0)
            upper = (sx * 0.22, _SHOULDER_Y - 0.02, 0.0)
            hand = hands[side]["pos"]
            elbow = (
                (upper[0] + hand[0]) / 2.0,
                (upper[1] + hand[1]) / 2.0 - 0.08,
                (upper[2] + hand[2]) / 2.0,
            )
            joints[f"{side}-shoulder"] = {"pos": list(shoulder), "quat": [0.0, 0.0, 0.0, 1.0]}
            joints[f"{side}-arm-upper"] = {"pos": list(upper), "quat": [0.0, 0.0, 0.0, 1.0]}
            joints[f"{side}-arm-lower"] = {"pos": list(elbow), "quat": [0.0, 0.0, 0.0, 1.0]}
        return joints

    # ── 송수신 루프 ──────────────────────────────────────────────────────────

    async def run(self, host: str, port: int):
        """서버와 WebRTC로 협상해 시나리오를 사이클 수만큼 송신한다. 반환값 없음."""
        # 자체 서명 인증서 검증 생략
        ssl_ctx = ssl.create_default_context()
        ssl_ctx.check_hostname = False
        ssl_ctx.verify_mode = ssl.CERT_NONE

        # 피어 연결과 state·image 데이터 채널 생성
        pc = RTCPeerConnection(configuration=_RTC_CONFIG)
        state_ch = pc.createDataChannel("state", ordered=True)
        image_ch = pc.createDataChannel("image", ordered=False, maxRetransmits=0)
        opened = asyncio.Event()

        @state_ch.on("open")
        def _on_open():
            opened.set()

        @state_ch.on("message")
        def _on_state_message(data):
            # 다운링크 메시지 종류별 개수 집계
            if '"robot_state"' in data:
                self._rx_state += 1
            elif '"camera_screen"' in data:
                self._rx_screen += 1

        @image_ch.on("message")
        def _on_image_message(_data):
            self._rx_image += 1

        # SDP offer 생성 후 ICE 후보 수집 완료 대기
        offer = await pc.createOffer()
        await pc.setLocalDescription(offer)
        while pc.iceGatheringState != "complete":
            await asyncio.sleep(0.05)

        # 시그널링: offer를 POST하고 받은 answer 적용
        offer_url = f"https://{host}:{port}{config.RTC_OFFER_PATH}"
        logger.info(f"WebRTC 협상: {offer_url}, {self._rate_hz:.0f} Hz, {self._cycles}사이클 ({_CYCLE_S:.0f}초/사이클)")
        async with aiohttp.ClientSession() as session:
            async with session.post(
                offer_url,
                json={"sdp": pc.localDescription.sdp, "type": pc.localDescription.type},
                ssl=ssl_ctx,
            ) as resp:
                answer = await resp.json()
        await pc.setRemoteDescription(RTCSessionDescription(sdp=answer["sdp"], type=answer["type"]))

        # state 채널이 열리면 송신 루프 실행 후 연결 종료
        await opened.wait()
        try:
            await self._send_loop(state_ch)
        finally:
            await pc.close()
        logger.info(
            f"종료: 송신 {self._sent}건, 수신 robot_state {self._rx_state}건, "
            f"camera_screen {self._rx_screen}건, 영상 프레임 {self._rx_image}건"
        )

    async def _send_loop(self, channel):
        """고정 주기로 샘플을 송신한다 (사이클 완료까지). 반환값 없음."""
        period = 1.0 / self._rate_hz
        t0 = time.monotonic()
        stats_t = t0
        total = self._cycles * _CYCLE_S
        while True:
            # 전체 사이클이 끝나면 종료
            now = time.monotonic()
            elapsed = now - t0
            if elapsed >= total:
                return

            # 현재 시각의 샘플 송신
            channel.send(json.dumps(self.sample(elapsed % _CYCLE_S)))
            self._sent += 1

            # 5초마다 송수신 통계 로그
            if now - stats_t >= 5.0:
                logger.info(
                    f"송신 {self._sent / (now - t0):.1f} Hz 평균, 수신 robot_state {self._rx_state}건, "
                    f"영상 프레임 {self._rx_image}건 (경과 {elapsed:.0f}/{total:.0f}초)"
                )
                stats_t = now

            # 다음 주기까지 대기
            await asyncio.sleep(max(0.0, period - (time.monotonic() - now)))


def main():
    """인자를 해석하고 송신기를 실행한다."""
    # 명령행 인자
    parser = argparse.ArgumentParser(description="dev 모드용 합성 포즈 송신기 (VR 클라이언트 대체)")
    parser.add_argument("--host", default="localhost", help="서버 주소 (기본 localhost)")
    parser.add_argument("--port", type=int, default=config.HTTPS_PORT, help=f"HTTPS 포트 (기본 {config.HTTPS_PORT})")
    parser.add_argument("--rate", type=float, default=50.0, help="송신 주기 Hz (기본 50, Quest 실측 45)")
    parser.add_argument("--cycles", type=int, default=1, help="시나리오 반복 횟수 (기본 1)")
    args = parser.parse_args()

    # 로그 설정 후 송신기 실행
    setup_logging()
    try:
        asyncio.run(FakeVrClient(args.rate, args.cycles).run(args.host, args.port))
    except KeyboardInterrupt:
        logger.info("중단 요청 수신, 종료")


if __name__ == "__main__":
    main()
