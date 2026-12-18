"""공통 샘플 해석: 로봇 좌표계 업링크 샘플에서 손 포즈·추종 여부·손가락 굽힘·조작자 시점·명령을 꺼낸다.

샘플 형식: {t, command, hands: {left/right: {pos[3], quat[x,y,z,w], follow, fingers[6](선택)} | None}, head, body}
(vr의 RtcHub가 transforms.webxr_sample_to_robot로 변환한 사본, fingers는 fake_vr_client 샘플에만 실린다).
"""

import numpy as np

# 손가락 자유도 수 (RH56E2: 새끼·약지·중지·검지·엄지 굽힘·엄지 회전)
FINGER_COUNT = 6

# 서버가 받아들이는 명령 목록 (home: ready pose로 복귀한 뒤 제어 해제)
COMMANDS = ("start", "ready", "stop", "home")


def _hand(sample: dict | None, side: str) -> dict | None:
    """해당 손 항목을 반환한다 (샘플·손이 없으면 None)."""
    hands = (sample or {}).get("hands") or {}
    return hands.get(side)


def hand_pose(sample: dict | None, side: str) -> tuple[list, list] | None:
    """해당 손의 (pos[3], quat[x,y,z,w])를 반환한다 (손이 없으면 None)."""
    hand = _hand(sample, side)
    if hand is None or "pos" not in hand or "quat" not in hand:
        return None
    return hand["pos"], hand["quat"]


def head_pose(sample: dict | None) -> tuple[list, list] | None:
    """조작자 시점의 (pos[3], quat[x,y,z,w])를 반환한다 (없으면 None)."""
    head = (sample or {}).get("head")
    if not isinstance(head, dict) or "pos" not in head or "quat" not in head:
        return None
    return head["pos"], head["quat"]


def hand_follow(sample: dict | None, side: str) -> bool:
    """해당 팔이 손을 추종해야 하면 True (손이 없으면 False)."""
    hand = _hand(sample, side)
    return bool(hand.get("follow", False)) if hand else False


def hand_fingers(sample: dict | None, side: str) -> list[float] | None:
    """해당 손의 손가락 굽힘 6개(0-1 클립)를 반환한다 (손이 없거나 형식이 틀리면 None)."""
    hand = _hand(sample, side)
    fingers = hand.get("fingers") if hand else None

    # 개수 검사
    if not isinstance(fingers, (list, tuple)) or len(fingers) != FINGER_COUNT:
        return None

    # 숫자 변환 후 0-1 클립
    try:
        clipped_fingers = np.clip(np.asarray(fingers, dtype=float), 0.0, 1.0)
    except (TypeError, ValueError):
        return None

    # 유한값 검사
    if not np.all(np.isfinite(clipped_fingers)):
        return None
    return clipped_fingers.tolist()


def sample_command(sample: dict | None) -> str | None:
    """샘플에 실린 명령(start/ready/stop/home)을 반환한다 (없거나 알 수 없는 값이면 None)."""
    command = (sample or {}).get("command")
    return command if command in COMMANDS else None
