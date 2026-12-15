"""로봇 시각화: control 노드의 상태 토픽으로 웹 표시 메시지(robot_config·robot_state)를 만들어 허브로 방송한다.

데이터 흐름: /robot/joint_states·/rby1/hand/joint_states·/robot/armed·/robot/status(하드웨어 종류)
             → 전체 모델 FK(손가락 굽힘 → 손 모델 관절각 포함) → WebXR 좌표 변환 → RtcHub robot_state (ROBOT_STATE_RATE_HZ)
접속 시 1회 보내는 robot_config(링크별 메시·origin, 카메라 메시)는 기동 시 URDF에서 한 번 만든다.
관절 측정값이 ROBOT_STATE_STALE_S 넘게 끊기면 ready pose로 그리고, 손가락 측정값이 끊기면 펼친 손으로 그린다.
구독 콜백과 타이머는 모두 ROS 단일 스레드 실행기에서 돌고, 허브 방송만 asyncio 루프로 넘긴다.
"""

import asyncio
import json
import logging
import time
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from rby1_control.robot.robot_model import RobotModel, load_fixed_urdf_xml
from rby1_control.ros import interfaces
from rby1_control.utils import config
from rby1_control.utils.inputs import FINGER_COUNT
from rby1_control.utils.transforms import robot_to_webxr

logger = logging.getLogger("robot_visualizer")

# robot_state 메시지 크기를 줄이기 위한 링크 포즈·관절값 반올림 소수 자릿수
_STATE_DECIMALS = 4


def origin_to_webxr(origin_element) -> dict:
    """URDF visual origin을 WebXR 기저의 {pos, quat}로 변환해 반환한다 (없으면 identity, rpy는 scipy 'xyz')."""
    if origin_element is None:
        return {"pos": [0.0, 0.0, 0.0], "quat": [0.0, 0.0, 0.0, 1.0]}
    xyz = [float(token) for token in origin_element.get("xyz", "0 0 0").split()]
    rpy = [float(token) for token in origin_element.get("rpy", "0 0 0").split()]
    webxr_pos, webxr_quat = robot_to_webxr(xyz, R.from_euler("xyz", rpy).as_quat())
    return {"pos": webxr_pos.tolist(), "quat": webxr_quat.tolist()}


def hand_joint_positions(fingers: dict | None) -> dict[str, float]:
    """손가락 굽힘 {left/right: [6] 0-1}을 손 모델 관절각 {관절명: rad}으로 바꿔 반환한다.

    굽힘 순서는 [little, ring, middle, index, thumb_bend, thumb_rotate]이다.
    """
    joint_positions = {}
    finger_max = np.radians(config.HAND_FINGER_MAX_DEG)
    rotate_ref, rotate_span = config.HAND_THUMB_ROTATE
    bend_ref, bend_span = config.HAND_THUMB_BEND
    for side, values in (fingers or {}).items():
        if values is None:
            continue
        curl = np.clip(np.asarray(values, dtype=float), 0.0, 1.0)

        # 네 손가락: 근위·원위 마디를 같은 각으로
        for name, index in (("little", 0), ("ring", 1), ("middle", 2), ("index", 3)):
            angle = float(finger_max * curl[index])
            joint_positions[f"{side}_{name}_proximal_joint"] = angle
            joint_positions[f"{side}_{name}_distal_joint"] = angle

        # 엄지: 기준 값에서의 차이 × 범위
        joint_positions[f"{side}_thumb_yaw_joint"] = float(np.radians(rotate_span) * (curl[5] - rotate_ref))
        joint_positions[f"{side}_thumb_distal_joint"] = float(np.radians(bend_span) * (curl[4] - bend_ref))
    return joint_positions


class RobotVisualizer:
    """로봇 모델·시각화 메타, 최신 로봇 상태(관절·손가락·제어 중 여부·모드)와 방송 타이머를 소유한다."""

    def __init__(self, node, rtc_hub):
        """node: 구독·타이머를 만들 rclpy 노드. rtc_hub: 표시 메시지를 방송할 WebRTC 허브."""
        self._node = node
        self._hub = rtc_hub
        self._loop: asyncio.AbstractEventLoop | None = None

        # 로봇 모델(전체 모델 FK용)과 시각화 메타(링크별 메시·origin), visual 링크 프레임 id
        self._robot_model = RobotModel()
        self._visuals = self._parse_visuals(load_fixed_urdf_xml(config.RBY1_URDF))
        self._visual_frame_ids = {name: self._robot_model.full_model.getFrameId(name) for name in self._visuals}

        # 최신 로봇 상태: 관절 측정값·손가락 측정값과 수신 시각, 제어 중 여부, 하드웨어 종류(sim·rby1)
        self._joints: dict[str, float] | None = None
        self._joints_rx_mono = 0.0
        self._fingers: dict[str, list[float]] = {}
        self._fingers_rx_mono = 0.0
        self._armed: bool | None = None
        self._device: str | None = None

        # 통계: 방송 횟수·측정값 수신 여부와 통계 시작 시각
        self._sent = 0
        self._had_joints = False
        self._stats_t = time.monotonic()

    def start(self):
        """robot_config를 허브에 등록하고 상태 구독·방송 타이머를 만든다 (asyncio 루프 안에서 호출). 반환값 없음."""
        self._loop = asyncio.get_running_loop()
        node = self._node

        # 브라우저가 접속 시 1회 받는 로봇 메시 구성
        self._hub.robot_config = {
            "type": "robot_config",
            "mesh_base": config.MESH_URL_PREFIX,
            "links": self._visuals,
            "camera": self._camera_visual_config(),
        }

        # 로봇 상태 구독: 관절 측정값, 손가락 측정값, 제어 중 여부, 모드 상태
        node.create_subscription(
            JointState, interfaces.TOPIC_ROBOT_JOINT_STATES, self._on_joint_states, interfaces.STREAM_QOS,
        )
        node.create_subscription(
            JointState, interfaces.TOPIC_HAND_JOINT_STATES, self._on_hand_joint_states, interfaces.STREAM_QOS,
        )
        node.create_subscription(Bool, interfaces.TOPIC_ROBOT_ARMED, self._on_armed, interfaces.LATCHED_QOS)
        node.create_subscription(String, interfaces.TOPIC_ROBOT_STATUS, self._on_robot_status, interfaces.LATCHED_QOS)

        # 방송·상태 로그 타이머
        node.create_timer(1.0 / config.ROBOT_STATE_RATE_HZ, self._broadcast_state)
        node.create_timer(config.ROS_STATS_INTERVAL_S, self._log_stats)
        logger.info(
            f"로봇 시각화 시작: visual 링크 {len(self._visuals)}개, 방송 {config.ROBOT_STATE_RATE_HZ:.0f} Hz"
        )

    # ── 시각화 메타 ─────────────────────────────────────────────────────────

    def _parse_visuals(self, xml: str) -> dict:
        """URDF에서 링크별 visual을 추출해 반환한다: {링크명: {mesh: glb 파일명, origin: {pos, quat(WebXR)}, mesh_base(손 메시만)}}."""
        # 손 URDF 조각에 속한 링크 이름 (메시 경로가 로봇 메시와 다르다)
        hand_link_names = set()
        for side in interfaces.SIDES:
            fragment = ET.parse(config.HAND_MODEL_DIR / f"inspire_hand_{side}.urdf").getroot()
            hand_link_names.update(link.get("name") for link in fragment.iter("link"))

        visuals = {}
        for link in ET.fromstring(xml).iter("link"):
            # visual 메시가 있는 링크만 대상
            visual = link.find("visual")
            if visual is None:
                continue
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue

            # 메시 파일명(glb)·origin, 손 링크면 손 메시 URL 접두어
            link_name = link.get("name")
            entry = {
                "mesh": mesh.get("filename", "").split("/")[-1].replace(".dae", ".glb"),
                "origin": origin_to_webxr(visual.find("origin")),
            }
            if link_name in hand_link_names:
                entry["mesh_base"] = config.HAND_MESH_URL_PREFIX
            visuals[link_name] = entry
        return visuals

    def _camera_visual_config(self) -> dict:
        """카메라 표시 메타 {link, origin{pos,quat}(WebXR 기저, 링크 로컬), mesh_base, mesh}를 반환한다."""
        webxr_pos, webxr_quat = robot_to_webxr(config.CAMERA_MOUNT_POS, [0.0, 0.0, 0.0, 1.0])
        return {
            "link": config.CAMERA_MOUNT_LINK,
            "origin": {"pos": webxr_pos.tolist(), "quat": webxr_quat.tolist()},
            "mesh_base": config.CAMERA_MESH_URL_PREFIX,
            "mesh": config.CAMERA_MESH_FILE,
        }

    # ── 상태 구독 콜백 (실행기 스레드) ───────────────────────────────────────

    def _on_joint_states(self, message: JointState):
        """관절 측정값 수신 콜백: {관절명: rad}과 수신 시각을 보관한다. 반환값 없음."""
        self._joints = {name: float(value) for name, value in zip(message.name, message.position)}
        self._joints_rx_mono = time.monotonic()

    def _on_hand_joint_states(self, message: JointState):
        """손가락 측정값 수신 콜백: 굽힘 {left/right: [6] 0-1}과 수신 시각을 보관한다. 반환값 없음."""
        self._fingers = interfaces.joint_state_to_fingers(message)
        self._fingers_rx_mono = time.monotonic()

    def _on_armed(self, message: Bool):
        """제어 중 여부 수신 콜백: 값을 보관한다. 반환값 없음."""
        self._armed = bool(message.data)

    def _on_robot_status(self, message: String):
        """로봇 상태 수신 콜백: 하드웨어 종류(sim·rby1)를 보관한다. 반환값 없음."""
        self._device = json.loads(message.data).get("device")

    # ── 방송 (실행기 스레드 → asyncio 루프) ──────────────────────────────────

    def _broadcast_state(self):
        """방송 타이머: 최신 상태로 robot_state를 만들어 허브 방송을 루프에 넘긴다. 반환값 없음."""
        now = time.monotonic()

        # 신선한 측정값만 사용 (관절이 끊기면 ready pose, 손가락이 끊기면 펼침)
        joints = self._joints if now - self._joints_rx_mono <= config.ROBOT_STATE_STALE_S else None
        measured_fingers = self._fingers if now - self._fingers_rx_mono <= config.HAND_STATE_STALE_S else {}
        fingers = {side: measured_fingers.get(side, [0.0] * FINGER_COUNT) for side in interfaces.SIDES}

        # 상태 메시지를 만들어 방송
        state_text = json.dumps(self._make_state(joints, fingers))
        self._loop.call_soon_threadsafe(self._hub.broadcast_state_text, state_text)
        self._sent += 1
        self._had_joints = self._had_joints or joints is not None

    def _make_state(self, joints: dict | None, fingers: dict) -> dict:
        """관절값·손가락 굽힘의 전체 모델 FK 결과를 WebXR 좌표계 링크 포즈 메시지(robot_state)로 만들어 반환한다."""
        # 관절값·손 관절각으로 전체 모델 FK
        named = dict(joints or {})
        named.update(hand_joint_positions(fingers))
        q_full = self._robot_model.q_full_from_named(named)
        full_model = self._robot_model.full_model
        full_data = self._robot_model.full_data
        pin.framesForwardKinematics(full_model, full_data, q_full)

        # visual 링크 포즈 → WebXR 좌표 변환·반올림
        links = {}
        for name, frame_id in self._visual_frame_ids.items():
            placement = full_data.oMf[frame_id]
            webxr_pos, webxr_quat = robot_to_webxr(placement.translation, pin.Quaternion(placement.rotation).coeffs())
            links[name] = {
                "pos": [round(value, _STATE_DECIMALS) for value in webxr_pos.tolist()],
                "quat": [round(value, _STATE_DECIMALS) for value in webxr_quat.tolist()],
            }

        # 메시지 조립: 공급자(하드웨어 종류), 측정값 유무, 링크 포즈, 관절값, 손가락, 제어 중 여부
        return {
            "type": "robot_state",
            "source": "sim" if self._device == "sim" else "robot",
            "live": joints is not None,
            "links": links,
            "joints": {name: round(value, _STATE_DECIMALS) for name, value in (joints or {}).items()},
            "hand_fingers": fingers,
            "armed": self._armed,
        }

    def _log_stats(self):
        """상태 로그 타이머: 방송률·하드웨어 종류·측정값 수신 여부를 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        elapsed = max(now - self._stats_t, 1e-6)
        logger.info(
            f"로봇 상태 방송 {self._sent / elapsed:.1f} Hz, 하드웨어 {self._device or '없음'}, "
            f"관절 측정값 {'수신' if self._had_joints else '없음(ready 표시)'}"
        )
        self._sent = 0
        self._had_joints = False
        self._stats_t = now
