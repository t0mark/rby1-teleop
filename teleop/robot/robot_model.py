"""RBY1 로봇 모델: URDF 로드, IK용 축소 모델, 시각화용 전체 모델 FK를 관리한다.

좌표계: 모든 FK 출력은 로봇 base 프레임 (x=전방, y=좌, z=상, 단위 m).

- 전체 모델(full): URDF 그대로(nq=30). 실로봇 관절값(토르소·머리 포함)을 반영해 시각화·카메라 외부 파라미터에 쓴다.
- 축소 모델(reduced): 양팔 12관절(arm_6 제외)만 자유, 나머지는 ready pose 고정. IK 전용이다.

손목: arm_4·5·6은 손목 한 점에 모여 있다. arm_4=손 비틀기(손바닥 뒤집기, 손목 위치의 roll), arm_5=손목 좌우 꺾기(엄지↔새끼, 손바닥 면 안),
arm_6=arm_4와 같은 방향의 손 비틀기로 IK에서 0°로 고정한다 (IK는 팔당 6관절). 명령은 14관절 모두 보내고 arm_6은 ready 값을 유지한다.

손: URDF의 그리퍼를 떼고 Inspire 손 URDF 조각(assets/inspire_hand)을 붙인다. 손가락 굽힘 6값은 hand_joint_positions()로 손 관절각으로 바꾼다.

관절값 입출력은 q 인덱스 대신 {관절명: 각도(rad)} 사전으로 주고받는다.
"""

import logging
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation as R

from teleop.utils import config
from teleop.utils.transforms import robot_to_webxr

logger = logging.getLogger("robot_model")

# ready pose (deg): 토르소·오른팔·왼팔
READY_TORSO_DEG = [0.0, 45.0, -80.0, 45.0, 0.0, 0.0]
READY_RIGHT_ARM_DEG = [0.0, -15.0, 0.0, -120.0, 0.0, 30.0, 0.0]
READY_LEFT_ARM_DEG = [0.0, 15.0, 0.0, -120.0, 0.0, 30.0, 0.0]
# ready pose 머리 (rad): head_0=yaw, head_1=pitch(약 23° 아래)
READY_HEAD_RAD = [0.0, 0.4]

# 팔 관절 (명령 대상 14개)
ARM_JOINT_NAMES = [f"right_arm_{i}" for i in range(7)] + [f"left_arm_{i}" for i in range(7)]
# IK에서 ready 값(0°)으로 고정하는 팔 관절: arm_4와 같은 방향의 손 비틀기
LOCKED_ARM_JOINT_NAMES = ["right_arm_6", "left_arm_6"]
# IK가 제어하는 팔 관절 (12개)
IK_ARM_JOINT_NAMES = [name for name in ARM_JOINT_NAMES if name not in LOCKED_ARM_JOINT_NAMES]

# 손 장착(ee) 프레임과, 여기에 HAND_TCP_OFFSET을 더해 축소 모델에 추가하는 손 TCP(파지 중심) 프레임
EE_FRAME_NAMES = {"right": "ee_right", "left": "ee_left"}
TCP_FRAME_NAMES = {"right": "tcp_right", "left": "tcp_left"}

# IK·매핑에 쓰는 프레임: 손 목표는 손 TCP 프레임, 제어 인터페이스 팔 목표는 flange(link_arm_6), 팔꿈치·어깨는 팔 링크
FRAME_NAMES = {
    side: {"wrist": TCP_FRAME_NAMES[side], "flange": f"link_{side}_arm_6",
           "elbow": f"link_{side}_arm_3", "shoulder": f"link_{side}_arm_0"}
    for side in ("right", "left")
}


def load_fixed_urdf_xml(path) -> str:
    """URDF를 읽어 보정한 XML을 반환한다: wheel limit(effort 누락) 보정 + 그리퍼를 Inspire 손으로 교체."""
    tree = ET.parse(path)
    root = tree.getroot()

    # effort가 없는 limit에 기본값 0을 넣는다
    for joint in root.iter("joint"):
        limit = joint.find("limit")
        if limit is not None and "effort" not in limit.attrib:
            limit.set("effort", "0")

    _attach_inspire_hands(root)
    return ET.tostring(root, encoding="unicode")


def _attach_inspire_hands(root: ET.Element):
    """그리퍼 손가락·몸체 메시를 떼고 손 URDF 조각을 붙인다 (root 수정, 손 메시 경로는 HAND_MESH_URL_PREFIX URL로 바꾼다)."""
    # 그리퍼 손가락: ee_*에 붙은 프리즘 관절과 그 자식 링크
    finger_links = set()
    for joint in list(root.findall("joint")):
        if joint.get("type") == "prismatic" and joint.find("parent").get("link").startswith("ee_"):
            finger_links.add(joint.find("child").get("link"))
            root.remove(joint)

    # 그리퍼 손가락 링크 제거 + ee 링크의 그리퍼 몸체 메시 제거 (링크·프레임은 유지)
    for link in list(root.findall("link")):
        if link.get("name") in finger_links:
            root.remove(link)
        elif link.get("name") in ("ee_right", "ee_left"):
            for visual in link.findall("visual"):
                link.remove(visual)

    # 손 URDF 조각 (장착 관절 parent = ee_{side})
    for side in ("right", "left"):
        fragment = ET.parse(config.HAND_MODEL_DIR / f"inspire_hand_{side}.urdf").getroot()
        for element in fragment:
            for mesh in element.iter("mesh"):
                mesh.set("filename", config.HAND_MESH_URL_PREFIX + mesh.get("filename").split("/")[-1])
            root.append(element)


def _origin_to_webxr(origin_el) -> dict:
    """URDF visual origin을 WebXR 기저(Cᵀ·T·C)의 {pos, quat}로 변환해 반환한다 (없으면 identity, rpy는 scipy 'xyz')."""
    if origin_el is None:
        return {"pos": [0.0, 0.0, 0.0], "quat": [0.0, 0.0, 0.0, 1.0]}
    xyz = [float(token) for token in origin_el.get("xyz", "0 0 0").split()]
    rpy = [float(token) for token in origin_el.get("rpy", "0 0 0").split()]
    webxr_pos, webxr_quat = robot_to_webxr(xyz, R.from_euler("xyz", rpy).as_quat())
    return {"pos": webxr_pos.tolist(), "quat": webxr_quat.tolist()}


class RobotModel:
    """RBY1 전체 모델(시각화)과 축소 모델(IK), 그리고 두 모델의 FK를 소유한다."""

    def __init__(self, urdf_path=config.RBY1_URDF):
        self._urdf_path = urdf_path
        xml = load_fixed_urdf_xml(urdf_path)

        # 전체 모델: 시각화·카메라 외부 파라미터용
        self._full_model = pin.buildModelFromXML(xml)
        self._full_data = self._full_model.createData()

        # ready pose 관절값 사전과 전체 모델 q
        ready_map = dict(
            zip(
                [f"torso_{i}" for i in range(6)] + ARM_JOINT_NAMES + ["head_0", "head_1"],
                np.concatenate([
                    np.deg2rad(READY_TORSO_DEG + READY_RIGHT_ARM_DEG + READY_LEFT_ARM_DEG),
                    READY_HEAD_RAD,
                ]),
            )
        )
        self._ready_map = ready_map
        self._q_full_ready = self._build_q_full(ready_map)

        # 축소 모델: IK 팔 관절 외 전 관절(arm_6 포함)을 ready로 잠근 12 DOF + 손 TCP 프레임
        locked_ids = [
            joint_id for joint_id in range(1, self._full_model.njoints)
            if self._full_model.names[joint_id] not in IK_ARM_JOINT_NAMES
        ]
        self._model = pin.buildReducedModel(self._full_model, locked_ids, self._q_full_ready)
        self._add_tcp_frames()
        self._data = self._model.createData()

        # ready pose에서의 팔 관절각 (IK 초기값·정규화 중심)
        self._q_ready = np.zeros(self._model.nq)
        for name in IK_ARM_JOINT_NAMES:
            self._q_ready[self._model.joints[self._model.getJointId(name)].idx_q] = ready_map[name]

        # IK 코스트용 프레임 id
        self._frame_ids = {
            side: {key: self._model.getFrameId(frame_name) for key, frame_name in frames.items()}
            for side, frames in FRAME_NAMES.items()
        }

        # 시각화 메타와 visual 링크 프레임 id
        self._visuals = self._parse_visuals(xml)
        self._visual_frame_ids = {name: self._full_model.getFrameId(name) for name in self._visuals}
        self._log_geometry()

    def _add_tcp_frames(self):
        """축소 모델의 ee 프레임에서 위치만 HAND_TCP_OFFSET만큼 옮긴 손 TCP 프레임을 추가한다 (data 생성 전에 호출)."""
        tcp_offset = pin.SE3(np.eye(3), np.asarray(config.HAND_TCP_OFFSET, dtype=float))
        for side, tcp_frame_name in TCP_FRAME_NAMES.items():
            ee_frame_id = self._model.getFrameId(EE_FRAME_NAMES[side])
            ee_frame = self._model.frames[ee_frame_id]
            self._model.addFrame(pin.Frame(
                tcp_frame_name, ee_frame.parentJoint, ee_frame_id, ee_frame.placement * tcp_offset, pin.FrameType.OP_FRAME,
            ))

    # ── 속성 ────────────────────────────────────────────────────────────────

    @property
    def tcp_frame_names(self) -> dict[str, str]:
        """축소 모델의 손 TCP 프레임 이름 {side: 프레임명}을 반환한다 (IK 손 작업 대상)."""
        return dict(TCP_FRAME_NAMES)

    @property
    def full_model(self):
        """전체 모델(pinocchio Model)을 반환한다."""
        return self._full_model

    @property
    def full_data(self):
        """전체 모델 FK 결과(pinocchio Data)를 반환한다."""
        return self._full_data

    @property
    def model(self):
        """축소 모델(양팔 12 DOF, pinocchio Model)을 반환한다."""
        return self._model

    @property
    def data(self):
        """축소 모델 FK 결과(pinocchio Data)를 반환한다."""
        return self._data

    @property
    def q_ready(self) -> np.ndarray:
        """ready pose의 축소 모델 q(12)를 반환한다."""
        return self._q_ready

    @property
    def q_full_ready(self) -> np.ndarray:
        """ready pose의 전체 모델 q를 반환한다."""
        return self._q_full_ready

    @property
    def frame_ids(self) -> dict:
        """IK 코스트용 프레임 id {side: {wrist/flange/elbow/shoulder: id}}를 반환한다."""
        return self._frame_ids

    # ── 관절값 변환 ──────────────────────────────────────────────────────────

    def _build_q_full(self, named: dict) -> np.ndarray:
        """{관절명: 각도(rad)} 사전을 전체 모델 q 벡터로 변환해 반환한다 (없는 관절은 neutral, 연속 관절은 cos·sin 2칸)."""
        q_full = pin.neutral(self._full_model)
        for name, value in named.items():
            if not self._full_model.existJointName(name):
                continue
            joint = self._full_model.joints[self._full_model.getJointId(name)]
            if joint.nq == 2:
                q_full[joint.idx_q] = np.cos(value)
                q_full[joint.idx_q + 1] = np.sin(value)
            else:
                q_full[joint.idx_q] = value
        return q_full

    def q_full_from_named(self, named: dict | None) -> np.ndarray:
        """측정 관절값 사전을 전체 모델 q로 변환해 반환한다 (누락 관절은 ready 값으로 채운다)."""
        if not named:
            return self._q_full_ready.copy()
        merged = dict(self._ready_map)
        merged.update(named)
        return self._build_q_full(merged)

    def arm_q_indices(self) -> dict[str, int]:
        """축소 모델 q 벡터에서 IK 팔 관절의 인덱스 {관절명: idx_q}를 반환한다 (측정값 동기화용, 고정 관절 제외)."""
        return {
            name: self._model.joints[self._model.getJointId(name)].idx_q
            for name in IK_ARM_JOINT_NAMES
        }

    def arm_positions(self, q_reduced: np.ndarray) -> dict:
        """축소 모델 q(12)를 팔 14관절 {관절명: 각도} 사전으로 변환해 반환한다 (고정 관절은 ready 값, 명령·시각화 입력용)."""
        positions = {
            name: float(q_reduced[self._model.joints[self._model.getJointId(name)].idx_q])
            for name in IK_ARM_JOINT_NAMES
        }
        for name in LOCKED_ARM_JOINT_NAMES:
            positions[name] = float(self._ready_map[name])
        return positions

    # ── URDF 파싱 ───────────────────────────────────────────────────────────

    def _parse_visuals(self, xml: str) -> dict:
        """URDF에서 링크별 visual을 추출해 반환한다 (브라우저 전송용).

        반환: {링크명: {mesh: glb 파일명, origin: {pos, quat(WebXR 기저)}, mesh_base(손 메시만)}}.
        """
        visuals = {}
        root = ET.fromstring(xml)
        for link in root.iter("link"):
            # visual 메시가 있는 링크만 대상
            visual = link.find("visual")
            if visual is None:
                continue
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue

            # 메시 파일명(glb)·origin, 손 메시 URL이면 mesh_base
            filename = mesh.get("filename", "")
            entry = {
                "mesh": filename.split("/")[-1].replace(".dae", ".glb"),
                "origin": _origin_to_webxr(visual.find("origin")),
            }
            if filename.startswith(config.HAND_MESH_URL_PREFIX):
                entry["mesh_base"] = filename.rsplit("/", 1)[0] + "/"
            visuals[link.get("name")] = entry
        return visuals

    # ── 손 ──────────────────────────────────────────────────────────────────

    @staticmethod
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

    # ── 시각화 FK (전체 모델) ────────────────────────────────────────────────

    def fk_visual(self, named: dict | None, fingers: dict | None = None) -> dict:
        """관절값·손가락 굽힘으로 visual 링크 포즈 {링크명: (pos(3), quat(x,y,z,w))}를 base 프레임으로 반환한다.

        named가 None이면 ready pose, fingers가 없으면 손은 기준 자세다.
        """
        self.full_fk(named, fingers)
        link_poses = {}
        for name, frame_id in self._visual_frame_ids.items():
            placement = self._full_data.oMf[frame_id]
            link_poses[name] = (placement.translation.copy(), pin.Quaternion(placement.rotation).coeffs().copy())
        return link_poses

    def full_fk(self, named: dict | None, fingers: dict | None = None):
        """관절값·손가락 굽힘으로 전체 모델 프레임 FK를 갱신한다 (결과는 full_data.oMf). 반환값 없음."""
        merged = dict(named or {})
        merged.update(self.hand_joint_positions(fingers))
        q_full = self.q_full_from_named(merged if merged else None)
        pin.framesForwardKinematics(self._full_model, self._full_data, q_full)

    def camera_pose(self, named: dict | None = None) -> tuple[np.ndarray, np.ndarray]:
        """머리 장착 카메라의 광학 프레임 포즈 (pos(3), R(3x3))를 로봇 base 프레임으로 반환한다.

        장착 링크 FK에 config.CAMERA_MOUNT_POS·ROT를 합성한다: p = p_link + R_link·t_mount, R = R_link·R_mount.
        """
        q_full = self.q_full_from_named(named)
        pin.framesForwardKinematics(self._full_model, self._full_data, q_full)
        link_placement = self._full_data.oMf[self._full_model.getFrameId(config.CAMERA_MOUNT_LINK)]
        mount_rotation = np.asarray(config.CAMERA_MOUNT_ROT, dtype=float)
        mount_translation = np.asarray(config.CAMERA_MOUNT_POS, dtype=float)
        return (
            link_placement.translation + link_placement.rotation @ mount_translation,
            link_placement.rotation @ mount_rotation,
        )

    def camera_link_pose(self, named: dict | None = None) -> tuple[np.ndarray, np.ndarray]:
        """카메라 장착 링크 자체의 포즈 (pos(3), quat(x,y,z,w))를 로봇 base 프레임으로 반환한다."""
        q_full = self.q_full_from_named(named)
        pin.framesForwardKinematics(self._full_model, self._full_data, q_full)
        link_placement = self._full_data.oMf[self._full_model.getFrameId(config.CAMERA_MOUNT_LINK)]
        return link_placement.translation.copy(), pin.Quaternion(link_placement.rotation).coeffs().copy()

    # ── IK 프레임 FK (축소 모델) ────────────────────────────────────────────

    def fk_frames(self, q: np.ndarray) -> dict:
        """축소 모델 q(12)로 IK 프레임 포즈 {side: {wrist/flange/elbow/shoulder: (pos, quat)}}를 base 프레임으로 반환한다.

        wrist는 손 TCP 프레임 포즈다.
        """
        pin.framesForwardKinematics(self._model, self._data, q)
        frame_poses = {}
        for side, ids in self._frame_ids.items():
            frame_poses[side] = {}
            for key, frame_id in ids.items():
                placement = self._data.oMf[frame_id]
                frame_poses[side][key] = (placement.translation.copy(), pin.Quaternion(placement.rotation).coeffs().copy())
        return frame_poses

    # ── 메타데이터·한계 ─────────────────────────────────────────────────────

    def _log_geometry(self):
        """모델 로드 결과와 기준 기하(어깨 위치·상완 길이)를 로그로 남긴다."""
        poses = self.fk_frames(self._q_ready)
        right_shoulder, left_shoulder = poses["right"]["shoulder"][0], poses["left"]["shoulder"][0]
        logger.info(
            f"모델 로드: 전체 nq={self._full_model.nq}, 축소 nq={self._model.nq}, "
            f"visual 링크 {len(self._visuals)}개, 오른어깨 {np.round(right_shoulder, 3)}, "
            f"왼어깨 {np.round(left_shoulder, 3)}, 상완 {self.upper_arm_length():.3f}m"
        )

    def visual_config(self) -> dict:
        """브라우저 1회 전송용 시각화 메타(링크별 메시 파일·origin)를 반환한다."""
        return self._visuals

    def camera_visual_config(self) -> dict:
        """브라우저 카메라 표시용 메타 {link, origin{pos,quat}(WebXR 기저, 링크 로컬), mesh_base, mesh}를 반환한다."""
        webxr_pos, webxr_quat = robot_to_webxr(config.CAMERA_MOUNT_POS, [0.0, 0.0, 0.0, 1.0])
        return {
            "link": config.CAMERA_MOUNT_LINK,
            "origin": {"pos": webxr_pos.tolist(), "quat": webxr_quat.tolist()},
            "mesh_base": config.CAMERA_MESH_URL_PREFIX,
            "mesh": config.CAMERA_MESH_FILE,
        }

    def shoulder_positions(self) -> dict:
        """ready pose 기준 좌·우 어깨(arm_0 원점) 위치를 반환한다."""
        poses = self.fk_frames(self._q_ready)
        return {side: poses[side]["shoulder"][0] for side in ("left", "right")}

    def upper_arm_length(self) -> float:
        """ready pose 기준 어깨-팔꿈치 거리(m)를 반환한다 (팔꿈치 방향 코스트의 스케일)."""
        poses = self.fk_frames(self._q_ready)
        return float(np.linalg.norm(poses["right"]["elbow"][0] - poses["right"]["shoulder"][0]))

    def joint_bounds(self) -> tuple[np.ndarray, np.ndarray]:
        """축소 모델의 관절 하한·상한(rad)을 URDF 한계와 SAFETY_JOINT_LIMITS의 교집합으로 반환한다."""
        lower_bounds = self._model.lowerPositionLimit.copy()
        upper_bounds = self._model.upperPositionLimit.copy()
        for name, (safety_lower, safety_upper) in config.SAFETY_JOINT_LIMITS.items():
            q_index = self._model.joints[self._model.getJointId(name)].idx_q
            lower_bounds[q_index] = max(lower_bounds[q_index], safety_lower)
            upper_bounds[q_index] = min(upper_bounds[q_index], safety_upper)
        return lower_bounds, upper_bounds

    def wrist_reach(self) -> dict[str, tuple[np.ndarray, float, float]]:
        """손별 어깨 중심 위치와 손목 중심(link_arm_6 원점)까지 도달 거리 범위(m)를 반환한다: {side: (어깨 위치, 최소, 최대)}.

        어깨 세 축과 손목 세 축이 각각 한 점에서 만나므로 거리는 팔꿈치(arm_3)만으로 정해지고, 팔꿈치 IK 한계 양 끝에서 잰다.
        """
        lower_bounds, upper_bounds = self.joint_bounds()
        ready_frames = self.fk_frames(self._q_ready)
        reach = {}
        for side in ("right", "left"):
            # 팔꿈치 IK 한계 양 끝에서 어깨 중심 → 손목 중심 거리
            elbow_index = self._model.joints[self._model.getJointId(f"{side}_arm_3")].idx_q
            distances = []
            for elbow_angle in (lower_bounds[elbow_index], upper_bounds[elbow_index]):
                q_elbow = self._q_ready.copy()
                q_elbow[elbow_index] = elbow_angle
                frames = self.fk_frames(q_elbow)[side]
                distances.append(float(np.linalg.norm(frames["flange"][0] - frames["shoulder"][0])))

            reach[side] = (ready_frames[side]["shoulder"][0].copy(), min(distances), max(distances))
        return reach

    def velocity_limits(self) -> np.ndarray:
        """축소 모델의 관절 속도 한계(rad/s, URDF velocity)를 반환한다."""
        return self._model.velocityLimit.copy()

    def velocity_limits_named(self) -> dict[str, float]:
        """전체 모델의 1자유도 관절 속도 한계 {관절명: rad/s}를 반환한다 (로봇 명령 안전 상한용)."""
        limits = {}
        for joint_id in range(1, self._full_model.njoints):
            joint = self._full_model.joints[joint_id]
            if joint.nv == 1:
                limits[self._full_model.names[joint_id]] = float(self._full_model.velocityLimit[joint.idx_v])
        return limits

    def position_limits_named(self) -> dict[str, tuple[float, float]]:
        """전체 모델의 1자유도 관절 위치 한계 {관절명: (하한, 상한) rad}를 반환한다 (로봇 명령 범위 제한용)."""
        limits = {}
        for joint_id in range(1, self._full_model.njoints):
            joint = self._full_model.joints[joint_id]
            if joint.nq == 1:
                limits[self._full_model.names[joint_id]] = (
                    float(self._full_model.lowerPositionLimit[joint.idx_q]),
                    float(self._full_model.upperPositionLimit[joint.idx_q]),
                )
        return limits

    def ready_positions(self) -> dict[str, float]:
        """ready pose의 관절값 {관절명: rad}(토르소·양팔·머리)를 반환한다."""
        return dict(self._ready_map)

    def flange_to_tcp(self) -> dict[str, np.ndarray]:
        """손별 flange(link_arm_6) → 손 TCP 고정 변환 4x4를 반환한다."""
        pin.framesForwardKinematics(self._model, self._data, self._q_ready)
        transforms = {}
        for side, ids in self._frame_ids.items():
            flange = self._data.oMf[ids["flange"]]
            tcp = self._data.oMf[ids["wrist"]]
            transforms[side] = (flange.inverse() * tcp).homogeneous.copy()
        return transforms

    def head_gaze_zero(self) -> tuple[float, float]:
        """ready 토르소·머리 (0, 0)에서 카메라 광축의 (yaw, 아래 방향 pitch)(rad)를 base 프레임 기준으로 반환한다."""
        # ready 자세에서 머리만 (0, 0)으로 둔 카메라 자세
        named = dict(self._ready_map)
        named["head_0"] = 0.0
        named["head_1"] = 0.0
        _, cam_rot = self.camera_pose(named)

        # 광축(z)의 yaw·pitch
        optical_axis = cam_rot[:, 2]
        yaw = float(np.arctan2(optical_axis[1], optical_axis[0]))
        pitch = float(-np.arctan2(optical_axis[2], np.hypot(optical_axis[0], optical_axis[1])))
        return yaw, pitch
