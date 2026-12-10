"""자기 충돌 모델: URDF 캡슐 충돌 형상과 손 캡슐로 IK 축소 모델용 pinocchio GeometryModel과 검사 쌍을 만든다.

형상: URDF <collision>의 캡슐(토르소·팔 링크)과, 충돌 형상이 없는 Inspire 손 대신 ee 프레임에 붙인 캡슐(HAND_COLLISION_CAPSULE).
검사 쌍: 팔(arm_2~5·손)↔토르소, 왼팔(arm_2~5·손)↔오른팔(arm_2~5·손). 어깨(arm_0·1)와 토르소는 붙어 있어 검사하지 않고,
손끼리 맞댈 수 있게 양쪽 손 영역(arm_5·손)끼리는 검사하지 않는다.
ready 자세에서 이미 IK_COLLISION_MIN_DISTANCE_M보다 가까운 쌍은 형상 겹침으로 보고 제외한다.
"""

import logging
import xml.etree.ElementTree as ET

import coal
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation as R

from rby1_control.utils import config

logger = logging.getLogger("collision_model")

# 검사 대상 링크 이름 (손 캡슐은 hand_{side}로 이름 짓는다)
_TORSO_LINKS = [f"link_torso_{i}" for i in range(6)]
_ARM_LINKS = {side: [f"link_{side}_arm_{i}" for i in range(2, 6)] + [f"hand_{side}"] for side in ("left", "right")}
_HAND_ZONE_LINKS = {side: [f"link_{side}_arm_5", f"hand_{side}"] for side in ("left", "right")}


def _origin_to_se3(origin_element) -> pin.SE3:
    """URDF origin(xyz, rpy)을 SE3로 변환해 반환한다 (없으면 identity, rpy는 scipy 'xyz')."""
    if origin_element is None:
        return pin.SE3.Identity()
    xyz = np.array([float(token) for token in origin_element.get("xyz", "0 0 0").split()])
    rpy = [float(token) for token in origin_element.get("rpy", "0 0 0").split()]
    return pin.SE3(R.from_euler("xyz", rpy).as_matrix(), xyz)


def _add_capsule(geometry_model: pin.GeometryModel, model: pin.Model, name: str, frame_name: str,
                 local_placement: pin.SE3, radius: float, length: float):
    """frame_name 프레임 기준 local_placement에 캡슐(z축 원통 길이 length)을 추가한다. 반환값 없음."""
    frame_id = model.getFrameId(frame_name)
    frame = model.frames[frame_id]
    geometry_model.addGeometryObject(pin.GeometryObject(
        name, frame.parentJoint, frame_id, frame.placement * local_placement, coal.Capsule(radius, length),
    ))


def build_collision_model(model: pin.Model, urdf_xml: str, q_ready: np.ndarray) -> pin.GeometryModel:
    """IK 축소 모델(model)용 충돌 GeometryModel을 만들어 반환한다 (검사 쌍 포함, ready 자세 q_ready로 겹침 쌍 제외)."""
    geometry_model = pin.GeometryModel()

    # URDF 캡슐 충돌 형상 (검사 대상 링크만, 축소 모델에 프레임이 있는 링크만)
    target_links = set(_TORSO_LINKS) | {name for names in _ARM_LINKS.values() for name in names}
    for link in ET.fromstring(urdf_xml).iter("link"):
        link_name = link.get("name")
        if link_name not in target_links or not model.existFrame(link_name):
            continue
        for index, collision in enumerate(link.findall("collision")):
            capsule = collision.find("geometry/capsule")
            if capsule is None:
                continue
            _add_capsule(
                geometry_model, model, link_name if index == 0 else f"{link_name}_{index}", link_name,
                _origin_to_se3(collision.find("origin")), float(capsule.get("radius")), float(capsule.get("length")),
            )

    # 손 캡슐 (ee 프레임 기준)
    hand_capsule = config.HAND_COLLISION_CAPSULE
    for side in ("left", "right"):
        _add_capsule(
            geometry_model, model, f"hand_{side}", f"ee_{side}",
            pin.SE3(np.eye(3), np.asarray(hand_capsule["center"], dtype=float)),
            hand_capsule["radius"], hand_capsule["length"],
        )

    # 검사 쌍 후보: 팔·손↔토르소
    names = [geometry_object.name for geometry_object in geometry_model.geometryObjects]
    candidate_pairs = []
    for side in ("left", "right"):
        for arm_name in _ARM_LINKS[side]:
            for torso_name in _TORSO_LINKS:
                candidate_pairs.append((arm_name, torso_name))

    # 검사 쌍 후보: 왼팔·손↔오른팔·손 (손 영역끼리는 제외)
    for left_name in _ARM_LINKS["left"]:
        for right_name in _ARM_LINKS["right"]:
            if left_name in _HAND_ZONE_LINKS["left"] and right_name in _HAND_ZONE_LINKS["right"]:
                continue
            candidate_pairs.append((left_name, right_name))

    # ready 자세 거리로 겹침 쌍을 걸러 검사 쌍 등록
    geometry_data = pin.GeometryData(geometry_model)
    data = model.createData()
    pin.updateGeometryPlacements(model, data, geometry_model, geometry_data, q_ready)
    excluded = []
    for first_name, second_name in candidate_pairs:
        if first_name not in names or second_name not in names:
            continue
        first_id = geometry_model.getGeometryId(first_name)
        second_id = geometry_model.getGeometryId(second_name)
        distance = _pair_distance(geometry_model, geometry_data, first_id, second_id)
        if distance < config.IK_COLLISION_MIN_DISTANCE_M:
            excluded.append(f"{first_name}↔{second_name} {distance * 100:.1f}cm")
            continue
        geometry_model.addCollisionPair(pin.CollisionPair(first_id, second_id))

    logger.info(
        f"충돌 모델: 형상 {geometry_model.ngeoms}개, 검사 쌍 {len(geometry_model.collisionPairs)}개, "
        f"최소 거리 {config.IK_COLLISION_MIN_DISTANCE_M * 100:.0f}cm"
    )
    if excluded:
        logger.info(f"ready 자세에서 겹쳐 제외한 쌍 {len(excluded)}개: {excluded}")
    return geometry_model


def _pair_distance(geometry_model: pin.GeometryModel, geometry_data: pin.GeometryData, first_id: int, second_id: int) -> float:
    """배치가 갱신된 geometry_data에서 두 형상 사이 최소 거리(m)를 반환한다 (겹치면 음수)."""
    request = coal.DistanceRequest()
    result = coal.DistanceResult()
    return coal.distance(
        geometry_model.geometryObjects[first_id].geometry, geometry_data.oMg[first_id],
        geometry_model.geometryObjects[second_id].geometry, geometry_data.oMg[second_id],
        request, result,
    )


def closest_pair(geometry_model: pin.GeometryModel, geometry_data: pin.GeometryData) -> tuple[str | None, float]:
    """computeDistances가 끝난 geometry_data에서 가장 가까운 검사 쌍 이름과 거리(m)를 반환한다 (쌍이 없으면 (None, inf))."""
    best_name, best_distance = None, float("inf")
    for index, pair in enumerate(geometry_model.collisionPairs):
        distance = geometry_data.distanceResults[index].min_distance
        if distance < best_distance:
            first = geometry_model.geometryObjects[pair.first].name
            second = geometry_model.geometryObjects[pair.second].name
            best_name, best_distance = f"{first}↔{second}", float(distance)
    return best_name, best_distance
