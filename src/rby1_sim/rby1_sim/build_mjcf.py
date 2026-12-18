"""RB-Y1 + Inspire 손 URDF(GLB 메시)를 MuJoCo 로봇 MJCF 로 변환한다 (한 번 실행해 생성물을 mjcf/ 에 저장).

  1. GLB 메시 → STL (MuJoCo 가 읽는 형식), 메시별 대표 색 추출
  2. 관성 없는 링크(Inspire 손)에 메시 볼록 껍질 부피·밀도로 구한 관성 추가
  3. URDF 에 MuJoCo 컴파일 옵션을 넣어 불러온 뒤 MJCF 로 저장
  4. 저장한 MJCF 후처리: 메시 색, 충돌 그룹(로봇끼리 충돌 안 함), 중력 보상, 바닥 위 높이, 손목 힘 센서 site, 머리 카메라
사용법 (sim 컨테이너):
  ros2 run rby1_sim build_mjcf --urdf <rby1_inspire.urdf> --package-root <rby1_description 폴더> --output-dir <mjcf 폴더>
"""
import argparse
import logging
import os
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import trimesh

# URDF 메시 경로 접두사 (rby1_description 패키지 기준)
PACKAGE_URI_PREFIX = 'package://rby1_description/'

# 생성물 이름 (mjcf 폴더 기준)
ROBOT_MJCF_NAME = 'rby1_inspire.xml'
MESH_DIR_NAME = 'meshes'
CONVERTED_URDF_NAME = '_converted.urdf'

# 충돌 그룹: 로봇 geom 은 환경(테이블·블록·바닥)과만 충돌 (로봇끼리 회피는 제어기 몫)
ROBOT_CONTYPE = 2
ROBOT_CONAFFINITY = 1

# 손목 힘 센서 링크 → site 이름
FT_SENSOR_SITES = {'FT_sensor_R': 'right_ft_site', 'FT_sensor_L': 'left_ft_site'}

# 머리 D455 컬러 카메라: 장착 링크, MuJoCo 카메라 이름, 세로 화각 [deg] (640x480 fy 384.8 px)
# 광학 프레임(z 전방, y 아래) → MuJoCo 카메라(-z 전방, y 위): x 축 180° 회전
HEAD_CAMERA_BODY = 'camera_color_optical_frame'
HEAD_CAMERA_NAME = 'head_camera'
HEAD_CAMERA_FOVY_DEG = 63.9
HEAD_CAMERA_QUAT = '0 1 0 0'

# 베이스 앞뒤 이동 관절 (테이블에서 물러나기·다가가기용, 범위 [m])
BASE_JOINT_NAME = 'base_x'
BASE_JOINT_RANGE = '-0.5 0.5'

# 메시 색을 읽지 못할 때 기본 색
DEFAULT_MESH_RGBA = (0.7, 0.7, 0.7, 1.0)

# 관성 없는 링크의 밀도 [kg/m^3] (손 외피·손가락 평균)
LINK_DENSITY = 1000.0

logger = logging.getLogger('build_mjcf')


def convert_mesh(glb_path, stl_path):
    """GLB 메시를 하나로 합쳐 STL 로 저장하고 (대표 색 (r, g, b, a), 합친 메시) 를 반환한다."""
    mesh_scene = trimesh.load(glb_path, force='scene')
    merged_mesh = mesh_scene.to_geometry()
    merged_mesh.export(stl_path)

    # 면 색 평균을 대표 색으로 (색 정보가 없으면 기본 색)
    try:
        face_colors = merged_mesh.visual.to_color().face_colors
        mean_color = tuple(float(value) for value in np.mean(face_colors, axis=0) / 255.0)
    except Exception:
        mean_color = DEFAULT_MESH_RGBA
    return mean_color, merged_mesh


def convert_urdf_meshes(urdf_root, package_root, mesh_dir):
    """URDF 의 GLB 메시를 STL 로 바꾸고 경로를 메시 폴더 기준 파일명으로 고친다. 반환: ({STL 파일명: 색}, {STL 파일명: 메시})."""
    mesh_colors = {}
    converted_meshes = {}
    for mesh_element in urdf_root.iter('mesh'):
        mesh_uri = mesh_element.get('filename')
        if not mesh_uri.startswith(PACKAGE_URI_PREFIX):
            raise ValueError(f'지원하지 않는 메시 경로: {mesh_uri}')

        # 같은 메시는 한 번만 변환 (폴더 구분을 이름에 넣어 중복 방지)
        relative_path = mesh_uri[len(PACKAGE_URI_PREFIX):]
        stl_name = relative_path.replace('meshes/', '').replace('/', '_').rsplit('.', 1)[0] + '.stl'
        if stl_name not in mesh_colors:
            mesh_colors[stl_name], converted_meshes[stl_name] = convert_mesh(
                os.path.join(package_root, relative_path), os.path.join(mesh_dir, stl_name))
            logger.info(f'메시 변환: {relative_path} → {stl_name}')
        mesh_element.set('filename', stl_name)
    return mesh_colors, converted_meshes


def parse_origin(element):
    """URDF origin 요소 → 4x4 변환 행렬 (없으면 단위 행렬)."""
    origin = element.find('origin')
    if origin is None:
        return np.eye(4)
    xyz = [float(value) for value in origin.get('xyz', '0 0 0').split()]
    rpy = [float(value) for value in origin.get('rpy', '0 0 0').split()]
    transform = trimesh.transformations.euler_matrix(*rpy, axes='sxyz')
    transform[:3, 3] = xyz
    return transform


def add_missing_inertials(urdf_root, converted_meshes):
    """관성 없는 링크에 보이는 메시 볼록 껍질의 부피·밀도로 구한 질량·무게중심·관성을 넣는다."""
    for link in urdf_root.findall('link'):
        if link.find('inertial') is not None:
            continue

        # 링크 좌표로 옮긴 메시들의 볼록 껍질
        link_meshes = []
        for visual in link.findall('visual'):
            mesh_element = visual.find('geometry/mesh')
            if mesh_element is None:
                continue
            link_mesh = converted_meshes[mesh_element.get('filename')].copy()
            link_mesh.apply_transform(parse_origin(visual))
            link_meshes.append(link_mesh)
        if not link_meshes:
            continue
        link_hull = trimesh.util.concatenate(link_meshes).convex_hull
        link_hull.density = LINK_DENSITY

        # 관성 요소 추가 (무게중심 기준, 링크 축)
        inertia = link_hull.moment_inertia
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'origin', {'xyz': ' '.join(f'{value:.6f}' for value in link_hull.center_mass),
                                           'rpy': '0 0 0'})
        ET.SubElement(inertial, 'mass', {'value': f'{link_hull.mass:.6f}'})
        ET.SubElement(inertial, 'inertia', {
            'ixx': f'{inertia[0, 0]:.9f}', 'ixy': f'{inertia[0, 1]:.9f}', 'ixz': f'{inertia[0, 2]:.9f}',
            'iyy': f'{inertia[1, 1]:.9f}', 'iyz': f'{inertia[1, 2]:.9f}', 'izz': f'{inertia[2, 2]:.9f}'})
        logger.info(f'관성 추가: {link.get("name")} {link_hull.mass * 1000:.1f} g')


def add_mujoco_compiler_options(urdf_root):
    """URDF 에 MuJoCo 컴파일 옵션을 넣는다 (보이는 메시를 충돌에도 쓰고, 고정 링크를 몸체로 유지)."""
    mujoco_element = ET.SubElement(urdf_root, 'mujoco')
    ET.SubElement(mujoco_element, 'compiler', {
        'meshdir': MESH_DIR_NAME, 'discardvisual': 'false', 'fusestatic': 'false',
        'balanceinertia': 'true', 'strippath': 'false'})


def compute_floor_offset(robot_model):
    """영 자세에서 로봇 메시의 가장 낮은 점 높이 [m] 를 구한다 (바닥 위에 세울 때 올릴 양)."""
    robot_data = mujoco.MjData(robot_model)
    mujoco.mj_forward(robot_model, robot_data)
    lowest_height = np.inf
    for geom_index in range(robot_model.ngeom):
        mesh_index = robot_model.geom_dataid[geom_index]
        if robot_model.geom_type[geom_index] != mujoco.mjtGeom.mjGEOM_MESH or mesh_index < 0:
            continue

        # 메시 꼭짓점을 월드 좌표로 옮겨 최저 높이 갱신
        vertex_start = robot_model.mesh_vertadr[mesh_index]
        vertex_count = robot_model.mesh_vertnum[mesh_index]
        vertices = robot_model.mesh_vert[vertex_start:vertex_start + vertex_count]
        geom_rotation = robot_data.geom_xmat[geom_index].reshape(3, 3)
        world_vertices = vertices @ geom_rotation.T + robot_data.geom_xpos[geom_index]
        lowest_height = min(lowest_height, float(world_vertices[:, 2].min()))
    return lowest_height


def postprocess_robot_mjcf(mjcf_path, mesh_colors, floor_offset):
    """저장한 로봇 MJCF 에 메시 색·충돌 그룹·중력 보상·바닥 높이·힘 센서 site·머리 카메라를 넣는다."""
    mjcf_tree = ET.parse(mjcf_path)
    mjcf_root = mjcf_tree.getroot()

    # 메시 이름 → 파일명 (geom 은 메시 이름으로 참조)
    mesh_files = {mesh.get('name'): mesh.get('file') for mesh in mjcf_root.iter('mesh')}

    # 로봇 geom: 메시 색, 충돌 그룹
    for geom in mjcf_root.iter('geom'):
        mesh_file = mesh_files.get(geom.get('mesh'))
        rgba = mesh_colors.get(mesh_file, DEFAULT_MESH_RGBA)
        geom.set('rgba', ' '.join(f'{value:.3f}' for value in rgba))
        geom.set('contype', str(ROBOT_CONTYPE))
        geom.set('conaffinity', str(ROBOT_CONAFFINITY))

    # 로봇 몸체: 중력 보상 (관절 서보가 중력을 따로 버팀), 힘 센서 site
    worldbody = mjcf_root.find('worldbody')
    for body in worldbody.iter('body'):
        body.set('gravcomp', '1')
        site_name = FT_SENSOR_SITES.get(body.get('name'))
        if site_name:
            ET.SubElement(body, 'site', {'name': site_name, 'size': '0.005'})

    # 머리 카메라
    camera_body = worldbody.find(f".//body[@name='{HEAD_CAMERA_BODY}']")
    ET.SubElement(camera_body, 'camera', {
        'name': HEAD_CAMERA_NAME, 'quat': HEAD_CAMERA_QUAT, 'fovy': f'{HEAD_CAMERA_FOVY_DEG}'})

    # 최상위 몸체를 바닥 위로 올림
    root_bodies = worldbody.findall('body')
    for root_body in root_bodies:
        root_position = np.array([float(value) for value in root_body.get('pos', '0 0 0').split()])
        root_position[2] -= floor_offset
        root_body.set('pos', ' '.join(f'{value:.6f}' for value in root_position))

    # 최상위 몸체(베이스)에 앞뒤 슬라이드 관절 추가 (관성 바로 뒤)
    base_body = root_bodies[0]
    base_joint = ET.Element('joint', {'name': BASE_JOINT_NAME, 'type': 'slide', 'axis': '1 0 0', 'range': BASE_JOINT_RANGE})
    base_body.insert(1, base_joint)

    # 기존 손바닥 장착부에 RH56E2 손가락 기구학을 연결한다
    for side in ('left', 'right'):
        palm = mjcf_tree.find(f".//body[@name='{side}_hand_base']")
        for finger in palm.findall('body'):
            palm.remove(finger)
        ET.SubElement(palm, 'include', file=f'rh56e2_{side}.xml')

    ET.indent(mjcf_tree)
    mjcf_tree.write(mjcf_path, encoding='unicode')


def main():
    logging.basicConfig(level=logging.INFO, format='[%(name)s] %(message)s')
    parser = argparse.ArgumentParser(description='RB-Y1 + Inspire URDF → MuJoCo MJCF 변환')
    parser.add_argument('--urdf', required=True, help='rby1_inspire.urdf 경로')
    parser.add_argument('--package-root', required=True, help='rby1_description 패키지 폴더 (메시 기준)')
    parser.add_argument('--output-dir', required=True, help='MJCF 출력 폴더 (rby1_sim/mjcf)')
    arguments = parser.parse_args()

    # 출력 폴더 준비
    mesh_dir = os.path.join(arguments.output_dir, MESH_DIR_NAME)
    os.makedirs(mesh_dir, exist_ok=True)

    # URDF 메시 변환, 빠진 관성 추가, 컴파일 옵션 추가
    urdf_tree = ET.parse(arguments.urdf)
    urdf_root = urdf_tree.getroot()
    mesh_colors, converted_meshes = convert_urdf_meshes(urdf_root, arguments.package_root, mesh_dir)
    add_missing_inertials(urdf_root, converted_meshes)
    add_mujoco_compiler_options(urdf_root)
    converted_urdf_path = os.path.join(arguments.output_dir, CONVERTED_URDF_NAME)
    urdf_tree.write(converted_urdf_path, encoding='unicode')

    # MuJoCo 로 불러와 MJCF 저장 (임시 URDF 삭제)
    robot_model = mujoco.MjModel.from_xml_path(converted_urdf_path)
    mjcf_path = os.path.join(arguments.output_dir, ROBOT_MJCF_NAME)
    mujoco.mj_saveLastXML(mjcf_path, robot_model)
    os.remove(converted_urdf_path)
    logger.info(f'MJCF 저장: {mjcf_path} (몸체 {robot_model.nbody}, 관절 {robot_model.njnt}, geom {robot_model.ngeom})')

    # 후처리: 바닥 높이, 색, 충돌 그룹, 중력 보상, 힘 센서 site, 머리 카메라
    floor_offset = compute_floor_offset(robot_model)
    postprocess_robot_mjcf(mjcf_path, mesh_colors, floor_offset)
    logger.info(f'후처리 완료: 바닥 위로 {-floor_offset:.3f} m, 메시 {len(mesh_colors)}개')


if __name__ == '__main__':
    main()
