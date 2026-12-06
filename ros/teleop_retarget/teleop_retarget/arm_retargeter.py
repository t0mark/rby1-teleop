"""사람 손목 포즈(몸통 기준) 변화량을 로봇 link_{side}_arm_6 목표 포즈(base 기준)로 옮긴다.

사람 몸통 좌표계(x 앞, y 왼쪽, z 위)는 로봇 base 좌표계와 축 방향이 같다고 보고, 동기화 시점 대비 변화량만 더한다.
  위치: 목표 = 로봇 기준 위치 + 배율 × (사람 현재 위치 - 사람 기준 위치)
  회전: 목표 = (사람 현재 회전 × 사람 기준 회전⁻¹) × 로봇 기준 회전
위치는 SMPL-X 손목, 회전은 WiLoR 손 키포인트로 구한다. 손이 안 보이면 회전은 유지하고, 다시 보이면 그 시점을 새 회전 기준으로 잡는다.
목표 위치·회전은 One Euro 필터로 떨림을 거른다 (기준 재설정 시 로봇 기준 포즈에서 다시 시작).
"""
import numpy as np
from scipy.spatial.transform import Rotation

from teleop_retarget.one_euro_filter import OneEuroFilter, QuaternionOneEuroFilter

# SMPL-X 관절 인덱스
SMPLX_PELVIS = 0
SMPLX_SHOULDER = {'left': 16, 'right': 17}
SMPLX_WRIST = {'left': 20, 'right': 21}

# MANO 21점 인덱스 (손목, 검지 MCP, 중지 MCP, 새끼 MCP)
MANO_WRIST = 0
MANO_INDEX_MCP = 5
MANO_MIDDLE_MCP = 9
MANO_PINKY_MCP = 17


def normalize_vector(vector):
    """벡터를 단위 길이로 정규화한다."""
    return vector / np.linalg.norm(vector)


def compute_torso_frame(joints_3d):
    """SMPL-X 관절(카메라 좌표)로 몸통 좌표계(원점 = 어깨 중앙, 열 = x 앞 / y 왼쪽 / z 위)를 구한다."""
    left_shoulder = joints_3d[SMPLX_SHOULDER['left']]
    right_shoulder = joints_3d[SMPLX_SHOULDER['right']]
    shoulder_center = (left_shoulder + right_shoulder) / 2

    # y: 오른쪽 어깨 → 왼쪽 어깨, z: 골반 → 어깨 중앙 (y 에 수직), x: 사람 정면
    y_axis = normalize_vector(left_shoulder - right_shoulder)
    up_vector = shoulder_center - joints_3d[SMPLX_PELVIS]
    z_axis = normalize_vector(up_vector - np.dot(up_vector, y_axis) * y_axis)
    x_axis = np.cross(y_axis, z_axis)
    return shoulder_center, np.stack([x_axis, y_axis, z_axis], axis=1)


def compute_hand_rotation(keypoints_3d):
    """손 21점(카메라 좌표)으로 손 좌표계 회전 행렬(x = 손목→중지 MCP, z = 손바닥 법선)을 구한다."""
    finger_direction = keypoints_3d[MANO_MIDDLE_MCP] - keypoints_3d[MANO_WRIST]
    palm_width_direction = keypoints_3d[MANO_INDEX_MCP] - keypoints_3d[MANO_PINKY_MCP]

    x_axis = normalize_vector(finger_direction)
    z_axis = normalize_vector(np.cross(x_axis, palm_width_direction))
    y_axis = np.cross(z_axis, x_axis)
    return np.stack([x_axis, y_axis, z_axis], axis=1)


class ArmRetargeter:
    """한 팔의 동기화 기준(로봇/사람)을 유지하며 사람 손목 포즈 → 로봇 팔 끝단 목표 포즈를 계산한다."""

    def __init__(self, side, position_scale=1.0, max_offset=0.4, position_filter_params=(1.0, 0.0, 1.0),
                 rotation_filter_params=(1.0, 0.0, 1.0), logger=None):
        """*_filter_params: One Euro (min_cutoff [Hz], beta, derivative_cutoff [Hz])."""
        self._side = side
        self._position_scale = position_scale
        self._max_offset = max_offset
        self._logger = logger

        # 목표 위치·회전 One Euro 필터
        self._position_filter = OneEuroFilter(*position_filter_params)
        self._rotation_filter = QuaternionOneEuroFilter(*rotation_filter_params)

        # 동기화 기준 (위치)
        self._robot_reference_position = None
        self._human_reference_position = None

        # 동기화 기준 (회전, 손이 다시 보일 때마다 갱신)
        self._robot_reference_rotation = None
        self._human_reference_rotation = None

        # 마지막 목표 (필터 출력)
        self._target_position = None
        self._target_rotation = None

    @property
    def has_reference(self):
        return self._robot_reference_position is not None

    def reset_reference(self, robot_position, robot_quaternion, human_position, timestamp):
        """현재 로봇 팔 포즈와 사람 손목 위치를 새 기준으로 잡는다 (목표·필터 = 현재 로봇 포즈에서 시작, timestamp [s])."""
        self._robot_reference_position = np.asarray(robot_position, dtype=np.float64)
        self._human_reference_position = np.asarray(human_position, dtype=np.float64)
        self._target_position = self._robot_reference_position.copy()
        self._target_rotation = Rotation.from_quat(robot_quaternion)
        self._position_filter.reset(self._target_position, timestamp)
        self._rotation_filter.reset(self._target_rotation.as_quat(), timestamp)

        # 회전 기준은 손이 보일 때 잡음
        self._robot_reference_rotation = None
        self._human_reference_rotation = None
        self.log(f'[{self._side}] 팔 기준 재설정: 로봇 {np.round(self._robot_reference_position, 3).tolist()}')

    def clear_rotation_reference(self):
        """손이 안 보일 때 회전 기준을 비운다 (다시 보이면 그 시점이 새 기준)."""
        self._human_reference_rotation = None

    def compute_target(self, human_position, human_rotation_matrix, timestamp):
        """사람 손목 위치와 손 회전(몸통 기준, 없으면 None), 영상 시각 [s] → (목표 위치, 목표 쿼터니언 xyzw)."""
        # 위치: 기준 대비 변화량 × 배율, 기준점에서 max_offset 이내로 제한
        offset = self._position_scale * (np.asarray(human_position) - self._human_reference_position)
        offset_norm = np.linalg.norm(offset)
        if offset_norm > self._max_offset:
            offset = offset * (self._max_offset / offset_norm)
        desired_position = self._robot_reference_position + offset

        # 회전: 손이 보이면 기준 대비 회전 변화량 적용, 안 보이면 마지막 목표 회전 유지
        desired_rotation = self._target_rotation
        if human_rotation_matrix is not None:
            human_rotation = Rotation.from_matrix(human_rotation_matrix)
            if self._human_reference_rotation is None:
                self._human_reference_rotation = human_rotation
                self._robot_reference_rotation = self._target_rotation
            desired_rotation = human_rotation * self._human_reference_rotation.inv() * self._robot_reference_rotation

        # One Euro 필터 (위치, 회전)
        self._target_position = self._position_filter.filter(desired_position, timestamp)
        self._target_rotation = Rotation.from_quat(self._rotation_filter.filter(desired_rotation.as_quat(), timestamp))
        return self._target_position.copy(), self._target_rotation.as_quat()

    def log(self, message):
        if self._logger:
            self._logger.info(message)
