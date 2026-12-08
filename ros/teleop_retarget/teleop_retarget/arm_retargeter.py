"""사람 손목 포즈(몸통 기준) 변화량을 로봇 link_{side}_arm_6 목표 포즈(base 기준)로 옮긴다.

사람 몸통 좌표계(x 앞, y 왼쪽, z 위)는 로봇 base 좌표계와 축 방향이 같다고 보고, 동기화 시점 대비 변화량만 더한다.
  위치: 목표 = 로봇 기준 위치 + Σ 배율(손목 속도) × (걸러진 손목 위치의 프레임 간 변화량)
        배율은 손목이 느리면 precision_scale, 빠르면 position_scale (사이는 선형 보간)
  회전: 목표 = (걸러진 사람 현재 회전 × 사람 기준 회전⁻¹) × 로봇 기준 회전
위치는 MHR70(FAB) 손목, 회전은 FAH 손 키포인트로 구한다. 손이 안 보이면 회전은 유지하고, 다시 보이면 그 시점을 새 회전 기준으로 잡는다.
손가락을 쥐거나 펴는 동안(쥠 정도 변화 속도가 기준 이상)과 그 뒤 grasp_hold_duration 동안은 팔 위치·회전을 고정한다.
"""
import numpy as np
from scipy.spatial.transform import Rotation

# MHR70 관절 인덱스 (fab.metadata.mhr70)
MHR70_SHOULDER = {'left': 5, 'right': 6}
MHR70_HIP = {'left': 9, 'right': 10}
MHR70_WRIST = {'left': 62, 'right': 41}

# MANO 21점 인덱스 (손목, 검지 MCP, 중지 MCP, 새끼 MCP)
MANO_WRIST = 0
MANO_INDEX_MCP = 5
MANO_MIDDLE_MCP = 9
MANO_PINKY_MCP = 17


def normalize_vector(vector):
    """벡터를 단위 길이로 정규화한다."""
    return vector / np.linalg.norm(vector)


def compute_torso_frame(joints_3d):
    """MHR70 관절(카메라 좌표)로 몸통 좌표계(원점 = 어깨 중앙, 열 = x 앞 / y 왼쪽 / z 위)를 구한다."""
    left_shoulder = joints_3d[MHR70_SHOULDER['left']]
    right_shoulder = joints_3d[MHR70_SHOULDER['right']]
    shoulder_center = (left_shoulder + right_shoulder) / 2
    pelvis = (joints_3d[MHR70_HIP['left']] + joints_3d[MHR70_HIP['right']]) / 2

    # y: 오른쪽 어깨 → 왼쪽 어깨, z: 골반(두 엉덩이 중앙) → 어깨 중앙 (y 에 수직), x: 사람 정면
    y_axis = normalize_vector(left_shoulder - right_shoulder)
    up_vector = shoulder_center - pelvis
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

    def __init__(self, side, position_filter, rotation_filter, closure_filter,
                 position_scale=1.0, precision_scale=0.3, slow_speed=0.08, fast_speed=0.4, max_offset=0.4,
                 grasp_speed_threshold=0.8, grasp_hold_duration=0.3, logger=None):
        self._side = side
        self._logger = logger

        # 손목 위치·손 회전·손 쥠 정도 필터 (속도 적응형)
        self._position_filter = position_filter
        self._rotation_filter = rotation_filter
        self._closure_filter = closure_filter

        # 위치 배율 (빠를 때 / 느릴 때)과 배율 전환 손목 속도 [m/s], 기준점에서 최대 이동 거리 [m]
        self._position_scale = position_scale
        self._precision_scale = precision_scale
        self._slow_speed = slow_speed
        self._fast_speed = fast_speed
        self._max_offset = max_offset

        # 쥐기·펴기 판단 (쥠 정도 변화 속도 기준 [1/s], 변화가 멈춘 뒤 고정 유지 시간 [s])
        self._grasp_speed_threshold = grasp_speed_threshold
        self._grasp_hold_duration = grasp_hold_duration
        self._grasp_hold_until = 0.0
        self._is_grasp_holding = False

        # 동기화 기준 (위치: 로봇 기준 위치, 직전 걸러진 사람 손목 위치, 누적 이동량)
        self._robot_reference_position = None
        self._human_previous_position = None
        self._position_offset = np.zeros(3)

        # 동기화 기준 (회전, 손이 다시 보일 때마다 갱신)
        self._robot_reference_rotation = None
        self._human_reference_rotation = None

        # 마지막 목표
        self._target_position = None
        self._target_rotation = None

    @property
    def has_reference(self):
        return self._robot_reference_position is not None

    def reset_reference(self, robot_position, robot_quaternion, human_position, timestamp):
        """현재 로봇 팔 포즈와 사람 손목 위치를 새 기준으로 잡는다 (목표 = 현재 로봇 포즈에서 시작)."""
        self._robot_reference_position = np.asarray(robot_position, dtype=np.float64)
        self._target_position = self._robot_reference_position.copy()
        self._target_rotation = Rotation.from_quat(robot_quaternion)
        self._position_offset = np.zeros(3)

        # 위치 필터를 현재 사람 손목 위치로 초기화
        self._position_filter.reset()
        self._human_previous_position = self._position_filter.filter(human_position, timestamp)

        # 회전 기준은 손이 보일 때 잡음
        self.clear_rotation_reference()
        self.log(f'[{self._side}] 팔 기준 재설정: 로봇 {np.round(self._robot_reference_position, 3).tolist()}')

    def clear_rotation_reference(self):
        """회전 기준과 회전 필터를 비운다 (손이 다시 보이거나 고정이 풀리면 그 시점이 새 기준)."""
        self._human_reference_rotation = None
        self._rotation_filter.reset()

    def update_grasp_state(self, closure, timestamp):
        """손 쥠 정도(0 = 펼침, 1 = 쥠)를 거르고, 변화 속도가 기준 이상이면 팔 고정 시간을 연장한다."""
        self._closure_filter.filter([closure], timestamp)
        if self._closure_filter.speed > self._grasp_speed_threshold:
            self._grasp_hold_until = timestamp + self._grasp_hold_duration

    def compute_position_scale(self, wrist_speed):
        """손목 속도 [m/s] → 위치 배율 (slow_speed 이하 precision_scale, fast_speed 이상 position_scale)."""
        blend = np.clip((wrist_speed - self._slow_speed) / (self._fast_speed - self._slow_speed), 0.0, 1.0)
        return self._precision_scale + blend * (self._position_scale - self._precision_scale)

    def compute_target(self, human_position, human_rotation_matrix, timestamp):
        """사람 손목 위치와 손 회전(몸통 기준, 없으면 None), 영상 시각[s] → (목표 위치, 목표 쿼터니언 xyzw)."""
        # 손목 위치 필터링 후 직전 대비 변화량
        filtered_position = self._position_filter.filter(human_position, timestamp)
        position_delta = filtered_position - self._human_previous_position
        self._human_previous_position = filtered_position

        # 쥐기·펴기 중 고정 상태 전환 로그
        is_grasp_holding = timestamp < self._grasp_hold_until
        if is_grasp_holding != self._is_grasp_holding:
            self.log(f'[{self._side}] 손 쥠 변화 → 팔 {"고정" if is_grasp_holding else "고정 해제"}')
            self._is_grasp_holding = is_grasp_holding

        # 위치: 고정 중이 아니면 속도별 배율로 변화량 누적, 기준점에서 max_offset 이내로 제한
        if not is_grasp_holding:
            position_offset = self._position_offset + self.compute_position_scale(
                self._position_filter.speed) * position_delta
            offset_norm = np.linalg.norm(position_offset)
            if offset_norm > self._max_offset:
                position_offset = position_offset * (self._max_offset / offset_norm)
            self._position_offset = position_offset
        self._target_position = self._robot_reference_position + self._position_offset

        # 회전: 고정 중이거나 손이 안 보이면 마지막 목표 회전 유지, 아니면 걸러진 회전의 기준 대비 변화량 적용
        if is_grasp_holding or human_rotation_matrix is None:
            self.clear_rotation_reference()
        else:
            human_rotation = self._rotation_filter.filter(Rotation.from_matrix(human_rotation_matrix), timestamp)
            if self._human_reference_rotation is None:
                self._human_reference_rotation = human_rotation
                self._robot_reference_rotation = self._target_rotation
            self._target_rotation = human_rotation * self._human_reference_rotation.inv() * self._robot_reference_rotation
        return self._target_position.copy(), self._target_rotation.as_quat()

    def log(self, message):
        if self._logger:
            self._logger.info(message)
