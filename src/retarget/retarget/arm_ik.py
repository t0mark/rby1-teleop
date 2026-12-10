"""RBY1 팔 해석적 IK: 몸통 좌표계의 사람 상완·전완 벡터와 손 회전 → 팔 7관절각 (반복 계산·이전 자세 없이 매 프레임 직접 계산).

팔 구조 (link_torso_5 기준, 모든 관절 원점 회전 0):
  어깨 arm_0(x축 기준 α 기울어진 y축) → arm_1(x) → arm_2(z) : 세 축이 어깨 중심에서 만남
  팔꿈치 arm_3(y), 원점 = 어깨 중심 + e (link_2 좌표)
  손목 arm_4(z) → arm_5(y) → arm_6(z) : 세 축이 손목 중심(팔꿈치 + w, link_3 좌표)에서 만남
계산 순서 (손 위치 우선, 팔꿈치는 비슷하게만):
  1. 손목 목표: 사람 어깨 → 손목 벡터(상완 + 전완)를 로봇/사람 팔 길이 비율로 맞춘 로봇 어깨 중심 기준 위치
  2. 팔꿈치: 로봇 어깨 → 손목 거리가 목표 거리가 되는 arm_3 각
  3. 어깨: 로봇 어깨 → 손목 방향을 목표 방향에, 팔꿈치 축을 사람 팔꿈치 축(전완×상완, 팔이 곧으면 손바닥 폭×전완 쪽)에
     맞추는 회전을 arm_0·1·2 로 분해 (손목 위치를 지키며 팔꿈치가 도는 각만 사람에 맞춤)
  4. 손목: 손 회전 전체를 arm_4·5·6 (z-y-z) 으로 분해 (arm_5 ≈ 0 근처에서는 같은 손 회전에도 arm_4·arm_6 이 크게 바뀜)
관절 한계를 넘으면 자르므로 그때는 손 위치·회전이 목표와 달라진다.
"""
import numpy as np
import pinocchio as pin

# 로봇 몸통 링크 (사람 몸통 좌표계와 대응)
TORSO_LINK_NAME = 'link_torso_5'

# ready 자세 관절각 [deg] (robot_control ready pose 와 동일, 토르소는 고정)
READY_JOINT_DEGREES = {
    **{f'torso_{index}': angle for index, angle in enumerate([0.0, 45.0, -80.0, 45.0, 0.0, 0.0])},
    **{f'right_arm_{index}': angle for index, angle in enumerate([0.0, -15.0, 0.0, -120.0, 0.0, 30.0, 0.0])},
    **{f'left_arm_{index}': angle for index, angle in enumerate([0.0, 15.0, 0.0, -120.0, 0.0, 30.0, 0.0])},
}

# 팔 관절 개수, 로봇 손 손가락 뿌리 링크 (사람 검지·중지·새끼 MCP 대응)
ARM_JOINT_COUNT = 7
ROBOT_HAND_LINK_NAMES = {'index': '{side}_index_proximal', 'middle': '{side}_middle_proximal',
                         'pinky': '{side}_little_proximal'}

# link_2 의 y 축 (팔꿈치 회전축)
LINK_Y_AXIS = np.array([0.0, 1.0, 0.0])

# 각도 감기 중심 (±180° 경계를 사람이 갈 수 없는 자세로 보냄): arm_0 은 앞(-)·뒤(+) 들기 중간
SHOULDER_PITCH_WRAP_CENTER = np.deg2rad(-60.0)

# 손목 z-y-z 분해: 특이 자세 판단 sin(arm_5) 기준, 두 해 중 고를 때 관절 한계 초과 [rad] 가중치
WRIST_SINGULAR_SINE = 1e-6
WRIST_LIMIT_VIOLATION_WEIGHT = 10.0


def normalize_vector(vector):
    """벡터를 단위 길이로 정규화한다."""
    return vector / np.linalg.norm(vector)


def rotation_x(angle):
    """x 축 회전 행렬."""
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]])


def rotation_y(angle):
    """y 축 회전 행렬."""
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array([[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]])


def rotation_z(angle):
    """z 축 회전 행렬."""
    cosine, sine = np.cos(angle), np.sin(angle)
    return np.array([[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])


def wrap_angle(angle, center=0.0):
    """각도를 [center - π, center + π) 로 감는다."""
    return (angle - center + np.pi) % (2.0 * np.pi) - np.pi + center


def compute_hand_rotation(wrist, index_mcp, middle_mcp, pinky_mcp):
    """손목·검지/중지/새끼 뿌리 위치 → 손 회전 행렬 (x = 손목→중지 뿌리, y = 손바닥 폭, z = 손바닥 법선)."""
    x_axis = normalize_vector(middle_mcp - wrist)
    z_axis = normalize_vector(np.cross(x_axis, index_mcp - pinky_mcp))
    y_axis = np.cross(z_axis, x_axis)
    return np.stack([x_axis, y_axis, z_axis], axis=1)


class RobotArmIk:
    """RBY1 URDF 에서 팔 기하(어깨 축 기울기, 팔꿈치·손목 오프셋, 손 좌표계)를 읽고 해석적으로 팔 관절각을 계산한다."""

    def __init__(self, urdf_path, straight_elbow_bend_range=(5.0, 30.0), logger=None):
        self._logger = logger

        # 팔꿈치 축 기준 전환 굽힘 범위 [rad]: 하한 이하 = 손바닥 폭×전완 방향, 상한 이상 = 실제 굽힘 면
        self._straight_elbow_bend_range = np.deg2rad(straight_elbow_bend_range)

        # URDF 모델 로드, ready 자세 관절 상태
        self._model = pin.buildModelFromUrdf(urdf_path)
        self._data = self._model.createData()
        self._ready_q = pin.neutral(self._model)
        for joint_name, angle_degree in READY_JOINT_DEGREES.items():
            self._ready_q[self.joint_q_index(joint_name)] = np.deg2rad(angle_degree)
        self._torso_frame_id = self._model.getFrameId(TORSO_LINK_NAME)

        # 팔별 기하 상수
        self._arm_joint_names = {}
        self._arm_q_indices = {}
        self._arm_lower_limits = {}
        self._arm_upper_limits = {}
        self._shoulder_tilt_angles = {}
        self._elbow_offsets = {}
        self._wrist_offsets = {}
        self._straight_elbow_angles = {}
        self._arm_lengths = {}
        self._hand_in_flange_rotations = {}
        for side in ('left', 'right'):
            self.load_arm_geometry(side)

    def joint_q_index(self, joint_name):
        """관절 이름 → 모델 q 인덱스."""
        return self._model.joints[self._model.getJointId(joint_name)].idx_q

    def arm_joint_names(self, side):
        """팔 7관절 이름 목록."""
        return list(self._arm_joint_names[side])

    def load_arm_geometry(self, side):
        """URDF 모델에서 한 팔의 관절 한계, 어깨 축 기울기, 팔꿈치·손목 오프셋, 팔 길이, 손 좌표계를 구한다."""
        joint_names = [f'{side}_arm_{index}' for index in range(ARM_JOINT_COUNT)]
        joint_ids = [self._model.getJointId(joint_name) for joint_name in joint_names]
        self._arm_joint_names[side] = joint_names
        self._arm_q_indices[side] = np.array([self._model.joints[joint_id].idx_q for joint_id in joint_ids])
        self._arm_lower_limits[side] = self._model.lowerPositionLimit[self._arm_q_indices[side]].copy()
        self._arm_upper_limits[side] = self._model.upperPositionLimit[self._arm_q_indices[side]].copy()

        # arm_0 회전축 (몸통 좌표): arm_0 만 돌린 자세와 ready 자세의 상대 회전에서 구함, x 축 기준 기울기 α
        probe_angle = 0.5
        probe_q = self._ready_q.copy()
        probe_q[self._arm_q_indices[side][0]] = 0.0
        pin.forwardKinematics(self._model, self._data, probe_q)
        torso_rotation = self._data.oMi[self._model.getJointId('torso_5')].rotation.copy()
        shoulder_rotation_zero = self._data.oMi[joint_ids[0]].rotation.copy()
        probe_q[self._arm_q_indices[side][0]] = probe_angle
        pin.forwardKinematics(self._model, self._data, probe_q)
        shoulder_rotation_probe = self._data.oMi[joint_ids[0]].rotation.copy()
        shoulder_axis = torso_rotation.T @ (pin.log3(shoulder_rotation_probe @ shoulder_rotation_zero.T) / probe_angle)
        self._shoulder_tilt_angles[side] = float(np.arctan2(shoulder_axis[2], shoulder_axis[1]))

        # 팔꿈치 원점(link_2 좌표), 손목 중심(link_3 좌표), 팔이 곧게 펴지는 arm_3 각, 팔 길이(어깨 → 손목 최대 거리)
        elbow_offset = self._model.jointPlacements[joint_ids[3]].translation.copy()
        wrist_offset = self._model.jointPlacements[joint_ids[4]].translation.copy()
        self._elbow_offsets[side] = elbow_offset
        self._wrist_offsets[side] = wrist_offset
        self._straight_elbow_angles[side] = float(np.arctan2(
            elbow_offset[0] * wrist_offset[2] - elbow_offset[2] * wrist_offset[0],
            elbow_offset[0] * wrist_offset[0] + elbow_offset[2] * wrist_offset[2]))
        self._arm_lengths[side] = float(np.linalg.norm(
            elbow_offset + rotation_y(self._straight_elbow_angles[side]) @ wrist_offset))

        # flange(link_arm_6) 기준 로봇 손 좌표계 (손가락 뿌리 링크 위치로 사람 손과 같은 방식)
        pin.framesForwardKinematics(self._model, self._data, self._ready_q)
        flange_placement = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_6')]
        finger_positions = {
            finger: flange_placement.actInv(
                self._data.oMf[self._model.getFrameId(link_name.format(side=side))]).translation
            for finger, link_name in ROBOT_HAND_LINK_NAMES.items()}
        self._hand_in_flange_rotations[side] = compute_hand_rotation(
            np.zeros(3), finger_positions['index'], finger_positions['middle'], finger_positions['pinky'])

        self.log(f'[{side}] 팔 기하: 어깨 축 기울기 {np.rad2deg(self._shoulder_tilt_angles[side]):.1f}°, '
                 f'상완 {np.linalg.norm(elbow_offset):.3f} m, 전완 {np.linalg.norm(wrist_offset):.3f} m, '
                 f'곧은 팔꿈치 {np.rad2deg(self._straight_elbow_angles[side]):.1f}°, '
                 f'어깨 → 손목 최대 {self._arm_lengths[side]:.3f} m')

    def compute_wrist_target(self, side, upper_arm_vector, forearm_vector):
        """사람 상완·전완 벡터(몸통 좌표) → 로봇 어깨 중심 기준 손목 중심 목표 [m] (팔 길이 비율로 맞춤)."""
        human_arm_length = np.linalg.norm(upper_arm_vector) + np.linalg.norm(forearm_vector)
        return (upper_arm_vector + forearm_vector) * (self._arm_lengths[side] / human_arm_length)

    def solve(self, side, upper_arm_vector, forearm_vector, hand_rotation):
        """몸통 좌표계 사람 상완·전완 벡터와 손 회전 → 팔 7관절각 [rad] (관절 한계로 자름)."""
        lower_limits = self._arm_lower_limits[side]
        upper_limits = self._arm_upper_limits[side]
        elbow_offset = self._elbow_offsets[side]
        wrist_offset = self._wrist_offsets[side]

        # 1. 손목 목표 거리·방향 (로봇 어깨 중심 기준)
        wrist_target = self.compute_wrist_target(side, upper_arm_vector, forearm_vector)
        wrist_distance = np.linalg.norm(wrist_target)
        wrist_direction = wrist_target / wrist_distance

        # 2. 팔꿈치: |e + Ry(arm_3)·w| = 손목 거리 (곧은 각에서 굽힘 쪽으로)
        bend_cosine = (wrist_distance ** 2 - elbow_offset @ elbow_offset - wrist_offset @ wrist_offset
                       - 2.0 * elbow_offset[1] * wrist_offset[1]) / (
            2.0 * np.hypot(elbow_offset[0] * wrist_offset[0] + elbow_offset[2] * wrist_offset[2],
                           elbow_offset[0] * wrist_offset[2] - elbow_offset[2] * wrist_offset[0]))
        elbow_angle = self._straight_elbow_angles[side] - np.arccos(np.clip(bend_cosine, -1.0, 1.0))
        elbow_angle = np.clip(elbow_angle, lower_limits[3], upper_limits[3])

        # 3-1. 팔꿈치 축 목표: 굽힘 면 법선(전완×상완)과 곧은 팔 기준(손바닥 폭×전완)을 굽힘각으로 부드럽게 섞고 손목 방향에 수직으로
        upper_arm_direction = normalize_vector(upper_arm_vector)
        forearm_direction = normalize_vector(forearm_vector)
        bend_angle = np.arccos(np.clip(np.dot(upper_arm_direction, forearm_direction), -1.0, 1.0))
        lower_bend, upper_bend = self._straight_elbow_bend_range
        bend_ratio = np.clip((bend_angle - lower_bend) / (upper_bend - lower_bend), 0.0, 1.0)
        bend_weight = bend_ratio * bend_ratio * (3.0 - 2.0 * bend_ratio)
        bend_plane_normal = np.cross(forearm_direction, upper_arm_direction)
        straight_reference = np.cross(hand_rotation[:, 1], forearm_direction)
        elbow_axis = (1.0 - bend_weight) * normalize_vector(straight_reference)
        if bend_weight > 0.0:
            elbow_axis = elbow_axis + bend_weight * normalize_vector(bend_plane_normal)
        elbow_axis = elbow_axis - np.dot(elbow_axis, wrist_direction) * wrist_direction
        if np.linalg.norm(elbow_axis) < 1e-6:
            elbow_axis = np.cross(wrist_direction, np.array([1.0, 0.0, 0.0]))
        elbow_axis = normalize_vector(elbow_axis)

        # 3-2. 어깨 회전: link_2 의 (어깨 → 손목 방향, y 축) → 목표 (손목 방향, 팔꿈치 축)
        arm_direction = normalize_vector(elbow_offset + rotation_y(elbow_angle) @ wrist_offset)
        link_y_axis = normalize_vector(LINK_Y_AXIS - np.dot(LINK_Y_AXIS, arm_direction) * arm_direction)
        link_frame = np.stack([arm_direction, link_y_axis, np.cross(arm_direction, link_y_axis)], axis=1)
        target_frame = np.stack(
            [wrist_direction, elbow_axis, np.cross(wrist_direction, elbow_axis)], axis=1)
        shoulder_rotation = target_frame @ link_frame.T

        # 3-3. 어깨 3관절 분해: Rx(α)ᵀ·R = Ry(arm_0)·Rx(arm_1 - α)·Rz(arm_2), cos(arm_1 - α) ≥ 0 갈래
        tilt_angle = self._shoulder_tilt_angles[side]
        untilted_rotation = rotation_x(tilt_angle).T @ shoulder_rotation
        shoulder_pitch = wrap_angle(
            np.arctan2(untilted_rotation[0, 2], untilted_rotation[2, 2]), SHOULDER_PITCH_WRAP_CENTER)
        shoulder_roll = np.arctan2(-untilted_rotation[1, 2], np.hypot(untilted_rotation[1, 0], untilted_rotation[1, 1]))
        shoulder_yaw = np.arctan2(untilted_rotation[1, 0], untilted_rotation[1, 1])
        shoulder_angles = np.array([shoulder_pitch, shoulder_roll + tilt_angle, shoulder_yaw])
        shoulder_angles = np.clip(shoulder_angles, lower_limits[:3], upper_limits[:3])

        # 4-1. 손목 기준(link_3) flange 목표 회전: 실제 어깨·팔꿈치 관절각으로 다시 계산한 link_3 회전 기준
        link3_rotation = (rotation_x(tilt_angle) @ rotation_y(shoulder_angles[0]) @ rotation_x(-tilt_angle)
                          @ rotation_x(shoulder_angles[1]) @ rotation_z(shoulder_angles[2]) @ rotation_y(elbow_angle))
        flange_in_link3 = link3_rotation.T @ hand_rotation @ self._hand_in_flange_rotations[side].T

        # 4-2. 손목 3관절 (z-y-z 분해)
        wrist_angles = self.decompose_wrist_rotation(side, flange_in_link3)

        joint_angles = np.concatenate([shoulder_angles, [elbow_angle], wrist_angles])
        return np.clip(joint_angles, lower_limits, upper_limits)

    def decompose_wrist_rotation(self, side, flange_in_link3):
        """link_3 기준 flange 회전 = Rz(arm_4)·Ry(arm_5)·Rz(arm_6) 의 두 해 중 관절 한계 안, arm_4·arm_6 이 0 에 가까운 해 [rad]."""
        lower_limits = self._arm_lower_limits[side][4:]
        upper_limits = self._arm_upper_limits[side][4:]
        rotation = flange_in_link3

        # 특이 자세(arm_5 = 0, arm_4·arm_6 같은 축): arm_4 = 0, arm_6 이 z 회전 전부
        wrist_pitch_sine = np.hypot(rotation[0, 2], rotation[1, 2])
        if wrist_pitch_sine < WRIST_SINGULAR_SINE:
            return np.array([0.0, 0.0, np.arctan2(rotation[1, 0], rotation[0, 0])])

        # 두 해: (arm_4, arm_5, arm_6), (arm_4 + π, -arm_5, arm_6 + π)
        wrist_roll = np.arctan2(rotation[1, 2], rotation[0, 2])
        wrist_pitch = np.arctan2(wrist_pitch_sine, rotation[2, 2])
        flange_roll = np.arctan2(rotation[2, 1], -rotation[2, 0])
        candidates = [np.array([wrist_roll, wrist_pitch, flange_roll]),
                      np.array([wrap_angle(wrist_roll + np.pi), -wrist_pitch, wrap_angle(flange_roll + np.pi)])]

        # 관절 한계 초과량이 작고 arm_4·arm_6 이 0 에 가까운 해 선택
        candidate_costs = [
            WRIST_LIMIT_VIOLATION_WEIGHT * np.sum(np.maximum(lower_limits - angles, 0.0)
                                                  + np.maximum(angles - upper_limits, 0.0))
            + abs(angles[0]) + abs(angles[2])
            for angles in candidates]
        return candidates[int(np.argmin(candidate_costs))]

    def compute_pose_error(self, side, joint_angles, upper_arm_vector, forearm_vector, hand_rotation):
        """관절각 FK 와 목표 비교: {손목 위치 오차 [m], 상완·전완 방향 차, 손가락·손바닥 법선 방향 오차 [rad]} (검증·로그용)."""
        q = self._ready_q.copy()
        q[self._arm_q_indices[side]] = joint_angles
        pin.framesForwardKinematics(self._model, self._data, q)
        torso_rotation = self._data.oMf[self._torso_frame_id].rotation
        shoulder = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_0')].translation
        elbow = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_3')].translation
        flange = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_6')]

        # 몸통 좌표계 로봇 손목 위치(어깨 기준), 상완·전완 방향과 손 좌표계
        robot_wrist = torso_rotation.T @ (flange.translation - shoulder)
        robot_upper_arm = torso_rotation.T @ normalize_vector(elbow - shoulder)
        robot_forearm = torso_rotation.T @ normalize_vector(flange.translation - elbow)
        robot_hand = torso_rotation.T @ flange.rotation @ self._hand_in_flange_rotations[side]
        wrist_target = self.compute_wrist_target(side, upper_arm_vector, forearm_vector)
        return {
            'hand_position': float(np.linalg.norm(robot_wrist - wrist_target)),
            'upper_arm': float(np.arccos(np.clip(np.dot(robot_upper_arm, normalize_vector(upper_arm_vector)), -1.0, 1.0))),
            'forearm': float(np.arccos(np.clip(np.dot(robot_forearm, normalize_vector(forearm_vector)), -1.0, 1.0))),
            'finger': float(np.arccos(np.clip(np.dot(robot_hand[:, 0], hand_rotation[:, 0]), -1.0, 1.0))),
            'palm': float(np.arccos(np.clip(np.dot(robot_hand[:, 2], hand_rotation[:, 2]), -1.0, 1.0))),
        }

    def log(self, message):
        if self._logger:
            self._logger.info(message)
