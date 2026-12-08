"""RBY1 팔 해석적 IK: 몸통 좌표계의 상완·전완 방향과 손 회전 → 팔 7관절각 (반복 계산·이전 자세 없이 매 프레임 직접 계산).

팔 구조 (link_torso_5 기준, 모든 관절 원점 회전 0):
  어깨 arm_0(x축 기준 α 기울어진 y축) → arm_1(x) → arm_2(z) : 세 축이 어깨 중심에서 만남
  팔꿈치 arm_3(y), 원점 = 어깨 중심 + e (link_2 좌표)
  손목 arm_4(z) → arm_5(y) → arm_6(z) : 세 축이 손목 중심(팔꿈치 + w, link_3 좌표)에서 만남
계산 순서:
  1. 팔꿈치: 사람 팔꿈치 굽힘각 θ → arm_3 = (로봇이 곧게 펴진 각) - θ
  2. 어깨: 상완 방향 u 와 팔꿈치 축(전완×상완 방향, 팔이 곧으면 손바닥 폭×전완 방향 쪽)으로 어깨 회전을 만들고 arm_0·1·2 로 분해
     (팔이 곧을 때 비틀기는 어깨가 맡고 손목은 중립에 둔다)
  3. 손목: arm_6 은 arm_5 축이 손바닥 폭 방향이 되는 각으로 고정, arm_4 = 손바닥 폭 방향의 전완 비틀기, arm_5 = 손목 위아래 꺾기
     (손목 좌우 꺾기는 축이 없어 따라 하지 않는다)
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

# 손목 비틀기 중립 자세 (상완 아래, 전완 앞, 엄지 위·손가락 앞): 손목·검지/중지/새끼 뿌리 위치
NEUTRAL_UPPER_ARM_DIRECTION = np.array([0.0, 0.0, -1.0])
NEUTRAL_FOREARM_DIRECTION = np.array([1.0, 0.0, 0.0])
NEUTRAL_HAND_POINTS = {'wrist': np.zeros(3), 'index': np.array([1.0, 0.0, 0.3]),
                       'middle': np.array([1.0, 0.0, 0.0]), 'pinky': np.array([1.0, 0.0, -0.3])}

# 손바닥 아래 자세 (엄지가 몸 안쪽): 팔별 검지 뿌리 위치 (arm_4 = 0° 가 되도록 arm_6 고정각 선택)
PALM_DOWN_INDEX_POINTS = {'right': np.array([1.0, 0.3, 0.0]), 'left': np.array([1.0, -0.3, 0.0])}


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
        self._hand_in_flange_rotations = {}
        self._wrist_fixed_roll_angles = {}
        self._neutral_wrist_roll_angles = {}
        for side in ('left', 'right'):
            self.load_arm_geometry(side)

    def joint_q_index(self, joint_name):
        """관절 이름 → 모델 q 인덱스."""
        return self._model.joints[self._model.getJointId(joint_name)].idx_q

    def arm_joint_names(self, side):
        """팔 7관절 이름 목록."""
        return list(self._arm_joint_names[side])

    def load_arm_geometry(self, side):
        """URDF 모델에서 한 팔의 관절 한계, 어깨 축 기울기, 팔꿈치·손목 오프셋, 손 좌표계, 손목 고정 roll 을 구한다."""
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

        # 팔꿈치 원점(link_2 좌표), 손목 중심(link_3 좌표), 팔이 곧게 펴지는 arm_3 각
        elbow_offset = self._model.jointPlacements[joint_ids[3]].translation.copy()
        wrist_offset = self._model.jointPlacements[joint_ids[4]].translation.copy()
        self._elbow_offsets[side] = elbow_offset
        self._wrist_offsets[side] = wrist_offset
        self._straight_elbow_angles[side] = float(np.arctan2(
            elbow_offset[0] * wrist_offset[2] - elbow_offset[2] * wrist_offset[0],
            elbow_offset[0] * wrist_offset[0] + elbow_offset[2] * wrist_offset[2]))

        # flange(link_arm_6) 기준 로봇 손 좌표계 (손가락 뿌리 링크 위치로 사람 손과 같은 방식)
        pin.framesForwardKinematics(self._model, self._data, self._ready_q)
        flange_placement = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_6')]
        finger_positions = {
            finger: flange_placement.actInv(
                self._data.oMf[self._model.getFrameId(link_name.format(side=side))]).translation
            for finger, link_name in ROBOT_HAND_LINK_NAMES.items()}
        hand_in_flange = compute_hand_rotation(
            np.zeros(3), finger_positions['index'], finger_positions['middle'], finger_positions['pinky'])
        self._hand_in_flange_rotations[side] = hand_in_flange

        # 중립(엄지 위)·손바닥 아래 자세 손 회전
        neutral_hand = compute_hand_rotation(
            NEUTRAL_HAND_POINTS['wrist'], NEUTRAL_HAND_POINTS['index'], NEUTRAL_HAND_POINTS['middle'],
            NEUTRAL_HAND_POINTS['pinky'])
        palm_down_index = PALM_DOWN_INDEX_POINTS[side]
        palm_down_hand = compute_hand_rotation(
            NEUTRAL_HAND_POINTS['wrist'], palm_down_index, NEUTRAL_HAND_POINTS['middle'],
            2.0 * NEUTRAL_HAND_POINTS['middle'] - palm_down_index)

        # arm_6 고정각: 손바닥 폭 방향이 arm_5 축(y)이 되는 두 각 중 손바닥 아래 자세에서 arm_4 가 0° 에 가까운 쪽
        palm_width = hand_in_flange[:, 1]
        base_roll = np.pi / 2 - np.arctan2(palm_width[1], palm_width[0])
        best_palm_down_roll = None
        for fixed_roll in (wrap_angle(base_roll), wrap_angle(base_roll + np.pi)):
            # 손목 비틀기 감기 중심: 중립 자세에서의 arm_4 각
            self._wrist_fixed_roll_angles[side] = float(fixed_roll)
            self._neutral_wrist_roll_angles[side] = 0.0
            neutral_roll = float(self.solve(
                side, NEUTRAL_UPPER_ARM_DIRECTION, NEUTRAL_FOREARM_DIRECTION, neutral_hand)[4])
            self._neutral_wrist_roll_angles[side] = neutral_roll
            palm_down_roll = abs(float(self.solve(
                side, NEUTRAL_UPPER_ARM_DIRECTION, NEUTRAL_FOREARM_DIRECTION, palm_down_hand)[4]))
            if best_palm_down_roll is None or palm_down_roll < best_palm_down_roll[0]:
                best_palm_down_roll = (palm_down_roll, float(fixed_roll), neutral_roll)
        _, self._wrist_fixed_roll_angles[side], self._neutral_wrist_roll_angles[side] = best_palm_down_roll

        self.log(f'[{side}] 팔 기하: 어깨 축 기울기 {np.rad2deg(self._shoulder_tilt_angles[side]):.1f}°, '
                 f'상완 {np.linalg.norm(elbow_offset):.3f} m, 전완 {np.linalg.norm(wrist_offset):.3f} m, '
                 f'곧은 팔꿈치 {np.rad2deg(self._straight_elbow_angles[side]):.1f}°, '
                 f'손목 고정 roll {np.rad2deg(self._wrist_fixed_roll_angles[side]):.1f}°, '
                 f'손목 비틀기 중립 {np.rad2deg(self._neutral_wrist_roll_angles[side]):.1f}°')

    def solve(self, side, upper_arm_direction, forearm_direction, hand_rotation):
        """몸통 좌표계 상완·전완 방향(단위 벡터)과 손 회전 → 팔 7관절각 [rad] (관절 한계로 자름)."""
        lower_limits = self._arm_lower_limits[side]
        upper_limits = self._arm_upper_limits[side]

        # 1. 팔꿈치: 사람 굽힘각만큼 곧은 자세에서 굽힘
        bend_angle = np.arccos(np.clip(np.dot(upper_arm_direction, forearm_direction), -1.0, 1.0))
        elbow_angle = np.clip(self._straight_elbow_angles[side] - bend_angle, lower_limits[3], upper_limits[3])

        # 2-1. 팔꿈치 축 목표: 굽힘 면 법선(전완×상완)과 곧은 팔 기준(손바닥 폭×전완)을 굽힘각으로 부드럽게 섞고 상완에 수직으로
        lower_bend, upper_bend = self._straight_elbow_bend_range
        bend_ratio = np.clip((bend_angle - lower_bend) / (upper_bend - lower_bend), 0.0, 1.0)
        bend_weight = bend_ratio * bend_ratio * (3.0 - 2.0 * bend_ratio)
        bend_plane_normal = np.cross(forearm_direction, upper_arm_direction)
        straight_reference = np.cross(hand_rotation[:, 1], forearm_direction)
        elbow_axis = (1.0 - bend_weight) * normalize_vector(straight_reference)
        if bend_weight > 0.0:
            elbow_axis = elbow_axis + bend_weight * normalize_vector(bend_plane_normal)
        elbow_axis = elbow_axis - np.dot(elbow_axis, upper_arm_direction) * upper_arm_direction
        if np.linalg.norm(elbow_axis) < 1e-6:
            elbow_axis = np.cross(upper_arm_direction, np.array([1.0, 0.0, 0.0]))
        elbow_axis = normalize_vector(elbow_axis)

        # 2-2. 어깨 회전: link_2 의 (팔꿈치 방향, y 축) → 목표 (상완 방향, 팔꿈치 축)
        elbow_direction = normalize_vector(self._elbow_offsets[side])
        link_frame = np.stack([elbow_direction, LINK_Y_AXIS, np.cross(elbow_direction, LINK_Y_AXIS)], axis=1)
        target_frame = np.stack(
            [upper_arm_direction, elbow_axis, np.cross(upper_arm_direction, elbow_axis)], axis=1)
        shoulder_rotation = target_frame @ link_frame.T

        # 2-3. 어깨 3관절 분해: Rx(α)ᵀ·R = Ry(arm_0)·Rx(arm_1 - α)·Rz(arm_2), cos(arm_1 - α) ≥ 0 갈래
        tilt_angle = self._shoulder_tilt_angles[side]
        untilted_rotation = rotation_x(tilt_angle).T @ shoulder_rotation
        shoulder_pitch = wrap_angle(
            np.arctan2(untilted_rotation[0, 2], untilted_rotation[2, 2]), SHOULDER_PITCH_WRAP_CENTER)
        shoulder_roll = np.arctan2(-untilted_rotation[1, 2], np.hypot(untilted_rotation[1, 0], untilted_rotation[1, 1]))
        shoulder_yaw = np.arctan2(untilted_rotation[1, 0], untilted_rotation[1, 1])
        shoulder_angles = np.array([shoulder_pitch, shoulder_roll + tilt_angle, shoulder_yaw])
        shoulder_angles = np.clip(shoulder_angles, lower_limits[:3], upper_limits[:3])

        # 3-1. 손목 기준(link_3) 사람 손 좌표계: 실제 어깨·팔꿈치 관절각으로 다시 계산한 link_3 회전 기준
        link3_rotation = (rotation_x(tilt_angle) @ rotation_y(shoulder_angles[0]) @ rotation_x(-tilt_angle)
                          @ rotation_x(shoulder_angles[1]) @ rotation_z(shoulder_angles[2]) @ rotation_y(elbow_angle))
        hand_in_link3 = link3_rotation.T @ hand_rotation

        # 3-2. arm_4: 로봇 손바닥 폭 방향(±y)이 사람 손바닥 폭과 같도록 (전완 비틀기, 중립 자세 중심으로 감기)
        fixed_roll = self._wrist_fixed_roll_angles[side]
        robot_palm_width = rotation_z(fixed_roll) @ self._hand_in_flange_rotations[side][:, 1]
        palm_width = np.sign(robot_palm_width[1]) * hand_in_link3[:, 1]
        wrist_roll = wrap_angle(np.arctan2(-palm_width[0], palm_width[1]), self._neutral_wrist_roll_angles[side])

        # 3-3. arm_5: 비틀기를 뺀 좌표에서 로봇 손가락(arm_5 = 0) → 사람 손가락 방향의 y 축 회전각 (위아래 꺾기)
        human_finger = rotation_z(wrist_roll).T @ hand_in_link3[:, 0]
        robot_finger = rotation_z(fixed_roll) @ self._hand_in_flange_rotations[side][:, 0]
        wrist_pitch = wrap_angle(np.arctan2(human_finger[0], human_finger[2])
                                 - np.arctan2(robot_finger[0], robot_finger[2]))

        joint_angles = np.concatenate([shoulder_angles, [elbow_angle, wrist_roll, wrist_pitch, fixed_roll]])
        return np.clip(joint_angles, lower_limits, upper_limits)

    def compute_pose_error(self, side, joint_angles, upper_arm_direction, forearm_direction, hand_rotation):
        """관절각 FK 와 목표 비교: {상완·전완 방향 오차, 손가락·손바닥 법선 방향 오차} [rad] (검증·로그용)."""
        q = self._ready_q.copy()
        q[self._arm_q_indices[side]] = joint_angles
        pin.framesForwardKinematics(self._model, self._data, q)
        torso_rotation = self._data.oMf[self._torso_frame_id].rotation
        shoulder = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_0')].translation
        elbow = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_3')].translation
        flange = self._data.oMf[self._model.getFrameId(f'link_{side}_arm_6')]

        # 몸통 좌표계 로봇 상완·전완 방향과 손 좌표계
        robot_upper_arm = torso_rotation.T @ normalize_vector(elbow - shoulder)
        robot_forearm = torso_rotation.T @ normalize_vector(flange.translation - elbow)
        robot_hand = torso_rotation.T @ flange.rotation @ self._hand_in_flange_rotations[side]
        return {
            'upper_arm': float(np.arccos(np.clip(np.dot(robot_upper_arm, upper_arm_direction), -1.0, 1.0))),
            'forearm': float(np.arccos(np.clip(np.dot(robot_forearm, forearm_direction), -1.0, 1.0))),
            'finger': float(np.arccos(np.clip(np.dot(robot_hand[:, 0], hand_rotation[:, 0]), -1.0, 1.0))),
            'palm': float(np.arccos(np.clip(np.dot(robot_hand[:, 2], hand_rotation[:, 2]), -1.0, 1.0))),
        }

    def log(self, message):
        if self._logger:
            self._logger.info(message)
