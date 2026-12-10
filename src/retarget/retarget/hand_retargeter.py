"""MANO 21점 손 키포인트를 Inspire Hand(RH56) 6자유도 명령(0~1000)으로 리타게팅한다.

dex-retargeting DexPilot 방식(손끝끼리 벡터 + 손목 → 손끝 벡터, 집기 거리 보정)과 저역통과 필터를 쓴다.
왼손은 좌우 반전해 오른손 형상으로 바꾼 뒤 같은 오른손 설정으로 리타게팅한다 (Inspire 왼손은 오른손의 거울상).
DexPilot 은 손목 → 손끝 거리를 맞추므로, 사람 손을 손가락별로 로봇 손 비율(손목 → MCP, MCP → 손끝 길이)로 바꿔 넣는다
(Inspire 는 새끼도 다른 손가락과 길이가 같아, 사람 비율 그대로면 새끼를 펴도 로봇 새끼가 굽은 채로 남음).
"""
import numpy as np
from dex_retargeting.retargeting_config import RetargetingConfig

# Inspire 명령 순서 (로봇 hand_target 이름 접미사)와 대응하는 URDF 관절, 관절 최대각 [rad]
INSPIRE_ACTUATORS = [
    ('little', 'pinky_proximal_joint', 1.47),
    ('ring', 'ring_proximal_joint', 1.47),
    ('middle', 'middle_proximal_joint', 1.47),
    ('index', 'index_proximal_joint', 1.47),
    ('thumb_bend', 'thumb_proximal_pitch_joint', 0.6),
    ('thumb_rotate', 'thumb_proximal_yaw_joint', 1.308),
]
INSPIRE_COMMAND_MAX = 1000

# 손가락별 사람 21점 인덱스(MCP·PIP·DIP·손끝)와 로봇 링크(MCP 원점, 손끝)
FINGER_CHAINS = [
    ((1, 2, 3, 4), 'thumb_proximal_base', 'thumb_tip'),
    ((5, 6, 7, 8), 'index_proximal', 'index_tip'),
    ((9, 10, 11, 12), 'middle_proximal', 'middle_tip'),
    ((13, 14, 15, 16), 'ring_proximal', 'ring_tip'),
    ((17, 18, 19, 20), 'pinky_proximal', 'pinky_tip'),
]
ROBOT_WRIST_LINK = 'base'

# dex-retargeting 손 좌표계(operator) → MANO 오른손 좌표계 회전
OPERATOR_TO_MANO_RIGHT = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], dtype=np.float64)


class InspireHandRetargeter:
    """손별 dex-retargeting 최적화기(저역통과 상태 분리)로 21점 → Inspire 6개 명령을 계산한다."""

    def __init__(self, config_path, urdf_dir, flip_left_thumb_rotate=False, logger=None):
        self._logger = logger
        self._flip_left_thumb_rotate = flip_left_thumb_rotate

        # 리타게팅 설정 로드 (urdf_path 는 urdf_dir 기준 상대 경로)
        RetargetingConfig.set_default_urdf_dir(urdf_dir)
        retargeting_config = RetargetingConfig.load_from_file(config_path)

        # 손마다 따로 생성 (이전 해/저역통과 상태를 공유하면 두 손 값이 섞임)
        self._retargeters = {side: retargeting_config.build() for side in ('left', 'right')}
        right_retargeter = self._retargeters['right']
        self._human_indices = right_retargeter.optimizer.target_link_human_indices
        self._retargeting_type = right_retargeter.optimizer.retargeting_type
        joint_names = right_retargeter.joint_names
        self._actuator_joint_indices = [joint_names.index(joint_name) for _, joint_name, _ in INSPIRE_ACTUATORS]
        self._actuator_max_angles = np.array([max_angle for _, _, max_angle in INSPIRE_ACTUATORS])

        # 로봇 손 비율: 손가락별 (손목 → MCP, MCP → 손끝) 길이 [m] (관절 0 = 펼친 자세)
        self._robot_finger_lengths = self.compute_robot_finger_lengths(right_retargeter.optimizer.robot)
        self.log('로봇 손 비율 (손목→MCP, MCP→손끝) [cm]: ' + ', '.join(
            f'{robot_tip_link.split("_")[0]} {palm_length * 100:.1f}/{finger_length * 100:.1f}'
            for (_, _, robot_tip_link), (palm_length, finger_length) in zip(FINGER_CHAINS, self._robot_finger_lengths)))

        self.log(f'손 리타게팅 설정: {config_path} (scaling {retargeting_config.scaling_factor}, '
                 f'low_pass {retargeting_config.low_pass_alpha}, type {self._retargeting_type})')

    @property
    def actuator_names(self):
        return [actuator_name for actuator_name, _, _ in INSPIRE_ACTUATORS]

    def retarget(self, side, keypoints_3d):
        """한 손 21점 3D(카메라 좌표, 실제 좌/우 형상) → Inspire 명령 6개 (0~1000, 1000 = 펼침)."""
        keypoints = np.asarray(keypoints_3d, dtype=np.float64)

        # 왼손은 좌우 반전해 오른손 형상으로 변환
        if side == 'left':
            keypoints = keypoints * np.array([-1.0, 1.0, 1.0])

        # 손목 원점 + 손 좌표계 정렬 (MANO 오른손 기준) + 로봇 손 비율로 변환
        hand_points = self.to_robot_proportions(self.to_mano_frame(keypoints))

        # 리타게팅 입력 (벡터·DexPilot 방식: 원점 링크 → 끝 링크 벡터)
        if self._retargeting_type == 'POSITION':
            reference_value = hand_points[self._human_indices, :]
        else:
            reference_value = hand_points[self._human_indices[1], :] - hand_points[self._human_indices[0], :]
        joint_angles = self._retargeters[side].retarget(reference_value)[self._actuator_joint_indices]

        # 관절각 → Inspire 명령 (최대각 대비 굽힘 비율을 0~1000 으로 반전)
        bend_ratio = np.clip(joint_angles / self._actuator_max_angles, 0.0, 1.0)
        commands = np.round((1.0 - bend_ratio) * INSPIRE_COMMAND_MAX).astype(np.int32)
        if side == 'left' and self._flip_left_thumb_rotate:
            commands[5] = INSPIRE_COMMAND_MAX - commands[5]
        return commands

    def compute_robot_finger_lengths(self, robot):
        """로봇 손 펼친 자세 FK 로 손가락별 (손목 → MCP, MCP → 손끝) 길이 [m] 목록을 구한다."""
        robot.compute_forward_kinematics(np.zeros(robot.dof))
        wrist_position = robot.get_link_pose(robot.get_link_index(ROBOT_WRIST_LINK))[:3, 3]
        finger_lengths = []
        for _, robot_mcp_link, robot_tip_link in FINGER_CHAINS:
            mcp_position = robot.get_link_pose(robot.get_link_index(robot_mcp_link))[:3, 3]
            tip_position = robot.get_link_pose(robot.get_link_index(robot_tip_link))[:3, 3]
            finger_lengths.append((np.linalg.norm(mcp_position - wrist_position), np.linalg.norm(tip_position - mcp_position)))
        return finger_lengths

    def to_robot_proportions(self, hand_points):
        """손가락별로 손목 → MCP 길이와 MCP → 손끝 마디 길이 합을 로봇 값에 맞춘다 (마디 방향·굽힘은 유지)."""
        scaled_points = hand_points.copy()
        for (human_indices, _, _), (robot_palm_length, robot_finger_length) in zip(FINGER_CHAINS, self._robot_finger_lengths):
            # 손목 → MCP: 방향 유지, 길이만 로봇 값
            palm_vector = hand_points[human_indices[0]] - hand_points[0]
            scaled_points[human_indices[0]] = hand_points[0] + palm_vector * (robot_palm_length / np.linalg.norm(palm_vector))

            # MCP → 손끝 마디: 마디 길이 합이 로봇 손가락 길이가 되도록 같은 배율
            segment_vectors = np.diff(hand_points[list(human_indices)], axis=0)
            finger_ratio = robot_finger_length / np.sum(np.linalg.norm(segment_vectors, axis=1))
            scaled_points[list(human_indices[1:])] = scaled_points[human_indices[0]] + np.cumsum(segment_vectors * finger_ratio, axis=0)
        return scaled_points

    def to_mano_frame(self, keypoints):
        """손목을 원점으로 옮기고 손바닥(손목, 검지 MCP, 중지 MCP) 평면 기준 좌표계로 회전한다."""
        hand_points = keypoints - keypoints[0:1]
        return hand_points @ self.estimate_palm_frame(hand_points) @ OPERATOR_TO_MANO_RIGHT

    def estimate_palm_frame(self, hand_points):
        """손목·검지 MCP·중지 MCP 세 점으로 손바닥 좌표계 회전 행렬(열 = x, 법선, z)을 구한다."""
        palm_points = hand_points[[0, 5, 9], :]
        x_vector = palm_points[0] - palm_points[2]

        # 세 점 평면의 법선
        palm_points = palm_points - np.mean(palm_points, axis=0, keepdims=True)
        normal = np.linalg.svd(palm_points)[2][2, :]

        # 법선에 수직인 x 축, z 축이 검지 쪽을 향하도록 방향 결정
        x_axis = x_vector - np.sum(x_vector * normal) * normal
        x_axis = x_axis / np.linalg.norm(x_axis)
        z_axis = np.cross(x_axis, normal)
        if np.sum(z_axis * (palm_points[1] - palm_points[2])) < 0:
            normal *= -1
            z_axis *= -1
        return np.stack([x_axis, normal, z_axis], axis=1)

    def log(self, message):
        if self._logger:
            self._logger.info(message)
