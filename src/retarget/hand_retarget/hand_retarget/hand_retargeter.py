"""MANO 21점 손 키포인트를 Inspire Hand(RH56) 6자유도 명령(0~1000)으로 리타게팅한다.

엄지와 나머지 네 손끝의 원본 절대 거리를 우선 최소화한다.
손가락별 비율 보정은 보조 형태 목표에만 사용하며 거리 목표에는 적용하지 않는다.
왼손은 반전 후 오른손 모델을 사용하고, 기존 저역통과 출력 필터를 유지한다.
"""
import time
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

import numpy as np
from hand_retarget.pinch_optimizer import PinchOptimizer, pinch_distances
from dex_retargeting.retargeting_config import RetargetingConfig

# Inspire 명령 순서 (로봇 hand_target 이름 접미사)와 대응하는 URDF 관절
INSPIRE_ACTUATORS = [
    ('little', 'pinky_proximal_joint'),
    ('ring', 'ring_proximal_joint'),
    ('middle', 'middle_proximal_joint'),
    ('index', 'index_proximal_joint'),
    ('thumb_bend', 'thumb_proximal_pitch_joint'),
    ('thumb_rotate', 'thumb_proximal_yaw_joint'),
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


def hand_parameters():
    """두 노드의 공통 기본값과 설치된 모델 경로를 반환한다."""
    folder = Path(get_package_share_directory('hand_retarget')) / 'config'
    params = yaml.safe_load((folder / 'hand_retarget.yaml').read_text())
    params['hand_config_path'] = str(folder / 'rh56e2.yml')
    params['hand_urdf_dir'] = str(Path(get_package_share_directory('rby1_description')) / 'urdf')
    return params


class InspireHandRetargeter:
    """손별 절대 거리 최적화기와 출력 필터로 21점 → Inspire 6개 명령을 계산한다."""

    def __init__(self, config_path, urdf_dir, flip_left_thumb_rotate=False, logger=None,
                 distance_weight=100.0, shape_weight=1.0, contact_mm=(11.0, 26.0, 40.0)):
        self._contact_target, self._contact_start, self._contact_end = np.asarray(contact_mm) / 1000
        if not 0 < self._contact_target <= self._contact_start < self._contact_end < np.inf:
            raise ValueError('핀치 거리 설정은 0 < 접촉 목표 ≤ 접촉 기준 < 보정 종료 순서여야 합니다')
        self._logger = logger
        self._flip_left_thumb_rotate = flip_left_thumb_rotate

        # 리타게팅 설정 로드 (urdf_path 는 urdf_dir 기준 상대 경로)
        RetargetingConfig.set_default_urdf_dir(urdf_dir)
        retargeting_config = RetargetingConfig.load_from_file(config_path)

        # 손마다 따로 생성 (이전 해/저역통과 상태를 공유하면 두 손 값이 섞임)
        self._retargeters = {side: retargeting_config.build() for side in ('left', 'right')}
        right_retargeter = self._retargeters['right']
        self._pinch_optimizers = {side: PinchOptimizer(retargeter, distance_weight, shape_weight)
                                  for side, retargeter in self._retargeters.items()}
        self._log_times = {side: 0.0 for side in self._retargeters}
        joint_names = right_retargeter.joint_names
        self._actuator_joint_indices = [joint_names.index(joint_name) for _, joint_name in INSPIRE_ACTUATORS]
        self._lower, self._upper = right_retargeter.optimizer.robot.joint_limits[self._actuator_joint_indices].T

        # 로봇 손 비율: 손가락별 (손목 → MCP, MCP → 손끝) 길이 [m] (관절 0 = 펼친 자세)
        self._robot_finger_lengths = self.compute_robot_finger_lengths(right_retargeter.optimizer.robot)
        self.log('로봇 손 비율 (손목→MCP, MCP→손끝) [cm]: ' + ', '.join(
            f'{robot_tip_link.split("_")[0]} {palm_length * 100:.1f}/{finger_length * 100:.1f}'
            for (_, _, robot_tip_link), (palm_length, finger_length) in zip(FINGER_CHAINS, self._robot_finger_lengths)))

        self.log(f'손 리타게팅 설정: {config_path} (scaling {retargeting_config.scaling_factor}, '
                 f'low_pass {retargeting_config.low_pass_alpha}, 절대 거리 가중치 {distance_weight}, 형태 {shape_weight})')

    @classmethod
    def from_parameters(cls, params, logger=None):
        return cls(params['hand_config_path'], params['hand_urdf_dir'],
                   params['flip_left_thumb_rotate'], logger, params['hand_distance_weight'],
                   params['hand_shape_weight'], params['hand_contact_mm'])

    def reset(self, side):
        self._pinch_optimizers[side].reset()

    @property
    def actuator_names(self):
        return [actuator_name for actuator_name, _ in INSPIRE_ACTUATORS]

    def contact_distances(self, raw):
        """접촉 부근만 보정하고 충분히 벌어진 손은 절대 거리를 유지한다."""
        blend = np.clip((raw - self._contact_start) / (self._contact_end - self._contact_start), 0, 1)
        return self._contact_target + blend * (raw - self._contact_target)

    def retarget(self, side, keypoints_3d):
        """한 손 21점 3D(카메라 좌표, 실제 좌/우 형상) → Inspire 명령 6개 (0~1000, 1000 = 펼침)."""
        keypoints = np.asarray(keypoints_3d, dtype=np.float64)

        if side not in self._pinch_optimizers or keypoints.shape != (21, 3) or not np.all(np.isfinite(keypoints)):
            raise ValueError('손 구분과 유한한 21점 키포인트가 필요합니다')

        # 왼손은 좌우 반전해 오른손 형상으로 변환
        if side == 'left':
            keypoints = keypoints * np.array([-1.0, 1.0, 1.0])

        # 거리 목표는 손가락별 비율 보정 전 원본에서 m 단위로 계산한다
        raw = pinch_distances(keypoints[[4, 8, 12, 16, 20]])
        distances = self.contact_distances(raw)
        hand_points = self.to_robot_proportions(self.to_mano_frame(keypoints))
        optimizer = self._pinch_optimizers[side]
        joint_angles = optimizer.solve(distances, hand_points[[0, 4, 8, 12, 16, 20]])[self._actuator_joint_indices]

        # 출력 필터 이후 네 핀치 거리 오차를 주기적으로 기록한다
        now = time.monotonic()
        if now - self._log_times[side] >= 5.0:
            self._log_times[side] = now
            self.log(f'[{side}] 핀치 검지·중지·약지·새끼 원본 mm {np.round(raw * 1000, 1)} 목표 mm {np.round(distances * 1000, 1)} '
                     f'오차 mm {np.round(optimizer.distance_error * 1000, 1)} 계산 {optimizer.evaluations}회')

        # 관절각 → Inspire 명령 (관절 범위 대비 굽힘 비율을 0~1000 으로 반전)
        bend_ratio = np.clip((joint_angles - self._lower) / (self._upper - self._lower), 0.0, 1.0)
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
            scaled_points[human_indices[0]] = hand_points[0] + palm_vector * (robot_palm_length / max(np.linalg.norm(palm_vector), 1e-8))

            # MCP → 손끝 마디: 마디 길이 합이 로봇 손가락 길이가 되도록 같은 배율
            segment_vectors = np.diff(hand_points[list(human_indices)], axis=0)
            finger_ratio = robot_finger_length / max(np.sum(np.linalg.norm(segment_vectors, axis=1)), 1e-8)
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
        _, singular_values, vectors = np.linalg.svd(palm_points)
        if singular_values[1] < 1e-8:
            raise ValueError('손바닥 기준점이 퇴화해 좌표계를 계산할 수 없습니다')
        normal = vectors[2, :]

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
