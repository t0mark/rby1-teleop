"""사람 팔 자세를 매 프레임 그대로 로봇 팔 관절각으로 옮긴다 (절대 매핑, 손 위치 우선).

손 위치: FAB MHR70 어깨 → 손목 벡터 (상완 + 전완, 같은 쪽 어깨 기준)
손 회전: FAH 손목 회전 (손이 안 잡히면 FAB MHR70 손목·손가락 뿌리로 계산)
사람 몸통 좌표계(x 앞, y 왼쪽, z 위)를 로봇 몸통(link_torso_5) 좌표계와 같다고 보고, 위 값을 몸통 좌표계로 옮겨
RobotArmIk(해석적 IK)로 관절각을 계산한다 (팔 위치·손 회전 필터 적용). 손목 목표는 로봇/사람 팔 길이 비율로 맞추고, 팔꿈치는 비슷하게만 따른다.
손 회전은 좌우 독립 필터 상태를 유지한다.
"""
import numpy as np
from arm_retarget.position_filter import ArmPositionFilter
from arm_retarget.wrist_filter import WristRotationFilter

from arm_retarget.arm_ik import compute_hand_rotation
from arm_retarget.mhr70 import MHR70_ELBOW, MHR70_HAND_MCP, MHR70_SHOULDER, MHR70_WRIST

# FAH 손목 회전(MHR 손목 관절 로컬 축) → 손 좌표계(x = 손목→중지 MCP, y = 손바닥 폭, z = 손바닥 법선) 축 대응
# 손 회전 = FAH 손목 회전 @ 아래 행렬 (FAH 샘플 11손 21점 손 좌표계와 평균 편차 4~5°)
MHR_WRIST_TO_HAND_AXES = {
    'right': np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]]),
    'left': np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]),
}


class ArmRetargeter:
    """한 팔의 사람 상완·전완 벡터와 손 회전(몸통 기준)을 로봇 팔 7관절각으로 바꾼다."""

    def __init__(self, side, arm_ik, wrist_filter_options=None, position_filter_options=None):
        self._side = side
        self._arm_ik = arm_ik
        self._position_filter = ArmPositionFilter(**(position_filter_options or {}))
        self._wrist_filter = WristRotationFilter(**(wrist_filter_options or {}))

        # 마지막 자세 오차 {손목 위치 [m], 상완, 전완, 손가락, 손바닥 [rad]}, 손 회전 출처 (상태 로그용)
        self._last_pose_error = None
        self._hand_rotation_source = None

    def reset_filters(self):
        self._position_filter.reset()
        self._wrist_filter.reset()

    @property
    def wrist_rejected_count(self):
        return self._wrist_filter.rejected_count

    @property
    def last_pose_error(self):
        return self._last_pose_error

    @property
    def hand_rotation_source(self):
        return self._hand_rotation_source

    def compute_joint_angles(self, joints_3d, torso_rotation, wrist_rotation=None, frame_time=None):
        """MHR70 관절(카메라 좌표), 몸통 회전, FAH 손목 회전(카메라 좌표, 없으면 None) → 로봇 팔 7관절각 [rad]."""
        shoulder = joints_3d[MHR70_SHOULDER[self._side]]
        elbow = joints_3d[MHR70_ELBOW[self._side]]
        wrist = joints_3d[MHR70_WRIST[self._side]]

        # 몸통 좌표계 상완·전완 벡터 (어깨 기준 손목 위치 = 두 벡터 합)
        upper_arm_vector = torso_rotation.T @ (elbow - shoulder)
        forearm_vector = torso_rotation.T @ (wrist - elbow)

        upper_arm_vector, forearm_vector = self._position_filter.update(
            upper_arm_vector, forearm_vector, now=frame_time)

        # 몸통 좌표계 손 회전: FAH 손목 회전, 없으면 FAB 손목·손가락 뿌리
        if wrist_rotation is not None:
            hand_rotation = torso_rotation.T @ wrist_rotation @ MHR_WRIST_TO_HAND_AXES[self._side]
            self._hand_rotation_source = 'FAH'
        else:
            hand_mcp = {finger: joints_3d[index] for finger, index in MHR70_HAND_MCP[self._side].items()}
            hand_rotation = torso_rotation.T @ compute_hand_rotation(
                wrist, hand_mcp['index'], hand_mcp['middle'], hand_mcp['pinky'])
            self._hand_rotation_source = 'FAB'

        # 몸통 기준 손 회전의 튐과 정지 떨림을 줄인다
        hand_rotation = self._wrist_filter.update(hand_rotation)

        # 로봇 팔 관절각 (해석적 IK) 과 자세 오차
        joint_angles = self._arm_ik.solve(self._side, upper_arm_vector, forearm_vector, hand_rotation)
        self._last_pose_error = self._arm_ik.compute_pose_error(
            self._side, joint_angles, upper_arm_vector, forearm_vector, hand_rotation)
        return joint_angles
