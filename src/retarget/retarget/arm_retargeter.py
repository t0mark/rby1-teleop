"""사람 팔 자세(FAB MHR70 어깨·팔꿈치·손목·손가락 뿌리)를 매 프레임 그대로 로봇 팔 관절각으로 옮긴다 (절대 매핑).

사람 몸통 좌표계(x 앞, y 왼쪽, z 위)를 로봇 몸통(link_torso_5) 좌표계와 같다고 보고,
상완·전완 방향과 손 회전을 몸통 좌표계로 구해 RobotArmIk(해석적 IK)로 관절각을 계산한다 (필터 없음).
길이는 쓰지 않고 방향만 쓰므로 사람과 로봇의 팔 길이가 달라도 같은 자세가 된다.
동기화 기준·변화량 누적이 없어 같은 사람 자세면 항상 같은 관절각이 나온다.
"""
import numpy as np

from retarget.arm_ik import compute_hand_rotation, normalize_vector
from retarget.body_frame import MHR70_SHOULDER

# MHR70 관절 인덱스 (fab.metadata.mhr70)
MHR70_ELBOW = {'left': 7, 'right': 8}
MHR70_WRIST = {'left': 62, 'right': 41}

# MHR70 손가락 뿌리(MCP = third_joint) 인덱스
MHR70_HAND_MCP = {
    'left': {'index': 49, 'middle': 53, 'pinky': 61},
    'right': {'index': 28, 'middle': 32, 'pinky': 40},
}


class ArmRetargeter:
    """한 팔의 사람 상완·전완 방향과 손 회전(몸통 기준)을 로봇 팔 7관절각으로 바꾼다."""

    def __init__(self, side, arm_ik):
        self._side = side
        self._arm_ik = arm_ik

        # 마지막 자세 오차 {상완, 전완, 손가락, 손바닥 [rad]} (상태 로그용)
        self._last_pose_error = None

    @property
    def last_pose_error(self):
        return self._last_pose_error

    def compute_joint_angles(self, joints_3d, torso_rotation):
        """MHR70 관절(카메라 좌표), 몸통 회전 → 로봇 팔 7관절각 [rad]."""
        shoulder = joints_3d[MHR70_SHOULDER[self._side]]
        elbow = joints_3d[MHR70_ELBOW[self._side]]
        wrist = joints_3d[MHR70_WRIST[self._side]]
        hand_mcp = {finger: joints_3d[index] for finger, index in MHR70_HAND_MCP[self._side].items()}

        # 몸통 좌표계 상완·전완 방향과 손 회전
        upper_arm_direction = torso_rotation.T @ normalize_vector(elbow - shoulder)
        forearm_direction = torso_rotation.T @ normalize_vector(wrist - elbow)
        hand_rotation = torso_rotation.T @ compute_hand_rotation(
            wrist, hand_mcp['index'], hand_mcp['middle'], hand_mcp['pinky'])

        # 로봇 팔 관절각 (해석적 IK) 과 자세 오차
        joint_angles = self._arm_ik.solve(self._side, upper_arm_direction, forearm_direction, hand_rotation)
        self._last_pose_error = self._arm_ik.compute_pose_error(
            self._side, joint_angles, upper_arm_direction, forearm_direction, hand_rotation)
        return joint_angles
