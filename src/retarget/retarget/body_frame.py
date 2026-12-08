"""FAB MHR70 관절(카메라 좌표)로 사람 몸통 좌표계(원점 = 어깨 중앙, x 앞 / y 왼쪽 / z 위)를 구한다 (numpy 만 사용)."""
import numpy as np

# 몸통 좌표계 계산용 MHR70 어깨·엉덩이 인덱스 (fab.metadata.mhr70)
MHR70_SHOULDER = {'left': 5, 'right': 6}
MHR70_HIP = {'left': 9, 'right': 10}


def compute_torso_frame(joints_3d):
    """MHR70 관절(카메라 좌표, N x 3) → 몸통 좌표계 원점(어깨 중앙), 회전 행렬(열 = x 앞 / y 왼쪽 / z 위)."""
    left_shoulder = joints_3d[MHR70_SHOULDER['left']]
    right_shoulder = joints_3d[MHR70_SHOULDER['right']]
    shoulder_center = (left_shoulder + right_shoulder) / 2
    pelvis = (joints_3d[MHR70_HIP['left']] + joints_3d[MHR70_HIP['right']]) / 2

    # y: 오른쪽 어깨 → 왼쪽 어깨, z: 골반(두 엉덩이 중앙) → 어깨 중앙 (y 에 수직), x: 사람 정면
    y_axis = left_shoulder - right_shoulder
    y_axis = y_axis / np.linalg.norm(y_axis)
    up_vector = shoulder_center - pelvis
    z_axis = up_vector - np.dot(up_vector, y_axis) * y_axis
    z_axis = z_axis / np.linalg.norm(z_axis)
    x_axis = np.cross(y_axis, z_axis)
    return shoulder_center, np.stack([x_axis, y_axis, z_axis], axis=1)
