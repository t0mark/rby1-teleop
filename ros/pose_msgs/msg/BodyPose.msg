# 사람 한 명의 전신 포즈 (Multi-HMR 출력 그대로, SMPL-X / 손은 HandPose 로 별도 발행)

# 추적 ID (프레임 간 동일 인물 유지)
int32 track_id

# 사람 검출 신뢰도 (Multi-HMR scores)
float32 score

# 대표점(머리) 2D 위치 (원본 영상 픽셀 x, y / z = 0)
geometry_msgs/Point loc

# 대표점(머리) 3D 위치 (카메라 광학 좌표계 [m])
geometry_msgs/Point transl

# 골반 3D 위치 (카메라 광학 좌표계 [m])
geometry_msgs/Point transl_pelvis

# SMPL-X 관절 회전 axis-angle 53x3 (global_orient, body 21, 왼손 15, 오른손 15, jaw 순서, 평탄화)
float32[] rotvec

# SMPL-X 표정 계수 (10)
float32[] expression

# SMPL-X 체형 계수 betas (10)
float32[] shape

# SMPL-X 관절 127점 3D (카메라 광학 좌표계 [m], smplx.joint_names.JOINT_NAMES 순서)
geometry_msgs/Point[] j3d

# SMPL-X 관절 127점 2D (원본 영상 픽셀 x, y / z = 0)
geometry_msgs/Point[] j2d
