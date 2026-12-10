# 사람 한 명의 전신 포즈 (FAB 출력, MHR70 관절 / 손은 HandPose 로 별도 발행)

# 추적 ID (프레임 간 동일 인물 유지)
int32 track_id

# 사람 검출 신뢰도
float32 score

# 사람 3D 위치 (FAB cam_t, 카메라 광학 좌표계 [m])
geometry_msgs/Point cam_t

# MHR70 관절 70점 3D (카메라 광학 좌표계 [m], fab.metadata.mhr70 순서: 0 코, 1-4 눈·귀, 5-6 어깨, 7-8 팔꿈치,
#                    9-10 엉덩이, 41 오른손목, 62 왼손목, 69 목)
geometry_msgs/Point[] keypoints_3d

# MHR70 관절 70점 2D (원본 영상 픽셀 x, y / z = 0)
geometry_msgs/Point[] keypoints_2d

# 모델이 추정한 MHR 관절 이름과 포즈 (위치·회전, 카메라 광학 좌표계 [m], 회전은 관절 로컬 축: x = 뼈 방향)
string[] joint_names
geometry_msgs/Pose[] joint_poses
