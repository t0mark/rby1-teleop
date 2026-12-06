# 손 하나의 포즈 (MANO 21점 순서: 0 손목, 1-4 엄지, 5-8 검지, 9-12 중지, 13-16 약지, 17-20 새끼)

# 손 구분 ("left" / "right")
string side

# 손 검출 신뢰도
float32 score

# 손 bbox (이미지 픽셀)
vision_msgs/BoundingBox2D bbox

# 21점 2D 좌표 (이미지 픽셀 x, y / z = 0)
geometry_msgs/Point[] keypoints_2d

# 21점 3D 좌표 (WiLoR 손목 기준 손 형상 [m] 을 BodyPose 의 같은 쪽 손목 위치에 붙인 값,
#               대상 전신과 매칭 안 된 손은 손 크기로 추정한 깊이의 손목 위치에 붙인 값, 카메라 광학 좌표계)
geometry_msgs/Point[] keypoints_3d
