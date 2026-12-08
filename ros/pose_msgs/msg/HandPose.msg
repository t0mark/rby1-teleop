# 손 하나의 포즈 (FAH 출력, 21점 순서: 0 손목, 1-4 엄지, 5-8 검지, 9-12 중지, 13-16 약지, 17-20 새끼)

# 손 구분 ("left" / "right")
string side

# 손 검출 신뢰도
float32 score

# 손 bbox (이미지 픽셀)
vision_msgs/BoundingBox2D bbox

# 21점 2D 좌표 (이미지 픽셀 x, y / z = 0)
geometry_msgs/Point[] keypoints_2d

# 21점 3D 좌표 (FAH 출력, 카메라 광학 좌표계 [m])
geometry_msgs/Point[] keypoints_3d
