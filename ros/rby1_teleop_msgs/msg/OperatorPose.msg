# 조작자 사람 포즈 (로봇 base 좌표계: x 전방, y 좌, z 상, 단위 m)
std_msgs/Header header

# 머리(시점) 추적 여부와 포즈
bool head_tracked
geometry_msgs/Pose head

# 왼손 손목: 추적 여부, 추종(클러치) 여부, 포즈
bool left_tracked
bool left_follow
geometry_msgs/Pose left_wrist

# 오른손 손목: 추적 여부, 추종(클러치) 여부, 포즈
bool right_tracked
bool right_follow
geometry_msgs/Pose right_wrist

# 손가락 굽힘 직접 입력 (선택, 비어 있으면 없음): 6값 0=펼침 1=굽힘
# 순서: little, ring, middle, index, thumb_bend, thumb_rotate
float32[] left_finger_curl
float32[] right_finger_curl

# 몸 관절 이름과 포즈 (body tracking, 없으면 빈 배열)
string[] body_joint_names
geometry_msgs/Pose[] body_joint_poses
