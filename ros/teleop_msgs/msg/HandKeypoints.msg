# 조작자 한 손의 키포인트 21개 (MediaPipe 순서, 단위 m, 오른손 좌표계면 어느 프레임이든 가능)
# 0 손목, 1-4 엄지(CMC·MCP·IP·끝), 5-8 검지(MCP·PIP·DIP·끝), 9-12 중지, 13-16 약지, 17-20 새끼
std_msgs/Header header

# 손 구분: left 또는 right
string side

# 키포인트 위치
geometry_msgs/Point[21] keypoints
