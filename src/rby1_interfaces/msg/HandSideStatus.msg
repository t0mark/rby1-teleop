# 한 손의 상태. 배열 순서는 joint_names (손가락 구동기 6개)를 따른다.
string side               # left, right
bool ready                # 접속·초기화 완료, 명령 받는 중
bool frozen               # 손 컨트롤러 응답 정지 판정 (24V 재투입 필요)
string[] joint_names      # {side}_little_1_joint, …, {side}_thumb_2_joint, {side}_thumb_1_joint
uint8[] error             # 구동기 ERROR 비트 (bit0 구속, bit1 과열, bit2 과전류, bit3 모터 이상, bit4 통신 오류), 읽기 전이면 빈 배열
uint8[] temperature       # 구동기 온도 [°C], 읽기 전이면 빈 배열
float32[] actuator_force  # 구동기 힘 센서 [N], 읽기 전이면 빈 배열
