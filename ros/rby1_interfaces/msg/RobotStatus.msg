# RB-Y1 하드웨어 상태 (rby1_driver, 마지막 값 유지). 배터리는 battery_state(sensor_msgs/BatteryState)로 따로 발행한다.
std_msgs/Header header

bool connected            # 로봇 gRPC 연결
bool streaming            # 몸 명령 스트림 열림
bool mobility_streaming   # 이동부 명령 스트림 열림
bool power                # 모든 전원 켜짐
bool emo_pressed          # 비상정지 눌림
bool ready                # 모든 관절 준비 (서보)
string control_manager    # Control Manager 상태 이름 (Idle, Enabled, MinorFault, MajorFault, …, 상태 수신 전이면 빈 문자열)
