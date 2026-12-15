"""rby1 드라이버 설정: 로봇 주소, 상태·명령 주기, 명령 게인."""

# 실로봇 gRPC 주소 (로봇 내장 PC의 mDNS 호스트명)
ROBOT_ADDRESS = "rby1.local:50051"
# 로봇 상태 구독·관절 측정값 발행 주기(Hz)
ROBOT_STATE_RATE_HZ = 30.0
# 상태 구독 신선도 한계(초): 마지막 수신 후 이 시간이 지나면 측정값 무효
ROBOT_STATE_STALE_S = 0.5
# 연결 실패 시 재시도 간격(초)
ROBOT_RECONNECT_S = 5.0

# 하드웨어 상태(/rby1/status) 발행 주기(Hz)
STATUS_RATE_HZ = 10.0
# 상태 로그 주기(초)
STATS_INTERVAL_S = 5.0

# 명령 주기(초): 명령 minimum_time 계산 기준 (control 노드 전송 주기 100 Hz)
COMMAND_PERIOD_S = 0.01
# 명령 감시: 스트림이 열린 채 이 시간(초) 동안 목표가 없으면 스트림을 닫는다
COMMAND_TIMEOUT_S = 0.5
# 명령 minimum_time = 명령 주기 × 배수
CONTROL_MIN_TIME_FACTOR = 1.01
# 명령 control_hold_time(초): 새 명령이 끊겨도 마지막 명령을 유지하는 시간
CONTROL_HOLD_TIME_S = 0.5
# 명령 전송 타임아웃(ms)
CONTROL_SEND_TIMEOUT_MS = 200
# 제어 준비(wait_for_control_ready) 대기 상한(ms)
CONTROL_READY_TIMEOUT_MS = 1000

# 이동부 명령 전송 주기(Hz): 명령 minimum_time 계산 기준
MOBILITY_RATE_HZ = 30.0
# 이동부 명령 감시: 이 시간(초) 동안 cmd_vel이 없으면 정지 명령을 보낸 뒤 스트림을 닫는다
MOBILITY_TIMEOUT_S = 0.5

# Control Manager unlimited 모드 사용 여부 (활성화 시 관절 펌웨어 한계 검사 생략)
CM_UNLIMITED_MODE = True
# 머리 관절 위치 PID 게인 {관절명: (P, I, D)}: Control Manager 활성화 전에 1회 적용
HEAD_PID_GAINS = {"head_0": (200, 0, 8000), "head_1": (200, 0, 8000)}
# 관절 임피던스 게인 {torso/arm: stiffness(Nm/rad)·토크 제한(Nm)·감쇠비}
IMPEDANCE_GAINS = {
    "torso": {"stiffness": [500.0] * 6, "torque_limit": [600.0] * 6, "damping_ratio": 0.7},
    # 팔 관절별 강성(Nm/rad)·토크 제한(Nm)·감쇠비
    "arm": {
        "stiffness": [150.0, 150.0, 150.0, 120.0, 80.0, 80.0, 60.0],
        "torque_limit": [40.0, 40.0, 40.0, 30.0, 30.0, 30.0, 30.0],
        "damping_ratio": 0.85,
    },
}
