"""Inspire 손 드라이버 설정: URDF 관절, Modbus 주소, 구동 주기, 손가락 속도·힘, 택타일, 재접속·응답 정지 판정."""

# 손가락 구동기(little, ring, middle, index, thumb_bend, thumb_rotate 순)에 대응하는 URDF 구동 관절 이름 접미사와
# 관절 상한(rad, 하한 0) — reference/ros-sdk/urdf/inspire_hand_ros.urdf.xacro, 양손 같음.
# 관절 이름은 {side}_{접미사}, rad = 굽힘(0 펼침 ~ 1 굽힘) × 상한 (구동기 스트로크와 관절각의 선형 근사)
HAND_JOINTS = (
    ("little_1_joint", 1.4381),
    ("ring_1_joint", 1.4381),
    ("middle_1_joint", 1.4381),
    ("index_1_joint", 1.4381),
    ("thumb_2_joint", 0.5864),
    ("thumb_1_joint", 1.1641),
)

# 다지 손(Inspire RH56E2) Modbus TCP 주소 {side: (IP, 포트)}
HAND_ADDRESSES = {"right": ("192.168.11.211", 6000), "left": ("192.168.11.210", 6000)}
# Modbus 장치 ID
HAND_DEVICE_ID = 0xFF
# 손별 구동 루프 주기(Hz)
HAND_RATE_HZ = 50.0
# 실측 힘(FORCE_ACT) 읽기 분주: 루프 N회마다 1회
HAND_FORCE_READ_DIVIDER = 5
# 손가락 속도(0-1000)와 힘 제어 임계값(g, 0-3000): 접속 시 1회 기록
HAND_SPEED = 1000
HAND_FORCE_LIMIT = 500
# 같은 목표를 변경 없이 재전송하는 주기(초)
HAND_RESEND_S = 1.0
# 접속·요청 타임아웃(초)과 재접속 대기(초, 실패할 때마다 두 배로 늘려 상한까지)
HAND_TIMEOUT_S = 0.5
HAND_RECONNECT_S = 1.0
HAND_RECONNECT_MAX_S = 10.0
# 손 상태 로그 주기(초)
HAND_STATS_INTERVAL_S = 5.0
# 목표 거부(유한하지 않은 값·준비 전)와 구동 루프 처리 오류 경고의 손별 최소 간격(초)
HAND_REJECT_LOG_INTERVAL_S = 5.0

# 손 응답 정지 판정: 실측 각도·힘이 이 시간(초) 동안 완전히 같고 목표와 차이(레지스터 단위)가 아래 값 이상이면
# 손 내부 컨트롤러 정지로 보고 준비 해제한다 (측정값이 다시 변하면 복귀)
HAND_FROZEN_S = 3.0
HAND_FROZEN_MIN_GAP = 50

# 택타일(촉각) 센서 읽기 주기(Hz): 손마다 전용 Modbus 접속·스레드로 전체(1062점, 요청 9회, 약 16 ms)를 읽어
# hand/{side}/tactile로 발행한다 (0이면 끔)
HAND_TACTILE_RATE_HZ = 20.0

# 손가락 측정값(hand/joint_states)·손 상태(hand/status) 발행 주기(Hz)
HAND_STATE_RATE_HZ = 30.0
HAND_STATUS_RATE_HZ = 10.0
