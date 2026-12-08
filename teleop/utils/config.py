"""전역 설정: 경로·포트·IK·카메라 파라미터 등 모듈 간 공유 파라미터를 모듈 수준 상수로 한곳에 모은다."""

import os
from pathlib import Path

# 저장소 루트 경로
REPO_ROOT = Path(__file__).resolve().parents[2]

# 초기 실행 모드 (환경 변수 TELEOP_MODE, 기본 dev):
#   dev = 시뮬 로봇·시뮬 손·합성 카메라로 전체 파이프라인 구동 (하드웨어 불필요)
#   deploy = 실로봇(gRPC)·Inspire 손·D455 사용 (로봇 내장 PC), 로봇 연결 실패 시 기동 실패
# 기동 후 웹 데스크톱 뷰의 모드 버튼으로 런타임 전환한다 (robot_main.py의 ModeManager, 전환 실패 시 현재 모드 유지)
TELEOP_MODE = os.environ.get("TELEOP_MODE", "dev")

# 서비스별 로그 폴더({LOG_DIR}/{서비스 이름}.log)와 회전 설정 (파일당 최대 바이트, 보관할 이전 파일 수)
LOG_DIR = REPO_ROOT / "logs"
LOG_MAX_BYTES = 10 * 1024 * 1024
LOG_BACKUP_COUNT = 5

# dev 모드 시뮬 로봇: 명령 추종 1차 지연 시간 상수(초)
SIM_TRACKING_TAU = 0.15
# dev 모드 시뮬 손: ready가 되기까지의 가짜 호밍 소요 시간(초)
SIM_HAND_HOMING_S = 1.0
# dev 모드 시뮬 손: 손가락 목표 추종 1차 지연 시간 상수(초)
SIM_HAND_TAU = 0.2

# 프론트엔드 정적 파일 루트
WEB_ROOT = REPO_ROOT / "web"

# 자체 서명 인증서·키 파일 경로
CERT_DIR = REPO_ROOT / "certs"
CERT_FILE = CERT_DIR / "server.crt"
KEY_FILE = CERT_DIR / "server.key"

# 정적 자산 루트: 로봇 모델(rby1a/)과 시각화 에셋(avatar.glb, d455.glb), /assets/ URL로 서빙한다 (web_server.py)
ASSETS_DIR = REPO_ROOT / "assets"
# 정적 자산 서빙 라우트 경로
ASSETS_ROUTE_PREFIX = "/assets/"

# RBY1 모델 폴더(환경 변수 RBY1_MODEL_ROOT로 덮어쓰기 가능)와 IK용 URDF·브라우저 시각화용 GLB 메시 경로
RBY1_MODEL_ROOT = Path(os.environ.get("RBY1_MODEL_ROOT", str(ASSETS_DIR / "rby1a")))
RBY1_URDF = RBY1_MODEL_ROOT / "urdf" / "model.urdf"
RBY1_MESH_DIR = RBY1_URDF.parent / "meshes"
# RBY1 메시 서빙 라우트 경로
MESH_ROUTE_PREFIX = "/models/"
# 브라우저에 보내는 RBY1 메시 URL 접두어 (index.html 기준 상대 경로)
MESH_URL_PREFIX = "models/"

# Inspire RH56E2 손 모델: RBY1 URDF의 그리퍼 자리(ee_right/ee_left)에 붙일 손 URDF 조각 경로와 메시 URL 접두어
HAND_MODEL_DIR = ASSETS_DIR / "inspire_hand"
HAND_MESH_URL_PREFIX = "assets/inspire_hand/meshes/"
# 손가락 굽힘(0-1) → 손 모델 관절각 변환: 네 손가락 마디별 최대 각(deg)
HAND_FINGER_MAX_DEG = 80.0
# 엄지 회전·굽힘: (모델 기준 자세의 굽힘 값, 전체 각도 범위 deg)
HAND_THUMB_ROTATE = (0.7, 75.0)
HAND_THUMB_BEND = (0.45, 83.0)

# HTTPS 서버 바인딩 주소와 본 포트
HTTP_HOST = "0.0.0.0"
HTTPS_PORT = 8443

# 접속 편의 포트: 443은 HTTPS 별칭, 80은 HTTPS 리다이렉트
HTTPS_STD_PORT = 443
HTTP_REDIRECT_PORT = 80

# WebRTC 시그널링 경로: SDP offer를 POST하면 answer를 JSON으로 반환한다
RTC_OFFER_PATH = "/rtc/offer"

# state 채널 송신 대기 상한(바이트): 초과한 피어에는 robot_state 등 방송을 건너뛴다
RTC_STATE_BUFFER_LIMIT_BYTES = 256 * 1024
# image 채널 송신 대기 상한(바이트): 초과한 피어에는 카메라 영상 프레임을 건너뛴다
RTC_IMAGE_BUFFER_LIMIT_BYTES = 512 * 1024

# 포즈 파이프라인 상태 로그 주기(초)와 샘플 신선도 한계(초, 초과 시 IK 입력 무효)
POSE_STATS_INTERVAL_S = 5.0
POSE_STALE_S = 0.5

# 손 TCP(파지 중심)의 ee 프레임 로컬 오프셋(m): 사용자 손(grip 중심)이 이 지점에 매핑된다
HAND_TCP_OFFSET = (-0.035, 0.0, -0.122)

# IK 기준 주기(Hz): 속도 제한 스텝 시간 계산에 쓴다
IK_RATE_HZ = 100.0

# IK(Pink 미분 IK) 작업 비용: 손 TCP 위치(1/m)·손 자세(1/rad)
IK_POSITION_COST = 1.0
IK_ORIENTATION_COST = 0.3
# IK 손 작업의 Levenberg-Marquardt 감쇠
IK_LM_DAMPING = 1e-3
# IK QP 솔버 이름(qpsolvers)과 전체 감쇠
IK_QP_SOLVER = "daqp"
IK_DAMPING = 1e-6
# IK 자세 유지 비용(1/rad): 팔당 7관절의 여유 자유도가 떠돌지 않게 ready 자세 쪽으로 약하게 당긴다
IK_POSTURE_COST = 1e-3
# IK 관절 목표 비용(1/rad): 관절 목표로 제어하는 관절(토르소·관절 모드 팔·목표가 끊긴 팔 유지)을 목표 각도로 당긴다
IK_JOINT_TARGET_COST = 10.0
# IK 토르소 고정: True면 IK가 토르소 관절을 움직이지 않는다 (팔만으로 손 목표 추종, 토르소 관절 목표 무시, ready 복귀는 그대로)
IK_LOCK_TORSO = True
# IK 자기 충돌 회피: 충돌 쌍 최소 거리(m)와 barrier 게인 (ready 자세에서 이 거리보다 가까운 쌍은 검사에서 제외)
IK_COLLISION_MIN_DISTANCE_M = 0.03
IK_COLLISION_BARRIER_GAIN = 1.0
# IK 자기 충돌 회피: 매 주기 QP 제약으로 거는 최근접 검사 쌍 수 (전체 쌍 거리는 모두 계산하고 가까운 쌍만 제약)
IK_COLLISION_ACTIVE_PAIRS = 6
# 손 충돌 캡슐 (Inspire 손 URDF에 충돌 형상이 없어 대신 쓴다): ee 프레임 기준 중심(m)·반지름(m)·원통 길이(m, ee z축 방향)
HAND_COLLISION_CAPSULE = {"center": (-0.025, 0.0, -0.09), "radius": 0.05, "length": 0.10}
# IK 관절 한계 복원 게인 (0-1, 한계 밖에서 안으로 돌아오는 속도 비율)
IK_CONFIG_LIMIT_GAIN = 0.5

# 팔 관절 속도 상한(rad/s): URDF velocity × IK_VEL_FRACTION, 전역 상한 IK_MAX_JOINT_VEL
IK_VEL_FRACTION = 0.7
IK_MAX_JOINT_VEL = 2.0

# 속도 제한 스텝에 쓰는 경과 시간 상한 = IK 주기(1 / IK_RATE_HZ) × 이 배수
IK_MAX_DT_FACTOR = 2.0

# IK 입력 거부·솔브 실패 경고를 모아서 남기는 주기(초)
IK_WARN_INTERVAL_S = 1.0

# 사람→로봇 팔 이동량 배율 (1.0 = 사람 1 m 이동 시 로봇 1 m 이동)
ARM_SCALE = 1.0

# Quest 직결 서버 IP (NetworkManager 공유 모드 주소, 인증서 SAN 기본값)
DIRECT_LINK_SERVER_IP = "10.42.0.1"

# 실로봇 gRPC 주소 (로봇 내장 PC의 mDNS 호스트명)
ROBOT_ADDRESS = "rby1.local:50051"
# 로봇 상태 구독·관절 측정값 발행(robot)·시각화 방송(vr) 주기(Hz)
ROBOT_STATE_RATE_HZ = 30.0
# 상태 구독 신선도 한계(초): 마지막 수신 후 이 시간이 지나면 측정값 무효
ROBOT_STATE_STALE_S = 0.5

# 실로봇 명령 스트리밍 주기(Hz)
CONTROL_RATE_HZ = 100.0
# 명령 minimum_time = 명령 주기 × 배수
CONTROL_MIN_TIME_FACTOR = 1.01
# 명령 control_hold_time(초): 새 명령이 끊겨도 마지막 명령을 유지하는 시간
CONTROL_HOLD_TIME_S = 0.5
# 명령 전송 타임아웃(ms)
CONTROL_SEND_TIMEOUT_MS = 200
# Control Manager unlimited 모드 사용 여부 (활성화 시 관절 펌웨어 한계 검사 생략)
CM_UNLIMITED_MODE = True
# 머리 관절 위치 PID 게인 {관절명: (P, I, D)}: Control Manager 활성화 전에 1회 적용
HEAD_PID_GAINS = {"head_0": (200, 0, 8000), "head_1": (200, 0, 8000)}
# 제어 준비(wait_for_control_ready) 대기 상한(ms)
CONTROL_READY_TIMEOUT_MS = 1000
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

# 제어 목표 필터 시간 상수(초): 매 제어 주기 α = 1 − exp(−dt/τ)만큼 최신 목표를 따라간다 (0이면 필터 없음)
#   팔 Cartesian 목표, 머리 관절 목표, 토르소·팔 관절 목표
ARM_TARGET_FILTER_TAU_S = 0.05
HEAD_TARGET_FILTER_TAU_S = 0.1
JOINT_TARGET_FILTER_TAU_S = 0.05
# 목표 타임스탬프: header.stamp가 현재 시각보다 이 시간(초) 넘게 미래면 거부 (보내는 PC와 시계 동기화 전제)
TARGET_STAMP_FUTURE_TOLERANCE_S = 0.1
# 거부한 목표(타임스탬프·형식·비활성 모드)의 경고 최소 간격(초)
TARGET_REJECT_LOG_INTERVAL_S = 2.0
# 로봇 하드웨어 상태(/robot/status) 발행 주기(Hz)와 제어 진단(/robot/control_diagnostics) 발행 주기(Hz)
ROBOT_STATUS_RATE_HZ = 1.0
CONTROL_DIAGNOSTICS_RATE_HZ = 10.0

# 입력 두절 해제 시간(초): 팔·토르소·머리 목표가 모두 이 시간 이상 끊기면 제어를 해제한다
CONTROL_INPUT_TIMEOUT_S = 3.0
# 추적 오차 한계(rad): 명령-측정 차이가 넘으면 명령·IK 상태를 측정 자세로 재동기화한다
CONTROL_MAX_TRACKING_ERR = 0.5
# 팔 목표 도달 범위 여유(m): 손목 중심을 (현재 토르소 자세의) 어깨 기준 도달 거리 범위보다 이만큼 안쪽으로 제한한다
ARM_REACH_MARGIN_M = 0.02
# 토르소 명령 속도 상한 = URDF 속도 한계 × 이 비율
CONTROL_BODY_VEL_FRACTION = 0.15
# 머리 명령 속도 상한 = URDF 속도 한계 × 이 비율
CONTROL_HEAD_VEL_FRACTION = 0.5
# 제어 루프 주기 처리 예외의 로그 최소 간격(초)
CONTROL_ERROR_LOG_INTERVAL_S = 1.0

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
# hand 서비스: 손 상태(/hand/status) 발행 주기(Hz)
HAND_STATUS_RATE_HZ = 1.0
# 목표 거부(유한하지 않은 값·준비 전)와 구동 루프 처리 오류 경고의 손별 최소 간격(초)
HAND_REJECT_LOG_INTERVAL_S = 5.0

# 손 응답 정지 판정: 실측 각도·힘이 이 시간(초) 동안 완전히 같고 목표와 차이(레지스터 단위)가 아래 값 이상이면
# 손 내부 컨트롤러 정지로 보고 준비 해제한다 (측정값이 다시 변하면 복귀)
HAND_FROZEN_S = 3.0
HAND_FROZEN_MIN_GAP = 50

# robot 서비스: 손 목표(/robot/hand_target) 수신이 이 시간(초)을 넘은 손은 무시 (마지막 목표 유지)
HAND_TARGET_STALE_S = 0.5

# hand 서비스: 손가락 측정값 발행 주기(Hz)
HAND_STATE_RATE_HZ = 30.0
# robot 서비스: 손가락 측정값 수신이 이 시간(초)을 넘으면 측정값 무효
HAND_STATE_STALE_S = 0.5
# ROS 링크(서비스 간 토픽 송수신) 상태 로그 주기(초)
ROS_STATS_INTERVAL_S = 5.0
# ROS 노드 시작 전 Fast DDS 프로필의 UDP 화이트리스트 주소·인터페이스가 호스트에 준비될 때까지 기다리는 최대 시간(초)과 확인 간격(초)
DDS_INTERFACE_WAIT_S = 120.0
DDS_INTERFACE_POLL_S = 1.0

# Manus 장갑: SDK 초기화·접속 재시도 대기(초), 장갑 상태 점검(자동 페어링) 주기(초), 상태 로그 주기(초)
MANUS_RECONNECT_S = 2.0
MANUS_POLL_S = 1.0
MANUS_STATS_INTERVAL_S = 5.0

# raw skeleton 미수신이 이 시간(초)을 넘은 손은 상태 로그에 미수신으로 표시
MANUS_STALE_S = 0.5

# 손 키포인트가 이 시간(초) 이상 완전히 같으면 경고 로그 (값은 계속 사용)
MANUS_FROZEN_WARN_S = 3.0

# 미페어링 장갑 자동 페어링 여부, 사용할 장갑 id 목록 (비어 있으면 모든 장갑 허용, 예: (0x7736F1B4,))
MANUS_AUTO_PAIR = True
MANUS_ALLOWED_GLOVE_IDS: tuple[int, ...] = ()

# 손 리타게팅(dex-retargeting DexPilot): 손별 최대 계산 주기(Hz)
HAND_RETARGET_RATE_HZ = 50.0
# 손 리타게팅: 키포인트 미수신이 이 시간(초)을 넘은 손은 미수신으로 처리
HAND_RETARGET_STALE_S = 0.5
# 손 리타게팅 상태 로그 주기(초)
HAND_RETARGET_STATS_INTERVAL_S = 5.0
# 손 리타게팅용 Inspire 손 URDF 폴더 (dex-urdf, 손끝 링크·mimic 관절 포함, 계산 전용)
HAND_RETARGET_URDF_DIR = HAND_MODEL_DIR / "retarget"
# 사람 손 → 로봇 손 크기 배율
HAND_RETARGET_SCALING = 1.15
# 리타게팅 결과 저역 통과 필터 계수 (작을수록 부드럽고 지연이 크다)
HAND_RETARGET_LOW_PASS_ALPHA = 0.5

# 카메라 depth 사용 여부 (끄면 color만 캡처: D455 depth 스트림·정렬·후처리와 합성 depth 계산 생략, 프레임 depth = None)
CAMERA_DEPTH_ENABLED = False
# 카메라 캡처: depth·color 공통 해상도(픽셀)·프레임률(Hz), 프레임률 로그 주기(초)
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30
CAMERA_STATS_INTERVAL_S = 5.0
# D455 끊김(USB 재연결 등) 시 파이프라인 재오픈 재시도 간격(초)
CAMERA_RECONNECT_S = 2.0
# D455 프레임셋 수신 대기 한도(ms), 캡처 스레드 정지 대기 여유(초)
CAMERA_FRAME_TIMEOUT_MS = 2000
CAMERA_STOP_MARGIN_S = 3.0
# D455 depth 프리셋 (pyrealsense2 rs400_visual_preset 이름)
CAMERA_DEPTH_PRESET = "high_accuracy"
# D455 depth 후처리: 공간 필터 (평활 강도 0.25-1, 경계 보존 기준 1-50, 반복 1-5)
CAMERA_SPATIAL_ALPHA = 0.5
CAMERA_SPATIAL_DELTA = 20
CAMERA_SPATIAL_MAGNITUDE = 2
# D455 depth 후처리: 시간 필터 (평활 강도 0-1, 경계 보존 기준 1-100)
CAMERA_TEMPORAL_ALPHA = 0.4
CAMERA_TEMPORAL_DELTA = 20

# 카메라 장착: 머리 팬틸트 끝 링크(link_head_2) 기준 depth 광학 프레임 포즈 (POS: m, ROT: 열 = 광학 x·y·z 축)
CAMERA_MOUNT_LINK = "link_head_2"
CAMERA_MOUNT_POS = (0.0176, 0.0490, 0.0849)
CAMERA_MOUNT_ROT = (
    (-0.03915, -0.02766, 0.99885),
    (-0.99919, -0.00699, -0.03935),
    (0.00807, -0.99959, -0.02736),
)

# 가상 로봇의 카메라 표시 메시 URL 접두어와 파일명 (원점 = 좌측 IR(depth) 광학 중심)
CAMERA_MESH_URL_PREFIX = "assets/"
CAMERA_MESH_FILE = "d455.glb"

# 카메라 영상 송출: 발행 주기 상한(Hz)과 JPEG 품질(1-95)
IMAGE_RATE_HZ = 30.0
IMAGE_JPEG_QUALITY = 80
# 카메라 영상 송출 상태 로그 주기(초)
IMAGE_STATS_INTERVAL_S = 5.0
# VR 카메라 영상 스크린: 카메라 광학 중심에서 스크린까지 거리(m)
IMAGE_SCREEN_DISTANCE_M = 2.0
