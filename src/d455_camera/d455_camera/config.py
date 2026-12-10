"""D455 카메라 설정: 스트림 해상도·주기, depth 후처리, 재연결, 영상 발행."""

# depth 스트림 사용 여부 (영상 발행은 color만 쓴다)
CAMERA_DEPTH_ENABLED = False
# color(·depth) 스트림 해상도와 주기(Hz)
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30
# 캡처 상태 로그 주기(초)
CAMERA_STATS_INTERVAL_S = 5.0
# 장치 재연결 대기(초)
CAMERA_RECONNECT_S = 2.0
# 프레임 대기 타임아웃(ms)과 정지 시 캡처 스레드 종료 대기 여유(초)
CAMERA_FRAME_TIMEOUT_MS = 2000
CAMERA_STOP_MARGIN_S = 3.0
# depth 프리셋과 spatial·temporal 후처리 필터 파라미터
CAMERA_DEPTH_PRESET = "high_accuracy"
CAMERA_SPATIAL_ALPHA = 0.5
CAMERA_SPATIAL_DELTA = 20
CAMERA_SPATIAL_MAGNITUDE = 2
CAMERA_TEMPORAL_ALPHA = 0.4
CAMERA_TEMPORAL_DELTA = 20

# 영상 발행 최대 주기(Hz), JPEG 품질, 발행 통계 로그 주기(초)
IMAGE_RATE_HZ = 30.0
IMAGE_JPEG_QUALITY = 80
IMAGE_STATS_INTERVAL_S = 5.0
