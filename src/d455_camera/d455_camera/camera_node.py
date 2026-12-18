"""D455 카메라 노드: 머리 D455 컬러 영상을 JPEG로 압축해 ROS 2 표준 이미지 토픽으로 발행한다.

이름은 모두 상대 이름이다 (launch에서 namespace rby1을 주면 /rby1/camera/...).
  발행  camera/color/image_raw/compressed (CompressedImage, JPEG)  새 프레임마다, IMAGE_RATE_HZ 이하
        camera/color/camera_info (CameraInfo, 마지막 값 유지)       카메라를 열 때 1회
카메라를 열 수 없으면 CAMERA_RECONNECT_S마다 다시 연다 (연 뒤의 끊김은 D455Camera가 재연결한다).
시각(header.stamp)은 프레임 수신 시각을 ROS 시계로 옮긴 값이다.
"""

import array
import io
import logging
import time

import rclpy
from PIL import Image
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage

from d455_camera import config
from d455_camera.d455_camera import D455Camera

logger = logging.getLogger("d455_camera_node")

# 영상 QoS (연속 스트림 / 마지막 값 유지)
STREAM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)

# 카메라 영상 좌표계 이름 (컬러 광학 프레임: x 우, y 하, z 전방)
CAMERA_FRAME_ID = "camera_color_optical_frame"


def encode_jpeg(color, quality: int) -> bytes:
    """RGB 컬러 배열(H, W, 3) uint8을 JPEG 바이트로 압축해 반환한다."""
    buffer = io.BytesIO()
    Image.fromarray(color).save(buffer, format="JPEG", quality=quality)
    return buffer.getvalue()


class D455CameraNode(Node):
    """D455 캡처, 영상·내부 파라미터 발행자, 마지막 발행 프레임 번호와 통계 카운터를 소유한다."""

    def __init__(self):
        super().__init__("d455_camera")
        self._camera = D455Camera()
        self._camera_started = False
        self._last_open_attempt = 0.0

        # 마지막으로 발행한 프레임 번호 (같은 프레임 재발행 방지)
        self._last_seq = -1

        # 통계: 발행 프레임 수·압축 시간 합·압축 바이트 합과 통계 시작 시각
        self._sent_count = 0
        self._encode_ms_sum = 0.0
        self._bytes_sum = 0
        self._last_log_time = time.monotonic()

        # 영상·내부 파라미터 발행자와 발행 타이머
        self._image_publisher = self.create_publisher(CompressedImage, "camera/color/image_raw/compressed", STREAM_QOS)
        self._info_publisher = self.create_publisher(CameraInfo, "camera/color/camera_info", LATCHED_QOS)
        self.create_timer(1.0 / config.IMAGE_RATE_HZ, self.publish_image)
        logger.info(
            f"D455 카메라 노드 시작: 최대 {config.IMAGE_RATE_HZ:.0f} Hz, JPEG 품질 {config.IMAGE_JPEG_QUALITY}"
        )

    def stop_camera(self):
        """캡처를 정지하고 장치를 해제한다. 반환값 없음."""
        if self._camera_started:
            self._camera.stop()

    def open_camera(self):
        """카메라를 열고 내부 파라미터를 발행한다 (실패하면 CAMERA_RECONNECT_S 뒤 재시도). 반환값 없음."""
        now = time.monotonic()
        if now - self._last_open_attempt < config.CAMERA_RECONNECT_S:
            return
        self._last_open_attempt = now

        # 장치 열기 (실패하면 경고 후 다음 시도)
        try:
            self._camera.start()
        except Exception as e:
            logger.warning(f"D455 열기 실패 — {config.CAMERA_RECONNECT_S:.0f}초 뒤 재시도: {e}")
            return
        self._camera_started = True
        self._info_publisher.publish(self.make_camera_info())

    def publish_image(self):
        """새 프레임이 있으면 JPEG로 압축해 발행한다 (카메라를 아직 못 열었으면 열기 시도). 반환값 없음."""
        if not self._camera_started:
            self.open_camera()
            return

        # 새 프레임만 압축·발행
        frame = self._camera.latest()
        if frame is not None and frame.seq != self._last_seq:
            self._last_seq = frame.seq
            encode_start = time.monotonic()
            jpeg_bytes = encode_jpeg(frame.color, config.IMAGE_JPEG_QUALITY)
            self._encode_ms_sum += (time.monotonic() - encode_start) * 1000.0
            self.publish_jpeg(jpeg_bytes, frame.t_mono)
        self.log_stats()

    def publish_jpeg(self, jpeg_bytes: bytes, frame_t_mono: float):
        """JPEG 바이트를 프레임 수신 시각을 붙여 발행한다. 반환값 없음."""
        # 프레임 수신 시각을 ROS 시계로 옮긴다 (현재 ROS 시각 - 프레임 경과 시간)
        frame_age_s = max(0.0, time.monotonic() - frame_t_mono)
        stamp = self.get_clock().now() - Duration(nanoseconds=int(frame_age_s * 1e9))

        # 메시지 구성과 발행
        image_msg = CompressedImage()
        image_msg.header.stamp = stamp.to_msg()
        image_msg.header.frame_id = CAMERA_FRAME_ID
        image_msg.format = "jpeg"
        image_msg.data = array.array("B", jpeg_bytes)
        self._image_publisher.publish(image_msg)
        self._sent_count += 1
        self._bytes_sum += len(jpeg_bytes)

    def make_camera_info(self) -> CameraInfo:
        """카메라 내부 파라미터로 CameraInfo 메시지를 만들어 반환한다."""
        intrinsics = self._camera.intrinsics
        info_msg = CameraInfo()
        info_msg.header.stamp = self.get_clock().now().to_msg()
        info_msg.header.frame_id = CAMERA_FRAME_ID
        info_msg.width = intrinsics.width
        info_msg.height = intrinsics.height
        info_msg.distortion_model = intrinsics.distortion_model
        info_msg.d = [float(coeff) for coeff in intrinsics.distortion_coeffs]
        info_msg.k = [intrinsics.fx, 0.0, intrinsics.ppx, 0.0, intrinsics.fy, intrinsics.ppy, 0.0, 0.0, 1.0]
        info_msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info_msg.p = [intrinsics.fx, 0.0, intrinsics.ppx, 0.0, 0.0, intrinsics.fy, intrinsics.ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info_msg

    def log_stats(self):
        """IMAGE_STATS_INTERVAL_S마다 발행률·압축 시간·프레임 크기를 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        elapsed = now - self._last_log_time
        if elapsed < config.IMAGE_STATS_INTERVAL_S:
            return

        # 발행률·평균 압축 시간·평균 프레임 크기
        sent_count = self._sent_count
        encode_ms = self._encode_ms_sum / sent_count if sent_count else 0.0
        frame_kb = self._bytes_sum / sent_count / 1024.0 if sent_count else 0.0
        logger.info(
            f"영상 발행 {sent_count / elapsed:.1f} Hz, 압축 {encode_ms:.1f} ms/프레임, "
            f"{frame_kb:.0f} KB/프레임 ({self._bytes_sum / elapsed / 1e6:.2f} MB/s)"
        )
        self._sent_count = 0
        self._encode_ms_sum = 0.0
        self._bytes_sum = 0
        self._last_log_time = now


def main(args=None):
    """로깅을 초기화하고 카메라 노드를 종료 신호까지 실행한다."""
    logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)-8s - %(name)s - %(message)s")
    rclpy.init(args=args)
    camera_node = D455CameraNode()
    try:
        rclpy.spin(camera_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        logger.info("종료 신호 수신")
    finally:
        camera_node.stop_camera()
        camera_node.destroy_node()
        rclpy.try_shutdown()
        logger.info("D455 카메라 노드 종료")


if __name__ == "__main__":
    main()
