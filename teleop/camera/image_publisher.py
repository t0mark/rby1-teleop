"""카메라 영상 발행: 카메라 최신 컬러 프레임을 JPEG로 압축해 ROS 2 표준 이미지 토픽으로 발행한다.

발행 (robot → vr·외부):
    /camera/color/image_raw/compressed (sensor_msgs/CompressedImage, JPEG)  새 프레임마다, IMAGE_RATE_HZ 이하
    /camera/color/camera_info (sensor_msgs/CameraInfo, 마지막 값 유지)       시작 시 1회 (모드 전환 시 다시 발행)

시각(header.stamp)은 프레임 수신 시각(t_mono)을 ROS 시계로 옮긴 값이다.
"""

import array
import asyncio
import contextlib
import io
import logging
import time

from PIL import Image
from rclpy.duration import Duration
from sensor_msgs.msg import CameraInfo, CompressedImage

from teleop.camera.camera_interface import FrameSource
from teleop.ros import interfaces
from teleop.utils import config

logger = logging.getLogger("image_publisher")

# 카메라 영상 좌표계 이름 (컬러 광학 프레임: x 우, y 하, z 전방)
CAMERA_FRAME_ID = "camera_color_optical_frame"


def _log_task_exception(task: asyncio.Task):
    """루프 태스크가 예외로 끝나면 로그에 남긴다. 반환값 없음."""
    if task.cancelled() or task.exception() is None:
        return
    logger.error(f"영상 발행 루프 종료: {task.exception()!r}", exc_info=task.exception())


def encode_jpeg(color, quality: int) -> bytes:
    """RGB 컬러 배열(H, W, 3) uint8을 JPEG 바이트로 압축해 반환한다."""
    buffer = io.BytesIO()
    Image.fromarray(color).save(buffer, format="JPEG", quality=quality)
    return buffer.getvalue()


class ImagePublisher:
    """발행 루프, 영상·내부 파라미터 발행자, 마지막 발행 프레임 번호와 통계 카운터를 소유한다."""

    def __init__(self, camera: FrameSource, node):
        """camera: 시작된 프레임 공급자. node: 발행자를 만들 rclpy 노드."""
        self._camera = camera
        self._node = node
        self._task: asyncio.Task | None = None

        # 발행자 (start에서 생성, stop에서 정리)
        self._image_publisher = None
        self._info_publisher = None

        # 마지막으로 발행한 프레임 번호 (같은 프레임 재발행 방지)
        self._last_seq = -1

        # 통계: 발행 프레임 수·압축 시간 합·압축 바이트 합과 통계 시작 시각
        self._sent_count = 0
        self._encode_ms_sum = 0.0
        self._bytes_sum = 0
        self._stats_t = 0.0

    def start(self):
        """발행자를 만들고 내부 파라미터를 발행한 뒤 발행 루프를 시작한다 (카메라 start 이후 호출). 반환값 없음."""
        # 영상·내부 파라미터 발행자
        self._image_publisher = self._node.create_publisher(
            CompressedImage, interfaces.TOPIC_CAMERA_IMAGE, interfaces.STREAM_QOS,
        )
        self._info_publisher = self._node.create_publisher(
            CameraInfo, interfaces.TOPIC_CAMERA_INFO, interfaces.LATCHED_QOS,
        )

        # 내부 파라미터 발행 (마지막 값 유지)
        intrinsics = self._camera.intrinsics
        self._info_publisher.publish(self._make_camera_info())

        # 발행 루프 시작
        self._stats_t = time.monotonic()
        self._task = asyncio.create_task(self._loop())
        self._task.add_done_callback(_log_task_exception)
        logger.info(
            f"영상 발행 시작: {intrinsics.width}x{intrinsics.height}, 최대 {config.IMAGE_RATE_HZ:.0f} Hz, "
            f"JPEG 품질 {config.IMAGE_JPEG_QUALITY}"
        )

    async def stop(self):
        """발행 루프를 멈추고 발행자를 정리한다. 반환값 없음."""
        # 루프 태스크 취소 후 종료까지 대기
        if self._task is not None:
            self._task.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await self._task
            self._task = None

        # 발행자 정리
        for publisher in (self._image_publisher, self._info_publisher):
            if publisher is not None:
                self._node.destroy_publisher(publisher)
        self._image_publisher = None
        self._info_publisher = None
        logger.info("영상 발행 정지")

    async def _loop(self):
        """주기마다 새 프레임이 있으면 JPEG로 압축해 발행한다 (루프 본체)."""
        loop = asyncio.get_running_loop()
        period = 1.0 / config.IMAGE_RATE_HZ
        while True:
            cycle_start = time.monotonic()

            # 새 프레임만 압축·발행
            frame = self._camera.latest()
            if frame is not None and frame.seq != self._last_seq:
                self._last_seq = frame.seq
                encode_start = time.monotonic()
                jpeg_bytes = await loop.run_in_executor(None, encode_jpeg, frame.color, config.IMAGE_JPEG_QUALITY)
                self._encode_ms_sum += (time.monotonic() - encode_start) * 1000.0
                self._publish_image(jpeg_bytes, frame.t_mono)

            self._log_stats()
            await asyncio.sleep(max(0.0, period - (time.monotonic() - cycle_start)))

    def _publish_image(self, jpeg_bytes: bytes, frame_t_mono: float):
        """JPEG 바이트를 프레임 수신 시각을 붙여 발행한다. 반환값 없음."""
        # 프레임 수신 시각을 ROS 시계로 옮긴다 (현재 ROS 시각 - 프레임 경과 시간)
        frame_age_s = max(0.0, time.monotonic() - frame_t_mono)
        stamp = self._node.get_clock().now() - Duration(nanoseconds=int(frame_age_s * 1e9))

        # 메시지 구성과 발행
        message = CompressedImage()
        message.header.stamp = stamp.to_msg()
        message.header.frame_id = CAMERA_FRAME_ID
        message.format = "jpeg"
        message.data = array.array("B", jpeg_bytes)
        self._image_publisher.publish(message)
        self._sent_count += 1
        self._bytes_sum += len(jpeg_bytes)

    def _make_camera_info(self) -> CameraInfo:
        """카메라 내부 파라미터로 CameraInfo 메시지를 만들어 반환한다."""
        intrinsics = self._camera.intrinsics
        message = CameraInfo()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.header.frame_id = CAMERA_FRAME_ID
        message.width = intrinsics.width
        message.height = intrinsics.height
        message.distortion_model = intrinsics.distortion_model
        message.d = [float(coeff) for coeff in intrinsics.distortion_coeffs]
        message.k = [intrinsics.fx, 0.0, intrinsics.ppx, 0.0, intrinsics.fy, intrinsics.ppy, 0.0, 0.0, 1.0]
        message.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        message.p = [intrinsics.fx, 0.0, intrinsics.ppx, 0.0, 0.0, intrinsics.fy, intrinsics.ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return message

    def _log_stats(self):
        """통계 주기마다 발행률·압축 시간·프레임 크기를 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        elapsed = now - self._stats_t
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
        self._stats_t = now
