"""로봇 링크: vr 서비스의 RtcHub를 robot 서비스와 ROS 2로 잇는다.

조작자 샘플을 팔·머리·손 목표로 리타게팅해 발행하고, robot의 웹 상태·카메라 영상을 허브로 방송한다.
"""

import asyncio
import functools
import json
import logging
import time

import numpy as np
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from teleop_msgs.msg import OperatorPose
from teleop_msgs.srv import SetMode

from teleop.net.arm_retargeter import ArmRetargeter
from teleop.ros import interfaces
from teleop.utils import config
from teleop.utils.inputs import hand_fingers, head_pose
from teleop.utils.transforms import pose_to_se3, robot_points_to_webxr_matrix, se3_to_pose

logger = logging.getLogger("robot_link")


def camera_screen_corners(camera_info: CameraInfo, distance_m: float) -> list[list[float]]:
    """카메라 화각을 distance_m 거리에 펼친 스크린 꼭짓점 4개(좌상·우상·우하·좌하, 카메라 앵커 로컬 WebXR 기저 m)를 반환한다."""
    # 카메라 내부 파라미터와 이미지 크기
    fx, ppx, fy, ppy = camera_info.k[0], camera_info.k[2], camera_info.k[4], camera_info.k[5]
    width, height = camera_info.width, camera_info.height

    # 이미지 모서리 픽셀의 광학 프레임 방향 (z = distance_m)
    corner_pixels = ((0.0, 0.0), (width, 0.0), (width, height), (0.0, height))
    optical_points = np.array([
        [(pixel_x - ppx) / fx * distance_m, (pixel_y - ppy) / fy * distance_m, distance_m]
        for pixel_x, pixel_y in corner_pixels
    ])

    # 광학 프레임 → 장착 링크 축 (CAMERA_MOUNT_ROT 열 = 광학 축) → WebXR 기저
    link_points = optical_points @ np.asarray(config.CAMERA_MOUNT_ROT, dtype=float).T
    webxr_points = link_points @ robot_points_to_webxr_matrix().T
    return webxr_points.tolist()


class RobotLink:
    """팔 리타게터·목표 발행자, 명령·모드 서비스 클라이언트, 웹 상태·카메라·팔 상태 구독과 제어 상태를 소유한다."""

    def __init__(self, node, rtc_hub):
        """node: 발행·구독·서비스 클라이언트를 만들 rclpy 노드. rtc_hub: 연결할 WebRTC 허브."""
        # ROS 노드, WebRTC 허브, asyncio 루프 (start에서 설정)
        self._node = node
        self._hub = rtc_hub
        self._loop: asyncio.AbstractEventLoop | None = None

        # 발행자·서비스 클라이언트 (start에서 생성)
        self._pose_publisher = None
        self._command_clients: dict = {}
        self._set_mode_client = None

        # 목표 발행자 (start에서 생성)
        self._arm_target_publishers: dict = {}
        self._head_target_publisher = None
        self._hand_target_publisher = None

        # robot 서비스의 제어 중 여부 (/robot/armed)
        self._armed = False

        # 팔 리타게팅: 리타게터, 손별 현재 link_arm_6 포즈, 제어 상태, 마지막으로 본 sync_epoch
        self._arm_retargeter = ArmRetargeter()
        self._arm_states: dict[str, tuple | None] = {side: None for side in interfaces.SIDES}
        self._control_state = {"mode": "idle", "sync_epoch": -1}
        self._anchor_epoch = -1

        # robot_config의 로봇 기하: 손별 flange → TCP 변환 4x4, 머리 (0, 0)의 카메라 시선 (yaw, pitch)
        self._flange_to_tcp: dict[str, np.ndarray] | None = None
        self._head_gaze_zero: tuple[float, float] | None = None

        # 통계: 포즈·팔 목표 발행·상태 수신·영상 프레임 수신 횟수와 통계 시작 시각
        self._arm_target_count = 0
        self._pose_count = 0
        self._state_count = 0
        self._image_count = 0
        self._stats_t = time.monotonic()

    @property
    def armed(self) -> bool:
        """robot 서비스가 제어 중이면 True."""
        return self._armed

    def start(self):
        """발행자·서비스 클라이언트·구독을 만들고 허브 콜백을 등록한다 (asyncio 루프 안에서 호출). 반환값 없음."""
        self._loop = asyncio.get_running_loop()
        node = self._node

        # 조작자 포즈 발행자와 명령·모드 서비스 클라이언트
        self._pose_publisher = node.create_publisher(OperatorPose, interfaces.TOPIC_OPERATOR_POSE, interfaces.STREAM_QOS)
        self._command_clients = {
            command: node.create_client(Trigger, service_name)
            for command, service_name in interfaces.SRV_ROBOT_COMMANDS.items()
        }
        self._set_mode_client = node.create_client(SetMode, interfaces.SRV_ROBOT_SET_MODE)

        # 제어 인터페이스 목표 발행자 (팔 link_arm_6 포즈, 머리 관절각, 손가락 각도)
        self._arm_target_publishers = {
            side: node.create_publisher(PoseStamped, interfaces.TOPIC_ARM_TARGET[side], interfaces.STREAM_QOS)
            for side in interfaces.SIDES
        }
        self._head_target_publisher = node.create_publisher(JointState, interfaces.TOPIC_HEAD_TARGET, interfaces.STREAM_QOS)
        self._hand_target_publisher = node.create_publisher(JointState, interfaces.TOPIC_HAND_TARGET, interfaces.WEB_STATE_QOS)

        # 제어 인터페이스 상태 구독 (현재 link_arm_6 포즈, 제어 상태)
        for side in interfaces.SIDES:
            node.create_subscription(
                PoseStamped, interfaces.TOPIC_ARM_STATE[side], functools.partial(self._on_arm_state, side),
                interfaces.STREAM_QOS,
            )
        node.create_subscription(String, interfaces.TOPIC_CONTROL_STATE, self._on_control_state, interfaces.LATCHED_QOS)

        # 웹 상태·초기 상태·카메라 영상·카메라 내부 파라미터·제어 중 여부 구독
        node.create_subscription(String, interfaces.TOPIC_WEB_STATE, self._on_web_state, interfaces.WEB_STATE_QOS)
        node.create_subscription(
            String, interfaces.TOPIC_WEB_ROBOT_CONFIG, self._on_robot_config, interfaces.LATCHED_QOS,
        )
        node.create_subscription(String, interfaces.TOPIC_WEB_MODE_STATUS, self._on_mode_status, interfaces.LATCHED_QOS)
        node.create_subscription(CompressedImage, interfaces.TOPIC_CAMERA_IMAGE, self._on_image, interfaces.STREAM_QOS)
        node.create_subscription(CameraInfo, interfaces.TOPIC_CAMERA_INFO, self._on_camera_info, interfaces.LATCHED_QOS)
        node.create_subscription(Bool, interfaces.TOPIC_ROBOT_ARMED, self._on_armed, interfaces.LATCHED_QOS)

        # 허브 콜백 등록
        self._hub.on_sample = self.publish_pose
        self._hub.on_command = self.send_command
        self._hub.on_set_mode = self.request_set_mode
        self._hub.armed_provider = self._read_armed

        # 상태 로그 타이머
        node.create_timer(config.ROS_STATS_INTERVAL_S, self._log_stats)
        logger.info("로봇 링크 시작")

    # ── 허브 → robot (asyncio 루프) ─────────────────────────────────────────

    def publish_pose(self, robot_sample: dict):
        """로봇 좌표계 샘플을 리타게팅해 팔·머리·손 목표로 발행하고, 원본을 /operator/pose로 발행한다. 반환값 없음."""
        # 팔·머리·손 목표와 원본 샘플 발행
        stamp = self._node.get_clock().now().to_msg()
        self._publish_arm_targets(robot_sample, stamp)
        self._publish_head_target(robot_sample, stamp)
        self._publish_manual_fingers(robot_sample, stamp)
        self._pose_publisher.publish(interfaces.sample_to_operator_pose(robot_sample, stamp))
        self._pose_count += 1

    def _publish_arm_targets(self, sample: dict, stamp):
        """팔 리타게팅 목표(체결된 팔) 또는 현재 arm_state(유지)를 link_arm_6 포즈로 발행한다 (robot 상태 수신 전이면 생략). 반환값 없음."""
        if self._flange_to_tcp is None or any(state is None for state in self._arm_states.values()):
            return

        # sync_epoch가 바뀌었거나 following이 아니면 클러치 해제 (다음 체결 때 현재 arm_state로 앵커를 다시 잡는다)
        mode = self._control_state.get("mode")
        epoch = self._control_state.get("sync_epoch")
        if epoch != self._anchor_epoch or mode != "following":
            self._arm_retargeter.disengage_all()
            self._anchor_epoch = epoch

        # following이면 현재 손 TCP 포즈 기준으로 리타게팅
        tcp_targets = {}
        if mode == "following":
            current_tcp = {
                side: {"wrist": se3_to_pose(pose_to_se3(*self._arm_states[side]) @ self._flange_to_tcp[side])}
                for side in interfaces.SIDES
            }
            tcp_targets = self._arm_retargeter.map(sample, current_tcp)

        # 손별 목표: 리타게팅 목표(손 TCP → link_arm_6) 또는 현재 포즈 유지
        for side in interfaces.SIDES:
            target = tcp_targets.get(side)
            if target is None:
                flange_pos, flange_quat = self._arm_states[side]
            else:
                tcp = pose_to_se3(target["wrist_pos"], target["wrist_quat"])
                flange_pos, flange_quat = se3_to_pose(tcp @ np.linalg.inv(self._flange_to_tcp[side]))
            self._arm_target_publishers[side].publish(interfaces.pose_stamped(flange_pos, flange_quat, stamp))
        self._arm_target_count += 1

    def _publish_head_target(self, sample: dict, stamp):
        """조작자 시선(head) 전방의 yaw·pitch에서 기준각을 뺀 머리 목표(head_0, head_1)를 발행한다 (head가 없으면 생략). 반환값 없음."""
        pose = head_pose(sample)
        if pose is None or self._head_gaze_zero is None:
            return

        # 조작자 전방(로봇 좌표에서 시점 로컬 x축)의 yaw·pitch
        forward = R.from_quat(pose[1]).as_matrix()[:, 0]
        yaw = float(np.arctan2(forward[1], forward[0]))
        pitch = float(-np.arctan2(forward[2], np.hypot(forward[0], forward[1])))

        # 기준값 차이만큼 머리 목표 (관절 한계는 robot이 자른다)
        message = JointState()
        message.header.stamp = stamp
        message.name = ["head_0", "head_1"]
        message.position = [yaw - self._head_gaze_zero[0], pitch - self._head_gaze_zero[1]]
        self._head_target_publisher.publish(message)

    def _publish_manual_fingers(self, sample: dict, stamp):
        """수동 조작 샘플의 손가락 굽힘을 손 목표(출처 manual)로 발행한다 (굽힘 입력이 없으면 생략). 반환값 없음."""
        fingers = {side: hand_fingers(sample, side) for side in interfaces.SIDES}
        fingers = {side: values for side, values in fingers.items() if values is not None}
        if fingers:
            self._hand_target_publisher.publish(interfaces.fingers_to_hand_target(fingers, stamp, "manual"))

    def send_command(self, command: str):
        """제어 명령 서비스를 비동기로 호출한다 (서비스가 없으면 경고). 반환값 없음."""
        client = self._command_clients[command]
        if not client.service_is_ready():
            logger.warning(f"명령 {command} 전달 실패: robot 서비스 응답 없음")
            return
        command_future = client.call_async(Trigger.Request())
        command_future.add_done_callback(functools.partial(self._on_command_done, command))

    async def request_set_mode(self, mode: str):
        """모드 전환 서비스를 비동기로 호출한다 (서비스가 없으면 실패 mode_status 방송). 반환값 없음."""
        if not self._set_mode_client.service_is_ready():
            logger.warning(f"모드 전환 요청 실패 ({mode}): robot 서비스 응답 없음")
            current_mode = (self._hub.mode_status or {}).get("mode")
            await self._hub.broadcast_state({
                "type": "mode_status",
                "mode": current_mode,
                "switching": False,
                "ok": False,
                "message": f"{mode} 전환 실패: robot 서비스 응답 없음",
            })
            return
        mode_future = self._set_mode_client.call_async(SetMode.Request(mode=mode))
        mode_future.add_done_callback(functools.partial(self._on_set_mode_done, mode))

    def _read_armed(self) -> bool:
        """허브의 제어 중 여부 조회 콜백. 반환: robot 서비스 제어 중 여부."""
        return self._armed

    # ── 서비스 응답 (실행기 스레드) ──────────────────────────────────────────

    def _on_command_done(self, command: str, command_future):
        """명령 서비스 응답을 로그로 남긴다. 반환값 없음."""
        self._on_service_done(f"명령 {command}", command_future)

    def _on_set_mode_done(self, mode: str, mode_future):
        """모드 전환 서비스 응답을 로그로 남긴다 (전환 결과는 mode_status로 온다). 반환값 없음."""
        self._on_service_done(f"모드 전환 {mode}", mode_future)

    def _on_service_done(self, request_name: str, service_future):
        """서비스 응답의 성공 여부와 메시지를 로그로 남긴다. 반환값 없음."""
        error = service_future.exception()
        if error is not None:
            logger.error(f"{request_name} 요청 예외: {type(error).__name__}: {error}")
            return
        response = service_future.result()
        if response.success:
            logger.info(f"{request_name} 요청 수락: {response.message}")
        else:
            logger.warning(f"{request_name} 요청 거부: {response.message}")

    # ── robot → 허브 (실행기 스레드에서 asyncio 루프로 넘김) ──────────────────

    def _on_web_state(self, message: String):
        """웹 상태 수신 콜백: 전 클라이언트 방송을 루프에 넘긴다. 반환값 없음."""
        self._loop.call_soon_threadsafe(self._hub.broadcast_state_text, message.data)
        self._state_count += 1

    def _on_robot_config(self, message: String):
        """로봇 메시 구성 수신 콜백: 신규 접속용 초기 상태로 보관한다. 반환값 없음."""
        robot_config = json.loads(message.data)
        self._loop.call_soon_threadsafe(setattr, self._hub, "robot_config", robot_config)

        # 리타게팅용 로봇 기하 보관
        if "flange_to_tcp" in robot_config and "head_gaze_zero" in robot_config:
            self._flange_to_tcp = {side: np.asarray(matrix, dtype=float) for side, matrix in robot_config["flange_to_tcp"].items()}
            self._head_gaze_zero = tuple(robot_config["head_gaze_zero"])
        else:
            logger.warning("robot_config에 flange_to_tcp·head_gaze_zero 없음 — 팔·머리 목표 발행 불가")
        logger.info(f"로봇 메시 구성 수신: 링크 {len(robot_config.get('links', []))}개")

    def _on_mode_status(self, message: String):
        """모드 상태 수신 콜백: 신규 접속용 초기 상태로 보관한다 (방송은 /web/state로 온다). 반환값 없음."""
        mode_status = json.loads(message.data)
        self._loop.call_soon_threadsafe(setattr, self._hub, "mode_status", mode_status)

    def _on_image(self, message: CompressedImage):
        """영상 프레임 수신 콜백: 전 클라이언트 image 채널 방송을 루프에 넘긴다. 반환값 없음."""
        self._loop.call_soon_threadsafe(self._hub.broadcast_image, bytes(message.data))
        self._image_count += 1

    def _on_camera_info(self, message: CameraInfo):
        """카메라 내부 파라미터 수신 콜백: 스크린 꼭짓점을 계산해 신규 접속용으로 보관하고 방송한다. 반환값 없음."""
        camera_screen = {
            "type": "camera_screen",
            "width": message.width,
            "height": message.height,
            "corners": camera_screen_corners(message, config.IMAGE_SCREEN_DISTANCE_M),
        }
        self._loop.call_soon_threadsafe(self._apply_camera_screen, camera_screen)
        logger.info(
            f"카메라 스크린 갱신: {message.width}x{message.height}, fx {message.k[0]:.1f}, "
            f"거리 {config.IMAGE_SCREEN_DISTANCE_M:.1f} m"
        )

    def _apply_camera_screen(self, camera_screen: dict):
        """카메라 스크린 배치를 신규 접속용으로 보관하고 전 클라이언트에 방송한다 (asyncio 루프에서 실행). 반환값 없음."""
        self._hub.camera_screen = camera_screen
        self._hub.broadcast_state_text(json.dumps(camera_screen))

    def _on_arm_state(self, side: str, message: PoseStamped):
        """현재 link_arm_6 포즈 수신 콜백: 손별 (pos, quat)로 보관한다. 반환값 없음."""
        pose = interfaces.msg_to_pose(message.pose)
        self._arm_states[side] = (pose["pos"], pose["quat"])

    def _on_control_state(self, message: String):
        """제어 상태 수신 콜백: {mode, sync_epoch}를 보관한다 (mode가 바뀌면 로그). 반환값 없음."""
        control_state = json.loads(message.data)
        if control_state.get("mode") != self._control_state.get("mode"):
            logger.info(f"robot 제어 상태: {self._control_state.get('mode')} → {control_state.get('mode')}")
        self._control_state = control_state

    def _on_armed(self, message: Bool):
        """제어 중 여부 수신 콜백: 값을 보관한다. 반환값 없음."""
        self._armed = bool(message.data)
        logger.info(f"robot 제어 상태: {'제어 중' if self._armed else '대기'}")

    def _log_stats(self):
        """상태 로그 타이머: 포즈 발행률·상태 수신률·영상 수신률을 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        elapsed = max(now - self._stats_t, 1e-6)
        robot_ready = self._set_mode_client is not None and self._set_mode_client.service_is_ready()
        logger.info(
            f"포즈 발행 {self._pose_count / elapsed:.1f} Hz, 팔 목표 발행 {self._arm_target_count / elapsed:.1f} Hz, "
            f"상태 수신 {self._state_count / elapsed:.1f} Hz, "
            f"영상 수신 {self._image_count / elapsed:.1f} Hz, robot 서비스 {'연결' if robot_ready else '없음'}, "
            f"제어 {'중' if self._armed else '대기'}"
        )
        self._pose_count = 0
        self._arm_target_count = 0
        self._state_count = 0
        self._image_count = 0
        self._stats_t = now
