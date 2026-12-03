"""조작자 링크: robot 서비스의 제어 인터페이스 창구로, 입력 쪽(vr·glove·외부)의 목표·명령을 받고 로봇 상태를 발행한다.

robot 서비스의 제어기·상태 방송·모드 매니저가 이 객체를 허브로 받아 쓴다.
"""

import asyncio
import functools
import json
import logging
import threading
import time

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from teleop_msgs.srv import SetMode

from teleop.ros import interfaces
from teleop.utils import config

logger = logging.getLogger("operator_link")

# 명령 래치 우선순위: 대기 중인 명령보다 낮은 순위의 새 명령은 대기 명령을 덮지 못한다
_COMMAND_PRIORITY = {"start": 0, "ready": 0, "home": 1, "stop": 2}
# 제어 중 여부 확인·발행 주기(Hz)
_ARMED_CHECK_HZ = 10.0
# 머리 관절 이름
_HEAD_JOINTS = ("head_0", "head_1")


class OperatorLink:
    """목표 입력 상태(팔·머리·손 목표, 명령 래치), 웹 시각화 상태, ROS 발행·구독·서비스를 소유한다."""

    def __init__(self, node):
        """node: 발행·구독·서비스를 만들 rclpy 노드."""
        # ROS 노드와 asyncio 루프 (start에서 설정)
        self._node = node
        self._loop: asyncio.AbstractEventLoop | None = None

        # 목표 입력: 손별 팔 목표 ((pos, quat), 수신 시각), 머리 목표 (dict, 수신 시각), 출처·손별 손 목표 ({side: (굽힘, 수신 시각)})
        self._arm_targets = {side: (None, 0.0) for side in interfaces.SIDES}
        self._head_target = (None, 0.0)
        self._hand_targets = {source: {} for source in interfaces.HAND_SOURCES}

        # 래치된 명령 (락으로 보호)
        self._command_lock = threading.Lock()
        self._pending_command: str | None = None

        # 신규 웹 접속용 상태, 모드 매니저 콜백, 마지막 발행한 제어 중 여부
        self._robot_config: dict | None = None
        self._mode_status: dict | None = None
        self._on_set_mode = None
        self._armed_provider = None
        self._last_armed: bool | None = None

        # 발행자 (start에서 생성)
        self._state_publisher = None
        self._robot_config_publisher = None
        self._mode_status_publisher = None
        self._armed_publisher = None
        self._joint_states_publisher = None
        self._joint_commands_publisher = None
        self._arm_state_publishers = {}
        self._control_state_publisher = None

        # 마지막으로 발행한 제어 상태 (바뀔 때만 발행)
        self._last_control_state = None

        # 통계: 목표 수신·상태 방송 횟수와 통계 시작 시각
        self._arm_rx_count = 0
        self._head_rx_count = 0
        self._hand_rx_counts = {source: 0 for source in interfaces.HAND_SOURCES}
        self._state_count = 0
        self._stats_t = time.monotonic()

    # ── 속성 ────────────────────────────────────────────────────────────────

    @property
    def robot_config(self) -> dict | None:
        """웹 신규 접속에 1회 보내는 로봇 메시 구성 메시지."""
        return self._robot_config

    @robot_config.setter
    def robot_config(self, robot_config: dict | None):
        self._robot_config = robot_config
        self._publish_json(self._robot_config_publisher, robot_config)

    @property
    def mode_status(self) -> dict | None:
        """웹 신규 접속에 1회 보내는 현재 모드 상태 메시지."""
        return self._mode_status

    @mode_status.setter
    def mode_status(self, mode_status: dict | None):
        self._mode_status = mode_status
        self._publish_json(self._mode_status_publisher, mode_status)

    @property
    def on_set_mode(self):
        """set_mode 요청 처리 콜백 (async, mode 문자열 인자)."""
        return self._on_set_mode

    @on_set_mode.setter
    def on_set_mode(self, handler):
        self._on_set_mode = handler
        logger.info(f"set_mode 처리 콜백 {'등록' if handler is not None else '해제'}")

    @property
    def armed_provider(self):
        """로봇 제어 중(armed) 여부를 반환하는 콜백 (None이면 대기로 간주)."""
        return self._armed_provider

    @armed_provider.setter
    def armed_provider(self, provider):
        self._armed_provider = provider
        logger.info(f"제어 상태 조회 콜백 {'등록' if provider is not None else '해제'}")

    # ── 목표 조회 (제어 루프) ────────────────────────────────────────────────

    def take_command(self) -> str | None:
        """래치된 최신 명령을 꺼내 반환하고 비운다 (없으면 None)."""
        with self._command_lock:
            command = self._pending_command
            self._pending_command = None
        return command

    def arm_target(self, side: str) -> tuple | None:
        """손별 팔 목표 (pos(3), quat(x,y,z,w)) — base 기준 link_arm_6 포즈를 반환한다 (없거나 POSE_STALE_S 초과면 None)."""
        value, rx_mono = self._arm_targets[side]
        if value is None or time.monotonic() - rx_mono > config.POSE_STALE_S:
            return None
        return value

    def head_target(self) -> dict[str, float] | None:
        """머리 목표 {head_0, head_1}(rad)를 반환한다 (없거나 POSE_STALE_S 초과면 None)."""
        value, rx_mono = self._head_target
        if value is None or time.monotonic() - rx_mono > config.POSE_STALE_S:
            return None
        return dict(value)

    def hand_targets(self) -> dict[str, tuple[list[float], str]]:
        """손별 손가락 목표 {side: (굽힘 [6] 0-1, 출처)}를 반환한다 (출처 우선순위 순으로 신선한 값, 없는 손은 빠진다)."""
        now = time.monotonic()
        targets = {}
        for source in interfaces.HAND_SOURCES:
            for side, (values, rx_mono) in list(self._hand_targets[source].items()):
                # 손별로 신선도 검사 (한쪽 손만 끊겨도 그 손은 다음 출처로 넘어간다)
                if now - rx_mono > config.HAND_TARGET_STALE_S:
                    continue
                targets.setdefault(side, (list(values), source))
        return targets

    def input_age_s(self) -> float:
        """팔 목표 최근 수신 후 경과 시간(초)을 반환한다 (입력 두절 판단용, 받은 적 없으면 inf)."""
        latest = max(rx_mono for _, rx_mono in self._arm_targets.values())
        return float("inf") if latest == 0.0 else time.monotonic() - latest

    # ── 기동 ────────────────────────────────────────────────────────────────

    def start(self):
        """발행자·구독·서비스·타이머를 만든다 (asyncio 루프 안에서 호출). 반환값 없음."""
        self._loop = asyncio.get_running_loop()
        node = self._node

        # 웹 시각화·로봇 상태 발행자
        self._state_publisher = node.create_publisher(String, interfaces.TOPIC_WEB_STATE, interfaces.WEB_STATE_QOS)
        self._robot_config_publisher = node.create_publisher(
            String, interfaces.TOPIC_WEB_ROBOT_CONFIG, interfaces.LATCHED_QOS,
        )
        self._mode_status_publisher = node.create_publisher(
            String, interfaces.TOPIC_WEB_MODE_STATUS, interfaces.LATCHED_QOS,
        )
        self._armed_publisher = node.create_publisher(Bool, interfaces.TOPIC_ROBOT_ARMED, interfaces.LATCHED_QOS)
        self._joint_states_publisher = node.create_publisher(
            JointState, interfaces.TOPIC_ROBOT_JOINT_STATES, interfaces.STREAM_QOS,
        )
        self._joint_commands_publisher = node.create_publisher(
            JointState, interfaces.TOPIC_ROBOT_JOINT_COMMANDS, interfaces.STREAM_QOS,
        )

        # 제어 인터페이스: 팔 상태·제어 상태 발행자
        self._arm_state_publishers = {
            side: node.create_publisher(PoseStamped, interfaces.TOPIC_ARM_STATE[side], interfaces.STREAM_QOS)
            for side in interfaces.SIDES
        }
        self._control_state_publisher = node.create_publisher(
            String, interfaces.TOPIC_CONTROL_STATE, interfaces.LATCHED_QOS,
        )

        # 제어 인터페이스: 팔·머리·손 목표 구독
        for side in interfaces.SIDES:
            node.create_subscription(
                PoseStamped, interfaces.TOPIC_ARM_TARGET[side], functools.partial(self._on_arm_target, side),
                interfaces.STREAM_QOS,
            )
        node.create_subscription(JointState, interfaces.TOPIC_HEAD_TARGET, self._on_head_target, interfaces.STREAM_QOS)
        node.create_subscription(JointState, interfaces.TOPIC_HAND_TARGET, self._on_hand_target, interfaces.WEB_STATE_QOS)

        # 제어 명령·모드 전환 서비스
        for command, service_name in interfaces.SRV_ROBOT_COMMANDS.items():
            node.create_service(Trigger, service_name, functools.partial(self._on_command_request, command))
        node.create_service(SetMode, interfaces.SRV_ROBOT_SET_MODE, self._on_set_mode_request)

        # 제어 중 여부 발행·상태 로그 타이머
        node.create_timer(1.0 / _ARMED_CHECK_HZ, self._publish_armed)
        node.create_timer(config.ROS_STATS_INTERVAL_S, self._log_stats)
        logger.info("조작자 링크 시작 (제어 인터페이스: 팔 link_arm_6 포즈, 머리 관절각, 손 Inspire 각도 0-1000)")

    # ── 발행 ────────────────────────────────────────────────────────────────

    async def broadcast_state(self, state: dict):
        """robot_state·mode_status 등 웹 발신 JSON 메시지를 /web/state로 발행한다. 반환값 없음."""
        self._publish_json(self._state_publisher, state)
        self._state_count += 1

    def publish_arm_state(self, flange_poses: dict[str, tuple]):
        """손별 현재 link_arm_6 포즈 {side: (pos, quat)}를 /robot/{side}/arm_state로 발행한다. 반환값 없음."""
        if not self._arm_state_publishers:
            return
        stamp = self._node.get_clock().now().to_msg()
        for side, (pos, quat) in flange_poses.items():
            self._arm_state_publishers[side].publish(interfaces.pose_stamped(pos, quat, stamp))

    def publish_control_state(self, mode: str, sync_epoch: int):
        """제어 상태 {mode, sync_epoch}가 바뀌었을 때만 /robot/control_state로 발행한다 (래치 토픽). 반환값 없음."""
        control_state = {"mode": mode, "sync_epoch": sync_epoch}
        if self._control_state_publisher is None or control_state == self._last_control_state:
            return
        self._publish_json(self._control_state_publisher, control_state)
        self._last_control_state = control_state

    def publish_joint_states(self, named: dict[str, float]):
        """몸 관절 측정값 {관절명: rad}을 /robot/joint_states로 발행한다. 반환값 없음."""
        self._publish_joint_state(self._joint_states_publisher, named)

    def publish_joint_commands(self, named: dict[str, float]):
        """몸 관절 명령 {관절명: rad}을 /robot/joint_commands로 발행한다. 반환값 없음."""
        self._publish_joint_state(self._joint_commands_publisher, named)

    def _publish_joint_state(self, publisher, named: dict[str, float]):
        """관절값 사전을 JointState로 발행한다 (발행자 생성 전이면 무시). 반환값 없음."""
        if publisher is None:
            return
        message = JointState()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.name = list(named.keys())
        message.position = [float(value) for value in named.values()]
        publisher.publish(message)

    def _publish_json(self, publisher, payload: dict | None):
        """사전을 JSON 문자열로 발행한다 (발행자 생성 전이거나 값이 없으면 무시). 반환값 없음."""
        if publisher is None or payload is None:
            return
        publisher.publish(String(data=json.dumps(payload)))

    def _publish_armed(self):
        """제어 중 여부 타이머: 값이 바뀌면 /robot/armed로 발행한다. 반환값 없음."""
        # 제어 중 여부 조회
        try:
            armed = bool(self._armed_provider()) if self._armed_provider is not None else False
        except Exception as e:
            logger.error(f"제어 상태 조회 실패: {type(e).__name__}: {e}")
            return

        # 값이 바뀌었을 때만 발행
        if armed == self._last_armed:
            return
        self._armed_publisher.publish(Bool(data=armed))
        self._last_armed = armed
        logger.info(f"제어 상태 발행: {'제어 중' if armed else '대기'}")

    # ── ROS 콜백 (실행기 스레드) ─────────────────────────────────────────────

    def _on_arm_target(self, side: str, message: PoseStamped):
        """팔 목표 수신 콜백: base 기준 link_arm_6 포즈를 보관한다 (기준 프레임이 다르면 무시). 반환값 없음."""
        if message.header.frame_id not in ("", interfaces.ARM_FRAME_ID):
            logger.warning(f"팔 목표 {side} 기준 프레임 {message.header.frame_id!r} 무시 (base만 허용)")
            return
        pose = interfaces.msg_to_pose(message.pose)
        self._arm_targets[side] = ((pose["pos"], pose["quat"]), time.monotonic())
        self._arm_rx_count += 1

    def _on_head_target(self, message: JointState):
        """머리 목표 수신 콜백: head_0·head_1 각도를 보관한다 (둘 다 있어야 한다). 반환값 없음."""
        values = dict(zip(message.name, message.position))
        if not all(joint in values for joint in _HEAD_JOINTS):
            return
        self._head_target = ({joint: float(values[joint]) for joint in _HEAD_JOINTS}, time.monotonic())
        self._head_rx_count += 1

    def _on_hand_target(self, message: JointState):
        """손 목표 수신 콜백: 출처(frame_id)·손별로 굽힘과 수신 시각을 보관한다 (모르는 출처는 무시). 반환값 없음."""
        source = message.header.frame_id
        if source not in self._hand_targets:
            return
        fingers = interfaces.hand_target_to_fingers(message)
        rx_mono = time.monotonic()
        for side, values in fingers.items():
            self._hand_targets[source][side] = (values, rx_mono)
        self._hand_rx_counts[source] += 1

    def _on_command_request(self, command: str, request, response):
        """제어 명령 서비스 콜백: 명령을 우선순위에 따라 래치한다. 반환: 응답 (래치 여부)."""
        with self._command_lock:
            pending_command = self._pending_command

            # 대기 명령보다 우선순위가 낮은 새 명령은 버린다
            if pending_command is not None and _COMMAND_PRIORITY[command] < _COMMAND_PRIORITY[pending_command]:
                logger.warning(f"미처리 명령 {pending_command} 유지 — 명령 {command} 무시")
                response.success = False
                response.message = f"미처리 명령 {pending_command} 유지"
                return response

            # 새 명령으로 래치 갱신
            if pending_command is not None:
                logger.warning(f"미처리 명령 {pending_command} 를 새 명령 {command} 로 대체")
            self._pending_command = command

        logger.info(f"명령 수신: {command}")
        response.success = True
        response.message = f"{command} 래치"
        return response

    def _on_set_mode_request(self, request, response):
        """모드 전환 서비스 콜백: on_set_mode를 asyncio 루프에서 실행하도록 넘긴다. 반환: 응답 (수락 여부)."""
        if self._on_set_mode is None:
            logger.warning("set_mode 처리자 미등록 — 거부")
            response.success = False
            response.message = "set_mode 처리자 미등록"
            return response

        # asyncio 루프에서 전환 실행 (결과는 mode_status로 방송된다)
        logger.warning(f"모드 전환 요청 수신: {request.mode}")
        mode_future = asyncio.run_coroutine_threadsafe(self._on_set_mode(request.mode), self._loop)
        mode_future.add_done_callback(self._on_mode_future_done)
        response.success = True
        response.message = f"{request.mode} 전환 요청 수락"
        return response

    def _on_mode_future_done(self, mode_future):
        """모드 전환 실행 완료 시 예외를 로그로 남긴다. 반환값 없음."""
        if mode_future.cancelled():
            logger.warning("모드 전환 처리 취소됨")
            return
        error = mode_future.exception()
        if error is not None:
            logger.error(
                f"모드 전환 처리 중 예외: {type(error).__name__}: {error}",
                exc_info=(type(error), error, error.__traceback__),
            )

    def _log_stats(self):
        """상태 로그 타이머: 목표 수신률·상태 방송률을 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        elapsed = max(now - self._stats_t, 1e-6)
        hand_text = ", ".join(f"{source} {count / elapsed:.1f}" for source, count in self._hand_rx_counts.items())
        logger.info(
            f"목표 수신: 팔 {self._arm_rx_count / elapsed:.1f} Hz (최근 {self.input_age_s():.2f}초 전), "
            f"머리 {self._head_rx_count / elapsed:.1f} Hz, 손 [{hand_text}] Hz | 상태 방송 {self._state_count / elapsed:.1f} Hz"
        )
        self._arm_rx_count = 0
        self._head_rx_count = 0
        self._hand_rx_counts = {source: 0 for source in interfaces.HAND_SOURCES}
        self._state_count = 0
        self._stats_t = now
