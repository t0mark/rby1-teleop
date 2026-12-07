"""조작자 링크: robot 서비스의 제어 인터페이스 창구로, 입력 쪽(vr·glove·vision·정책)의 목표·명령을 받고 로봇 상태를 발행한다.

목표 입력 (모두 header.stamp 필수)
- 팔 Cartesian 목표 /robot/{side}/arm_target, 관절 목표 /robot/joint_target(토르소·팔·머리 일부), 손 목표 /robot/hand_target
- stamp가 0이거나, 현재보다 TARGET_STAMP_FUTURE_TOLERANCE_S 넘게 미래이거나, 이미 신선도 한계를 넘은 목표는 거부한다
- 신선도는 stamp 기준이다 (팔·관절 POSE_STALE_S, 손 HAND_TARGET_STALE_S). 보내는 PC와 시계 동기화가 전제다
팔 제어 모드: /robot/{side}/set_control_mode(cartesian·joint)로 입력 쪽이 명시적으로 전환한다 (기본 cartesian).
robot 서비스의 제어기·모드 매니저가 이 객체를 허브로 받아 쓴다.
"""

import asyncio
import functools
import json
import logging
import math
import threading
import time

from geometry_msgs.msg import PoseStamped, WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from teleop_msgs.srv import SetMode

from teleop.robot.robot_model import IK_JOINT_NAMES
from teleop.ros import interfaces
from teleop.utils import config

logger = logging.getLogger("operator_link")

# 명령 래치 우선순위: 대기 중인 명령보다 낮은 순위의 새 명령은 대기 명령을 덮지 못한다
_COMMAND_PRIORITY = {"start": 0, "ready": 0, "home": 1, "stop": 2}
# 제어 중 여부 확인·발행 주기(Hz)
_ARMED_CHECK_HZ = 10.0
# 관절 목표로 받는 관절 (토르소·양팔·머리)
_JOINT_TARGET_NAMES = frozenset(IK_JOINT_NAMES + ["head_0", "head_1"])


class OperatorLink:
    """목표 입력 상태(팔·관절·손 목표, 팔 제어 모드, 명령 래치)와 ROS 발행·구독·서비스를 소유한다."""

    def __init__(self, node):
        """node: 발행·구독·서비스를 만들 rclpy 노드."""
        # ROS 노드와 asyncio 루프 (start에서 설정)
        self._node = node
        self._loop: asyncio.AbstractEventLoop | None = None

        # 목표 입력 (값, stamp 초): 손별 팔 목표 (pos, quat), 관절별 관절 목표, 손별 손 목표 (굽힘)
        self._arm_targets = {side: (None, 0.0) for side in interfaces.SIDES}
        self._joint_targets: dict[str, tuple[float, float]] = {}
        self._hand_targets = {side: (None, 0.0) for side in interfaces.SIDES}
        # 팔·관절 목표 중 가장 최근 stamp (입력 두절 판단용, 받은 적 없으면 0.0)
        self._latest_target_stamp = 0.0

        # 팔별 제어 모드 (cartesian·joint, 입력 쪽 서비스 요청으로 전환)
        self._arm_modes = {side: "cartesian" for side in interfaces.SIDES}

        # 래치된 명령 (락으로 보호)
        self._command_lock = threading.Lock()
        self._pending_command: str | None = None

        # 모드 매니저 콜백, 마지막 발행한 제어 중 여부
        self._on_set_mode = None
        self._armed_provider = None
        self._last_armed: bool | None = None

        # 발행자 (start에서 생성)
        self._geometry_publisher = None
        self._mode_status_publisher = None
        self._armed_publisher = None
        self._joint_states_publisher = None
        self._joint_commands_publisher = None
        self._ft_publishers = {}
        self._robot_status_publisher = None
        self._diagnostics_publisher = None
        self._arm_state_publishers = {}
        self._control_state_publisher = None

        # 마지막으로 발행한 제어 상태 (바뀔 때만 발행)
        self._last_control_state = None

        # 거부한 목표: 사유별 누적 횟수와 마지막 경고 시각
        self._reject_counts: dict[str, int] = {}
        self._reject_log_t: dict[str, float] = {}

        # 통계: 목표 수신 횟수와 통계 시작 시각
        self._arm_rx_count = 0
        self._joint_rx_count = 0
        self._hand_rx_count = 0
        self._stats_t = time.monotonic()

    # ── 속성 ────────────────────────────────────────────────────────────────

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

    def arm_modes(self) -> dict[str, str]:
        """팔별 제어 모드 {side: cartesian 또는 joint}를 반환한다."""
        return dict(self._arm_modes)

    def arm_target(self, side: str) -> tuple | None:
        """손별 팔 목표 (pos(3), quat(x,y,z,w)) — base 기준 link_arm_6 포즈를 반환한다 (없거나 stamp가 POSE_STALE_S 초과면 None)."""
        value, stamp = self._arm_targets[side]
        if value is None or self._now() - stamp > config.POSE_STALE_S:
            return None
        return value

    def joint_targets(self) -> dict[str, float]:
        """관절 목표 {관절명: rad}를 반환한다 (stamp가 POSE_STALE_S 이내인 관절만 담는다)."""
        now = self._now()
        return {
            name: value
            for name, (value, stamp) in list(self._joint_targets.items())
            if now - stamp <= config.POSE_STALE_S
        }

    def hand_targets(self) -> dict[str, list[float]]:
        """손별 손가락 목표 {side: 굽힘 [6] 0-1}를 반환한다 (stamp가 HAND_TARGET_STALE_S 이내인 손만 담는다)."""
        now = self._now()
        return {
            side: list(values)
            for side, (values, stamp) in self._hand_targets.items()
            if values is not None and now - stamp <= config.HAND_TARGET_STALE_S
        }

    def input_age_s(self) -> float:
        """팔·관절 목표 중 가장 최근 stamp로부터 경과 시간(초)을 반환한다 (입력 두절 판단용, 받은 적 없으면 inf)."""
        if self._latest_target_stamp == 0.0:
            return float("inf")
        return self._now() - self._latest_target_stamp

    # ── 기동 ────────────────────────────────────────────────────────────────

    def start(self):
        """발행자·구독·서비스·타이머를 만든다 (asyncio 루프 안에서 호출). 반환값 없음."""
        self._loop = asyncio.get_running_loop()
        node = self._node

        # 로봇 기하·모드 상태·로봇 상태(관절·FT·하드웨어·제어 진단) 발행자
        self._geometry_publisher = node.create_publisher(String, interfaces.TOPIC_ROBOT_GEOMETRY, interfaces.LATCHED_QOS)
        self._mode_status_publisher = node.create_publisher(String, interfaces.TOPIC_MODE_STATUS, interfaces.LATCHED_QOS)
        self._armed_publisher = node.create_publisher(Bool, interfaces.TOPIC_ROBOT_ARMED, interfaces.LATCHED_QOS)
        self._joint_states_publisher = node.create_publisher(
            JointState, interfaces.TOPIC_ROBOT_JOINT_STATES, interfaces.STREAM_QOS,
        )
        self._joint_commands_publisher = node.create_publisher(
            JointState, interfaces.TOPIC_ROBOT_JOINT_COMMANDS, interfaces.STREAM_QOS,
        )
        self._ft_publishers = {
            side: node.create_publisher(WrenchStamped, interfaces.TOPIC_FT_SENSOR[side], interfaces.STREAM_QOS)
            for side in interfaces.SIDES
        }
        self._robot_status_publisher = node.create_publisher(String, interfaces.TOPIC_ROBOT_STATUS, interfaces.LATCHED_QOS)
        self._diagnostics_publisher = node.create_publisher(
            String, interfaces.TOPIC_CONTROL_DIAGNOSTICS, interfaces.STREAM_QOS,
        )

        # 제어 인터페이스: 팔 상태·제어 상태 발행자
        self._arm_state_publishers = {
            side: node.create_publisher(PoseStamped, interfaces.TOPIC_ARM_STATE[side], interfaces.STREAM_QOS)
            for side in interfaces.SIDES
        }
        self._control_state_publisher = node.create_publisher(
            String, interfaces.TOPIC_CONTROL_STATE, interfaces.LATCHED_QOS,
        )

        # 제어 인터페이스: 팔 Cartesian·관절·손 목표 구독
        for side in interfaces.SIDES:
            node.create_subscription(
                PoseStamped, interfaces.TOPIC_ARM_TARGET[side], functools.partial(self._on_arm_target, side),
                interfaces.STREAM_QOS,
            )
        node.create_subscription(JointState, interfaces.TOPIC_JOINT_TARGET, self._on_joint_target, interfaces.QUEUED_QOS)
        node.create_subscription(JointState, interfaces.TOPIC_HAND_TARGET, self._on_hand_target, interfaces.QUEUED_QOS)

        # 제어 명령·모드 전환·팔 제어 모드 전환 서비스
        for command, service_name in interfaces.SRV_ROBOT_COMMANDS.items():
            node.create_service(Trigger, service_name, functools.partial(self._on_command_request, command))
        node.create_service(SetMode, interfaces.SRV_ROBOT_SET_MODE, self._on_set_mode_request)
        for side in interfaces.SIDES:
            node.create_service(
                SetMode, interfaces.SRV_ARM_CONTROL_MODE[side], functools.partial(self._on_arm_mode_request, side),
            )

        # 제어 중 여부 발행·상태 로그 타이머
        node.create_timer(1.0 / _ARMED_CHECK_HZ, self._publish_armed)
        node.create_timer(config.ROS_STATS_INTERVAL_S, self._log_stats)
        logger.info(
            "조작자 링크 시작 (제어 인터페이스: 팔 link_arm_6 포즈·관절 목표(토르소·팔·머리)·손 Inspire 각도 0-1000, "
            f"stamp 필수, 팔 제어 모드 {self._arm_modes})"
        )

    # ── 발행 ────────────────────────────────────────────────────────────────

    def publish_geometry(self, geometry: dict):
        """로봇 기하 {flange_to_tcp, head_gaze_zero}를 /robot/geometry로 발행한다 (마지막 값 유지). 반환값 없음."""
        self._publish_json(self._geometry_publisher, geometry)

    def publish_mode_status(self, mode_status: dict):
        """모드 상태 {mode, switching, ok, message}를 /robot/mode_status로 발행한다 (마지막 값 유지). 반환값 없음."""
        self._publish_json(self._mode_status_publisher, mode_status)

    def publish_arm_state(self, flange_poses: dict[str, tuple]):
        """손별 현재 link_arm_6 포즈 {side: (pos, quat)}를 /robot/{side}/arm_state로 발행한다. 반환값 없음."""
        if not self._arm_state_publishers:
            return
        stamp = self._node.get_clock().now().to_msg()
        for side, (pos, quat) in flange_poses.items():
            self._arm_state_publishers[side].publish(interfaces.pose_stamped(pos, quat, stamp))

    def publish_control_state(self, control_state: dict):
        """제어 상태 {mode, sync_epoch, arm_modes, disarm_reason}가 바뀌었을 때만 /robot/control_state로 발행한다 (래치 토픽). 반환값 없음."""
        if self._control_state_publisher is None or control_state == self._last_control_state:
            return
        self._publish_json(self._control_state_publisher, control_state)
        self._last_control_state = control_state

    def publish_control_diagnostics(self, diagnostics: dict):
        """제어 진단(그룹별 모드·목표 수신·클램프·한계 도달, 최근접 충돌 쌍)을 /robot/control_diagnostics로 발행한다. 반환값 없음."""
        self._publish_json(self._diagnostics_publisher, diagnostics)

    def publish_robot_status(self, robot_status: dict):
        """로봇 하드웨어 상태를 /robot/status로 발행한다 (마지막 값 유지). 반환값 없음."""
        self._publish_json(self._robot_status_publisher, robot_status)

    def publish_joint_states(self, measurements: dict[str, dict[str, float]]):
        """몸 관절 측정값 {position/velocity/torque: {관절명: 값}}을 /robot/joint_states로 발행한다. 반환값 없음."""
        if self._joint_states_publisher is None:
            return
        positions = measurements["position"]
        velocities = measurements.get("velocity", {})
        torques = measurements.get("torque", {})

        # 위치 순서대로 속도·토크를 맞춰 싣는다 (없는 값은 0)
        message = JointState()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.name = list(positions.keys())
        message.position = [float(positions[name]) for name in message.name]
        message.velocity = [float(velocities.get(name, 0.0)) for name in message.name]
        message.effort = [float(torques.get(name, 0.0)) for name in message.name]
        self._joint_states_publisher.publish(message)

    def publish_joint_commands(self, named: dict[str, float]):
        """몸 관절 명령 {관절명: rad}을 /robot/joint_commands로 발행한다. 반환값 없음."""
        if self._joint_commands_publisher is None:
            return
        message = JointState()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.name = list(named.keys())
        message.position = [float(value) for value in named.values()]
        self._joint_commands_publisher.publish(message)

    def publish_ft_sensors(self, ft_sensors: dict[str, tuple[list[float], list[float]]]):
        """손목 FT 센서 {side: (힘, 토크)}를 /robot/{side}/ft_sensor로 발행한다. 반환값 없음."""
        if not self._ft_publishers:
            return
        stamp = self._node.get_clock().now().to_msg()
        for side, (force, torque) in ft_sensors.items():
            self._ft_publishers[side].publish(
                interfaces.wrench_stamped(force, torque, stamp, interfaces.FT_SENSOR_FRAME_IDS[side])
            )

    def _publish_json(self, publisher, payload: dict | None):
        """사전을 JSON 문자열로 발행한다 (발행자 생성 전이거나 값이 없으면 무시). 반환값 없음."""
        if publisher is None or payload is None:
            return
        publisher.publish(String(data=json.dumps(payload, ensure_ascii=False)))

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

    # ── 목표 검사 ───────────────────────────────────────────────────────────

    def _now(self) -> float:
        """ROS 시계의 현재 시각(초)을 반환한다 (목표 stamp와 같은 기준)."""
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _accepted_stamp(self, kind: str, stamp, stale_s: float) -> float | None:
        """목표 stamp를 검사해 초로 반환한다 (0·미래·이미 오래된 stamp면 거부 기록 후 None)."""
        stamp_sec = interfaces.stamp_to_sec(stamp)
        age = self._now() - stamp_sec

        # 거부 사유: stamp 없음, 허용 오차를 넘는 미래, 신선도 한계를 넘은 과거
        if stamp_sec == 0.0:
            self._reject(f"{kind} stamp 없음")
            return None
        if age < -config.TARGET_STAMP_FUTURE_TOLERANCE_S:
            self._reject(f"{kind} 미래 stamp ({-age:.3f}초 앞섬, 시계 동기화 확인)")
            return None
        if age > stale_s:
            self._reject(f"{kind} 오래된 stamp ({age:.3f}초 지남)")
            return None
        return stamp_sec

    def _reject(self, reason: str):
        """거부 사유별로 횟수를 세고 TARGET_REJECT_LOG_INTERVAL_S마다 누적 횟수와 함께 경고한다. 반환값 없음."""
        self._reject_counts[reason] = self._reject_counts.get(reason, 0) + 1
        now = time.monotonic()
        if now - self._reject_log_t.get(reason, -math.inf) < config.TARGET_REJECT_LOG_INTERVAL_S:
            return
        logger.warning(f"목표 거부: {reason} (최근 {self._reject_counts[reason]}회)")
        self._reject_counts[reason] = 0
        self._reject_log_t[reason] = now

    # ── ROS 콜백 (실행기 스레드) ─────────────────────────────────────────────

    def _on_arm_target(self, side: str, message: PoseStamped):
        """팔 목표 수신 콜백: stamp·기준 프레임을 검사해 base 기준 link_arm_6 포즈를 보관한다. 반환값 없음."""
        if message.header.frame_id not in ("", interfaces.ARM_FRAME_ID):
            self._reject(f"팔 목표 {side} 기준 프레임 {message.header.frame_id!r} (base만 허용)")
            return
        stamp = self._accepted_stamp(f"팔 목표 {side}", message.header.stamp, config.POSE_STALE_S)
        if stamp is None:
            return
        pose = interfaces.msg_to_pose(message.pose)
        self._arm_targets[side] = ((pose["pos"], pose["quat"]), stamp)
        self._latest_target_stamp = max(self._latest_target_stamp, stamp)
        self._arm_rx_count += 1

    def _on_joint_target(self, message: JointState):
        """관절 목표 수신 콜백: stamp를 검사해 관절별 목표를 보관한다 (모르는 관절·유한하지 않은 값은 무시). 반환값 없음."""
        stamp = self._accepted_stamp("관절 목표", message.header.stamp, config.POSE_STALE_S)
        if stamp is None:
            return

        # 관절별 보관 (모르는 관절·이름과 값 개수 불일치·유한하지 않은 값은 거부 기록)
        if len(message.name) != len(message.position):
            self._reject("관절 목표 이름·값 개수 불일치")
            return
        for name, value in zip(message.name, message.position):
            if name not in _JOINT_TARGET_NAMES:
                self._reject(f"관절 목표 모르는 관절 {name}")
                continue
            if not math.isfinite(value):
                self._reject(f"관절 목표 유한하지 않은 값 {name}")
                continue
            self._joint_targets[name] = (float(value), stamp)
        self._latest_target_stamp = max(self._latest_target_stamp, stamp)
        self._joint_rx_count += 1

    def _on_hand_target(self, message: JointState):
        """손 목표 수신 콜백: stamp를 검사해 손별 굽힘을 보관한다. 반환값 없음."""
        stamp = self._accepted_stamp("손 목표", message.header.stamp, config.HAND_TARGET_STALE_S)
        if stamp is None:
            return
        for side, values in interfaces.hand_target_to_fingers(message).items():
            self._hand_targets[side] = (values, stamp)
        self._hand_rx_count += 1

    def _on_arm_mode_request(self, side: str, request, response):
        """팔 제어 모드 전환 서비스 콜백: cartesian·joint 중 하나로 바꾼다. 반환: 응답 (수락 여부)."""
        mode = request.mode
        if mode not in interfaces.ARM_CONTROL_MODES:
            logger.warning(f"팔 {side} 제어 모드 요청 거부: {mode!r} (허용 {interfaces.ARM_CONTROL_MODES})")
            response.success = False
            response.message = f"알 수 없는 모드 {mode!r}, 허용 {list(interfaces.ARM_CONTROL_MODES)}"
            return response

        # 모드 변경 (같은 모드면 그대로)
        if mode != self._arm_modes[side]:
            logger.warning(f"팔 {side} 제어 모드 전환 요청: {self._arm_modes[side]} → {mode}")
            self._arm_modes[side] = mode
        response.success = True
        response.message = f"팔 {side} 제어 모드 {mode}"
        return response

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
        """상태 로그 타이머: 목표 수신률·팔 제어 모드를 남기고 카운터를 비운다. 반환값 없음."""
        now = time.monotonic()
        elapsed = max(now - self._stats_t, 1e-6)
        logger.info(
            f"목표 수신: 팔 {self._arm_rx_count / elapsed:.1f} Hz, 관절 {self._joint_rx_count / elapsed:.1f} Hz "
            f"(최근 {self.input_age_s():.2f}초 전), 손 {self._hand_rx_count / elapsed:.1f} Hz | 팔 제어 모드 {self._arm_modes}"
        )
        self._arm_rx_count = 0
        self._joint_rx_count = 0
        self._hand_rx_count = 0
        self._stats_t = now
