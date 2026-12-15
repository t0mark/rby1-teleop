"""RBY1 로봇: rby1-sdk gRPC로 상태를 구독하고 관절 목표를 스트리밍한다.

연결(connect)은 읽기 전용이다: 전원이 꺼져 있을 때만 켜고 서보·Control Manager는 건드리지 않는다.
서보 투입·Control Manager 활성화는 제어 시작 시 prepare_control()에서만 한다.

명령: IK 관절각을 목표로 하는 스트림
    body = torso(6) + right_arm(7) + left_arm(7) 각각 JointImpedanceControlCommand, head(2) JointPositionCommand.
    관절 순서는 SDK 구성요소 순서(torso_0.., right_arm_0.., left_arm_0.., head_0..)대로 이름에서 조립한다.
이동부: 몸 스트림과 별도의 이동부 스트림으로 SE2VelocityCommand(vx, vy, wz)를 보낸다.

상태 콜백(SDK 스레드)은 최신 값 한 벌을 락으로 보호해 보관하고, 소비자는 스냅샷을 가져간다.
"""

import logging
import threading
import time

import numpy as np

from rby1_driver import config

logger = logging.getLogger("rby1")

# 명령 구성요소별 관절명 (SDK 모델 A의 DOF 순서와 일치)
_TORSO = [f"torso_{i}" for i in range(6)]
_RIGHT_ARM = [f"right_arm_{i}" for i in range(7)]
_LEFT_ARM = [f"left_arm_{i}" for i in range(7)]
_HEAD = [f"head_{i}" for i in range(2)]
COMMAND_JOINT_NAMES = _TORSO + _RIGHT_ARM + _LEFT_ARM + _HEAD

# 명령 스트림 우선순위: 몸(관절) 스트림, 이동부 스트림
BODY_STREAM_PRIORITY = 3
MOBILITY_STREAM_PRIORITY = 1
# 이동부 명령 control_hold_time(초): 다음 명령이 늦어도 마지막 속도를 유지하는 시간
MOBILITY_HOLD_TIME_S = 0.1
# 이동부 가속 한계: 선가속 (x, y) [m/s²], 각가속 [rad/s²]
MOBILITY_LINEAR_ACCELERATION_LIMIT = (10.0, 10.0)
MOBILITY_ANGULAR_ACCELERATION_LIMIT = 10.0


class Rby1Robot:
    """rby1-sdk 연결, 최신 관절 측정값, 명령 스트림을 소유한다."""

    def __init__(self, address: str = config.ROBOT_ADDRESS, rate_hz: float = config.ROBOT_STATE_RATE_HZ):
        """address: 로봇 gRPC 주소. rate_hz: 상태 구독 주기(Hz)."""
        self._address = address
        self._rate_hz = rate_hz

        # SDK 모듈·로봇 핸들·명령 스트림·관절 이름
        self._rby = None
        self._robot = None
        self._stream = None
        self._mobility_stream = None
        self._joint_names: list[str] = []

        # 최신 관절값(SDK 콜백 스레드와 공유)과 마지막 수신 시각(monotonic, 수신 전 0.0), 두절 로그 플래그
        self._lock = threading.Lock()
        self._positions: dict[str, float] | None = None
        # 최신 관절 속도·토크, 손목 FT 센서, 하드웨어 상태 (SDK 콜백 스레드와 공유)
        self._velocities: dict[str, float] = {}
        self._torques: dict[str, float] = {}
        self._ft_sensors: dict[str, tuple[list[float], list[float]]] | None = None
        self._hardware_status: dict = {}
        self._state_rx_mono = 0.0
        self._state_stale_logged = False
        self._connected = False

        # 명령에 실을 관절별 속도 상한과 연결당 1회 적용하는 머리 PID 게인 적용 여부
        self._velocity_limits: dict[str, float] = {}
        self._head_gains_applied = False

    # ── 속성 ────────────────────────────────────────────────────────────────

    @property
    def connected(self) -> bool:
        """현재 연결 상태를 반환한다."""
        return self._connected

    @property
    def streaming(self) -> bool:
        """명령 스트림이 열려 있으면 True."""
        return self._stream is not None

    @property
    def mobility_streaming(self) -> bool:
        """이동부 명령 스트림이 열려 있으면 True."""
        return self._mobility_stream is not None

    @property
    def joint_names(self) -> list[str]:
        """로봇이 보고하는 관절 이름 순서를 반환한다 (연결 전에는 빈 목록)."""
        return list(self._joint_names)

    def set_velocity_limits(self, limits: dict[str, float]):
        """명령에 실을 관절별 속도 상한 {관절명: rad/s}을 설정한다. 반환값 없음."""
        self._velocity_limits = dict(limits)

    # ── 연결·상태 ────────────────────────────────────────────────────────────

    def connect(self) -> bool:
        """로봇에 연결하고 상태 구독을 시작한다. 반환: 성공 여부 (실패는 예외 대신 False)."""
        # 선택 의존성 rby1-sdk 로드 (없으면 실로봇 비활성)
        try:
            import rby1_sdk as rby
        except ImportError as e:
            logger.warning(f"rby1-sdk를 불러올 수 없음, 실로봇 비활성: {e}")
            return False

        # 로봇 연결 (실패하면 False)
        try:
            robot = rby.create_robot_a(self._address)
            if not robot.connect():
                logger.warning(f"로봇 연결 실패: {self._address}")
                return False
        except Exception as e:
            logger.warning(f"로봇 연결 예외: {e!r}")
            return False

        # 핸들·관절 이름 보관과 전원 확인
        self._rby = rby
        self._robot = robot
        self._joint_names = list(robot.model().robot_joint_names)
        self._ensure_power()

        # 상태 구독: 콜백이 SDK 스레드에서 로봇 상태·Control Manager 상태와 함께 호출된다
        robot.start_state_update(self._on_state, self._rate_hz)
        self._connected = True
        logger.info(
            f"로봇 연결: {self._address}, 관절 {len(self._joint_names)}개, "
            f"상태 구독 {self._rate_hz:.0f} Hz"
        )
        return True

    def _ensure_power(self) -> bool:
        """전원이 꺼져 있으면 켠다. 반환: 전원이 켜져 있는지."""
        try:
            if self._robot.is_power_on(".*"):
                return True
            logger.warning("로봇 전원이 꺼져 있어 투입한다")
            if not self._robot.power_on(".*"):
                logger.error("전원 투입 실패")
                return False
            return True
        except Exception as e:
            logger.warning(f"전원 상태 확인 실패: {e!r}")
            return False

    def _on_state(self, state, control_manager_state):
        """상태 구독 콜백(SDK 스레드): 관절 위치·속도·토크, FT 센서, 하드웨어 상태를 보관한다. 반환값 없음."""
        # 관절값·FT·하드웨어 상태 변환
        try:
            positions = {name: float(value) for name, value in zip(self._joint_names, state.position)}
            velocities = {name: float(value) for name, value in zip(self._joint_names, state.velocity)}
            torques = {name: float(value) for name, value in zip(self._joint_names, state.torque)}
            ft_sensors = {
                side: (np.asarray(sensor.force, dtype=float).tolist(), np.asarray(sensor.torque, dtype=float).tolist())
                for side, sensor in (("left", state.ft_sensor_left), ("right", state.ft_sensor_right))
            }
            hardware_status = {
                "power": all(power.state == self._rby.PowerState.State.PowerOn for power in state.power_states),
                "emo_pressed": any(emo.state == self._rby.EMOState.State.Pressed for emo in state.emo_states),
                "ready": bool(np.all(state.is_ready)),
                "control_manager": control_manager_state.state.name,
                "battery": {
                    "voltage": float(state.battery_state.voltage),
                    "level_percent": float(state.battery_state.level_percent),
                },
            }
        except Exception as e:
            logger.warning(f"상태 파싱 실패: {e!r}")
            return

        # 최신 값과 수신 시각 보관
        with self._lock:
            self._positions = positions
            self._velocities = velocities
            self._torques = torques
            self._ft_sensors = ft_sensors
            self._hardware_status = hardware_status
            self._state_rx_mono = time.monotonic()

    def joint_positions(self) -> dict[str, float] | None:
        """최신 관절값 스냅샷을 반환한다 (수신 전이거나 ROBOT_STATE_STALE_S 넘게 갱신이 없으면 None)."""
        with self._lock:
            # 수신 전이면 없음, 마지막 수신 후 경과 시간으로 두절 판정
            if self._positions is None:
                return None
            age = time.monotonic() - self._state_rx_mono
            stale = age > config.ROBOT_STATE_STALE_S

            # 두절·복구 전이를 1회씩 로그로 남긴다
            if stale and not self._state_stale_logged:
                logger.warning(f"로봇 상태 수신 두절: {age:.2f}초 경과 — 측정값 무효")
                self._state_stale_logged = True
            elif not stale and self._state_stale_logged:
                logger.info("로봇 상태 수신 복구")
                self._state_stale_logged = False

            return None if stale else dict(self._positions)

    def joint_measurements(self) -> dict[str, dict[str, float]] | None:
        """최신 관절 측정값 {position/velocity/torque: {관절명: 값}}을 반환한다 (수신 전이거나 오래됐으면 None)."""
        positions = self.joint_positions()
        if positions is None:
            return None
        with self._lock:
            return {"position": positions, "velocity": dict(self._velocities), "torque": dict(self._torques)}

    def ft_sensors(self) -> dict[str, tuple[list[float], list[float]]] | None:
        """손목 FT 센서 {left/right: (힘[3] N, 토크[3] Nm)}를 반환한다 (수신 전이거나 오래됐으면 None)."""
        if self.joint_positions() is None:
            return None
        with self._lock:
            return dict(self._ft_sensors) if self._ft_sensors is not None else None

    def status(self) -> dict:
        """하드웨어 상태 {connected, streaming, mobility_streaming, power, emo_pressed, ready, control_manager, battery}를 반환한다 (상태 수신 전이면 연결·스트림만)."""
        with self._lock:
            hardware_status = dict(self._hardware_status)
        return {
            "connected": self._connected,
            "streaming": self.streaming,
            "mobility_streaming": self.mobility_streaming,
            **hardware_status,
        }

    # ── 제어 준비 ────────────────────────────────────────────────────────────

    def prepare_control(self) -> bool:
        """전원 → 서보 → CM 폴트 리셋 → 머리 PID 게인 → CM 활성화 순으로 제어를 준비한다 (준비된 단계는 건너뜀).

        반환: 성공 여부 (블로킹).
        """
        if self._robot is None:
            return False
        rby = self._rby
        robot = self._robot
        try:
            # 전원 확인
            if not self._ensure_power():
                return False

            # 서보 투입
            if robot.is_servo_on(".*"):
                logger.info("서보 이미 켜짐")
            else:
                logger.warning("서보 투입")
                if not robot.servo_on(".*"):
                    logger.error("서보 투입 실패")
                    return False

            # Control Manager 폴트 리셋
            cm = robot.get_control_manager_state()
            faulted = cm.state in (rby.ControlManagerState.State.MajorFault,
                                   rby.ControlManagerState.State.MinorFault)
            if faulted:
                logger.warning(f"Control Manager 폴트({cm.state}) 리셋")
                if not robot.reset_fault_control_manager():
                    logger.error("Control Manager 폴트 리셋 실패")
                    return False

            # 머리 PID 게인 적용 (연결당 1회)
            if not self._head_gains_applied:
                if not self._apply_head_gains():
                    return False
                self._head_gains_applied = True

            # Control Manager 활성화
            if robot.get_control_manager_state().state == rby.ControlManagerState.State.Enabled:
                logger.info("Control Manager 이미 활성")
            else:
                if not robot.enable_control_manager(unlimited_mode_enabled=config.CM_UNLIMITED_MODE):
                    logger.error("Control Manager 활성화 실패")
                    self._log_robot_reason()
                    return False
                logger.info(f"Control Manager 활성화 (unlimited: {config.CM_UNLIMITED_MODE})")
            return True
        except Exception as e:
            logger.error(f"제어 준비 예외: {e!r}")
            return False

    def _apply_head_gains(self) -> bool:
        """Control Manager를 끈 상태에서 머리 관절 위치 PID 게인을 적용한다. 반환: 성공 여부."""
        rby = self._rby
        robot = self._robot
        # CM이 켜져 있으면 끄고, Idle로 내려올 때까지 기다린다
        if robot.get_control_manager_state().state == rby.ControlManagerState.State.Enabled:
            logger.info("머리 PID 게인 적용을 위해 Control Manager 일시 비활성")
            robot.disable_control_manager()
            deadline = time.monotonic() + 5.0
            while robot.get_control_manager_state().state == rby.ControlManagerState.State.Enabled:
                if time.monotonic() > deadline:
                    logger.error("Control Manager 비활성 대기 시간 초과")
                    return False
                time.sleep(0.1)

        # 관절별 PID 게인 적용
        for joint, (gain_p, gain_i, gain_d) in config.HEAD_PID_GAINS.items():
            if not robot.set_position_pid_gain(joint, gain_p, gain_i, gain_d):
                logger.error(f"머리 PID 게인 적용 실패: {joint}")
                return False
        logger.info(f"머리 PID 게인 적용: {config.HEAD_PID_GAINS}")
        return True

    def _log_robot_reason(self):
        """로봇 측 최근 로그에서 Control Manager 관련 줄을 서버 로그로 옮긴다. 반환값 없음."""
        # 최근 로그 30줄 중 Control Manager 관련 줄 출력
        try:
            for entry in self._robot.get_last_log(30):
                message = getattr(entry, "message", str(entry))
                if "ControlManager" in message and "Loop Stat" not in message:
                    logger.error(f"로봇 로그: {message.strip()}")
        except Exception as e:
            logger.warning(f"로봇 로그 조회 실패: {e!r}")

    # ── 명령 스트림 ──────────────────────────────────────────────────────────

    def start_stream(self) -> bool:
        """진행 중인 제어를 취소하고 연속 명령 스트림을 연다. 반환: 성공 여부 (블로킹)."""
        if self._robot is None:
            return False
        rby = self._rby
        robot = self._robot
        try:
            # 이동부 스트림이 없을 때만 진행 중인 제어를 취소하고, 제어 준비를 기다린 뒤 스트림 생성
            is_control_busy = (
                robot.get_control_manager_state().control_state != rby.ControlManagerState.ControlState.Idle
            )
            if is_control_busy and not self.mobility_streaming:
                logger.warning("진행 중인 제어 취소")
                robot.cancel_control()
            if not robot.wait_for_control_ready(config.CONTROL_READY_TIMEOUT_MS):
                logger.error("제어 준비 대기 시간 초과")
                return False
            self._stream = robot.create_command_stream(BODY_STREAM_PRIORITY)
            logger.info("명령 스트림 열림")
            return True
        except Exception as e:
            logger.error(f"명령 스트림 생성 예외: {e!r}")
            self._stream = None
            return False

    def send_targets(self, named: dict[str, float], dt: float) -> bool:
        """한 주기의 관절 목표를 스트림으로 보낸다. 반환: 성공 여부 (실패 시 스트림을 닫는다)."""
        if self._stream is None:
            return False

        # 명령 최소 도달 시간·유지 시간
        rby = self._rby
        min_time = dt * config.CONTROL_MIN_TIME_FACTOR
        hold_time = config.CONTROL_HOLD_TIME_S
        try:
            # 몸통(토르소·양팔) 임피던스 명령과 머리 위치 명령을 조립해 전송
            body = (
                rby.BodyComponentBasedCommandBuilder()
                .set_torso_command(self._impedance_command(named, _TORSO, "torso", min_time, hold_time))
                .set_right_arm_command(self._impedance_command(named, _RIGHT_ARM, "arm", min_time, hold_time))
                .set_left_arm_command(self._impedance_command(named, _LEFT_ARM, "arm", min_time, hold_time))
            )
            head = self._joint_command(named, _HEAD, min_time, hold_time)
            command = rby.RobotCommandBuilder().set_command(
                rby.ComponentBasedCommandBuilder()
                .set_body_command(body)
                .set_head_command(head)
            )
            self._stream.send_command(command, config.CONTROL_SEND_TIMEOUT_MS)
            return True
        except Exception as e:
            logger.error(f"명령 전송 실패, 스트림 닫음: {e!r}")
            self.stop_stream()
            return False

    def _joint_command(self, named: dict, joints: list[str], min_time: float, hold_time: float):
        """구성요소 하나의 JointPositionCommand 빌더를 joints 순서로 만들어 반환한다."""
        rby = self._rby
        builder = (
            rby.JointPositionCommandBuilder()
            .set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(hold_time))
            .set_position(np.array([named[joint] for joint in joints], dtype=np.float64))
            .set_minimum_time(min_time)
        )
        self._attach_velocity_limit(builder, joints)
        return builder

    def _impedance_command(self, named: dict, joints: list[str], gain_key: str, min_time: float, hold_time: float):
        """구성요소 하나의 JointImpedanceControlCommand 빌더를 만들어 반환한다 (게인은 IMPEDANCE_GAINS[gain_key])."""
        rby = self._rby
        gains = config.IMPEDANCE_GAINS[gain_key]
        builder = (
            rby.JointImpedanceControlCommandBuilder()
            .set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(hold_time))
            .set_position(np.array([named[joint] for joint in joints], dtype=np.float64))
            .set_stiffness(np.array(gains["stiffness"], dtype=np.float64))
            .set_torque_limit(np.array(gains["torque_limit"], dtype=np.float64))
            .set_damping_ratio(gains["damping_ratio"])
            .set_minimum_time(min_time)
        )
        self._attach_velocity_limit(builder, joints)
        return builder

    def _attach_velocity_limit(self, builder, joints: list[str]):
        """set_velocity_limits로 받은 속도 상한이 joints 전부에 있으면 빌더에 싣는다. 반환값 없음."""
        if all(joint in self._velocity_limits for joint in joints):
            builder.set_velocity_limit(
                np.array([self._velocity_limits[joint] for joint in joints], dtype=np.float64)
            )

    def stop_stream(self):
        """명령 스트림을 닫는다 (열려 있지 않으면 무시, 서보는 유지). 반환값 없음."""
        stream, self._stream = self._stream, None
        if stream is None:
            return

        # 스트림 취소
        try:
            stream.cancel()
        except Exception as e:
            logger.warning(f"스트림 취소 중 예외: {e!r}")
        logger.info("명령 스트림 닫힘")

    # ── 이동부 스트림 ────────────────────────────────────────────────────────

    def start_mobility_stream(self) -> bool:
        """이동부 명령 스트림을 연다 (진행 중인 몸 제어는 건드리지 않음). 반환: 성공 여부."""
        if self._robot is None:
            return False
        try:
            self._mobility_stream = self._robot.create_command_stream(MOBILITY_STREAM_PRIORITY)
            logger.info(f"이동부 스트림 열림 (우선순위 {MOBILITY_STREAM_PRIORITY})")
            return True
        except Exception as e:
            logger.error(f"이동부 스트림 생성 예외: {e!r}")
            self._mobility_stream = None
            return False

    def send_velocity(self, linear_x: float, linear_y: float, angular_z: float, dt: float) -> bool:
        """한 주기의 이동부 속도(vx, vy [m/s], wz [rad/s])를 보낸다. 반환: 성공 여부 (실패 시 이동부 스트림을 닫는다)."""
        if self._mobility_stream is None:
            return False

        # SE2 속도 명령 조립과 전송
        rby = self._rby
        try:
            velocity_command = (
                rby.SE2VelocityCommandBuilder()
                .set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(MOBILITY_HOLD_TIME_S))
                .set_velocity(np.array([linear_x, linear_y], dtype=np.float64), angular_z)
                .set_minimum_time(dt * config.CONTROL_MIN_TIME_FACTOR)
                .set_acceleration_limit(
                    np.array(MOBILITY_LINEAR_ACCELERATION_LIMIT, dtype=np.float64),
                    MOBILITY_ANGULAR_ACCELERATION_LIMIT,
                )
            )
            command = rby.RobotCommandBuilder().set_command(
                rby.ComponentBasedCommandBuilder()
                .set_mobility_command(rby.MobilityCommandBuilder().set_command(velocity_command))
            )
            self._mobility_stream.send_command(command, config.CONTROL_SEND_TIMEOUT_MS)
            return True
        except Exception as e:
            logger.error(f"이동부 명령 전송 실패, 스트림 닫음: {e!r}")
            self.stop_mobility_stream()
            return False

    def stop_mobility_stream(self):
        """이동부 명령 스트림을 닫는다 (열려 있지 않으면 무시). 반환값 없음."""
        stream, self._mobility_stream = self._mobility_stream, None
        if stream is None:
            return

        # 스트림 취소
        try:
            stream.cancel()
        except Exception as e:
            logger.warning(f"이동부 스트림 취소 중 예외: {e!r}")
        logger.info("이동부 스트림 닫힘")

    # ── 종료 ────────────────────────────────────────────────────────────────

    def disconnect(self):
        """스트림·상태 구독을 멈추고 연결을 닫는다 (서보·Control Manager는 유지). 반환값 없음."""
        if self._robot is None:
            return
        self.stop_stream()
        self.stop_mobility_stream()

        # 상태 구독 중지·연결 종료 (예외는 로그만 남긴다)
        try:
            self._robot.stop_state_update()
            self._robot.disconnect()
        except Exception as e:
            logger.warning(f"로봇 연결 종료 중 예외: {e!r}")
        self._robot = None
        self._connected = False
        logger.info("로봇 연결 종료")
