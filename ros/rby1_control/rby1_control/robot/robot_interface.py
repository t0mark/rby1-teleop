"""로봇 백엔드 추상 인터페이스: 관절 공급자(JointSource), 로봇 본체(RobotBackend), 손(HandBackend).

관절값은 항상 {관절명: 각도(rad)} 사전으로 주고받는다.

제어 경로
    prepare_control()  전원·서보·Control Manager를 명령 수신 가능 상태로 만든다 (블로킹)
    start_stream()     연속 명령 스트림을 연다 (제어 시작마다)
    send_targets()     목표 관절각을 한 주기 보낸다 (CONTROL_RATE_HZ)
    stop_stream()      스트림을 닫는다 (로봇은 서보가 잡은 채 현재 자세 유지)
"""

from abc import ABC, abstractmethod


class JointSource(ABC):
    """관절 측정값 공급자. 실로봇 백엔드와 시뮬레이션(IK 결과)이 함께 구현한다."""

    @abstractmethod
    def joint_positions(self) -> dict[str, float] | None:
        """최신 관절값 {URDF 관절명: 각도(rad)}를 반환한다 (값이 없거나 오래됐으면 None)."""

    @abstractmethod
    def hand_fingers(self) -> dict[str, list[float]] | None:
        """손가락 측정 굽힘 {left/right: [6] 0(펼침)-1(굽힘)}를 반환한다 (값이 없으면 None)."""


class RobotBackend(JointSource):
    """실로봇 연결·상태 구독·명령 스트리밍의 공통 인터페이스."""

    @abstractmethod
    def connect(self) -> bool:
        """로봇에 연결하고 상태 구독을 시작한다. 반환: 성공 여부."""

    @abstractmethod
    def disconnect(self):
        """스트림·상태 구독을 멈추고 연결을 닫는다. 반환값 없음."""

    @property
    @abstractmethod
    def connected(self) -> bool:
        """현재 연결 상태를 반환한다."""

    @abstractmethod
    def set_velocity_limits(self, limits: dict[str, float]):
        """명령에 실을 관절별 속도 상한 {관절명: rad/s}을 설정한다. 반환값 없음."""

    @abstractmethod
    def prepare_control(self) -> bool:
        """전원·서보·제어 관리자를 명령 수신 가능 상태로 만든다. 반환: 성공 여부 (블로킹)."""

    @abstractmethod
    def start_stream(self) -> bool:
        """연속 명령 스트림을 연다. 반환: 성공 여부 (블로킹, 제어 준비 대기 포함)."""

    @abstractmethod
    def send_targets(self, named: dict[str, float], dt: float) -> bool:
        """한 주기의 목표 named {관절명: rad}(torso·양팔·머리)를 보낸다. dt: 명령 주기(초). 반환: 성공 여부."""

    @abstractmethod
    def send_base_velocity(self, speed: float):
        """전후진 속도 [m/s]를 발행한다."""

    @abstractmethod
    def stop_stream(self):
        """명령 스트림을 닫는다 (열려 있지 않으면 무시). 반환값 없음."""

    @property
    @abstractmethod
    def streaming(self) -> bool:
        """명령 스트림이 열려 있으면 True."""

    @abstractmethod
    def joint_measurements(self) -> dict[str, dict[str, float]] | None:
        """최신 관절 측정값 {position/velocity/torque: {관절명: 값(rad, rad/s, Nm)}}을 반환한다 (값이 없거나 오래됐으면 None)."""

    @abstractmethod
    def ft_sensors(self) -> dict[str, tuple[list[float], list[float]]] | None:
        """손목 FT 센서 {left/right: (힘[3] N, 토크[3] Nm)}를 반환한다 (값이 없으면 None)."""

    @abstractmethod
    def status(self) -> dict:
        """하드웨어 상태 {connected, streaming, power, emo, ready, control_manager, battery}를 반환한다 (블로킹 호출 없이 보관값)."""


class HandBackend(ABC):
    """다지 손 구동 인터페이스.

    손가락 값은 굽힘 0(펼침)-1(굽힘), 순서 [little, ring, middle, index, thumb_bend, thumb_rotate].
    """

    @abstractmethod
    def start(self):
        """장치를 열고 초기화를 백그라운드에서 시작한다. 반환값 없음."""

    @abstractmethod
    def stop(self):
        """구동을 멈추고 장치를 놓는다. 반환값 없음."""

    @property
    @abstractmethod
    def ready(self) -> bool:
        """초기화가 끝나 목표를 받을 수 있으면 True."""

    @abstractmethod
    def set_fingers(self, fingers: dict[str, list[float]]):
        """목표 손가락 굽힘 {left/right: [6] 0-1}를 설정한다. 반환값 없음 (준비 전이면 무시)."""

    @abstractmethod
    def fingers(self) -> dict[str, list[float]] | None:
        """측정 손가락 굽힘 {left/right: [6] 0-1}를 반환한다. 준비 전이면 None."""

    @abstractmethod
    def forces(self) -> dict[str, list[float]] | None:
        """측정 손가락 힘 {left/right: [6] g}를 반환한다. 준비 전이면 None."""

    @abstractmethod
    def status(self) -> dict:
        """손별 상태 {left/right: {ready, frozen, errors, temperature, forces}}를 반환한다."""
