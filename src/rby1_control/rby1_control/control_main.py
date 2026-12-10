"""제어 노드 엔트리포인트: 입력 쪽(vision·vr·glove) 목표를 IK·안전 검사 후 하드웨어 ROS 인터페이스로 보낸다.

하드웨어는 실제 로봇 드라이버(robot 브랜치) 또는 MuJoCo 시뮬(sim 브랜치)이며, 둘 다 /robot/hw/*, /hand/* 를 제공한다.

사용법 (컨테이너 내부):
    ros2 run rby1_control control_node
"""

import asyncio
import functools
import inspect
import logging
import signal

from rby1_control.ik.ik_solver import ArmIkSolver
from rby1_control.robot.operator_link import OperatorLink
from rby1_control.robot.remote_hand import RemoteHand
from rby1_control.robot.robot_controller import RobotController
from rby1_control.robot.robot_model import RobotModel
from rby1_control.robot.ros_robot import RosRobotBackend
from rby1_control.ros.node_runner import RosNodeRunner
from rby1_control.utils.log import setup_logging

logger = logging.getLogger("control_main")


def request_shutdown(shutdown_event: asyncio.Event, received_signal: signal.Signals):
    """종료 시그널 수신을 기록하고 종료 이벤트를 세운다. 반환값 없음."""
    logger.warning(f"종료 시그널 수신: {received_signal.name}")
    shutdown_event.set()


async def shutdown_services(controller, robot_backend, remote_hand, ros_runner):
    """제어기 → 하드웨어 연결 → 원격 손 → ROS 노드 순으로 정리한다 (단계별 실패는 로그만 남기고 다음 단계 진행). 반환값 없음."""
    loop = asyncio.get_running_loop()

    # 정리 단계 목록 (만들지 못한 단계는 건너뜀)
    shutdown_steps = []
    if controller is not None:
        shutdown_steps.append(("제어기 정지", controller.stop))
    shutdown_steps += [
        ("하드웨어 연결 종료", robot_backend.disconnect),
        ("원격 손 정지", remote_hand.stop),
        ("ROS 노드 정지", ros_runner.stop),
    ]

    # 단계별 정리: 코루틴은 직접 await, 블로킹 함수는 executor에서
    for step_name, step in shutdown_steps:
        try:
            if inspect.iscoroutinefunction(step):
                await step()
            else:
                await loop.run_in_executor(None, step)
        except Exception:
            logger.exception(f"종료 단계 실패: {step_name}")
    logger.info("종료 정리 완료")


async def run():
    """제어 스택을 조립·기동하고 종료 신호(SIGTERM·SIGINT)까지 대기한다. 반환값 없음."""
    loop = asyncio.get_running_loop()

    # ROS 노드 생성 (조작자 링크·하드웨어 연결·원격 손의 발행·구독용)
    ros_runner = RosNodeRunner("control")

    # IK 스택 조립: 모델 로드 → 솔버(Pink) 구성
    robot_model = RobotModel()
    solver = ArmIkSolver(robot_model)

    # 제어 인터페이스 링크, 하드웨어 연결(원격 손 포함) 생성
    operator_link = OperatorLink(ros_runner.node)
    remote_hand = RemoteHand(ros_runner.node)
    robot_backend = RosRobotBackend(ros_runner.node, hand=remote_hand)
    controller = None

    # SIGTERM·SIGINT 수신 시 종료 이벤트를 세워 정리 경로로 진입
    shutdown_event = asyncio.Event()
    for shutdown_signal in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(shutdown_signal, request_shutdown, shutdown_event, shutdown_signal)

    # 기동 후 종료 시그널 대기, 종료·실패 시 정리
    try:
        # 조작자 링크 시작과 로봇 기하 발행, ROS 실행기 시작
        operator_link.start()
        operator_link.publish_geometry({
            "flange_to_tcp": {side: transform.tolist() for side, transform in robot_model.flange_to_tcp().items()},
            "head_gaze_zero": list(robot_model.head_gaze_zero()),
        })
        ros_runner.start()

        # 하드웨어 연결 (측정값이 들어올 때까지 대기, 실패하면 기동 실패)
        remote_hand.start()
        if not await loop.run_in_executor(None, robot_backend.connect):
            raise SystemExit("하드웨어 연결 실패 — 로봇 드라이버 또는 시뮬(/robot/hw/joint_states) 실행 확인")

        # 제어기 생성·기동
        controller = RobotController(operator_link, robot_model, solver, robot_backend, remote_hand)
        operator_link.armed_provider = functools.partial(getattr, controller, "armed")
        controller.start()
        logger.info("control 노드 기동 완료 — 종료 시그널 대기")
        await shutdown_event.wait()
    finally:
        await shutdown_services(controller, robot_backend, remote_hand, ros_runner)


def main():
    """로깅을 초기화하고 asyncio 루프를 실행한다."""
    setup_logging()

    # 노드 실행과 종료 사유 로그
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        logger.info("종료 요청 수신, 정상 종료")
    except SystemExit as e:
        logger.critical(f"기동 실패로 종료: {e}")
        raise
    except Exception:
        logger.exception("control 노드 비정상 종료")
        raise


if __name__ == "__main__":
    main()
