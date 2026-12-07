"""vr 서비스 엔트리포인트: 웹 클라이언트의 HTTPS·WebRTC 접속을 받아 팔·머리 리타게팅 후 robot 서비스와 ROS 2로 잇고, 로봇 상태를 시각화한다.

사용법 (컨테이너 내부):
    python -m teleop.vr_main
"""

import asyncio
import inspect
import logging
import signal

from teleop.vr.robot_link import RobotLink
from teleop.vr.robot_visualizer import RobotVisualizer
from teleop.vr.rtc_hub import RtcHub
from teleop.vr.web_server import WebAPIServer
from teleop.ros.node_runner import RosNodeRunner
from teleop.utils import config
from teleop.utils.log import setup_logging

logger = logging.getLogger("vr_main")


def request_shutdown(shutdown_event: asyncio.Event, received_signal: signal.Signals):
    """종료 시그널 수신을 기록하고 종료 이벤트를 세운다. 반환값 없음."""
    logger.warning(f"종료 시그널 수신: {received_signal.name}")
    shutdown_event.set()


async def shutdown_services(server, rtc_hub, ros_runner):
    """서버 → 허브 → ROS 노드 순으로 정리한다 (단계별 실패는 로그만 남기고 다음 단계 진행). 반환값 없음."""
    loop = asyncio.get_running_loop()

    # 정리 단계 목록
    shutdown_steps = (
        ("HTTPS 서버 정지", server.stop),
        ("WebRTC 연결 정리", rtc_hub.close_all),
        ("WebRTC 허브 정지", rtc_hub.stop),
        ("ROS 노드 정지", ros_runner.stop),
    )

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
    """허브·로봇 링크·로봇 시각화·HTTPS 서버를 기동하고 종료 신호(SIGTERM·SIGINT)까지 대기한다. 반환값 없음."""
    # ROS 노드, WebRTC 허브, HTTPS 서버, 로봇 링크, 로봇 시각화 생성
    ros_runner = RosNodeRunner("vr")
    rtc_hub = RtcHub()
    server = WebAPIServer(rtc_hub)
    robot_link = RobotLink(ros_runner.node, rtc_hub)
    robot_visualizer = RobotVisualizer(ros_runner.node, rtc_hub)

    # SIGTERM·SIGINT 수신 시 종료 이벤트를 세워 정리 경로로 진입
    shutdown_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for shutdown_signal in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(shutdown_signal, request_shutdown, shutdown_event, shutdown_signal)

    # 기동 후 종료 시그널 대기, 종료·실패 시 정리
    try:
        robot_link.start()
        robot_visualizer.start()
        ros_runner.start()
        rtc_hub.start()
        await server.start()
        logger.info("vr 서비스 기동 완료 — 종료 시그널 대기")
        await shutdown_event.wait()
    finally:
        await shutdown_services(server, rtc_hub, ros_runner)


def main():
    """로깅을 초기화하고 asyncio 루프를 실행한다."""
    setup_logging(log_file=config.LOG_DIR / "vr.log")

    # 서비스 실행과 종료 사유 로그
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        logger.info("종료 요청 수신, 정상 종료")
    except Exception:
        logger.exception("vr 서비스 비정상 종료")
        raise


if __name__ == "__main__":
    main()
