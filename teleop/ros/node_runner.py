"""ROS 2 노드 실행기: rclpy 노드를 만들고 실행기(executor)를 별도 스레드에서 돌린다 (rclpy 시그널 처리는 끈다)."""

import logging
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

logger = logging.getLogger("ros_node")

# 실행기 스레드 종료 대기 시간(초)
_STOP_TIMEOUT_S = 3.0


class RosNodeRunner:
    """rclpy 노드와 단일 스레드 실행기, 실행기 스레드를 소유한다."""

    def __init__(self, node_name: str):
        # rclpy 초기화 (시그널 처리는 엔트리포인트가 담당)
        if not rclpy.ok():
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

        # 노드와 실행기 생성
        self._node = rclpy.create_node(node_name)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread: threading.Thread | None = None

    @property
    def node(self):
        """rclpy 노드를 반환한다 (구독·발행·서비스 생성용)."""
        return self._node

    def start(self):
        """실행기를 별도 스레드에서 돌린다. 반환값 없음."""
        self._thread = threading.Thread(target=self._spin, name="ros-executor", daemon=True)
        self._thread.start()
        logger.info(f"ROS 노드 시작: {self._node.get_name()}")

    def stop(self):
        """실행기를 멈추고 노드를 정리한 뒤 rclpy를 종료한다. 반환값 없음."""
        # 실행기 정지 후 스레드 종료 대기
        self._executor.shutdown()
        if self._thread is not None:
            self._thread.join(timeout=_STOP_TIMEOUT_S)
            if self._thread.is_alive():
                logger.warning(f"ROS 실행기 스레드가 {_STOP_TIMEOUT_S:.0f}초 안에 종료되지 않음")
            self._thread = None

        # 노드 정리와 rclpy 종료
        self._node.destroy_node()
        rclpy.try_shutdown()
        logger.info("ROS 노드 정지")

    def _spin(self):
        """실행기 스레드 본체: 종료될 때까지 콜백을 처리한다."""
        try:
            self._executor.spin()
        except Exception:
            logger.exception("ROS 실행기 비정상 종료")
