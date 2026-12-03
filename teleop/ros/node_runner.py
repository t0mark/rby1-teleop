"""ROS 2 노드 실행기: rclpy 노드를 만들고 실행기(executor)를 별도 스레드에서 돌린다 (rclpy 시그널 처리는 끈다).

Fast DDS는 참가자 생성 시점의 인터페이스만 쓰므로, 노드 생성 전에 프로필의 UDP 화이트리스트 주소가 호스트에 생길 때까지 기다린다.
"""

import logging
import os
import socket
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from teleop.utils import config

logger = logging.getLogger("ros_node")

# 실행기 스레드 종료 대기 시간(초)
_STOP_TIMEOUT_S = 3.0


class RosNodeRunner:
    """rclpy 노드와 단일 스레드 실행기, 실행기 스레드를 소유한다."""

    def __init__(self, node_name: str):
        # DDS 전송 인터페이스 준비 대기
        self._wait_for_dds_interfaces()

        # rclpy 초기화 (시그널 처리는 엔트리포인트가 담당)
        if not rclpy.ok():
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

        # 노드와 실행기 생성
        self._node = rclpy.create_node(node_name)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread: threading.Thread | None = None

    @staticmethod
    def _dds_whitelist_addresses() -> list[str]:
        """FASTRTPS_DEFAULT_PROFILES_FILE 프로필의 UDP 화이트리스트 주소 중 루프백이 아닌 주소 목록을 반환한다 (프로필이 없으면 빈 목록)."""
        profile_path = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE")
        if not profile_path or not os.path.isfile(profile_path):
            return []

        # 네임스페이스와 무관하게 interfaceWhiteList 아래 address 값을 모은다
        addresses = []
        for element in ET.parse(profile_path).getroot().iter():
            if element.tag.split("}")[-1] != "interfaceWhiteList":
                continue
            for child in element:
                address = (child.text or "").strip()
                if child.tag.split("}")[-1] == "address" and address and not address.startswith("127."):
                    addresses.append(address)
        return addresses

    @staticmethod
    def _address_assigned(address: str) -> bool:
        """주소가 호스트 인터페이스에 할당돼 있는지(UDP 바인드 가능 여부) 반환한다."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.bind((address, 0))
            except OSError:
                return False
        return True

    def _wait_for_dds_interfaces(self):
        """화이트리스트 주소가 모두 할당될 때까지 기다린다 (DDS_INTERFACE_WAIT_S 초과 시 경고 후 진행). 반환값 없음."""
        addresses = self._dds_whitelist_addresses()
        if not addresses:
            return

        # 할당되지 않은 주소가 남아 있는 동안 주기적으로 확인
        start = time.monotonic()
        last_report = -float("inf")
        while True:
            missing = [address for address in addresses if not self._address_assigned(address)]
            elapsed = time.monotonic() - start
            if not missing:
                if elapsed > config.DDS_INTERFACE_POLL_S:
                    logger.info(f"DDS 인터페이스 준비 완료: {addresses} ({elapsed:.0f}초 대기)")
                return
            if elapsed >= config.DDS_INTERFACE_WAIT_S:
                logger.warning(f"DDS 인터페이스 {missing} 미할당 {elapsed:.0f}초 — 외부 PC 통신 없이 시작 (주소 할당 후 서비스 재시작 필요)")
                return
            if elapsed - last_report >= 10.0:
                logger.info(f"DDS 인터페이스 {missing} 할당 대기 중 ({elapsed:.0f}/{config.DDS_INTERFACE_WAIT_S:.0f}초)")
                last_report = elapsed
            time.sleep(config.DDS_INTERFACE_POLL_S)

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
