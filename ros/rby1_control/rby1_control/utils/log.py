"""로그 설정: 모든 엔트리포인트가 쓰는 공통 로그 포맷과 (선택) 회전 파일 로그를 설정한다."""

import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path

from rby1_control.utils import config


def setup_logging(level: int = logging.INFO, log_file: Path | None = None):
    """루트 로거를 공통 포맷(시각-레벨-모듈-메시지)으로 초기화한다 (log_file이 있으면 회전 파일에도 기록). 반환값 없음."""
    # 콘솔 출력 핸들러
    handlers: list[logging.Handler] = [logging.StreamHandler()]

    # 파일 경로가 주어지면 크기 기준 회전 파일 핸들러 추가
    if log_file is not None:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        handlers.append(RotatingFileHandler(
            log_file,
            maxBytes=config.LOG_MAX_BYTES,
            backupCount=config.LOG_BACKUP_COUNT,
            encoding="utf-8",
        ))

    # 공통 포맷으로 루트 로거 초기화
    logging.basicConfig(
        level=level,
        format="%(asctime)s - %(levelname)-8s - %(name)s - %(message)s",
        handlers=handlers,
    )
