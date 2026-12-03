"""자체 서명 TLS 인증서 생성 도구: WebXR secure context 요건용 (저장소 루트 certs/에 출력).

사용법 (컨테이너 내부, 최초 1회):
    python tools/make_https_cert.py [--ip 192.168.100.1 ...] [--days 825]
"""

import argparse
import datetime
import ipaddress
import logging
import sys
from pathlib import Path

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.x509.oid import NameOID

# 저장소 루트를 모듈 탐색 경로에 추가 (teleop 패키지 import용)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from teleop.utils import config
from teleop.utils.log import setup_logging

logger = logging.getLogger("make_https_cert")


def generate_self_signed_cert(ips: list[str], days: int) -> tuple[bytes, bytes]:
    """자체 서명 인증서·개인키 PEM 바이트를 생성해 (cert, key) 튜플로 반환한다.

    ips: SAN에 넣을 서버 IP 목록.
    days: 유효 기간(일).
    """
    # RSA 개인키 생성
    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)

    # SAN: localhost·127.0.0.1과 지정한 서버 IP
    san_entries = [x509.DNSName("localhost"), x509.IPAddress(ipaddress.ip_address("127.0.0.1"))]
    for ip in ips:
        san_entries.append(x509.IPAddress(ipaddress.ip_address(ip)))

    # 자체 서명 인증서 생성
    subject = issuer = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "rby1-web-teleop")])
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = (
        x509.CertificateBuilder()
        .subject_name(subject)
        .issuer_name(issuer)
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now)
        .not_valid_after(now + datetime.timedelta(days=days))
        .add_extension(x509.SubjectAlternativeName(san_entries), critical=False)
        .sign(key, hashes.SHA256())
    )

    # 인증서·개인키 PEM 직렬화
    cert_pem = cert.public_bytes(serialization.Encoding.PEM)
    key_pem = key.private_bytes(
        serialization.Encoding.PEM,
        serialization.PrivateFormat.TraditionalOpenSSL,
        serialization.NoEncryption(),
    )
    return cert_pem, key_pem


def write_cert_files(ips: list[str], days: int):
    """인증서·키를 생성해 config에 정의된 경로(certs/)에 기록한다. 반환값 없음."""
    config.CERT_DIR.mkdir(parents=True, exist_ok=True)
    cert_pem, key_pem = generate_self_signed_cert(ips, days)
    config.CERT_FILE.write_bytes(cert_pem)
    config.KEY_FILE.write_bytes(key_pem)
    logger.info(f"인증서 생성 완료: {config.CERT_FILE} (SAN IP: {ips}, 유효 {days}일)")


def main():
    """CLI 인자를 파싱해 인증서를 생성한다."""
    # 명령행 인자
    parser = argparse.ArgumentParser(description="자체 서명 TLS 인증서 생성")
    parser.add_argument(
        "--ip", nargs="+", default=[config.DIRECT_LINK_SERVER_IP],
        help=f"SAN에 포함할 서버 IP (기본: {config.DIRECT_LINK_SERVER_IP})",
    )
    parser.add_argument("--days", type=int, default=825, help="유효 기간(일, 기본 825)")
    args = parser.parse_args()

    # 로그 설정 후 인증서 생성
    setup_logging()
    write_cert_files(args.ip, args.days)


if __name__ == "__main__":
    main()
