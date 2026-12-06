"""RB-Y1 UPC에서 실행: 네트워크(UDP)로 받은 양손 명령을 Inspire 핸드에 쓴다.

연구실 PC(GPU)에서 wilor_teleop_mcp_bimanual.py --robot-ip 192.168.0.7 로 보내면
이 프로그램이 받아서 오른손/왼손 핸드로 전달한다.

핸드 연결: RB-Y1의 Inspire 핸드는 랜(Modbus TCP)으로 붙어 있다.
  오른손 192.168.11.211, 왼손 192.168.11.210, 포트 6000
  통신은 UPC에 이미 있는 ~/nurilab/teleop/rh56.py (RH56 클래스)를 그대로 쓴다.

실행 (UPC, ~/nurilab/rby1-env 같은 python3 환경이면 충분 — numpy만 필요):
    python3 hand_server.py --dry-run              # 핸드 없이 수신만 확인
    python3 hand_server.py --sides left           # 왼손만
    python3 hand_server.py                        # 양손

패킷: struct '<I12h' = (seq, 오른손 6개, 왼손 6개), 값 -1 = 그 손은 이번 프레임 갱신 없음
명령 순서: [새끼, 약지, 중지, 검지, 엄지굽힘, 엄지회전], 0~1000 (1000 = 펴짐)
안전: --timeout 동안 패킷이 없으면 명령을 멈춘다(마지막 자세 유지). 종료 시 양손 펴기.
"""
import argparse
import os
import socket
import struct
import sys
import time

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--bind', default='0.0.0.0')
ap.add_argument('--port', type=int, default=5005)
ap.add_argument('--sides', choices=['both', 'right', 'left'], default='both')
ap.add_argument('--right-ip', default='192.168.11.211')
ap.add_argument('--left-ip', default='192.168.11.210')
ap.add_argument('--hand-port', type=int, default=6000)
ap.add_argument('--rh56-dir', default=os.path.expanduser('~/nurilab/teleop'), help='rh56.py 가 있는 폴더')
ap.add_argument('--timeout', type=float, default=0.5, help='패킷 끊김 판단 [s]')
ap.add_argument('--no-open-on-exit', action='store_true', help='종료 시 펴지 않고 자세 유지')
ap.add_argument('--dry-run', action='store_true', help='핸드 연결 없이 수신값만 출력')
args = ap.parse_args()

PKT = struct.Struct('<I12h')
SIDES = ('right', 'left')
OPEN = [1000] * 6

hands = {}
if not args.dry_run:
    sys.path.insert(0, args.rh56_dir)
    from rh56 import RH56
    ips = {'right': args.right_ip, 'left': args.left_ip}
    for s in SIDES:
        if args.sides in (s, 'both'):
            h = RH56(ip=ips[s], port=args.hand_port)
            h.connect()
            try:
                err = h.errors()
                if any(err):
                    print(f'[{s}] 경고: 핸드 에러 코드 {err} — 계속하려면 원인 확인 필요')
            except Exception as e:  # 읽기 실패해도 연결은 유지
                print(f'[{s}] 에러 레지스터 읽기 실패: {e}')
            h.set_angles(OPEN)
            hands[s] = h
            print(f'[{s}] 연결 완료 ({ips[s]}:{args.hand_port})')
    time.sleep(0.8)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((args.bind, args.port))
sock.settimeout(args.timeout)
print(f'[server] UDP {args.bind}:{args.port} 대기 중 (Ctrl+C 종료)')

prev = {s: None for s in SIDES}
last_seq, n_rx, t_stat, alive = -1, 0, time.time(), False
try:
    while True:
        try:
            data, addr = sock.recvfrom(64)
        except socket.timeout:
            if alive:
                print('[server] 패킷 끊김 → 명령 정지 (마지막 자세 유지)')
                alive = False
            continue
        if len(data) != PKT.size:
            continue
        seq, *vals = PKT.unpack(data)
        if seq <= last_seq and last_seq - seq < 1000:   # 순서 뒤바뀐 오래된 패킷 무시
            continue
        last_seq = seq
        if not alive:
            print(f'[server] 수신 시작 ← {addr[0]}')
            alive = True
        n_rx += 1
        cmds = {'right': np.array(vals[:6]), 'left': np.array(vals[6:])}
        for s in SIDES:
            c = cmds[s]
            if c[0] < 0:
                continue
            c = np.clip(c, 0, 1000).astype(int)
            if s in hands and (prev[s] is None or np.abs(c - prev[s]).max() > 3):
                hands[s].set_angles([int(v) for v in c])
                prev[s] = c
        if time.time() - t_stat >= 1.0:
            msg = '  '.join(f'{s[0].upper()}{cmds[s].tolist()}' for s in SIDES)
            print(f'[server] {n_rx / (time.time() - t_stat):.1f} Hz  {msg}')
            n_rx, t_stat = 0, time.time()
except KeyboardInterrupt:
    pass
finally:
    sock.close()
    for s, h in hands.items():
        try:
            if not args.no_open_on_exit:
                h.set_angles(OPEN)
            h.close()
        except Exception as e:
            print(f'[{s}] 종료 중 오류: {e}')
    print('[server] 종료')
