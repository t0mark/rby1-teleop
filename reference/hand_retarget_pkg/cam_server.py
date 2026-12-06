"""RB-Y1 UPC에서 실행: UPC에 꽂은 카메라 영상을 연구실 PC로 보낸다 (TCP, JPEG).

연구실 PC에서는 wilor_teleop_mcp_bimanual.py --cam-url 192.168.0.7:5006 으로 받는다.
손 추정(WiLoR, GPU)은 그대로 연구실 PC에서 하고, 카메라만 로봇 옆에 둔다.

실행 (UPC):
    python3 cam_server.py                 # 카메라 자동 탐색 (RealSense 우선, 없으면 /dev/video*)
    python3 cam_server.py --device 4      # /dev/video4 직접 지정
    python3 cam_server.py --list          # 열리는 카메라 장치만 확인하고 종료

필요: numpy, opencv (JetPack 기본 python3에 보통 들어 있음). pyrealsense2는 있으면 사용.
패킷: [4바이트 길이(big-endian)] + [JPEG 바이트], 프레임마다 반복.
"""
import argparse
import glob
import socket
import struct
import time

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--port', type=int, default=5006)
ap.add_argument('--device', type=int, default=None, help='/dev/videoN 번호 (지정하면 RealSense SDK 안 씀)')
ap.add_argument('--width', type=int, default=640)
ap.add_argument('--height', type=int, default=480)
ap.add_argument('--fps', type=int, default=30)
ap.add_argument('--quality', type=int, default=80, help='JPEG 품질')
ap.add_argument('--list', action='store_true', help='열리는 카메라만 출력하고 종료')
args = ap.parse_args()


class RSCam:
    def __init__(self):
        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
        self.pipe.start(cfg)
        self.name = 'RealSense (pyrealsense2)'

    def read(self):
        try:
            f = self.pipe.wait_for_frames(timeout_ms=3000).get_color_frame()
        except RuntimeError as e:                   # USB 2.0 허브 등에서 프레임이 잠깐 안 올 때
            print(f'[cam] 프레임 지연: {e}')
            return None
        return np.asanyarray(f.get_data()).copy() if f else None

    def close(self):
        self.pipe.stop()


class CVCam:
    def __init__(self, idx):
        self.cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        self.cap.set(cv2.CAP_PROP_FPS, args.fps)
        ok, img = self.cap.read() if self.cap.isOpened() else (False, None)
        # 컬러 영상만 사용 (RealSense의 깊이/IR 노드는 회색 또는 열리지 않음)
        if not ok or img is None or img.ndim != 3 or float(np.std(img[..., 0] - img[..., 2])) < 1e-3:
            self.cap.release()
            raise RuntimeError(f'/dev/video{idx}: 컬러 영상 아님')
        self.name = f'/dev/video{idx} ({img.shape[1]}x{img.shape[0]})'

    def read(self):
        ok, img = self.cap.read()
        return img if ok else None

    def close(self):
        self.cap.release()


def video_indices():
    return sorted(int(p.replace('/dev/video', '')) for p in glob.glob('/dev/video*'))


def open_camera():
    if args.device is not None:
        return CVCam(args.device)
    try:
        return RSCam()
    except Exception as e:                      # SDK 없음 / RealSense 아님
        print(f'[cam] RealSense SDK 사용 불가 ({type(e).__name__}) → /dev/video* 탐색')
    for i in video_indices():
        try:
            return CVCam(i)
        except Exception:
            continue
    raise SystemExit('[cam] 열리는 컬러 카메라가 없음. ls /dev/video* 로 연결부터 확인')


if args.list:
    print('장치:', [f'/dev/video{i}' for i in video_indices()])
    for i in video_indices():
        try:
            c = CVCam(i); print('  OK  ', c.name); c.close()
        except Exception as e:
            print('  --  ', e)
    raise SystemExit

cam = open_camera()
print(f'[cam] {cam.name} 열림')
srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(('0.0.0.0', args.port))
srv.listen(1)
enc = [int(cv2.IMWRITE_JPEG_QUALITY), args.quality]
print(f'[cam] TCP 0.0.0.0:{args.port} 대기 중 (Ctrl+C 종료)')
try:
    while True:
        conn, addr = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 256 * 1024)   # 버퍼가 크면 지연이 쌓임
        print(f'[cam] 연결 ← {addr[0]}')
        n, t0 = 0, time.time()
        try:
            while True:
                img = cam.read()
                if img is None:
                    continue
                ok, jpg = cv2.imencode('.jpg', img, enc)
                if not ok:
                    continue
                data = jpg.tobytes()
                conn.sendall(struct.pack('>I', len(data)) + data)
                n += 1
                if time.time() - t0 >= 2.0:
                    print(f'[cam] {n / (time.time() - t0):.1f} fps, {len(data) / 1024:.0f} KB/frame')
                    n, t0 = 0, time.time()
        except (BrokenPipeError, ConnectionResetError):
            print('[cam] 연결 끊김 → 다시 대기')
        finally:
            conn.close()
except KeyboardInterrupt:
    pass
finally:
    cam.close()
    srv.close()
    print('[cam] 종료')
