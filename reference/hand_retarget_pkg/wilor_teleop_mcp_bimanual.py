"""WiLoR 실시간 양손 → dex-retargeting (MCP 기준) → MuJoCo (+ 실물 Inspire 양손) + CSV 기록. (wilor env)

wilor_teleop_mcp.py의 양손 버전.
- 카메라 1대에서 양손을 검출하고, 두 손 크롭을 WiLoR에 한 번에 넣는다.
- 왼손: WiLoR는 왼손을 좌우반전해 '오른손 MANO'로 추론한다. 기존 코드는 x에 (2*right-1)을 곱해
  왼손으로 되돌렸지만, 여기서는 왼손 3D 키포인트를 되돌리지 않고(=오른손처럼 생긴 왼손)
  오른손 MCP 설정(inspire_hand_right_mcp.yml)으로 리타게팅한 뒤 그 명령을 왼손 핸드에 보낸다.
  Inspire 왼손은 오른손의 거울상이라 같은 굽힘값 = 같은 자세.
- 리타게터는 손마다 따로 만든다 (low-pass/이전 qpos 상태를 공유하면 두 손 값이 섞임).

실행:
    python wilor_teleop_mcp_bimanual.py                         # MuJoCo만 (오른손 뷰어)
    python wilor_teleop_mcp_bimanual.py --sim left              # 왼손 MuJoCo 뷰어로 확인
    python wilor_teleop_mcp_bimanual.py --hand left             # 실물 왼손만
    python wilor_teleop_mcp_bimanual.py --hand both --fast      # 실물 양손

포트: --right-port /dev/ttyUSB0 --left-port /dev/ttyUSB1 (ls /dev/ttyUSB* 로 확인)
왼손 엄지 회전이 반대로 돌면: --flip-left-thumb-yaw

터미널 입력 (Enter): 동작 이름 → 이후 프레임 label, '-' → 비우기, q → 저장 후 종료
CSV: /home/abc/dex-urdf/robots/hands/inspire_hand/logs/wilor_mcp_bi_<날짜>.csv
"""
import argparse
import csv
import os
import sys
import threading
import time
from datetime import datetime

WILOR_DIR = '/home/abc/wilor/WiLoR'
HAND_DIR = '/home/abc/dex-urdf/robots/hands/inspire_hand'
sys.path.insert(0, WILOR_DIR)
sys.path.insert(0, '/home/abc/inspire_demos')

import cv2
import numpy as np
import pyrealsense2 as rs
import torch

from dex_retargeting.retargeting_config import RetargetingConfig

ap = argparse.ArgumentParser()
ap.add_argument('--hand', choices=['none', 'right', 'left', 'both'], default='none', help='실물 핸드 전송 대상')
ap.add_argument('--robot-ip', default=None, help='RB-Y1 쪽 hand_server.py로 UDP 전송 (예: 192.168.30.1)')
ap.add_argument('--robot-port', type=int, default=5005)
ap.add_argument('--cam-url', default=None, help='UPC cam_server.py 주소 (예: 192.168.0.7:5006). 없으면 이 PC의 RealSense')
ap.add_argument('--no-view', action='store_true', help='카메라 창 안 띄움 (SSH로 원격 실행할 때)')
ap.add_argument('--web-port', type=int, default=0, help='브라우저로 카메라 화면 보기 (예: 8080 → http://PC주소:8080)')
ap.add_argument('--right-port', default='/dev/ttyUSB0')
ap.add_argument('--left-port', default='/dev/ttyUSB1')
ap.add_argument('--flip-left-thumb-yaw', action='store_true', help='왼손 엄지 회전 명령 반전')
ap.add_argument('--sim', choices=['none', 'right', 'left', 'both'], default='both', help='MuJoCo 뷰어에 띄울 손')
ap.add_argument('--gap', type=float, default=0.25, help='--sim both 일 때 두 손 사이 간격 [m]')
ap.add_argument('--left-xml', default=os.path.join(HAND_DIR, 'inspire_hand_left.xml'))
ap.add_argument('--fast', action='store_true', help='WiLoR FP16 + layer skip')
ap.add_argument('--config', default=os.path.join(HAND_DIR, 'inspire_hand_right_mcp.yml'))
ap.add_argument('--conf', type=float, default=0.3, help='손 검출 신뢰도 기준')
ap.add_argument('--out', default=os.path.join(HAND_DIR, 'logs'))
args = ap.parse_args()

SIDES = ('right', 'left')

# ---------------- WiLoR ----------------
os.chdir(WILOR_DIR)
from wilor.models import load_wilor
from wilor.utils import recursive_to
from wilor.datasets.vitdet_dataset import ViTDetDataset
from ultralytics import YOLO

model, wcfg = load_wilor(checkpoint_path='./pretrained_models/wilor_final.ckpt',
                         cfg_path='./pretrained_models/model_config.yaml')
if args.fast:
    torch.set_float32_matmul_precision('high')
    model = model.half()
    model.backbone = torch.compile(model.backbone)
    model.backbone.skip_blocks = True
detector = YOLO('./pretrained_models/detector.pt')
dev = torch.device('cuda')
model = model.to(dev).eval()
detector = detector.to(dev)
print('[wilor] loaded on', dev)

# ---------------- retargeting (손마다 따로) ----------------
RetargetingConfig.set_default_urdf_dir('/home/abc/dex-urdf/robots/hands')
rcfg = RetargetingConfig.load_from_file(args.config)
retargeting = {s: rcfg.build() for s in SIDES}
joint_names = retargeting['right'].joint_names
print(f'[retarget] {args.config}  scaling={rcfg.scaling_factor}  low_pass={rcfg.low_pass_alpha}')

ACT = [('pinky_proximal_joint', 'r_pinky_proximal', 1.47),
       ('ring_proximal_joint', 'r_ring_proximal', 1.47),
       ('middle_proximal_joint', 'r_middle_proximal', 1.47),
       ('index_proximal_joint', 'r_index_proximal', 1.47),
       ('thumb_proximal_pitch_joint', 'r_thumb_proximal_pitch', 0.6),
       ('thumb_proximal_yaw_joint', 'r_thumb_proximal_yaw', 1.308)]
QIDX = [joint_names.index(j) for j, _, _ in ACT]

OPERATOR2MANO_RIGHT = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])


def estimate_frame(kp):
    points = kp[[0, 5, 9], :]
    x_vector = points[0] - points[2]
    points = points - np.mean(points, axis=0, keepdims=True)
    normal = np.linalg.svd(points)[2][2, :]
    x = x_vector - np.sum(x_vector * normal) * normal
    x = x / np.linalg.norm(x)
    z = np.cross(x, normal)
    if np.sum(z * (points[1] - points[2])) < 0:
        normal *= -1
        z *= -1
    return np.stack([x, normal, z], axis=1)


def to_mano(J):
    kp = J - J[0:1]
    return kp @ estimate_frame(kp) @ OPERATOR2MANO_RIGHT


def qpos_to_cmd(q6):
    return np.array([int((1 - np.clip(q / qmax, 0, 1)) * 1000)
                     for q, (_, _, qmax) in zip(q6, ACT)], dtype=np.int32)


# ---------------- 양손 검출 ----------------
def pick_hands(cls, conf, box):
    """→ {'right': idx, 'left': idx}. 같은 라벨이 2개면 화면 위치로 나눔
    (마주보는 카메라: 화면 왼쪽 = 조작자 오른손)."""
    order = np.argsort(-conf)
    out = {}
    for j in order:
        s = 'right' if cls[j] == 1 else 'left'
        if s not in out:
            out[s] = j
    if len(out) == 1 and len(order) >= 2:
        a, b = order[0], order[1]
        cx = (box[[a, b], 0] + box[[a, b], 2]) / 2
        r, l = (a, b) if cx[0] < cx[1] else (b, a)
        out = {'right': r, 'left': l}
    return out


def wilor_detect(img):
    """→ {side: (joints 21x3 [오른손 좌표], 2D 키포인트 21x2 px, bbox)}"""
    d = detector(img, conf=args.conf, verbose=False)[0]
    if len(d) == 0:
        return {}
    cls = d.boxes.cls.cpu().numpy()
    conf = d.boxes.conf.cpu().numpy()
    box = d.boxes.xyxy.cpu().numpy()
    sel = pick_hands(cls, conf, box)
    sides = list(sel.keys())
    idx = [sel[s] for s in sides]
    rights = np.array([1.0 if s == 'right' else 0.0 for s in sides])
    ds = ViTDetDataset(wcfg, img, box[idx], rights, rescale_factor=2.0, fp16=args.fast)
    batch = recursive_to(next(iter(torch.utils.data.DataLoader(ds, batch_size=len(sides)))), dev)
    with torch.no_grad():
        out = model(batch)
    res = {}
    for n, s in enumerate(sides):
        right = rights[n]
        J = out['pred_keypoints_3d'][n].float().cpu().numpy()   # 왼손도 반전 안 되돌림 → 오른손 리타게팅용
        k2 = out['pred_keypoints_2d'][n].float().cpu().numpy()
        k2[:, 0] = (2 * right - 1) * k2[:, 0]                    # 그리기용 2D는 실제 위치로 되돌림
        k2 = k2 * float(batch['box_size'][n]) + batch['box_center'][n].float().cpu().numpy()
        res[s] = (J.astype(np.float64), k2, box[sel[s]])
    return res


CHAINS = [[0, 1, 2, 3, 4], [0, 5, 6, 7, 8], [0, 9, 10, 11, 12], [0, 13, 14, 15, 16], [0, 17, 18, 19, 20]]
COLOR = {'right': (0, 0, 255), 'left': (255, 128, 0)}   # 빨강=오른손, 파랑=왼손


def draw(img, k2, box, side):
    x0, y0_, x1, y1 = box.astype(int)
    cv2.rectangle(img, (x0, y0_), (x1, y1), COLOR[side], 2)
    cv2.putText(img, side, (x0, max(y0_ - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR[side], 2)
    for ch in CHAINS:
        for a, b in zip(ch[:-1], ch[1:]):
            cv2.line(img, tuple(k2[a].astype(int)), tuple(k2[b].astype(int)), (0, 255, 0), 2)
    for p in k2:
        cv2.circle(img, tuple(p.astype(int)), 3, COLOR[side], -1)


# ---------------- 카메라 (로컬 RealSense 또는 UPC cam_server.py) ----------------
class NetCam:
    """UPC의 cam_server.py에서 JPEG 프레임을 받는다. 항상 가장 최근 프레임만 쓴다."""

    def __init__(self, url):
        import socket
        import struct
        host, port = url.rsplit(':', 1)
        self.sock = socket.create_connection((host, int(port)), timeout=5.0)
        self.sock.settimeout(2.0)
        self.hdr = struct.Struct('>I')
        self.latest, self.seq, self.used = None, 0, 0
        self.cv = threading.Condition()
        self.alive = True
        threading.Thread(target=self._rx, daemon=True).start()
        print(f'[cam] 네트워크 카메라 연결 → {url}')

    def _recv(self, n):
        import socket
        buf = bytearray()
        while len(buf) < n:
            try:
                chunk = self.sock.recv(n - len(buf))
            except socket.timeout:                  # 잠깐 프레임이 안 와도 연결은 유지
                if not self.alive:
                    raise ConnectionError('중지됨')
                continue
            if not chunk:
                raise ConnectionError('cam_server 연결 끊김')
            buf += chunk
        return bytes(buf)

    def _rx(self):
        try:
            while self.alive:
                (n,) = self.hdr.unpack(self._recv(4))
                img = cv2.imdecode(np.frombuffer(self._recv(n), np.uint8), cv2.IMREAD_COLOR)
                with self.cv:
                    self.latest, self.seq = img, self.seq + 1
                    self.cv.notify_all()
        except Exception as e:
            print(f'[cam] 수신 중단: {e}')
            self.alive = False
            with self.cv:
                self.cv.notify_all()

    def read(self):
        with self.cv:
            self.cv.wait_for(lambda: self.seq != self.used or not self.alive, timeout=1.0)
            if self.seq == self.used:
                return None
            self.used = self.seq
            return self.latest

    def stop(self):
        self.alive = False
        self.sock.close()


class LocalCam:
    def __init__(self):
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.pipe.start(cfg)

    def read(self):
        f = self.pipe.wait_for_frames(timeout_ms=1000).get_color_frame()
        return np.asanyarray(f.get_data()).copy() if f else None

    def stop(self):
        self.pipe.stop()


cam = NetCam(args.cam_url) if args.cam_url else LocalCam()

# ---------------- Inspire Hand (양손) ----------------
hands = {}
if args.hand != 'none':
    from inspire_demos import InspireHandSerial
    ports = {'right': args.right_port, 'left': args.left_port}
    for s in SIDES:
        if args.hand in (s, 'both'):
            h = InspireHandSerial(ports[s], 115200, generation=3)
            h.connect()
            h.reset_error()
            time.sleep(0.1)
            h.perform_open()
            hands[s] = h
            print(f'[{s}] 핸드 연결 완료 ({ports[s]})')
    time.sleep(0.8)

# ---------------- 원격 전송 (RB-Y1 hand_server.py) ----------------
udp = None
if args.robot_ip:
    import socket
    import struct
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    PKT = struct.Struct('<I12h')   # seq, 오른손 6, 왼손 6 (-1 = 갱신 없음)
    print(f'[udp] → {args.robot_ip}:{args.robot_port}')

# ---------------- CSV ----------------
os.makedirs(args.out, exist_ok=True)
csv_path = os.path.join(args.out, f"wilor_mcp_bi_{datetime.now():%Y%m%d_%H%M%S}.csv")
csv_file = open(csv_path, 'w', newline='')
writer = csv.writer(csv_file)
writer.writerow(['t', 'frame', 'side', 'detected', 'label', 'infer_ms']
                + [f'q_{j}' for j, _, _ in ACT]
                + [f'deg_{j}' for j, _, _ in ACT]
                + [f'cmd_{j}' for j, _, _ in ACT]
                + [f'kp{i}_{a}' for i in range(21) for a in 'xyz'])

state = {'label': '', 'q6': {'right': None, 'left': None}}
lock = threading.Lock()
stop_event = threading.Event()


def stdin_thread():
    while not stop_event.is_set():
        try:
            line = input().strip()
        except EOFError:
            return
        if line == 'q':
            stop_event.set()
        elif line:
            with lock:
                state['label'] = '' if line == '-' else line
            print(f"[label] '{state['label']}'")


# ---------------- 브라우저 화면 (MJPEG) ----------------
web = {'jpg': None, 'cv': threading.Condition()}


def start_web(port):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path != '/stream':
                body = b'<html><body style="margin:0;background:#111"><img src="/stream" style="width:100%"></body></html>'
                self.send_response(200); self.send_header('Content-Type', 'text/html')
                self.send_header('Content-Length', str(len(body))); self.end_headers(); self.wfile.write(body)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            try:
                while not stop_event.is_set():
                    with web['cv']:
                        web['cv'].wait(timeout=1.0)
                        jpg = web['jpg']
                    if jpg is None:
                        continue
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass

    srv = ThreadingHTTPServer(('0.0.0.0', port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f'[web] 브라우저에서 http://<이 PC 주소>:{port} 열기')


def camera_loop():
    indices = retargeting['right'].optimizer.target_link_human_indices
    rtype = retargeting['right'].optimizer.retargeting_type
    t0 = time.time()
    frame_id = 0
    prev_cmd = {'right': None, 'left': None}
    fps_t, fps_n, fps = time.time(), 0, 0.0
    while not stop_event.is_set():
        img = cam.read()
        if img is None:
            if args.cam_url and not cam.alive:
                stop_event.set()
            continue
        frame_id += 1
        torch.cuda.synchronize()
        ti = time.time()
        res = wilor_detect(img)
        torch.cuda.synchronize()
        ms = (time.time() - ti) * 1000
        with lock:
            label = state['label']
        t = f'{time.time() - t0:.4f}'
        send = {'right': [-1] * 6, 'left': [-1] * 6}

        for s in SIDES:
            if s not in res:
                writer.writerow([t, frame_id, s, 0, label, f'{ms:.1f}'] + [''] * (18 + 63))
                continue
            J, k2, box = res[s]
            draw(img, k2, box, s)
            joint_pos = to_mano(J)
            if rtype == 'POSITION':
                ref = joint_pos[indices, :]
            else:
                ref = joint_pos[indices[1], :] - joint_pos[indices[0], :]
            q6 = retargeting[s].retarget(ref)[QIDX]
            cmd = qpos_to_cmd(q6)
            if s == 'left' and args.flip_left_thumb_yaw:
                cmd[5] = 1000 - cmd[5]
            with lock:
                state['q6'][s] = q6
            writer.writerow([t, frame_id, s, 1, label, f'{ms:.1f}']
                            + [f'{v:.4f}' for v in q6]
                            + [f'{np.degrees(v):.2f}' for v in q6]
                            + list(cmd)
                            + [f'{v:.5f}' for v in joint_pos.reshape(-1)])
            send[s] = [int(v) for v in cmd]
            if s in hands and (prev_cmd[s] is None or np.abs(cmd - prev_cmd[s]).max() > 3):
                hands[s].set_angle(cmd, 1)
                prev_cmd[s] = cmd.copy()
            deg4 = np.degrees(q6[:4])
            y = 460 if s == 'right' else 435
            cv2.putText(img, '{} P{:.0f} R{:.0f} M{:.0f} I{:.0f}'.format(s[0].upper(), *deg4), (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOR[s], 2)

        if udp is not None:
            udp.sendto(PKT.pack(frame_id, *send['right'], *send['left']), (args.robot_ip, args.robot_port))

        fps_n += 1
        if time.time() - fps_t >= 1.0:
            fps, fps_n, fps_t = fps_n / (time.time() - fps_t), 0, time.time()
        cv2.putText(img, f'{label or "-"}  {fps:.1f} fps  ({ms:.0f} ms)', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        if args.web_port:
            ok, jpg = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            if ok:
                with web['cv']:
                    web['jpg'] = jpg.tobytes()
                    web['cv'].notify_all()
        if not args.no_view:
            cv2.imshow('WiLoR retarget (MCP, bimanual)', img)
            cv2.waitKey(1)


threading.Thread(target=stdin_thread, daemon=True).start()
print(f'기록 중 → {csv_path}')
print("터미널에 label 입력 후 Enter, '-'=비우기, q=종료")

def build_both(xml, gap):
    """오른손/왼손 MJCF를 MjSpec으로 한 장면에 합친다 (이름 충돌 방지용 접두어 right/, left/)."""
    import mujoco
    parent = mujoco.MjSpec()
    parent.worldbody.add_light(pos=[0, 0, 1.5], dir=[0, 0, -1])
    # 화면 기준: 마주보는 카메라처럼 조작자 오른손이 왼쪽에 보이도록 배치
    pos = {'right': [0, -gap / 2, 0], 'left': [0, gap / 2, 0]}
    for s in SIDES:
        child = mujoco.MjSpec.from_file(xml[s])
        base = os.path.dirname(os.path.abspath(xml[s]))
        mdir = child.meshdir or ''
        for m in child.meshes:                       # 합친 뒤에도 메시 파일을 찾도록 절대경로로
            if m.file and not os.path.isabs(m.file):
                m.file = os.path.normpath(os.path.join(base, mdir, m.file))
        frame = parent.worldbody.add_frame(pos=pos[s])
        if hasattr(parent, 'attach'):                # mujoco >= 3.3
            parent.attach(child, prefix=f'{s}/', frame=frame)
        else:                                        # mujoco 3.2.x
            frame.attach_body(child.worldbody.first_body(), f'{s}/', '')
    return parent.compile()


def find_actuators(mj_model, prefix=''):
    """손가락 키워드로 actuator id 찾기 (접두어 r_/l_/left_ 등 무관)."""
    import mujoco
    names = [mujoco.mj_id2name(mj_model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or '' for i in range(mj_model.nu)]
    ids = []
    for _, a, _ in ACT:
        key = a[2:]                                  # 예: 'pinky_proximal', 'thumb_proximal_yaw'
        hit = [i for i, n in enumerate(names) if n.startswith(prefix) and key in n]
        if len(hit) != 1:
            raise RuntimeError(f'"{prefix}*{key}*" actuator를 못 찾음 (후보 {hit})\nactuators: {names}')
        ids.append(hit[0])
    return ids


if args.web_port:
    start_web(args.web_port)

try:
    xml = {'right': os.path.join(HAND_DIR, 'inspire_hand_right.xml'), 'left': args.left_xml}
    need = list(SIDES) if args.sim == 'both' else ([] if args.sim == 'none' else [args.sim])
    missing = [xml[s] for s in need if not os.path.exists(xml[s])]
    if not need or missing:
        if missing:
            print(f'[sim] {missing} 없음 → 뷰어 없이 실행')
        camera_loop()
    else:
        import mujoco
        import mujoco.viewer
        if args.sim == 'both':
            mj_model = build_both(xml, args.gap)
            aids = {s: find_actuators(mj_model, f'{s}/') for s in SIDES}
        else:
            mj_model = mujoco.MjModel.from_xml_path(xml[args.sim])
            aids = {args.sim: find_actuators(mj_model)}
        mj_data = mujoco.MjData(mj_model)
        print(f'[sim] {args.sim} 로드 완료 (actuators {mj_model.nu}개)')
        threading.Thread(target=camera_loop, daemon=True).start()
        with mujoco.viewer.launch_passive(mj_model, mj_data) as viewer:
            while viewer.is_running() and not stop_event.is_set():
                step_start = time.time()
                with lock:
                    q6s = dict(state['q6'])
                for s, ids in aids.items():
                    if q6s[s] is not None:
                        for aid, q in zip(ids, q6s[s]):
                            mj_data.ctrl[aid] = q
                mujoco.mj_step(mj_model, mj_data)
                viewer.sync()
                dt = mj_model.opt.timestep - (time.time() - step_start)
                if dt > 0:
                    time.sleep(dt)
except KeyboardInterrupt:
    pass
finally:
    stop_event.set()
    time.sleep(0.3)
    csv_file.close()
    cam.stop()
    cv2.destroyAllWindows()
    for h in hands.values():
        h.perform_open()
        h.disconnect()
    print(f'저장 완료: {csv_path}')
