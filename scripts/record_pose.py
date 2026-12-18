"""한 동작당 한 MCAP. ROS 메시지의 원본 header.stamp를 보존한다."""
import argparse
import json
import multiprocessing
import shutil
import time
from datetime import datetime
from pathlib import Path

CASES = {
    'home': (20, '홈 자세에서 정지'),
    'reach_hold': (20, '블록 바로 위에서 파지 직전 자세로 정지'),
    'fine_5mm': (20, '눈금 기준 좌우 5 mm 왕복 3회, 양 끝에서 잠시 정지'),
    'fine_10mm': (20, '눈금 기준 좌우 10 mm 왕복 3회, 양 끝에서 잠시 정지'),
    'normal': (15, '평소 속도로 홈 ↔ 블록 위치 왕복 3회'),
    'grasp': (25, '블록 접근 → 집기 → 들기 → 내려놓기 → 놓기 3회'),
    **{f'pinch_{key}': (15, f'엄지와 {finger} 접촉 → 1초 유지 → 펴기 5회')
       for key, finger in zip(('index', 'middle', 'ring', 'little'), ('검지', '중지', '약지', '새끼'))},
    'fist': (15, '손 펴기 → 주먹 → 1초 유지 → 펴기 5회'),
}
TOPICS = ('/pose/camera/color/image_raw', '/pose/bodies', '/pose/hands')


def summary(stamps, counts, detections):
    common = set.intersection(*stamps)
    return dict(messages=dict(zip(TOPICS, counts)), unique_stamps=list(map(len, stamps)),
                matched_frames=len(common),
                matched_nonempty=[len(common & s) for s in detections])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', nargs='+', choices=CASES, default=list(CASES))
    parser.add_argument('--hand', choices=['left', 'right', 'both'], default='right')
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--no-preview', action='store_true', help='영상 창 없이 녹화')
    args = parser.parse_args()
    if args.list:
        for key in args.cases:
            print(key, *CASES[key])
        return

    import rclpy
    import rosbag2_py as bag
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image
    from rby1_teleop_msgs.msg import BodyPoseArray, HandPoseArray

    root = Path(__file__).resolve().parents[1] / 'logs' / 'pose' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    root.mkdir(parents=True)
    print(f'저장 위치 {root} / 대상 {args.hand} / 원본 영상 약 {sum(CASES[k][0] for k in args.cases)*0.056:.1f} GB')
    rclpy.init(args=[])
    node = rclpy.create_node('pose_recorder')
    types = (Image, BodyPoseArray, HandPoseArray)
    names = ('sensor_msgs/msg/Image', 'rby1_teleop_msgs/msg/BodyPoseArray', 'rby1_teleop_msgs/msg/HandPoseArray')
    last = [0.0] * 3
    writer = None

    def receive(i, msg):
        last[i] = time.monotonic()
        if writer is None:
            return
        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        writer.write(TOPICS[i], serialize_message(msg), time.time_ns())
        counts[i] += 1
        if ns > 0:
            stamps[i].add(ns)
            if i and (msg.bodies if i == 1 else msg.hands):
                detections[i-1].add(ns)

    for i, cls in enumerate(types):
        node.create_subscription(cls, TOPICS[i], lambda msg, i=i: receive(i, msg),
                                 qos_profile_sensor_data if i == 0 else 20)

    preview = None

    def display(text):
        if preview is not None and preview.is_alive():
            try:
                channel.send(text)
            except (BrokenPipeError, ConnectionResetError):
                print('미리보기 종료, 녹화는 계속합니다.')

    def spin(seconds, recording=False):
        end = time.monotonic() + seconds
        next_display = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if recording and now >= next_display:
                display(f'REC {label}  {end-now:.1f}s  IMG {counts[0]}  BODY {counts[1]}  HAND {counts[2]}')
                next_display = now + 0.2
            if not rclpy.ok():
                raise KeyboardInterrupt
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        if not args.no_preview:
            from pose_preview import run
            ctx = multiprocessing.get_context('spawn')
            channel, child = ctx.Pipe()
            preview = ctx.Process(target=run, args=(child,), daemon=True)
            preview.start()
            child.close()
            try:
                if not channel.poll(10) or not channel.recv():
                    raise EOFError
            except (EOFError, ConnectionResetError):
                raise SystemExit('미리보기 실패. DISPLAY와 X11 권한을 확인하거나 --no-preview를 사용하세요.')
        print('카메라와 전신·손 추정 준비 대기 중')
        deadline = time.monotonic() + 180
        while time.monotonic() - min(last) > 1:
            if time.monotonic() > deadline:
                raise SystemExit('수신 실패 ' + str([t for t, v in zip(TOPICS, last) if time.monotonic()-v > 1]))
            spin(0.2)
        for idx, key in enumerate(args.cases, 1):
            seconds, instruction = CASES[key]
            label = f'{idx:02}_{key}'
            display(f'READY {label}  {args.hand}  |  Enter in terminal')
            input(f'[{idx}/{len(args.cases)}] {args.hand} {instruction} ({seconds}초) 준비되면 Enter ')
            if shutil.disk_usage(root).free < seconds * 65_000_000 + 500_000_000:
                raise SystemExit('녹화 공간 부족')
            for n in (3, 2, 1):
                display(f'START IN {n}   {label}')
                print(n, flush=True)
                spin(1)
            if time.monotonic()-min(last) > 1:
                raise SystemExit('입력 스트림 중단')
            counts = [0] * 3
            stamps = [set() for _ in types]
            detections = [set(), set()]
            writer = bag.SequentialWriter()
            writer.open(bag.StorageOptions(uri=str(root / label), storage_id='mcap'),
                        bag.ConverterOptions('cdr', 'cdr'))
            complete = False
            try:
                for i, (topic, name) in enumerate(zip(TOPICS, names)):
                    writer.create_topic(bag.TopicMetadata(id=i+1, name=topic, type=name, serialization_format='cdr'))
                print('녹화 시작\a', flush=True)
                spin(seconds, recording=True)
                complete = True
            finally:
                writer.close()
                writer = None
                display(f'STOP {label}')
                result = summary(stamps, counts, detections)
                result.update(case=key, hand=args.hand, seconds_requested=seconds, complete=complete)
                (root / f'{label}.json').write_text(json.dumps(result, indent=2))
                print('종료\a 이미지/전신/손', counts, '시각 일치', result['matched_frames'],
                      '일치 중 전신/손 검출', result['matched_nonempty'])
                if not all(result['matched_nonempty']):
                    print('경고: 검출 결과 확인 후 해당 구간 재녹화 필요')
    finally:
        if preview is not None:
            display(None)
            preview.join(timeout=2)
            if preview.is_alive():
                preview.terminate()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print('녹화 종료')
