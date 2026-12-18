"""녹화와 별도 프로세스에서 최신 프레임에만 포즈를 그린다."""
import time

import cv2
import numpy as np
import rclpy
from rclpy.time import Time
from pose_estimation.viz_node import VizNode

WINDOW = 'Pose recording'


class Preview(VizNode):
    def __init__(self, channel):
        super().__init__()
        self.channel = channel
        self.status = 'Preparing'
        self.frame = None
        self.received = 0.0
        self.create_timer(1 / 20, self.render)

    def image_callback(self, msg):
        self.frame = msg
        self.received = time.monotonic()

    def render(self):
        while self.channel.poll():
            self.status = self.channel.recv()
            if self.status is None:
                raise SystemExit
        if self.frame is None or time.monotonic() - self.received > 0.5:
            canvas = np.zeros((480, 640, 3), dtype=np.uint8)
            info = 'NO CAMERA FRAMES'
        else:
            stamp = Time.from_msg(self.frame.header.stamp)
            canvas = self._bridge.imgmsg_to_cv2(self.frame, desired_encoding='bgr8').copy()
            bodies = self._latest_bodies
            hands = self._latest_hands
            body_ok = self.is_recent(bodies, stamp)
            hand_ok = self.is_recent(hands, stamp)
            if body_ok:
                for body in bodies.bodies:
                    self.draw_body(canvas, body)
            if hand_ok:
                for hand in hands.hands:
                    self.draw_hand(canvas, hand)
            info = f'Bodies: {len(bodies.bodies) if body_ok else "--"}   Hands: {len(hands.hands) if hand_ok else "--"}'
        canvas = cv2.copyMakeBorder(canvas, 32, 32, 0, 0, cv2.BORDER_CONSTANT)
        color = (70, 70, 255) if self.status.startswith('REC ') else (100, 255, 160)
        cv2.putText(canvas, self.status, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, .55, color, 1, cv2.LINE_AA)
        cv2.putText(canvas, info, (8, len(canvas)-9), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(WINDOW, canvas)
        cv2.waitKey(1)


def run(channel):
    rclpy.init(args=['--ros-args', '-r', '__node:=pose_record_preview'])
    node = Preview(channel)
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        node.render()
        channel.send(True)
        rclpy.spin(node)
    except (EOFError, KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
