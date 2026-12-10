"""포즈 시각화 노드: 손(FAH)/전신(FAB MHR70) 결과를 RViz 용 2D 오버레이 영상과 3D 마커로 발행한다.

3D 마커는 카메라 좌표 키포인트를 사람 몸통 좌표계(원점 = 어깨 중앙, x 앞 / y 왼쪽 / z 위, 로봇 base 와 같은 축)로 옮겨
marker_frame 기준으로 발행한다 (marker_frame 은 rby1_viz.launch 가 로봇 옆에 배치).
모델이 추정한 MHR 관절 포즈(전신 joint_poses, 손 wrist_pose)는 관절 로컬 축(x 빨강 / y 초록 / z 파랑)으로 그린다.
"""
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from rby1_teleop_msgs.msg import BodyPoseArray, HandPoseArray
from vision_retarget.body_frame import compute_torso_frame
from vision_retarget.mhr70 import MHR70_NECK, MHR70_WRIST

# MHR70 몸 골격 연결 (다리, 몸통, 팔, 얼굴, 발, 목: fab.metadata.mhr70 skeleton_info 기준 + 목)
BODY_LINKS = [
    (13, 11), (11, 9), (14, 12), (12, 10), (9, 10), (5, 9), (6, 10), (5, 6), (5, 7), (6, 8), (7, 62), (8, 41),
    (1, 2), (0, 1), (0, 2), (1, 3), (2, 4), (13, 15), (13, 16), (13, 17), (14, 18), (14, 19), (14, 20),
    (5, 69), (6, 69), (69, 0),
]
BODY_JOINT_INDICES = list(range(0, 21)) + [MHR70_WRIST['right'], MHR70_WRIST['left'], MHR70_NECK]

# 손 21점 연결 (손목 → 각 손가락 끝)
HAND_LINKS = [
    (0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (0, 9), (9, 10), (10, 11), (11, 12),
    (0, 13), (13, 14), (14, 15), (15, 16), (0, 17), (17, 18), (18, 19), (19, 20),
]

# 2D 오버레이 색상 (BGR)
COLOR_BODY = (0, 200, 0)
COLOR_HAND = {'right': (0, 0, 255), 'left': (255, 128, 0)}

# 3D 마커 크기 [m]
BODY_LINE_WIDTH = 0.02
BODY_JOINT_SIZE = 0.04
HAND_LINE_WIDTH = 0.005
HAND_JOINT_SIZE = 0.01

# 관절 축 마커 길이·굵기 [m], 축 색상 (x 빨강 / y 초록 / z 파랑)
AXIS_LENGTH = 0.05
AXIS_LINE_WIDTH = 0.005
AXIS_COLORS = [ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0), ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0),
               ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)]


def points_to_array(points):
    """geometry_msgs/Point 목록을 N x 3 배열로 바꾼다."""
    return np.array([[point.x, point.y, point.z] for point in points], dtype=float)


def array_to_points(point_array):
    """N x 3 배열을 geometry_msgs/Point 목록으로 바꾼다."""
    return [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in point_array]


def quaternion_to_matrix(quaternion):
    """geometry_msgs/Quaternion 을 3 x 3 회전 행렬로 바꾼다."""
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def copy_header(source_header, frame_id):
    """시각은 유지하고 좌표계만 바꾼 header 를 만든다."""
    header = Header()
    header.stamp = source_header.stamp
    header.frame_id = frame_id
    return header


class VizNode(Node):
    """최신 영상에 가장 최근 손/전신 결과를 그려 발행하고, 3D 키포인트를 MarkerArray 로 발행한다."""

    def __init__(self):
        super().__init__('viz_node')

        # 파라미터 선언
        self.declare_parameter('image_topic', '/pose/camera/color/image_raw')
        self.declare_parameter('hand_topic', '/pose/hands')
        self.declare_parameter('body_topic', '/pose/bodies')
        self.declare_parameter('overlay_topic', '/pose/overlay')
        self.declare_parameter('marker_topic', '/pose/markers')
        self.declare_parameter('marker_frame', 'human')
        self.declare_parameter('keypoint_threshold', 0.3)
        self.declare_parameter('max_result_age', 0.5)
        self.declare_parameter('log_interval', 5.0)

        self._keypoint_threshold = self.get_parameter('keypoint_threshold').value
        self._max_result_age = self.get_parameter('max_result_age').value
        self._log_interval = self.get_parameter('log_interval').value
        self._marker_frame = self.get_parameter('marker_frame').value

        # 최근 추정 결과 저장소
        self._latest_hands = None
        self._latest_bodies = None

        # 통신 설정
        self._bridge = CvBridge()
        image_topic = self.get_parameter('image_topic').value
        hand_topic = self.get_parameter('hand_topic').value
        body_topic = self.get_parameter('body_topic').value
        overlay_topic = self.get_parameter('overlay_topic').value
        marker_topic = self.get_parameter('marker_topic').value
        self._image_subscription = self.create_subscription(
            Image, image_topic, self.image_callback, qos_profile_sensor_data)
        self._hand_subscription = self.create_subscription(HandPoseArray, hand_topic, self.hand_callback, 10)
        self._body_subscription = self.create_subscription(BodyPoseArray, body_topic, self.body_callback, 10)
        self._overlay_publisher = self.create_publisher(Image, overlay_topic, 10)
        self._marker_publisher = self.create_publisher(MarkerArray, marker_topic, 10)
        self.get_logger().info(f'구독: {image_topic}, {hand_topic}, {body_topic}')
        self.get_logger().info(f'발행: {overlay_topic} (2D 오버레이), {marker_topic} (3D 마커, {self._marker_frame} 몸통 좌표계)')

        # FPS 표시용 통계
        self._frame_count = 0
        self._display_fps = 0.0
        self._last_fps_time = time.time()
        self._last_log_time = time.time()

    def hand_callback(self, hand_array_msg):
        """최근 손 추정 결과를 저장한다."""
        self._latest_hands = hand_array_msg

    def body_callback(self, body_array_msg):
        """최근 전신 추정 결과를 저장한다."""
        self._latest_bodies = body_array_msg

    def image_callback(self, image_msg):
        """영상 프레임마다 최근 결과로 2D 오버레이와 3D 마커를 발행한다."""
        canvas = self._bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
        image_stamp = Time.from_msg(image_msg.header.stamp)

        # 너무 오래된 결과는 제외
        body_poses = self._latest_bodies.bodies if self.is_recent(self._latest_bodies, image_stamp) else []
        hand_poses = self._latest_hands.hands if self.is_recent(self._latest_hands, image_stamp) else []

        # 2D 오버레이 그리기
        for body_pose in body_poses:
            self.draw_body(canvas, body_pose)
        for hand_pose in hand_poses:
            self.draw_hand(canvas, hand_pose)

        # 상태 텍스트 표시
        self.update_fps()
        status_text = f'FPS {self._display_fps:.1f} | hands {len(hand_poses)} | bodies {len(body_poses)}'
        cv2.putText(canvas, status_text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        # 오버레이 영상 발행 (입력 영상 header 유지)
        overlay_msg = self._bridge.cv2_to_imgmsg(canvas, encoding='bgr8')
        overlay_msg.header = image_msg.header
        self._overlay_publisher.publish(overlay_msg)

        # 3D 마커 발행
        self._marker_publisher.publish(self.build_markers(image_msg.header, body_poses, hand_poses))

        self.log_status(len(hand_poses), len(body_poses))

    def is_recent(self, result_msg, image_stamp):
        """결과가 존재하고 영상 시각 기준 max_result_age 이내인지 확인한다."""
        if result_msg is None:
            return False
        result_age = abs((image_stamp - Time.from_msg(result_msg.header.stamp)).nanoseconds) * 1e-9
        return result_age <= self._max_result_age

    def draw_body(self, canvas, body_pose):
        """MHR70 관절로 몸 골격과 관절점을 그린다."""
        points = [(int(point.x), int(point.y)) for point in body_pose.keypoints_2d]
        scores = [1.0] * len(points)

        # 몸 골격과 관절점
        self.draw_links(canvas, points, scores, BODY_LINKS, 0, COLOR_BODY, 2)
        for joint_index in BODY_JOINT_INDICES:
            cv2.circle(canvas, points[joint_index], 3, COLOR_BODY, -1)

    def draw_links(self, canvas, points, scores, links, index_offset, color, thickness):
        """신뢰도 기준을 넘는 키포인트 쌍만 선으로 잇는다."""
        for start_index, end_index in links:
            start_index += index_offset
            end_index += index_offset
            if scores[start_index] < self._keypoint_threshold or scores[end_index] < self._keypoint_threshold:
                continue
            cv2.line(canvas, points[start_index], points[end_index], color, thickness)

    def draw_hand(self, canvas, hand_pose):
        """손 bbox, 21점 골격, 좌우 라벨을 그린다."""
        color = COLOR_HAND.get(hand_pose.side, (255, 255, 255))
        points = [(int(point.x), int(point.y)) for point in hand_pose.keypoints_2d]

        # bbox 와 라벨
        half_width = hand_pose.bbox.size_x / 2
        half_height = hand_pose.bbox.size_y / 2
        top_left = (int(hand_pose.bbox.center.position.x - half_width), int(hand_pose.bbox.center.position.y - half_height))
        bottom_right = (int(hand_pose.bbox.center.position.x + half_width), int(hand_pose.bbox.center.position.y + half_height))
        cv2.rectangle(canvas, top_left, bottom_right, color, 1)
        cv2.putText(canvas, f'{hand_pose.side} {hand_pose.score:.2f}', (top_left[0], max(top_left[1] - 5, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

        # 골격과 관절점
        for start_index, end_index in HAND_LINKS:
            cv2.line(canvas, points[start_index], points[end_index], color, 2)
        for point in points:
            cv2.circle(canvas, point, 3, color, -1)

    def build_markers(self, image_header, body_poses, hand_poses):
        """전신/손 3D 키포인트를 대상 사람 몸통 좌표계(marker_frame) 기준 MarkerArray 로 만든다."""
        marker_array = MarkerArray()
        header = copy_header(image_header, self._marker_frame)

        # 이전 프레임 마커 전체 삭제
        clear_marker = Marker()
        clear_marker.header = header
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)

        # 대상 사람(첫 번째)이 없으면 몸통 좌표계를 구할 수 없어 삭제만 발행
        if not body_poses:
            return marker_array
        torso_origin, torso_rotation = compute_torso_frame(points_to_array(body_poses[0].keypoints_3d))

        # 전신: 몸 골격 + 관절점 + 모델 추정 관절 축
        for body_index, body_pose in enumerate(body_poses):
            points = self.to_torso_frame(body_pose.keypoints_3d, torso_origin, torso_rotation)
            scores = [1.0] * len(points)
            marker_array.markers.append(self.build_line_marker(
                header, 'body', body_index, points, scores, BODY_LINKS, 0, COLOR_BODY, BODY_LINE_WIDTH))
            marker_array.markers.append(self.build_joint_marker(
                header, 'body_joints', body_index,
                [points[joint_index] for joint_index in BODY_JOINT_INDICES], COLOR_BODY, BODY_JOINT_SIZE))
            if body_pose.joint_poses:
                marker_array.markers.append(self.build_axes_marker(
                    header, 'joint_axes', body_index, body_pose.joint_poses, torso_origin, torso_rotation))

        # 손: 골격 + 관절점 + 손 모델 추정 손목 축
        for hand_index, hand_pose in enumerate(hand_poses):
            color = COLOR_HAND.get(hand_pose.side, (255, 255, 255))
            hand_points = self.to_torso_frame(hand_pose.keypoints_3d, torso_origin, torso_rotation)
            all_scores = [1.0] * len(hand_points)
            marker_array.markers.append(self.build_line_marker(
                header, 'hand', hand_index, hand_points, all_scores, HAND_LINKS, 0,
                color, HAND_LINE_WIDTH))
            marker_array.markers.append(self.build_joint_marker(
                header, 'hand_joints', hand_index, hand_points, color, HAND_JOINT_SIZE))
            marker_array.markers.append(self.build_axes_marker(
                header, 'hand_wrist_axes', hand_index, [hand_pose.wrist_pose], torso_origin, torso_rotation))

        return marker_array

    def build_axes_marker(self, header, namespace, marker_id, joint_poses, torso_origin, torso_rotation):
        """카메라 좌표 관절 포즈들을 몸통 좌표계로 옮겨 관절 로컬 x/y/z 축 LINE_LIST 마커로 만든다."""
        marker = self.create_base_marker(header, namespace, marker_id, Marker.LINE_LIST, (255, 255, 255))
        marker.scale.x = AXIS_LINE_WIDTH
        for joint_pose in joint_poses:
            camera_position = np.array([joint_pose.position.x, joint_pose.position.y, joint_pose.position.z])
            origin = (camera_position - torso_origin) @ torso_rotation
            axes = torso_rotation.T @ quaternion_to_matrix(joint_pose.orientation)
            for axis_index, axis_color in enumerate(AXIS_COLORS):
                axis_end = origin + AXIS_LENGTH * axes[:, axis_index]
                marker.points += [Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2])),
                                  Point(x=float(axis_end[0]), y=float(axis_end[1]), z=float(axis_end[2]))]
                marker.colors += [axis_color, axis_color]
        return marker

    def to_torso_frame(self, camera_points, torso_origin, torso_rotation):
        """카메라 좌표 키포인트를 몸통 좌표계 좌표로 바꾼다."""
        torso_points = (points_to_array(camera_points) - torso_origin) @ torso_rotation
        return array_to_points(torso_points)

    def build_line_marker(self, header, namespace, marker_id, points, scores, links, index_offset, color_bgr, width):
        """신뢰도 기준을 넘는 키포인트 쌍을 LINE_LIST 마커로 만든다."""
        marker = self.create_base_marker(header, namespace, marker_id, Marker.LINE_LIST, color_bgr)
        marker.scale.x = width
        for start_index, end_index in links:
            start_index += index_offset
            end_index += index_offset
            if scores[start_index] < self._keypoint_threshold or scores[end_index] < self._keypoint_threshold:
                continue
            marker.points.append(Point(x=points[start_index].x, y=points[start_index].y, z=points[start_index].z))
            marker.points.append(Point(x=points[end_index].x, y=points[end_index].y, z=points[end_index].z))
        return marker

    def build_joint_marker(self, header, namespace, marker_id, points, color_bgr, size):
        """관절점들을 SPHERE_LIST 마커로 만든다."""
        marker = self.create_base_marker(header, namespace, marker_id, Marker.SPHERE_LIST, color_bgr)
        marker.scale.x = size
        marker.scale.y = size
        marker.scale.z = size
        marker.points = [Point(x=point.x, y=point.y, z=point.z) for point in points]
        return marker

    def create_base_marker(self, header, namespace, marker_id, marker_type, color_bgr):
        """공통 속성(header, ns, id, 색상, 수명)을 채운 마커를 만든다."""
        marker = Marker()
        marker.header = header
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color = ColorRGBA(r=color_bgr[2] / 255.0, g=color_bgr[1] / 255.0, b=color_bgr[0] / 255.0, a=1.0)
        marker.lifetime = Duration(sec=0, nanosec=int(self._max_result_age * 1e9))
        return marker

    def update_fps(self):
        """1초 주기로 표시 FPS를 갱신한다."""
        self._frame_count += 1
        elapsed = time.time() - self._last_fps_time
        if elapsed < 1.0:
            return

        self._display_fps = self._frame_count / elapsed
        self._frame_count = 0
        self._last_fps_time = time.time()

    def log_status(self, hand_count, body_count):
        """일정 주기로 시각화 상태를 로그로 남긴다."""
        if time.time() - self._last_log_time < self._log_interval:
            return

        self.get_logger().info(f'FPS {self._display_fps:.1f} | 손 {hand_count}개 | 사람 {body_count}명')
        self._last_log_time = time.time()


def main(args=None):
    rclpy.init(args=args)
    viz_node = VizNode()
    try:
        rclpy.spin(viz_node)
    except KeyboardInterrupt:
        pass
    finally:
        viz_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
