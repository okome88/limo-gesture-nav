from pathlib import Path
from time import monotonic

from cv_bridge import CvBridge, CvBridgeError
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Header, String

from .gestures import GestureHold, classify_hand, wrist_distance


class GestureRecognizer(Node):
    def __init__(self):
        super().__init__('gesture_recognizer_node')
        self.declare_parameter('model_path', '')
        self.declare_parameter('process_hz', 8.0)
        self.declare_parameter('min_distance_m', 0.5)
        self.declare_parameter('max_distance_m', 2.0)
        self.declare_parameter('debounce_sec', 0.5)
        self.declare_parameter('unlock_hold_sec', 2.0)
        self.declare_parameter('max_frame_age_sec', 0.4)
        self.declare_parameter('sync_slop_sec', 0.06)
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('reliable_images', False)

        model = self.get_parameter('model_path').value
        hz = self.get_parameter('process_hz').value
        self.min_dist = self.get_parameter('min_distance_m').value
        self.max_dist = self.get_parameter('max_distance_m').value
        debounce = self.get_parameter('debounce_sec').value
        unlock = self.get_parameter('unlock_hold_sec').value
        self.max_age = self.get_parameter('max_frame_age_sec').value
        slop = self.get_parameter('sync_slop_sec').value
        if not (
            5 <= hz <= 10 and 0 < self.min_dist < self.max_dist
            and 0 < slop < self.max_age and 0.5 <= debounce < unlock and unlock >= 2
        ):
            raise ValueError('Invalid gesture timings or depth bounds')
        if not model or not Path(model).is_file():
            raise ValueError('Set model_path to a local MediaPipe hand_landmarker.task')

        import mediapipe as mp

        self.mp = mp
        self.hands = mp.tasks.vision.HandLandmarker.create_from_options(
            mp.tasks.vision.HandLandmarkerOptions(
                base_options=mp.tasks.BaseOptions(model_asset_path=model),
                running_mode=mp.tasks.vision.RunningMode.VIDEO,
                num_hands=1,
                min_hand_detection_confidence=0.7,
                min_tracking_confidence=0.6,
            )
        )
        self.bridge = CvBridge()
        self.hold = GestureHold(debounce, unlock, self.max_age)
        self.pair = None
        self.last_rgb_stamp = 0
        self.last_video_ms = -1
        self.command = self.create_publisher(String, '/gesture_cmd', 10)
        self.heartbeat = self.create_publisher(Header, '/gesture_camera_alive', 1)
        image_qos = (QoSProfile(depth=4) if self.get_parameter('reliable_images').value
                     else qos_profile_sensor_data)
        self.rgb = Subscriber(self, Image, self.get_parameter('color_topic').value,
                              qos_profile=image_qos)
        self.depth = Subscriber(self, Image, self.get_parameter('depth_topic').value,
                                qos_profile=image_qos)
        self.sync = ApproximateTimeSynchronizer([self.rgb, self.depth], 6, slop)
        self.sync.registerCallback(self.receive_pair)
        self.timer = self.create_timer(1 / hz, self.process_pair, clock=Clock(
            clock_type=ClockType.STEADY_TIME))

    def receive_pair(self, rgb, depth):
        self.pair = (rgb, depth)

    def process_pair(self):
        if self.pair is None:
            return
        rgb, depth = self.pair
        self.pair = None
        stamps = [Time.from_msg(image.header.stamp).nanoseconds for image in (rgb, depth)]
        now_ns = self.get_clock().now().nanoseconds
        if (stamps[0] <= self.last_rgb_stamp
                or any(stamp == 0 or not 0 <= now_ns - stamp <= self.max_age * 1e9
                       for stamp in stamps)):
            return
        self.last_rgb_stamp = stamps[0]
        stamp_sec = stamps[0] / 1e9
        if ((rgb.width, rgb.height) != (depth.width, depth.height)
                or depth.encoding not in ('16UC1', 'mono16', '32FC1')):
            self.get_logger().warning('Aligned depth must match RGB size and use a depth encoding',
                                      throttle_duration_sec=5.0)
            self.hold.update(None, stamp_sec)
            return

        try:
            image = self.bridge.imgmsg_to_cv2(rgb, desired_encoding='rgb8')
            depths = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
            if not np.any(np.isfinite(depths) & (depths > 0)):
                self.hold.update(None, stamp_sec)
                return
            image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB,
                                  data=np.ascontiguousarray(image))
            self.last_video_ms = max(self.last_video_ms + 1, int(monotonic() * 1000))
            result = self.hands.detect_for_video(image, self.last_video_ms)
        except (CvBridgeError, ValueError, RuntimeError) as error:
            self.get_logger().warning(f'Gesture frame failed: {error}', throttle_duration_sec=5.0)
            self.hold.update(None, stamp_sec)
            return

        now_ns = self.get_clock().now().nanoseconds
        if now_ns - min(stamps) > self.max_age * 1e9:
            return
        self.heartbeat.publish(Header(stamp=rgb.header.stamp))
        gesture = None
        distance = None
        if result.hand_landmarks and result.hand_world_landmarks:
            points = result.hand_landmarks[0]
            distance = wrist_distance(depths, depth.encoding, points[0])
            if distance is not None and self.min_dist <= distance <= self.max_dist:
                gesture = classify_hand(points, result.hand_world_landmarks[0])
        command = self.hold.update(gesture, stamp_sec)
        if command:
            self.command.publish(String(data=command))
            self.get_logger().info(f'Gesture: {command} (wrist {distance:.2f} m)')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GestureRecognizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.hands.close()
            node.destroy_node()
        rclpy.try_shutdown()
