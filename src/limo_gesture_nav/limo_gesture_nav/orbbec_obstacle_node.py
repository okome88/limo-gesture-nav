"""Detect visible foreground objects using Orbbec RGB independently of depth."""

import json
from pathlib import Path
import select
import shlex
import struct
import subprocess
from time import monotonic, time_ns

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import mediapipe as mp
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .ros1_sensor_bridge_node import clock_offset, limo_ssh


HEADER = struct.Struct('!QI')


def visual_obstruction(bgr):
    # The lower central patch samples the floor immediately in front of the
    # camera. This independent RGB cue can flag an object outside the labels
    # of the detector. Textured floors and shadows can also trigger it.
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    floor = lab[405:470, 210:430]
    center = np.median(floor, axis=(0, 1))
    variation = np.median(np.linalg.norm(floor - center, axis=2))
    if variation > 14.:
        return None
    left, top = 155, 145
    roi = lab[top:400, left:485]
    mask = (np.linalg.norm(roi - center, axis=2) > max(35., 3.5 * variation)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    _, _, regions, _ = cv2.connectedComponentsWithStats(mask)
    candidates = [(area, x, y, w, h) for x, y, w, h, area in regions[1:]
                  if area >= 1800 and w >= 45 and h >= 40 and 215 <= top + y + h]
    if not candidates:
        return None
    _, x, y, w, h = max(candidates)
    return int(left + x), int(top + y), int(w), int(h)


class OrbbecObstacleDetector(Node):
    def __init__(self):
        super().__init__('limo_orbbec_obstacle_detector')
        self.declare_parameter('ssh_target', '')
        self.declare_parameter('ssh_control_path', '')
        self.declare_parameter('model_path', '')
        self.ssh = limo_ssh(self.get_parameter('ssh_target').value,
                            self.get_parameter('ssh_control_path').value)
        model = Path(self.get_parameter('model_path').value)
        if not model.is_file():
            raise ValueError('model_path must point to a MediaPipe object detector model')
        self.detector = mp.tasks.vision.ObjectDetector.create_from_options(
            mp.tasks.vision.ObjectDetectorOptions(base_options=mp.tasks.BaseOptions(model_asset_path=str(model)),
                                                 score_threshold=.45, max_results=12))
        self.convert = CvBridge()
        self.raw = self.create_publisher(Image, '/limo/orbbec/image_raw', qos_profile_sensor_data)
        self.annotated = self.create_publisher(Image, '/limo/perception/front_view', qos_profile_sensor_data)
        self.objects = self.create_publisher(String, '/limo/perception/front_obstacles', 5)

    def publish_image(self, bgr, stamp, publisher):
        image = self.convert.cv2_to_imgmsg(bgr, encoding='bgr8')
        image.header.stamp = Time(nanoseconds=stamp).to_msg()
        image.header.frame_id = 'orbbec_rgb_optical_frame'
        publisher.publish(image)

    def process(self, stamp, compressed):
        if not 0 <= time_ns() - stamp <= 750_000_000:
            return False
        bgr = cv2.imdecode(np.frombuffer(compressed, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None or bgr.shape != (480, 640, 3):
            return False
        self.publish_image(bgr, stamp, self.raw)
        rgb = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        detections = self.detector.detect(rgb).detections
        unclassified = None
        objects = []
        for detection in detections:
            label = detection.categories[0]
            box = detection.bounding_box
            x, y, w, h = box.origin_x, box.origin_y, box.width, box.height
            in_front = x < 425 and x + w > 215 and y + h > 235 and h >= 48
            objects.append({'label': label.category_name, 'score': round(label.score, 3),
                            'bbox': [x, y, w, h], 'front_candidate': in_front,
                            'method': 'object_detector'})
        if not any(obj['front_candidate'] for obj in objects):
            unclassified = visual_obstruction(bgr)
        if unclassified is not None:
            objects.append({'label': 'unclassified obstacle', 'score': None,
                            'bbox': list(unclassified), 'front_candidate': True,
                            'method': 'floor_appearance'})
        for obj in objects:
            x, y, w, h = obj['bbox']
            in_front = obj['front_candidate']
            color = (0, 175, 255) if in_front else (80, 195, 80)
            score = f' {obj["score"]:.2f}' if obj['score'] is not None else ' candidate'
            cv2.rectangle(bgr, (x, y), (x + w, y + h), color, 2)
            cv2.putText(bgr, obj['label'] + score, (x, max(16, y - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2)
        self.publish_image(bgr, stamp, self.annotated)
        self.objects.publish(String(data=json.dumps({'stamp_ns': stamp, 'detections': objects})))
        return True

    def run(self):
        offset, _ = clock_offset(self.ssh)
        script = Path(get_package_share_directory('limo_gesture_nav')) / 'scripts/limo_orbbec_rgb_source.sh'
        with subprocess.Popen(self.ssh + ['bash -c ' + shlex.quote(script.read_text())],
                              stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, bufsize=0) as process:
            buffer = bytearray()
            count = 0
            last_frame = last_report = monotonic()
            try:
                while rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0)
                    ready, _, _ = select.select([process.stdout], [], [], .1)
                    if ready:
                        block = process.stdout.read(131072)
                        if not block:
                            raise RuntimeError('Orbbec RGB stream closed')
                        buffer.extend(block)
                    latest = None
                    while len(buffer) >= HEADER.size:
                        stamp, length = HEADER.unpack_from(buffer)
                        if not 0 < length <= 1_000_000:
                            raise ValueError('Invalid Orbbec RGB packet size')
                        end = HEADER.size + length
                        if len(buffer) < end:
                            break
                        latest = stamp + offset, bytes(buffer[HEADER.size:end])
                        del buffer[:end]
                    if latest is not None and self.process(*latest):
                        count += 1
                        last_frame = monotonic()
                    now = monotonic()
                    if now - last_frame > 20.:
                        raise RuntimeError('Fresh Orbbec RGB frames did not arrive')
                    if now - last_report >= 10.:
                        self.get_logger().info(f'Processed {count} Orbbec RGB frames')
                        last_report = now
            finally:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()


def main(args=None):
    rclpy.init(args=args)
    node = OrbbecObstacleDetector()
    try:
        node.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.detector.close()
        node.destroy_node()
        rclpy.try_shutdown()
