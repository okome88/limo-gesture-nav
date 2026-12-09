import zlib

import cv2
import numpy as np
import pytest

from limo_gesture_nav.ros1_sensor_bridge_node import decode_rgbd


@pytest.fixture
def packet():
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    rgb[0] = (255, 0, 0)
    rgb[399] = (0, 255, 0)
    rgb[400:] = (0, 0, 255)
    ok, color = cv2.imencode('.png', rgb)
    assert ok
    depth = np.arange(640 * 400, dtype='<u2').reshape(400, 640)
    return ({
        'width': 640, 'height': 400, 'step': 1280, 'bigendian': False,
        'color_bytes': color.size, 'color_frame': 'color', 'depth_frame': 'color',
    }, color.tobytes() + zlib.compress(depth.tobytes()), rgb, depth)


def test_dabai_roi_keeps_native_depth_coordinates(packet):
    header, payload, original, original_depth = packet
    color, depth = decode_rgbd(header, payload)
    np.testing.assert_array_equal(color, original[:400])
    np.testing.assert_array_equal(depth, original_depth)


def test_rejects_unregistered_depth(packet):
    header, payload, _, _ = packet
    header['depth_frame'] = 'depth'
    with pytest.raises(ValueError, match='RGB optical frame'):
        decode_rgbd(header, payload)


def test_rejects_incomplete_depth_payload(packet):
    header, payload, _, _ = packet
    with pytest.raises(ValueError, match='depth frame size'):
        decode_rgbd(header, payload[:-2])


def test_realsense_source_preserves_full_registered_frame(packet):
    header, payload, rgb, _ = packet
    header['height'] = 480
    native_depth = np.full((480, 640), 1234, dtype='<u2')
    payload = payload[:header['color_bytes']] + zlib.compress(native_depth.tobytes())
    color, depth = decode_rgbd(header, payload)
    np.testing.assert_array_equal(color, rgb)
    np.testing.assert_array_equal(depth, native_depth)
