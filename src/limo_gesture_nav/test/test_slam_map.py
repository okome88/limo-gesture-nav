from math import floor

from geometry_msgs.msg import Vector3
from nav_msgs.msg import OccupancyGrid

from limo_gesture_nav.slam_map_node import pad_grid


def read_cell(grid, x, y):
    info = grid.info
    column = floor((x - info.origin.position.x) / info.resolution)
    row = floor((y - info.origin.position.y) / info.resolution)
    return grid.data[row * info.width + column]


def test_forward_scan_map_keeps_base_connected_to_the_measured_area():
    raw = OccupancyGrid()
    raw.info.resolution = 0.05
    raw.info.width, raw.info.height = 8, 6
    raw.info.origin.position.x = 0.105
    raw.info.origin.position.y = -0.16
    raw.info.origin.orientation.w = 1.0
    raw.data = [0] * 48
    raw.data[3 * 8 + 2] = 100
    result = pad_grid(raw, Vector3(), Vector3(x=0.105))
    assert result.info.origin.position.x < 0
    assert read_cell(result, 0.0, 0.0) == 0
    assert read_cell(result, 0.05, 0.0) == 0
    assert read_cell(result, -0.10, 0.0) == -1
    assert read_cell(result, 0.05, 0.12) == -1
    assert read_cell(result, 0.22, 0.0) == 100
    assert raw.info.width == 8
