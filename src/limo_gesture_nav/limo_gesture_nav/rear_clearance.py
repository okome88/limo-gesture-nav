"""Verify that a rear scanner actually observes the full reverse corridor."""

from enum import Enum, auto
from math import cos, isfinite, sin

import numpy as np


BACKUP_DISTANCE = .22
BACKUP_SPEED = .04
BACKUP_SECONDS = 9


class RearClearance(Enum):
    CLEAR = auto()
    OUTSIDE_SCAN = auto()
    BLOCKED = auto()
    UNKNOWN = auto()


def corridor_clearance(ranges, angle_min, angle_increment, range_min, range_max, sensor, distance):
    if (not len(ranges) or not all(isfinite(value) for value in
                                   (angle_min, angle_increment, range_min, range_max, *sensor))
            or abs(angle_increment) < 1e-6 or not 0 <= range_min < range_max):
        return RearClearance.UNKNOWN
    tx, ty, heading = sensor
    ranges = np.asarray(ranges)
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    if not np.any(valid):
        return RearClearance.UNKNOWN
    angles = angle_min + np.flatnonzero(valid) * angle_increment + heading
    x = tx + ranges[valid] * np.cos(angles)
    y = ty + ranges[valid] * np.sin(angles)
    if np.any((x <= -.165) & (x >= -.215 - distance) & (np.abs(y) <= .155)):
        return RearClearance.BLOCKED

    depth, side = np.meshgrid(np.linspace(.175, .18 + distance, 11), np.linspace(-.15, .15, 15))
    dx, dy = -depth - tx, side - ty
    sx = cos(heading) * dx + sin(heading) * dy
    sy = -sin(heading) * dx + cos(heading) * dy
    nearest = np.hypot(sx, sy)
    bearings = np.arctan2(sy, sx)
    center = angle_min + (len(ranges) - 1) * angle_increment / 2
    bearings = center + (bearings - center + np.pi) % (2 * np.pi) - np.pi
    indices = np.rint((bearings - angle_min) / angle_increment).astype(int)
    if (np.any(indices < 0) or np.any(indices >= len(ranges))
            or np.any(nearest < range_min) or np.any(nearest + .035 > range_max)):
        return RearClearance.OUTSIDE_SCAN
    measured = ranges[indices]
    if not np.all(valid[indices]):
        return RearClearance.UNKNOWN
    if np.any(measured < nearest + .035):
        return RearClearance.BLOCKED
    return RearClearance.CLEAR


def corridor_is_clear(ranges, angle_min, angle_increment, range_min, range_max, sensor, distance):
    return corridor_clearance(ranges, angle_min, angle_increment, range_min, range_max,
                              sensor, distance) == RearClearance.CLEAR
