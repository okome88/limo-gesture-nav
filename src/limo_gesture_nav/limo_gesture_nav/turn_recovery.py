"""Geometry for turning in surveyed space and returning along a recent approach."""

from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, sin

import numpy as np


TURN_RADIUS = .29
TURN_MIN_ANGLE = 2.26
TURN_SECONDS = 16
RETURN_MIN = .30
RETURN_MAX = .48
RETURN_SPEED = .05
RETURN_SECONDS = 13
SURVEY_AGE = 8.


def in_frame(points, pose):
    x, y, angle = pose
    c, s = cos(angle), sin(angle)
    return (points - [x, y]) @ np.array([[c, -s], [s, c]])


def in_map(points, pose):
    x, y, angle = pose
    c, s = cos(angle), sin(angle)
    return points @ np.array([[c, s], [-s, c]]) + [x, y]


def mesh(x, y):
    return np.column_stack([axis.ravel() for axis in np.meshgrid(x, y)])


def inside_chassis(points):
    # The part of the clearance disk already occupied by the rigid chassis.
    return (np.abs(points[:, 0]) < .13) & (np.abs(points[:, 1]) < .08)


@dataclass
class SurveyScan:
    seen: float
    pose: tuple
    angle_min: float
    angle_step: float
    minimum: float
    maximum: float
    ranges: np.ndarray

    def sees_free(self, points):
        local = in_frame(points, self.pose)
        distance = np.linalg.norm(local, axis=1)
        angle = np.arctan2(local[:, 1], local[:, 0])
        center = self.angle_min + (len(self.ranges) - 1) * self.angle_step / 2
        angle = center + (angle - center + np.pi) % (2 * np.pi) - np.pi
        indices = np.rint((angle - self.angle_min) / self.angle_step).astype(int)
        seen = (indices >= 0) & (indices < len(self.ranges))
        measured = self.ranges[np.clip(indices, 0, len(self.ranges) - 1)]
        return (seen & np.isfinite(measured) & (measured <= self.maximum)
                & (distance >= self.minimum) & (measured >= distance + .045))


def map_is_free(grid, points):
    info, cells = grid
    origin = info.origin.position
    x, y = np.floor((points - [origin.x, origin.y]) / info.resolution).astype(int).T
    if np.any((x < 0) | (y < 0) | (x >= info.width) | (y >= info.height)):
        return False
    return bool(np.all(cells[y, x] == 0))


def checked_turn_area(grid, pose, scan, radius):
    hits = np.column_stack(scan[1:])
    if np.any((np.linalg.norm(hits, axis=1) <= radius) & ~inside_chassis(hits)):
        return None
    coords = np.linspace(-radius, radius, 23)
    samples = mesh(coords, coords)
    swept = samples[(np.linalg.norm(samples, axis=1) <= radius) & ~inside_chassis(samples)]
    area = in_map(swept, pose)
    return area if map_is_free(grid, area) else None


def surveyed_free(views, area):
    observed = np.zeros(len(area), dtype=bool)
    for view in reversed(views):
        observed |= view.sees_free(area)
        if observed.all():
            return True
    return False


def recent_return_point(trail, pose):
    if not trail:
        return None
    points = np.asarray(trail)
    relative = in_frame(points, pose)
    for i in range(len(points) - 1, -1, -1):
        dx, dy = relative[i]
        if not RETURN_MIN <= hypot(dx, dy) <= RETURN_MAX or abs(atan2(dy, dx)) < TURN_MIN_ANGLE:
            continue
        x, y = points[i]
        path = in_frame(points[i:], (x, y, atan2(pose[1] - y, pose[0] - x)))
        if np.max(np.abs(path[:, 1])) <= .065 and np.all(np.diff(path[:, 0]) >= -.035):
            return float(x), float(y)
    return None


def clear_return_corridor(grid, pose, target, scan, view):
    forward, lateral = in_frame(np.array([target]), pose)[0]
    if not -.045 <= forward <= RETURN_MAX + .045 or abs(lateral) > .065:
        return False
    x, y = scan[1:]
    if np.any((x >= .15) & (x <= forward + .27) & (np.abs(y) <= .18)):
        return False
    # The scanner's minimum range leaves a small strip against the chassis.
    # The map and the live returns still have to clear that strip.
    points = mesh(np.linspace(.16, max(.26, forward + .23), 17), np.linspace(-.16, .16, 13))
    area = in_map(points, pose)
    return map_is_free(grid, area) and bool(np.all(view.sees_free(area[points[:, 0] >= .25])))


def close_orbbec_object(objects):
    """A conservative veto based on projected size, not metric distance."""
    for obj in objects:
        if obj.get('front_candidate') is not True:
            continue
        _, y, width, height = obj['bbox']
        if not all(isfinite(value) for value in (y, width, height)) or width <= 0 or height <= 0:
            raise ValueError('Invalid Orbbec obstacle bounds')
        if y + height >= 355 and height >= 100:
            return True
    return False
