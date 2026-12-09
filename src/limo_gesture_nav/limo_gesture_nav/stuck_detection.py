"""Detect loss of motion even when spinning wheels advance odometry."""

from math import atan2, ceil, cos, isfinite, sin

import numpy as np


def segment_distances(points, starts, ends):
    segments = ends - starts
    offsets = points[:, None, :] - starts
    fractions = np.clip(np.sum(offsets * segments, axis=2) / np.sum(segments**2, axis=1), 0., 1.)
    residuals = offsets - fractions[:, :, None] * segments
    return np.sqrt(np.min(np.sum(residuals**2, axis=2), axis=1))


def scene_is_stationary(previous, current, displacement, rotation):
    """Require surfaces that would look different if the robot had actually moved."""
    previous = np.column_stack(previous)
    current = np.column_stack(current)
    previous_range = np.linalg.norm(previous, axis=1)
    valid = (previous_range > .20) & (previous_range < 5.5)
    lengths = np.linalg.norm(np.diff(previous, axis=0), axis=1)
    edges = valid[:-1] & valid[1:] & (lengths > .004) & (lengths < .18)
    current_range = np.linalg.norm(current, axis=1)
    current = current[(current_range > .20) & (current_range < 5.5)]
    if np.count_nonzero(edges) < 30 or len(current) < 40:
        return False
    current = current[::ceil(len(current) / 128)]
    to_current_frame = np.array([[cos(rotation), -sin(rotation)], [sin(rotation), cos(rotation)]])
    previous = previous @ to_current_frame
    starts, ends = previous[:-1][edges], previous[1:][edges]
    stationary_error = segment_distances(current, starts, ends)
    shift = np.array([displacement, 0.]) @ to_current_frame
    moving_error = segment_distances(current, starts - shift, ends - shift)
    matches = stationary_error < .025
    informative = matches & (moving_error > stationary_error + .025) & (moving_error > .035)
    return np.mean(matches) >= .67 and np.count_nonzero(informative) >= max(12, .21 * len(current))


class ProgressMonitor:
    def __init__(self):
        self.reset()

    def reset(self):
        self.start = self.last_sample = None
        self.expected = 0.

    def observe(self, now, command, pose, scan, direction=1):
        if (command is None or not all(isfinite(value) for value in pose + command)
                or now - command[0] > .25 or direction * command[1] < .035
                or abs(command[2]) > .16):
            self.reset()
            return None
        if self.last_sample is None or now - self.last_sample > .25:
            self.reset()
            self.start = now, pose, scan
            self.last_sample = now
            return None
        self.expected += direction * command[1] * (now - self.last_sample)
        self.last_sample = now
        since, (x, y, heading), initial_scan = self.start
        delta_heading = pose[2] - heading
        rotation = atan2(sin(delta_heading), cos(delta_heading))
        if abs(rotation) > .17:
            self.reset()
            return None
        if now - since < 1.35 or self.expected < .048:
            return None
        expected = self.expected
        self.reset()
        progress = direction * ((pose[0] - x) * cos(heading) + (pose[1] - y) * sin(heading))
        if progress < max(.014, .25 * expected):
            return f'odometry advanced {progress:.3f} m with {expected:.3f} m commanded'
        if (scan[0] > initial_scan[0]
                and scene_is_stationary(initial_scan[1:], scan[1:], direction * expected, rotation)):
            return f'LiDAR scene stayed stationary while odometry advanced {progress:.3f} m'
        return None


def enters_stalled_corridor(path, site):
    """Reject paths that lead back into the area of a contact unseen by LiDAR."""
    x, y, heading = site
    transform = np.array([[cos(heading), -sin(heading)], [sin(heading), cos(heading)]])
    points = (np.asarray(path) - [x, y]) @ transform
    # Check between path poses as well as at poses returned by the planner.
    for start, end in zip(points, points[1:]):
        intervals = max(1, ceil(np.linalg.norm(end - start) / .025))
        forward, lateral = np.linspace(start, end, intervals + 1).T
        if np.any((forward >= -.12) & (forward <= .55) & (np.abs(lateral) <= .28)):
            return True
    return False
