from types import SimpleNamespace

import numpy as np
import pytest

from limo_gesture_nav.gestures import GestureHold, classify_hand, wrist_distance


@pytest.mark.parametrize(('fingers', 'thumb', 'expected'), [
    ((True, True, True, True), False, 'STOP'),
    ((True, True, False, False), False, 'PATROL'),
    ((True, False, False, False), False, 'RETURN_HOME'),
    ((False, False, False, False), False, 'LOCK'),
    ((False, False, False, False), True, 'RESUME'),
    ((False, True, False, False), False, None),
])
def test_finger_patterns(fingers, thumb, expected):
    points = [SimpleNamespace(x=i / 30, y=0.5) for i in range(21)]
    points[4].y = 0.25 if thumb else 0.75
    world = [None] * 21
    for base, extended in zip((5, 9, 13, 17), fingers):
        path = [(0, 0), (1, 0), (2, 0), (3, 0)] if extended else [
            (0, 0), (1, 0), (1, 1), (0, 1),
        ]
        world[base:base + 4] = [SimpleNamespace(x=x, y=y, z=0) for x, y in path]
    assert classify_hand(points, world) == expected


def test_unlock_requires_two_seconds_of_fresh_frames():
    hold = GestureHold(0.5, 2.0, 0.4)
    events = [(i / 8, hold.update('RESUME', i / 8)) for i in range(25)]
    assert [(stamp, command) for stamp, command in events if command] == [
        (0.5, 'RESUME'), (2.0, 'UNLOCK'),
    ]


def test_dropped_or_repeated_frames_restart_the_hold():
    hold = GestureHold(0.5, 2.0, 0.4)
    assert hold.update('PATROL', 0.0) is None
    assert hold.update('PATROL', 0.25) is None
    assert hold.update('PATROL', 1.0) is None
    assert hold.update('PATROL', 1.25) is None
    assert hold.update('PATROL', 1.25) is None
    assert hold.update('PATROL', 1.5) is None
    assert hold.update('PATROL', 1.75) == 'PATROL'
    assert hold.update(None, 1.875) is None


@pytest.mark.parametrize(('value', 'encoding', 'expected'), [
    (500, '16UC1', 0.5),
    (2000, '16UC1', 2.0),
    (1.5, '32FC1', 1.5),
    (0, '16UC1', None),
    (float('nan'), '32FC1', None),
    (1000, 'bgr8', None),
])
def test_depth_encodings(value, encoding, expected):
    wrist = SimpleNamespace(x=0.4, y=0.4)
    assert wrist_distance(np.full((2, 2), value), encoding, wrist) == expected
