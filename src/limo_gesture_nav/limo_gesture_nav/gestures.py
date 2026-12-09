from dataclasses import dataclass
from math import dist, hypot, isfinite


def classify_hand(points, world_points):
    fingers = []
    for base in (5, 9, 13, 17):
        joints = [(p.x, p.y, p.z) for p in world_points[base:base + 4]]
        length = sum(dist(a, b) for a, b in zip(joints, joints[1:]))
        if length <= 0 or not isfinite(length):
            return None
        straightness = dist(joints[0], joints[-1]) / length
        if 0.74 < straightness < 0.80:
            return None
        fingers.append(straightness >= 0.80)
    if all(fingers):
        return 'STOP'
    if fingers == [True, True, False, False]:
        return 'PATROL'
    if fingers == [True, False, False, False]:
        return 'RETURN_HOME'
    if not any(fingers):
        palm_width = hypot(points[5].x - points[17].x, points[5].y - points[17].y)
        thumb_up = (points[4].y < points[5].y
                    and points[3].y - points[4].y > 0.12 * palm_width)
        return 'RESUME' if thumb_up else 'LOCK'
    return None


def wrist_distance(depth, encoding, wrist):
    if depth.ndim != 2 or not (0 <= wrist.x < 1 and 0 <= wrist.y < 1):
        return None
    height, width = depth.shape
    raw = float(depth[int(wrist.y * height), int(wrist.x * width)])
    if encoding in ('16UC1', 'mono16'):
        raw /= 1000.0
    elif encoding != '32FC1':
        return None
    return raw if isfinite(raw) and raw > 0 else None


@dataclass
class GestureHold:
    debounce: float
    unlock_hold: float
    max_gap: float
    candidate: str | None = None
    started: float = 0.0
    last_seen: float = 0.0
    sent: bool = False
    unlocked: bool = False

    def update(self, gesture, stamp):
        if (gesture != self.candidate or stamp <= self.last_seen
                or stamp - self.last_seen > self.max_gap):
            self.candidate = gesture
            self.started = stamp
            self.sent = self.unlocked = False
        self.last_seen = stamp
        if gesture is None:
            return None
        elapsed = stamp - self.started
        if not self.sent and elapsed >= self.debounce:
            self.sent = True
            return gesture
        if gesture == 'RESUME' and not self.unlocked and elapsed >= self.unlock_hold:
            self.unlocked = True
            return 'UNLOCK'
        return None
