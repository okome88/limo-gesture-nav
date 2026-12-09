"""Global 2-D scan matching for reinitializing AMCL while stationary."""

from dataclasses import dataclass
from math import atan2, pi

import cv2
import numpy as np


def angle_delta(a, b):
    return (a - b + pi) % (2 * pi) - pi


def yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def planar_pose(pose):
    return pose.position.x, pose.position.y, yaw(pose.orientation)


@dataclass(frozen=True)
class Match:
    pose: tuple
    score: float
    inliers: float
    separation: float
    competing_pose: tuple | None


class ScanMap:
    def __init__(self, cells, resolution, origin):
        self.cells = np.asarray(cells)
        self.resolution = resolution
        self.origin = np.asarray(origin)
        self.distance = cv2.distanceTransform(
            (self.cells < 65).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE
        ) * resolution

    def indices(self, points):
        index = np.floor((points - self.origin) / self.resolution).astype(np.intp)
        x, y = index[..., 0], index[..., 1]
        valid = (x >= 0) & (y >= 0) & (x < self.cells.shape[1]) & (y < self.cells.shape[0])
        return x, y, valid

    def values(self, points):
        x, y, valid = self.indices(points)
        values = np.full(x.shape, -1, dtype=np.int16)
        values[valid] = self.cells[y[valid], x[valid]]
        return values

    def evaluate(self, poses, hits, rays, sigma):
        x = poses[:, 0, None]
        y = poses[:, 1, None]
        c, s = np.cos(poses[:, 2, None]), np.sin(poses[:, 2, None])

        def place(points):
            px, py = points.T
            return np.stack((x + c * px - s * py, y + s * px + c * py), axis=-1)

        ix, iy, valid = self.indices(place(hits))
        distances = np.full(ix.shape, 1.0)
        distances[valid] = self.distance[iy[valid], ix[valid]]
        support = np.exp(-0.5 * (distances / sigma) ** 2).mean(axis=1)
        crossed = (self.values(place(rays)) >= 65).mean(axis=1)
        centers = self.values(poses[:, :2])
        score = support - 1.1 * crossed
        score[(centers < 0) | (centers > 25)] = -1.0
        return score, (distances < 0.23).mean(axis=1)

    def line_support(self, poses, hits, sensor):
        """Score the first mapped surface along each measured beam."""
        beams = hits - sensor
        measured = np.linalg.norm(beams, axis=1)
        step = max(self.resolution * .75, .025)
        steps = np.arange(.16, min(7.1, measured.max() + .25), step)
        offsets = sensor + steps[None, :, None] * (beams / measured[:, None])[:, None]
        offsets = offsets.reshape(-1, 2)
        x, y = offsets.T
        c, s = np.cos(poses[:, 2, None]), np.sin(poses[:, 2, None])
        points = np.stack((poses[:, 0, None] + c*x - s*y, poses[:, 1, None] + s*x + c*y), axis=-1)
        values = self.values(points).reshape(len(poses), len(hits), len(steps))
        occupied = values >= 65
        first = steps[np.argmax(occupied, axis=2)]
        has_surface = occupied.any(axis=2)
        earlier = has_surface & (first + .18 < measured)
        near = has_surface & (np.abs(first - measured) < .22)
        unobstructed = steps <= np.maximum(.16, measured[:, None] - .13)
        coverage = ((values >= 0) & unobstructed).sum(axis=2) / unobstructed.sum(axis=1)
        return .50 * near.mean(axis=1) - .35 * earlier.mean(axis=1) + .15 * coverage.mean(axis=1)

    def search(self, hits, rays, sensor=(0., 0.), hint=None):
        if len(hits) < 28 or len(rays) < 14:
            return None
        stride = max(1, round(0.18 / self.resolution))
        rows, cols = np.where((self.cells[::stride, ::stride] >= 0)
                              & (self.cells[::stride, ::stride] <= 25)
                              & (self.distance[::stride, ::stride] >= 0.13))
        if not len(rows):
            return None
        # Bound the search effort for large maps while always sampling the whole map.
        keep = max(1, int(np.ceil(len(rows) / 4400)))
        centers = self.origin + (np.column_stack((cols[::keep], rows[::keep])) * stride
                                 + 0.5) * self.resolution
        headings = np.linspace(-pi, pi, 64, endpoint=False)
        coarse = np.column_stack((np.repeat(centers, len(headings), axis=0),
                                  np.tile(headings, len(centers))))
        if hint is not None:
            radius, yaw_limit = hint[3:]
            nearby = np.linalg.norm(coarse[:, :2] - hint[:2], axis=1) < radius
            heading = np.abs(angle_delta(coarse[:, 2], hint[2])) < yaw_limit
            coarse = coarse[nearby & heading]
            if not len(coarse):
                return None
        scores = np.concatenate([
            self.evaluate(batch, hits[::2], rays[::2], 0.22)[0]
            for batch in np.array_split(coarse, (len(coarse) + 2047) // 2048)
        ])
        seeds = []
        for index in np.argsort(scores)[::-1]:
            p = coarse[index]
            if all(np.linalg.norm(p[:2] - q[:2]) > 0.28 or abs(angle_delta(p[2], q[2])) > 0.24
                   for q in seeds):
                seeds.append(p)
                if len(seeds) == 36:
                    break
        delta = np.arange(-0.15, 0.151, 0.05)
        offsets = np.stack(np.meshgrid(delta, delta, np.arange(-0.14, 0.141, 0.035),
                                       indexing='ij'), axis=-1).reshape(-1, 3)
        hypotheses = (np.asarray(seeds)[:, None] + offsets).reshape(-1, 3)
        if hint is not None:
            nearby = np.linalg.norm(hypotheses[:, :2] - hint[:2], axis=1) < radius
            heading = np.abs(angle_delta(hypotheses[:, 2], hint[2])) < yaw_limit
            hypotheses = hypotheses[nearby & heading]
        results = [self.evaluate(batch, hits, rays, 0.15)
                   for batch in np.array_split(hypotheses, (len(hypotheses) + 1023) // 1024)]
        quality = np.concatenate([result[0] for result in results])
        inliers = np.concatenate([result[1] for result in results])
        finalists = []
        for index in np.argsort(quality)[::-1]:
            p = hypotheses[index]
            if all(np.linalg.norm(p[:2] - hypotheses[j, :2]) > .11
                   or abs(angle_delta(p[2], hypotheses[j, 2])) > .11 for j in finalists):
                finalists.append(index)
                if len(finalists) == 25:
                    break
        poses = hypotheses[finalists]
        combined = .68 * quality[finalists] + .52 * self.line_support(
            poses, hits[::2], np.asarray(sensor))
        winner = int(np.argmax(combined))
        best = poses[winner]
        distinct = ((np.linalg.norm(poses[:, :2] - best[:2], axis=1) >= .52)
                    | (np.abs(angle_delta(poses[:, 2], best[2])) >= .42))
        other = int(np.argmax(np.where(distinct, combined, -np.inf))) if np.any(distinct) else None
        separation = combined[winner] - (combined[other] if other is not None else -1.)
        return Match((float(best[0]), float(best[1]), float(angle_delta(best[2], 0))),
                     float(quality[finalists[winner]]), float(inliers[finalists[winner]]),
                     float(separation), tuple(map(float, poses[other])) if other is not None else None)
