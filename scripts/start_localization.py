"""Bounded, stationary lidar registration near a published route's start pose."""
import base64
import math

import cv2
import numpy as np


def angle_delta(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


class StartMatcher:
    def __init__(self, grid):
        self.ox, self.oy, theta = grid["origin"]
        if abs(theta) > 1e-5:
            raise ValueError("ROTATED_MAP_REQUIRES_MANUAL_POSE")
        self.resolution = grid["resolution"]
        raw = base64.b64decode(grid["pgm_base64"])
        self.pixels = np.frombuffer(raw, np.uint8).reshape(grid["height"], grid["width"])[::-1]
        if not np.any(self.pixels < 50):
            raise ValueError("NO_MAP_FEATURES")
        distance = cv2.distanceTransform((self.pixels >= 50).astype(np.uint8), cv2.DIST_L2, 5)
        self.weights = np.maximum(0, 1 - distance * (self.resolution / .18))

    @staticmethod
    def cloud(scan):
        p = np.asarray(scan, dtype=float)
        if len(p) < 60:
            raise ValueError("INSUFFICIENT_SCAN")
        r = np.linalg.norm(p, axis=1)
        p = p[(r > .10) & (r < 10)]
        sectors = np.floor(np.arctan2(p[:, 1], p[:, 0]) * 4 / math.pi)
        if len(p) < 60 or len(np.unique(sectors)) < 6:
            raise ValueError("INSUFFICIENT_SCAN")
        return p

    def scores(self, p, x, y, yaw):
        h, w = self.pixels.shape
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = p.T
        i = np.floor(((c*u - s*v)[:, None] + x - self.ox) / self.resolution).astype(int)
        j = np.floor(((s*u + c*v)[:, None] + y - self.oy) / self.resolution).astype(int)
        inside = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        return (inside * self.weights[j.clip(0, h-1), i.clip(0, w-1)]).mean(axis=0)

    def search(self, p, center, offsets, angles):
        x, y = np.meshgrid(center["x"] + offsets, center["y"] + offsets)
        x, y = x.ravel(), y.ravel()
        angles = np.deg2rad(angles) + center["yaw"]
        scores = np.stack([self.scores(p, x, y, a) for a in angles])
        i, k = np.unravel_index(scores.argmax(), scores.shape)
        other = ((np.hypot(x - x[k], y - y[k]) > .25) |
                 (np.abs(angle_delta(angles[:, None], angles[i])) > .20))
        pose = dict(x=float(x[k]), y=float(y[k]), yaw=float(angle_delta(angles[i], 0)))
        return pose, scores[i, k], scores[i, k] - scores[other].max(initial=0)

    def estimate(self, start, scans):
        if len(scans) < 3:
            raise ValueError("INSUFFICIENT_SCAN")
        points = self.cloud(scans[0])
        rough, _, margin = self.search(points, start, np.arange(-8, 9)*.1, np.arange(-180, 180, 5))
        if margin < .10:
            raise ValueError("AMBIGUOUS_START_POSE")
        pose, score, _ = self.search(points, rough, np.arange(-5, 6)*.02, np.arange(-6, 7))
        if math.hypot(pose["x"]-start["x"], pose["y"]-start["y"]) > .60:
            raise ValueError("OUTSIDE_START_AREA")
        if score < .72 or not all(self.agrees(pose, scan) for scan in scans[1:]):
            raise ValueError("LOW_START_CONFIDENCE")
        return pose

    def agrees(self, pose, scan):
        return self.scores(self.cloud(scan), pose["x"], pose["y"], pose["yaw"])[0] >= .65
