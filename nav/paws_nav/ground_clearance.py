"""Calibrated, label-free ground evidence for the shared detour controller."""
import json
import math
from pathlib import Path

import numpy as np

from paws_nav.obstacle_avoidance import Obstacle


class GroundView:
    def __init__(self, x, y, floor, blocked=None):
        self.x, self.y, self.floor = x, y, floor
        self.blocked = ~floor if blocked is None else blocked

    def strip_clear(self, centre, half_width, start, end):
        if (centre - half_width < self.x[0] or centre + half_width > self.x[-1]
                or start < self.y[0] or end > self.y[-1]):
            return False
        cols = abs(self.x - centre) <= half_width
        rows = (self.y >= start) & (self.y <= end)
        return bool(cols.any() and rows.any() and self.floor[np.ix_(rows, cols)].all())

    def obstacle(self, distance_cm, footprint):
        """Find a non-floor patch consistent with the front sonar return."""
        distance = distance_cm / 100.
        rows = abs(self.y - distance) <= .18
        middle = np.argmin(abs(self.x))
        # Associate the leading edge with sonar. The next blocked row can lie
        # just beyond the range band because the camera sees the object's face.
        center_blocked = self.blocked[:, middle]
        matches = np.flatnonzero(rows[:-1] & center_blocked[:-1] & center_blocked[1:])
        if not matches.size:
            return None, ()
        # Read the contact row nearest sonar rather than accumulating the
        # silhouette from rows farther behind the obstacle's leading face.
        row = min(matches, key=lambda index: abs(self.y[index]-distance))
        uncertain_or_blocked = ~self.floor[row]
        left = right = middle
        while left > 0 and uncertain_or_blocked[left - 1]:
            left -= 1
        while right + 1 < len(self.x) and uncertain_or_blocked[right + 1]:
            right += 1
        if left == 0 or right == len(self.x) - 1:
            return None, ()
        # Include the boundary cells rather than treating their centre as the edge.
        lo = (self.x[left] + self.x[left - 1]) / 2
        hi = (self.x[right] + self.x[right + 1]) / 2
        candidates = ((-1, lo - footprint), (1, hi + footprint))
        clear_sides = tuple(side for side, centre in candidates
                            if self.strip_clear(centre, footprint, max(self.y[0], distance - .3), distance + .5))
        angle = lambda x: math.degrees(math.atan2(x, distance))
        return Obstacle(angle(lo), angle(hi), .8, 'unclassified obstacle'), clear_sides

    def with_recent_floor(self, pose, history):
        """Project recently observed ground into the current rover frame."""
        x, y = np.meshgrid(self.x, self.y)
        px, py, yaw = pose
        angle = math.radians(yaw)
        world_x = px + x * math.cos(angle) + y * math.sin(angle)
        world_y = py - x * math.sin(angle) + y * math.cos(angle)
        clear = self.floor.copy()
        for (old_x, old_y, old_yaw), view in history:
            angle = math.radians(old_yaw)
            dx, dy = world_x - old_x, world_y - old_y
            col = (dx * math.cos(angle) - dy * math.sin(angle) - view.x[0]) / (view.x[1] - view.x[0])
            row = (dx * math.sin(angle) + dy * math.cos(angle) - view.y[0]) / (view.y[1] - view.y[0])
            # All surrounding cells must have been clear before crediting a transformed cell.
            valid = (col >= 0) & (col < len(view.x) - 1) & (row >= 0) & (row < len(view.y) - 1)
            i = np.clip(np.floor(col).astype(int), 0, len(view.x) - 2)
            j = np.clip(np.floor(row).astype(int), 0, len(view.y) - 2)
            clear |= valid & view.floor[j, i] & view.floor[j + 1, i] & view.floor[j, i + 1] & view.floor[j + 1, i + 1]
        return GroundView(self.x, self.y, clear & ~self.blocked, self.blocked)

    def rejoin_clear(self, side, offset, footprint):
        # Require observed floor between the rover and its original line on the
        # intended side before starting and while travelling the rejoin buffer.
        if not side:
            return False
        return all(self.strip_clear(-side * offset * fraction, footprint, start, end)
                   for fraction, start, end in ((.1, .75, 1.1), (.45, 1.1, 1.45), (.8, 1.45, 1.8)))


class GroundCalibration:
    """Project free-space probabilities onto a calibrated ground grid."""
    def __init__(self, filename):
        p = json.loads(Path(filename).read_text(encoding='utf-8'))
        self.size = tuple(p['image_size'])
        half, near, far = (float(p[k]) for k in ('half_width_m', 'near_m', 'far_m'))
        pixels = np.asarray(p['corners_px'], dtype=float)
        if (len(self.size) != 2 or any(not isinstance(v, int) or v < 8 for v in self.size)
                or pixels.shape != (4, 2) or not np.isfinite(pixels).all()
                or not .8 <= half <= 3
                or not .15 <= near <= .45 or not 2 <= far <= 5):
            raise ValueError('Invalid ground calibration')
        corners = np.asarray(p['ground_corners_m'], dtype=float)
        if corners.shape != (4, 2) or not np.isfinite(corners).all():
            raise ValueError('Expected four corresponding floor points')
        matrix, values = [], []
        for (x, y), (u, v) in zip(corners, pixels):
            matrix.extend([[x, y, 1, 0, 0, 0, -u*x, -u*y], [0, 0, 0, x, y, 1, -v*x, -v*y]])
            values.extend([u, v])
        h = np.linalg.solve(matrix, values)
        self.x = np.linspace(-half, half, math.ceil(2*half/.05)+1)
        self.y = np.linspace(near, far, math.ceil((far-near)/.05)+1)
        x, y = np.meshgrid(self.x, self.y)
        scale = h[6]*x + h[7]*y + 1
        safe_scale = np.where(scale > 1e-6, scale, 1.)
        u = (h[0]*x+h[1]*y+h[2])/safe_scale
        v = (h[3]*x+h[4]*y+h[5])/safe_scale
        self.visible = (scale > 1e-6) & (u >= 2) & (u < self.size[0]-3) & (v >= 2) & (v < self.size[1]-3)
        self.u = np.where(self.visible, np.rint(u), 2).astype(int)
        self.v = np.where(self.visible, np.rint(v), 2).astype(int)

    def estimate(self, probability):
        if probability.shape != (self.size[1], self.size[0]):
            return None
        clear = self.visible.copy()
        blocked = self.visible.copy()
        for dx, dy in ((0, 0), (-2, 0), (2, 0), (0, -2), (0, 2)):
            scores = probability[self.v + dy, self.u + dx]
            valid = (0 <= scores) & (scores <= 1)
            clear &= valid & (scores >= .85)
            blocked &= valid & (scores <= .15)
        return GroundView(self.x, self.y, clear, blocked)
