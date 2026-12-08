"""Short-horizon forward curves in the active route segment's coordinate frame."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Chassis:
    length_m: float
    rear_overhang_m: float
    sonar_ahead_of_rear_axle_m: float
    left_radius_m: float
    right_radius_m: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in vars(self).values()) or not (
            0 < self.rear_overhang_m < self.length_m <= 2
            and 0 <= self.sonar_ahead_of_rear_axle_m <= self.length_m
            and .1 <= min(self.left_radius_m, self.right_radius_m)
            and max(self.left_radius_m, self.right_radius_m) <= 5
        ):
            raise ValueError('Invalid measured detour chassis dimensions')

    @classmethod
    def load(cls, path):
        return cls(**json.loads(Path(path).read_text(encoding='utf-8')))


class LocalPlanner:
    """Grid anchored to the route. A grid shift retains the overlapping observations."""
    cell = .05
    memory_s = 6.
    size = 161

    def __init__(self, chassis, half_width, margin, max_offset):
        self.body = chassis
        self.body_half_width = half_width
        self.half_width = half_width + margin
        self.max_offset = max_offset
        self.origin = None
        self.floor_at = np.full((self.size, self.size), -np.inf)
        self.block_at = self.floor_at.copy()
        self.visual_block_at = self.floor_at.copy()

    def observe(self, view, pose, stamp):
        px, py, yaw = pose
        centre = np.rint(np.array([px, py])/self.cell).astype(int)
        if self.origin is None or np.max(abs(centre-self.origin)) > 12:
            if self.origin is not None:
                dx, dy = centre-self.origin
                for grid in (self.floor_at, self.block_at, self.visual_block_at):
                    grid[:] = np.roll(grid, (-dy, -dx), axis=(0, 1))
                    if dx:
                        new_columns = slice(-dx, None) if dx > 0 else slice(0, -dx)
                        grid[:, new_columns] = -np.inf
                    if dy:
                        new_rows = slice(-dy, None) if dy > 0 else slice(0, -dy)
                        grid[new_rows, :] = -np.inf
            self.origin = centre
        axis = np.arange(self.size)-self.size//2
        dx, dy = np.meshgrid((axis+self.origin[0])*self.cell-px,
                             (axis+self.origin[1])*self.cell-py)
        a = math.radians(yaw)
        u = dx*math.cos(a)-dy*math.sin(a)
        v = dx*math.sin(a)+dy*math.cos(a)-self.body.sonar_ahead_of_rear_axle_m
        i = np.floor((u-view.x[0])/(view.x[1]-view.x[0])).astype(int)
        j = np.floor((v-view.y[0])/(view.y[1]-view.y[0])).astype(int)
        valid = (i >= 0) & (i < len(view.x)-1) & (j >= 0) & (j < len(view.y)-1)
        i, j = i.clip(0, len(view.x)-2), j.clip(0, len(view.y)-2)
        floor, block = valid.copy(), np.zeros_like(valid)
        for di, dj in ((0,0), (1,0), (0,1), (1,1)):
            floor &= view.floor[j+dj, i+di]
            block |= view.blocked[j+dj, i+di]
        self.floor_at[floor] = stamp
        self.visual_block_at[valid & block] = stamp
        self.block_at[valid & block] = stamp

    def sonar(self, pose, distance, now):
        # Unresolved bearing. Reserve the beam footprint at the measured range.
        if self.origin is None:
            return
        px, py, yaw = pose
        a = math.radians(yaw)
        front = self.body.sonar_ahead_of_rear_axle_m + distance
        cx, cy = px + front*math.sin(a), py + front*math.cos(a)
        axis = (np.arange(self.size)-self.size//2)*self.cell
        dx = axis+self.origin[0]*self.cell-cx
        dy = axis+self.origin[1]*self.cell-cy
        radius = self.cell + distance*math.tan(math.radians(15))
        region = dx[None,:]**2 + dy[:,None]**2 <= radius**2
        if not (region & (self.visual_block_at >= now-.70)).any():
            self.block_at[region] = now

    def footprint_indices(self, x, y, heading, body_only=False, *, interpolate=True):
        """Grid squares touched by the swept rectangle, including between poses."""
        half_width = self.body_half_width if body_only else self.half_width
        rear = self.body.rear_overhang_m
        half_length = self.body.length_m / 2
        # Between adjacent poses enclose translation and corner rotation about
        # the rear axle. Bounds shrink with sample spacing; a stationary pose
        # has exactly its physical envelope.
        if interpolate and len(x) > 1:
            dx, dy = np.diff(x), np.diff(y)
            turn = (np.diff(heading) + np.pi) % (2*np.pi) - np.pi
            heading = heading[:-1] + turn/2
            x, y = x[:-1] + dx/2, y[:-1] + dy/2
        else:
            dx = dy = turn = 0.
        c, s = np.cos(heading), np.sin(heading)
        radius = math.hypot(half_width, max(rear, self.body.length_m-rear))
        rotation = 2*radius*np.sin(np.abs(turn)/4)
        across = half_width + np.abs(c*dx-s*dy)/2 + rotation
        along = half_length + np.abs(s*dx+c*dy)/2 + rotation
        cx, cy = x + (half_length-rear)*s, y + (half_length-rear)*c
        # Separating-axis test on world X/Y and the two chassis axes.
        cell_half = self.cell/2
        reach_x = np.abs(c)*across + np.abs(s)*along + cell_half
        reach_y = np.abs(s)*across + np.abs(c)*along + cell_half
        span = math.ceil(max(reach_x.max(), reach_y.max())/self.cell) + 1
        offsets = np.arange(-span, span+1)
        col = np.rint(cx/self.cell).astype(int)[:, None, None] + offsets[None, None, :]
        row = np.rint(cy/self.cell).astype(int)[:, None, None] + offsets[None, :, None]
        gx, gy = col*self.cell-cx[:, None, None], row*self.cell-cy[:, None, None]
        square = cell_half*(np.abs(c)+np.abs(s))
        overlap = ((np.abs(gx) <= reach_x[:, None, None])
                   & (np.abs(gy) <= reach_y[:, None, None])
                   & (np.abs(c[:, None, None]*gx-s[:, None, None]*gy) <= (across+square)[:, None, None])
                   & (np.abs(s[:, None, None]*gx+c[:, None, None]*gy) <= (along+square)[:, None, None]))
        sample, iy, ix = np.nonzero(overlap)
        return (row[sample, iy, 0]+self.size//2-self.origin[1],
                col[sample, 0, ix]+self.size//2-self.origin[0])

    def swept_clear(self, x, y, heading, clear, body_only=False):
        def fits(x, y, heading, interpolate):
            row, col = self.footprint_indices(x, y, heading, body_only, interpolate=interpolate)
            if col.min()<0 or row.min()<0 or col.max()>=self.size or row.max()>=self.size:
                return False
            return clear[row, col].all()

        # A bounding rectangle can graze a corner that the rotating rover never
        # touches. Refine ambiguous intervals; reject actual sampled collisions
        # immediately and keep any unresolved boundary conservative.
        for _ in range(4):
            if fits(x, y, heading, True):
                return True
            if len(x) == 1 or not fits(x, y, heading, False):
                return False
            def interleave(values, midpoints):
                result = np.empty(2*len(values)-1)
                result[::2], result[1::2] = values, midpoints
                return result
            turn = (np.diff(heading)+np.pi) % (2*np.pi)-np.pi
            x = interleave(x, (x[:-1]+x[1:])/2)
            y = interleave(y, (y[:-1]+y[1:])/2)
            heading = interleave(heading, heading[:-1]+turn/2)
        return False

    def clearance_grid(self, pose, now):
        """Credit only whole cells inside the current body; never store that credit."""
        px, py, yaw = pose
        axis = np.arange(self.size) - self.size//2
        dx = ((axis+self.origin[0])*self.cell-px)[None, :]
        dy = ((axis+self.origin[1])*self.cell-py)[:, None]
        angle = math.radians(yaw)
        c, s = math.cos(angle), math.sin(angle)
        across, forward = c*dx-s*dy, s*dx+c*dy
        edge = .5*self.cell*(abs(c)+abs(s))
        under_body = ((abs(across)+edge <= self.body_half_width)
                      & (forward-edge >= -self.body.rear_overhang_m)
                      & (forward+edge <= self.body.length_m-self.body.rear_overhang_m))
        recent_floor = self.floor_at >= now-self.memory_s
        return (recent_floor | under_body) & (self.block_at < now-self.memory_s)

    def command(self, pose, now, side, horizon, force_side=0, speed=.54, mask_age=0., lane_target=None, prefix_only=False):
        """Sample smooth lane changes, then tangent continuations to a common horizon."""
        if self.origin is None or horizon < .4:
            return None
        px, py, yaw = pose
        if abs(yaw) >= 65:
            return None
        start = np.array([px]), np.array([py]), np.radians([yaw])
        unblocked = self.block_at < now-self.memory_s
        if not self.swept_clear(*start, unblocked):
            return None
        slope = math.tan(math.radians(yaw))
        forward = np.linspace(0., horizon, math.ceil(horizon/.035)+1)
        offsets = np.arange(.10, self.max_offset, .10)
        targets = [0., px]
        for direction in (1, -1):
            if (not side or direction == side) and (not force_side or direction == force_side):
                targets.extend(direction*offsets)
        candidates = []
        for target in ([lane_target] if lane_target is not None else dict.fromkeys(targets)):
            for span in np.unique(np.minimum([.65, 1., 1.45, 2., horizon], horizon)):
                # Cubic Hermite curve starts tangent to the current heading and
                # finishes parallel to the search line at the proposed offset.
                t = np.minimum(forward/span, 1.)
                delta = target-px
                x = px+delta*t*t*(3-2*t)+slope*span*t*(1-t)**2
                derivative = delta*6*t*(1-t)/span+slope*(1-4*t+3*t*t)
                second = delta*(6-12*t)/span**2+slope*(-4+6*t)/span
                second[forward>span] = 0.
                curvature = second/(1+derivative**2)**1.5
                if (curvature.min() < -1/self.body.left_radius_m
                        or curvature.max() > 1/self.body.right_radius_m
                        or np.max(abs(x)) > self.max_offset):
                    continue
                extra = np.hypot(np.diff(x), np.diff(forward)).sum()-horizon
                # Prefer returning to the line; then minimize extra distance and lateral travel.
                cost = extra + .40*abs(target) + .18*np.mean(abs(x))
                candidates.append((cost, target, x, np.arctan(derivative), curvature))
        ordered = sorted(candidates, key=lambda item: item[0])
        route_free = unblocked if lane_target is None else self.visual_block_at < now-self.memory_s
        for _, target, x, angles, curvature in ordered:
            if not prefix_only and not self.swept_clear(x, py+forward, angles, route_free):
                continue
            k = curvature[0]
            if self.arc_clear(pose, now, k, speed, mask_age):
                radius = self.body.right_radius_m if k >= 0 else self.body.left_radius_m
                return target, float(np.clip(30.*k*radius, -30., 30.))
        return None

    def arc_clear(self, pose, now, k, speed, mask_age):
        """Check the actual next steering command through mask expiry and neutral coast."""
        if self.origin is None or not 0. <= mask_age <= .70:
            return False
        px, py, yaw = pose
        start = np.array([px]), np.array([py]), np.radians([yaw])
        unblocked = self.block_at < now-self.memory_s
        if not self.swept_clear(*start, unblocked):
            return False
        clear = self.clearance_grid(pose, now)
        # Compare each swept region with its own starting region. Margin overlap
        # never grants permission for the physical body to enter unknown space.
        evidence = []
        for body_only in (False, True):
            available = clear.copy()
            available[self.footprint_indices(*start, body_only)] = True
            evidence.append(available & unblocked)

        # Bound the motion until mask expiry plus one controller tick. The
        # neutral coast allowance is provisional pending a measured stop test.
        powered = speed * (.70-mask_age+.10)
        travel = np.linspace(0., powered + .30, math.ceil((powered + .30)/.025)+1)
        h = math.radians(yaw)
        for arc in (travel, np.minimum(travel, powered)):
            heading = h + k*arc
            # sinc gives the straight-line limit at zero curvature.
            chord = arc*np.sinc(k*arc/(2*math.pi))
            ax = px + chord*np.sin((h+heading)/2) + (travel-arc)*np.sin(heading)
            ay = py + chord*np.cos((h+heading)/2) + (travel-arc)*np.cos(heading)
            if np.max(abs(ax)) > self.max_offset or not all(
                self.swept_clear(ax, ay, heading, grid, body_only)
                for body_only, grid in enumerate(evidence)
            ):
                return False
        return True
