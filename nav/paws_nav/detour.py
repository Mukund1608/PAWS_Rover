"""Drive-around-obstacle course: swerve, pass, rejoin the original line and finish the route.

Who decides what:
  * SONAR says how far (only straight ahead). It decides WHEN to swerve and when to stop.
  * CAMERA measures angular edges and follows the obstacle during the detour.
    Starting a new detour still requires sonar range.
  * GYRO + estimated speed place the rover on the route (x across the line, y along it).

Phases:  follow -> swerve -> pass -> rejoin -> follow ... until the route length is reached.
With a measured chassis, sonar anchors the visual edge and the shared planner
checks the next steering command through mask expiry and neutral coast. The
legacy course uses repeated sonar and camera confirmation.

Pure Python (plus the heading controller): no hardware, easy to simulate.
"""
import math
from collections import deque
from dataclasses import dataclass, replace
from typing import Optional

from paws_nav.local_planner import Chassis, LocalPlanner
from paws_nav.ultrasonic import FORWARD_SONAR_STOP_CM
from paws_nav.heading_controller import compute_ackermann_command
from paws_nav.obstacle_avoidance import AvoidanceParams

FOLLOW, SWERVE, PASS, REJOIN = 'follow', 'swerve', 'pass', 'rejoin'
PHASE_TEXT = {FOLLOW: 'Following original line', SWERVE: 'Swerving around obstacle',
              PASS: 'Passing obstacle', REJOIN: 'Rejoining original line'}
SONAR_MIN_CM, SONAR_MAX_CM = 2., 400.
GROUND_APPROACH_CM = 70.
GROUND_MEMORY_S = 1.5
GROUND_MEMORY_M = .65


@dataclass
class DetourSettings:
    route_m: float = 10.  # distance to drive along the original line
    speed_mps: float = .55  # measured at 0.12 throttle (100-120 in in 5 s)
    trigger_cm: float = 150.  # sonar range at which an object in the path starts a swerve
    stop_cm: float = 60.  # an object this near is too close to swerve around: stop
    backstop_cm: float = 50.  # inside a swerve/pass, stop only this close (firmware refuses under 40)
    confirm_cycles: int = 2  # consecutive cycles of "near and in the path" before swerving
    out_heading_deg: float = 45.  # heading held while moving sideways, away from the line
    rover_half_width_m: float = .1625  # measured 32.5 cm overall
    chassis: Optional[Chassis] = None
    lateral_margin_m: float = .15  # turning clearance
    straight_margin_m: float = .0661  # 18-inch parallel passage with the measured 32.5 cm body
    reverse_recovery: bool = True
    baseline_clearance_m: float = .50
    pass_margin_m: float = .50  # extra estimated forward travel after visual exit
    pass_max_m: float = 5.  # stop if the end cannot be confirmed
    line_tol_m: float = .15  # close enough to the line to resume following it
    finish_tol_m: float = .3  # at the end of the route the rover must be within this of the line
    swerve_max_m: float = 3.  # give up if this far along without gaining the clearance
    timeout_s: Optional[float] = None  # default: twice the route time plus 8 s

    force_side: int = 0  # 0 = choose from the camera, +1 = always swerve right, -1 = always swerve left (narrow halls)
    max_offset_m: float = 1.5  # stop if this far sideways of the original line (a normal detour peaks near 0.9 m)
    return_check_m: float = 1.0  # after this much driving in the pass phase the rover must be nearly straight again
    return_yaw_deg: float = 20.  # ... within this many degrees of the original heading
    rejoin_check_m: float = 2.0  # after this much driving in the rejoin phase it must have come back toward the line
    rejoin_gain_m: float = .2  # ... by at least this much
    blind_s: float = 1.  # stop if the sonar has no echo this long while still angled off the line in the pass phase
    blind_yaw_deg: float = 20.  # "angled": a wall seen at this angle bounces the sonar pulse away, so no echo is not "clear"

    def validate(self):
        if not 3 <= self.route_m <= 30:
            raise ValueError('Route length must be 3-30 m')
        if not .1 <= self.speed_mps <= 1.5:
            raise ValueError('Speed must be 0.1-1.5 m/s')
        if not SONAR_MIN_CM < self.backstop_cm <= self.stop_cm < self.trigger_cm <= SONAR_MAX_CM:
            raise ValueError('Need backstop_cm <= stop_cm < trigger_cm <= 400')
        if self.force_side not in (-1, 0, 1):
            raise ValueError('force_side must be -1 (left), 0 (automatic) or +1 (right)')
        if not self.rover_half_width_m + self.lateral_margin_m < self.max_offset_m <= 5:
            raise ValueError('Sideways limit must exceed the footprint allowance and be at most 5 m')
        if not (.3 <= self.return_check_m <= 3 and 5 <= self.return_yaw_deg <= 45 and .5 <= self.rejoin_check_m <= 5
                and 0 < self.rejoin_gain_m < 1 and .2 <= self.blind_s <= 10 and 5 <= self.blind_yaw_deg <= 45):
            raise ValueError('Bad return/rejoin/blind check settings')
        return self

    @property
    def timeout(self):
        return self.timeout_s if self.timeout_s else 2 * self.route_m / self.speed_mps + 8


def wrap_deg(angle):
    return (angle + 180.) % 360. - 180.


class DetourCourse:
    def __init__(self, settings=None, *, waypoint_leg=False):
        self.waypoint_leg = waypoint_leg
        self.s = (settings or DetourSettings()).validate()
        self.corridor = AvoidanceParams().corridor_half_width_deg + AvoidanceParams().safety_margin_deg
        self.origin = None
        self.x = self.y = self.yaw = 0.
        self.phase = FOLLOW
        self.side = 0  # +1 swerving to the right, -1 to the left
        self.obstacle_y = 0.
        self.pass_until_y = None
        self.clearance_target = 0.
        self.tracked_label = ''
        self.ground_detour = False
        self.last_ground_trigger_frame = None
        self.last_frame = None
        self.edge_seen = False
        self.missing_frames = 0
        self.phase_distance = 0.  # path length driven in this phase (not y: y can go backwards)
        self.detours = 0
        self.max_offset = 0.
        self.near_count = 0
        self.sonar_lost = False
        self.blind_since = None
        self.recovery = None
        self.recovery_used = False
        self.drive_history = deque()
        self.gyro_check = None
        self.frozen_gyro_s = 0.
        self.straightening_target = None
        self.ground_edge = None
        self.rejoin_x0 = 0.
        self.events = []
        self.last_range_cm = None
        self.ground_history = deque(maxlen=16)
        self.pose_history = deque(maxlen=24)
        self.last_ground_frame = None
        self.echo_history = deque(maxlen=32)
        self.mask_stamp = -math.inf
        self.lane_target = None
        self.waiting_since = None
        self.collecting_approach = False
        self.planner = (LocalPlanner(self.s.chassis, self.s.rover_half_width_m, self.s.lateral_margin_m,
                                     self.s.max_offset_m) if self.s.chassis else None)

    # ---- helpers -------------------------------------------------------------------
    def event(self, elapsed, text):
        self.events.append((round(elapsed, 2), text))

    def in_path(self, obstacle):
        return obstacle.left_deg <= self.corridor and obstacle.right_deg >= -self.corridor

    @staticmethod
    def sonar_range(sensors):
        """Sonar range in cm, or None when there is no echo / no usable reading."""
        if sensors.get('sonar_state') == 'no_echo':
            return None
        distance = sensors.get('sonar_cm')
        if isinstance(distance, bool) or not isinstance(distance, (int, float)) or not math.isfinite(distance):
            return None
        return float(distance) if SONAR_MIN_CM <= distance <= SONAR_MAX_CM else None

    @staticmethod
    def needs_ground_vision(sensors, course=None):
        if course is not None and course.phase != FOLLOW:
            return True
        distance = DetourCourse.sonar_range(sensors)
        if course is not None and course.planner:
            return distance is not None or course.collecting_approach
        trigger_cm = course.s.trigger_cm if course is not None else DetourSettings.trigger_cm
        # Give the CPU worker about 1.3 seconds to collect masks at 0.54 m/s.
        return distance is not None and distance <= trigger_cm + GROUND_APPROACH_CM

    def obstacle_evidence(self, sensors, distance, elapsed=None):
        obstacles = sensors.get('obstacles') or []
        ahead = [o for o in obstacles if self.in_path(o)]
        floor = sensors.get('ground_view')
        if distance is None or distance > self.s.trigger_cm + GROUND_APPROACH_CM:
            return obstacles, ahead, None
        footprint = self.s.rover_half_width_m + self.s.straight_margin_m
        capture_offset = 0.
        if self.s.chassis and self.phase == FOLLOW and self.ground_history and elapsed is not None:
            stamp, pose, previous_floor = self.ground_history[-1]
            if elapsed-stamp <= .85 and abs(wrap_deg(self.yaw-pose[2])) <= 3.:
                floor = previous_floor
                capture_offset = (self.y-pose[1])*100.
        obstacle, sides = floor.obstacle(distance+capture_offset, footprint) if floor is not None else (None, ())
        if obstacle is not None and capture_offset:
            def current_angle(angle):
                offset = (distance+capture_offset)*math.tan(math.radians(angle))
                return math.degrees(math.atan2(offset, distance))
            obstacle = replace(obstacle, left_deg=current_angle(obstacle.left_deg),
                               right_deg=current_angle(obstacle.right_deg))

        if self.s.chassis and elapsed is not None and self.phase == FOLLOW:
            heading = math.radians(self.yaw)
            depth = distance/100.
            front = self.y + (depth+self.s.chassis.sonar_ahead_of_rear_axle_m)*math.cos(heading)
            if obstacle is not None:
                offsets = tuple(depth*math.tan(math.radians(edge))
                                for edge in (obstacle.left_deg, obstacle.right_deg))
                centre = self.x + (depth+self.s.chassis.sonar_ahead_of_rear_axle_m)*math.sin(heading)
                self.ground_edge = (elapsed, front, self.yaw,
                                    tuple(centre+math.cos(heading)*offset for offset in offsets),
                                    obstacle)
            elif self.ground_edge is not None:
                when, previous_front, yaw, edges, previous = self.ground_edge
                if elapsed-when <= 1.2 and abs(front-previous_front) <= .18 and abs(wrap_deg(self.yaw-yaw)) <= 3.:
                    centre = self.x + (depth+self.s.chassis.sonar_ahead_of_rear_axle_m)*math.sin(heading)
                    offsets = tuple((edge-centre)/math.cos(heading) for edge in edges)
                    obstacle = replace(previous, left_deg=math.degrees(math.atan2(offsets[0], depth)),
                                       right_deg=math.degrees(math.atan2(offsets[1], depth)))
                    # The remembered edge locates the obstacle. Only a fresh
                    # mask can confirm that the adjoining lane is clear.
                    if sensors.get('ground_view') is not None and floor is not None:
                        band = depth + capture_offset/100.
                        sides = tuple(side for side, edge in zip((-1, 1), offsets)
                                      if floor.strip_clear(edge+side*footprint, footprint,
                                                           max(floor.y[0], band-.30), band+.50))
        if obstacle is None:
            return obstacles, ahead, None
        if distance > self.s.trigger_cm and not sides:
            return obstacles, [], None
        return [*obstacles, obstacle], [obstacle], sides

    def sonar_fallback(self, distance, sensors):
        """A stable near echo can request clearance, never authorize steering."""
        if (distance is None or distance > self.s.trigger_cm or abs(self.yaw) > 10
                or abs(self.x) > .25
                or any(sensors.get(key, 0) >= .5 for key in ('dog_confidence', 'cat_confidence'))):
            return False
        if not self.waypoint_leg and distance > (self.s.route_m-self.y)*100 + 30:
            return False
        ranges = sensors.get('recent_sonar_ranges')
        if ranges is None:  # Recorded samples and simulations lack the ESP32 history.
            ranges = [echo for _, echo in list(self.echo_history)[-3:]]
        recent = ranges[-3:]
        return (len(recent) == 3
                and all(echo is not None and SONAR_MIN_CM <= echo <= self.s.trigger_cm for echo in recent)
                and recent[-1] == distance
                and all(new <= old+25 for old, new in zip(recent, recent[1:])))

    def plan_entry(self, distance, elapsed, sonar_led=False):
        """Choose the smallest floor-supported lane when its turn is due."""
        if not self.ground_history or elapsed-self.mask_stamp > .70:
            return None
        stamp, (cx, cy, yaw), floor = self.ground_history[-1]
        echo_time, echo = min(self.echo_history, key=lambda sample: abs(sample[0]-stamp))
        if echo is None or abs(echo_time-stamp) > .2 or abs(yaw) > 10:
            return None
        half = self.s.rover_half_width_m + self.s.straight_margin_m
        obstacle, _ = floor.obstacle(echo, half)
        angle = math.radians(yaw)
        depth = echo/100.
        front = depth + self.s.chassis.sonar_ahead_of_rear_axle_m
        face = cy + front*math.cos(angle)
        current_front = self.y + (distance/100. + self.s.chassis.sonar_ahead_of_rear_axle_m)*math.cos(math.radians(self.yaw))
        if abs(current_front-face) > .18:
            return None
        mid = cx + front*math.sin(angle)
        if obstacle is not None:
            edges = tuple(depth*math.tan(math.radians(edge))
                          for edge in (obstacle.left_deg, obstacle.right_deg))
        elif sonar_led and self.ground_edge is not None:
            when, previous_front, previous_yaw, world_edges, _ = self.ground_edge
            if (elapsed-when > 1.2 or abs(previous_front-current_front) > .18
                    or abs(wrap_deg(previous_yaw-yaw)) > 3.):
                return None
            edges = tuple((edge-mid)/math.cos(angle) for edge in world_edges)
        else:
            return None
        lanes = []
        for side, edge in zip((-1, 1), edges):
            if self.s.force_side and self.s.force_side != side:
                continue
            centre = edge + side*self.planner.half_width
            while abs(centre)+half <= floor.x[-1]:
                target = cx + front*math.sin(angle) + centre*math.cos(angle)
                if (abs(target) <= self.s.max_offset_m and side*(target-self.x) > 0
                        and floor.strip_clear(centre, half, max(floor.y[0], depth-.30), depth+.50)):
                    lanes.append((abs(target-self.x), side, target))
                centre += side*self.planner.cell
        if not lanes:
            return None
        # A tangent-to-tangent cubic lane change needs span sqrt(6*offset*radius).
        # Reserve one controller tick before the latest modeled start.
        offset = min(lanes)[0]
        radius = max(self.s.chassis.left_radius_m, self.s.chassis.right_radius_m)
        if distance/100. > math.sqrt(6*offset*radius) + .10*self.s.speed_mps:
            return None
        horizon = max(1.25, min(2.7, face-self.y+.35))
        # Prefer curves clear of mapped obstacles throughout. If none qualify,
        # commit only the verified prefix and check again before more motion.
        for prefix_only in (False, True):
            for _, side, target in sorted(lanes):
                choice = self.planner.command((self.x,self.y,self.yaw), elapsed, side, horizon,
                                              speed=self.s.speed_mps, mask_age=elapsed-stamp, lane_target=target,
                                                  prefix_only=prefix_only)
                if choice and side*choice[1] > 0:
                    return side, target, face, choice[1]
        return None

    def checked_steering(self, steering, elapsed, phase):
        # Prefer the requested steering, then the closest verified correction.
        pose = self.x, self.y, self.yaw
        age = elapsed - self.mask_stamp
        if 0 <= age <= .70:
            alternatives = sorted(range(-30,31,5), key=lambda a: abs(a-steering))
            for angle in (steering, *alternatives):
                if self.phase == SWERVE and self.side*angle < 0 and self.side*self.yaw <= 0:
                    continue
                radius = self.s.chassis.right_radius_m if angle >= 0 else self.s.chassis.left_radius_m
                if self.planner.arc_clear(pose, elapsed, angle/(30.*radius), self.s.speed_mps, age):
                    self.waiting_since = None
                    return None, angle, phase
        return self.hold_for_clearance(elapsed)

    def hold_for_clearance(self, elapsed):
        if self.waiting_since is None:
            self.waiting_since = elapsed
        if elapsed-self.waiting_since > 2.:
            return 'Stopped: no observed clear curve for the next movement', 0., PHASE_TEXT[self.phase]
        return None, 0., 'Waiting for verified turn clearance'

    def ground_for_rejoin(self, sensors, elapsed):
        floor = sensors.get('ground_view')
        self.pose_history.append((elapsed, (self.x, self.y, self.yaw)))
        observation = floor if floor is not None else sensors.get('ground_history_view')
        if observation is None:
            return None
        frame = sensors.get('ground_frame_id', elapsed)
        if frame != self.last_ground_frame:
            captured = elapsed - (sensors.get('ground_age_s') or 0.)
            pose_time, pose = min(self.pose_history, key=lambda sample: abs(sample[0] - captured))
            if abs(pose_time-captured) <= .2 and self.mask_stamp < captured <= elapsed:
                self.last_ground_frame = frame
                self.ground_history.append((captured, pose, observation))
                if self.planner:
                    self.planner.observe(observation, pose, captured)
                self.mask_stamp = captured
        if floor is None or not self.ground_history:
            return None
        _, current_pose, current_floor = self.ground_history[-1]
        prior = [(pose, view) for at, pose, view in tuple(self.ground_history)[:-1]
                 if elapsed - at <= GROUND_MEMORY_S
                 and math.hypot(pose[0] - self.x, pose[1] - self.y) <= GROUND_MEMORY_M]
        return current_floor.with_recent_floor(current_pose, prior) if prior and self.phase == PASS else current_floor

    def choose_side(self, obstacles, allowed_sides=(-1, 1), *, ahead=None, range_cm=None):
        """+1 swerve right / -1 left: away from the obstacle, and not into another one in view."""
        ahead = [o for o in obstacles if self.in_path(o)] if ahead is None else ahead
        centre = sum((o.left_deg + o.right_deg) / 2 for o in ahead) / len(ahead) if ahead else 0.

        def blocked(side):
            lo, hi = sorted((side * 8., side * 50.))
            return sum(1 for o in obstacles if not self.in_path(o) and o.left_deg <= hi and o.right_deg >= lo)

        preferred = 1 if centre <= 0 else -1
        candidates = []
        for side in (preferred, -preferred):
            edge = max((side * (o.right_deg if side > 0 else o.left_deg) for o in ahead), default=33.)
            if side in allowed_sides and edge < 30 and not blocked(side):
                cost = self.clearance_for_side(ahead, range_cm, side) if range_cm is not None else edge
                candidates.append((cost, side))
        return min(candidates, key=lambda candidate: candidate[0])[1] if candidates else 0

    def clearance_for_side(self, ahead, range_cm, side):
        edge = max(side * (o.right_deg if side > 0 else o.left_deg) for o in ahead)
        footprint = self.s.rover_half_width_m + self.s.lateral_margin_m
        edge_x = side * self.x + range_cm / 100. * math.tan(math.radians(edge + side * self.yaw))
        return max(footprint, edge_x + footprint)

    def steer(self, target_deg, gain=4):
        return compute_ackermann_command(self.yaw, target_deg, base_throttle=0., kp=gain, max_steering_deg=30)[1]

    def set_phase(self, phase, elapsed, why=''):
        self.event(elapsed, f'{phase}{": " + why if why else ""} (x {self.x:+.2f} m, y {self.y:.2f} m, yaw {self.yaw:+.0f} deg)')
        self.phase = phase
        self.phase_distance = 0.

    def snapshot(self):
        return dict(phase=self.phase, x=round(self.x, 3), y=round(self.y, 3), yaw=round(self.yaw, 1),
                    side=self.side, near_count=self.near_count, sonar_lost=self.sonar_lost,
                    sonar_range_cm=self.last_range_cm, detours=self.detours,
                    clearance_target_m=round(self.clearance_target, 2), pass_until_y=self.pass_until_y)

    def can_straighten(self):
        """Test the inside body edge as the rover countersteers to parallel."""
        body = self.s.chassis
        angle = math.radians(self.side * self.yaw)
        if angle <= 0 or angle >= math.pi / 2:
            return False
        radius = body.left_radius_m if self.side > 0 else body.right_radius_m
        # Sample the tightest measured return. A slower gyro response travels
        # farther outward and is checked separately while actually straightening.
        half = self.s.rover_half_width_m
        edge_with_margin = self.straightening_target - half
        lateral, forward = self.side*self.x, self.y
        h = angle
        while True:
            nose = body.length_m - body.rear_overhang_m
            # The lowest lateral coordinate of the body at/after the near
            # obstacle face lies on its inside edge (including rear swing).
            along = max(-body.rear_overhang_m,
                        (self.obstacle_y-self.s.lateral_margin_m-forward-half*math.sin(h))/math.cos(h))
            if along <= nose and lateral-half*math.cos(h)+along*math.sin(h) < edge_with_margin:
                return False
            if h <= math.radians(1.):
                break
            # Use the same proportional steering law that PASS will issue.
            steer = abs(compute_ackermann_command(math.degrees(h), 0., base_throttle=0.,
                                                  kp=4, max_steering_deg=30)[1])
            turn_radius = radius * 30. / max(steer, 1.)
            next_h = max(0., h-math.radians(1.))
            lateral += turn_radius*(math.cos(next_h)-math.cos(h))
            forward += turn_radius*(math.sin(h)-math.sin(next_h))
            h = next_h
        return lateral >= self.straightening_target

    def recovery_command(self, forward):
        if self.waiting_since is not None:
            return 0.
        if self.recovery is None:
            return forward
        return -.20 if self.recovery[0] == 'reverse' else 0.

    def recover_or_stop(self, elapsed, reason):
        # Reuse a recent, steady forward steering segment in reverse. The
        # optional supervised mode assumes the operator keeps the rear clear.
        history = self.drive_history
        if (not self.s.reverse_recovery or self.recovery_used or len(history) < 2
                or elapsed-history[0][0] < .55 or elapsed-history[-1][0] > .2
                or max(angle for _, angle in history)-min(angle for _, angle in history) > 4.):
            return reason, 0., PHASE_TEXT[self.phase]
        self.recovery_used = True
        self.recovery = 'settle', elapsed, history[-1][1]
        self.event(elapsed, 'reverse recovery: neutral before retracing recent motion')
        return None, history[-1][1], 'Preparing reverse recovery'

    def step_recovery(self, sensors, elapsed):
        state, started, steer = self.recovery
        motor = sensors.get('motor')
        if (not sensors.get('connected') or not motor
                or (self.sonar_range(sensors) is None and sensors.get('sonar_state') != 'no_echo')):
            return 'Stopped: recovery telemetry unavailable', 0., PHASE_TEXT[self.phase]
        age = elapsed-started
        if state == 'reverse':
            if age < .35:
                return None, steer, 'Reversing along recent path'
            self.recovery = 'retry', elapsed, steer
            if motor[0] >= 0:
                return 'Stopped: reverse command was not acknowledged', 0., PHASE_TEXT[self.phase]
        elif age > 1.2:
            return 'Stopped: recovery could not confirm neutral', 0., PHASE_TEXT[self.phase]
        elif age >= .6 and abs(motor[0]) < .01:
            if state == 'settle':
                self.recovery = 'reverse', elapsed, steer
                return None, steer, 'Reversing along recent path'
            self.recovery = None
            self.gyro_check = self.blind_since = None
            self.set_phase(PASS, elapsed, 'retrying forward heading correction')
            if self.pass_until_y is None:
                self.pass_until_y = self.obstacle_y + .9
            distance = self.sonar_range(sensors)
            if distance is not None and distance <= self.s.backstop_cm:
                return 'Stopped: still boxed in after reverse recovery', 0., PHASE_TEXT[PASS]
            return None, self.steer(0.), PHASE_TEXT[PASS]
        return None, steer, 'Waiting in neutral for recovery'

    def poor_gyro_return(self, elapsed):
        outward = self.side*self.yaw
        if outward <= self.s.return_yaw_deg:
            self.gyro_check = None
        elif self.gyro_check is None:
            self.gyro_check = elapsed, outward
        else:
            start, initial = self.gyro_check
            if elapsed-start >= .8:
                self.gyro_check = elapsed, outward
                return initial-outward < 5.
        return False

    # ---- the step --------------------------------------------------------------------
    def step(self, sensors, elapsed, dt, moving):
        result = self._step(sensors, elapsed, dt, moving)
        reason, steer, phase = result
        if (self.lane_target is not None and reason is None and self.recovery is None
                and self.phase in (PASS, REJOIN) and phase == PHASE_TEXT[self.phase]):
            return self.checked_steering(steer, elapsed, phase)
        if self.phase == FOLLOW and self.lane_target is not None:
            self.lane_target = self.waiting_since = None
        return result

    def _step(self, sensors, elapsed, dt, moving):
        """One control cycle. Returns (reason, steering_deg, phase_text); reason None = carry on."""
        s = self.s
        heading = sensors.get('yaw_deg')
        if not sensors.get('imu_ready') or not isinstance(heading, (int, float)) or not math.isfinite(heading):
            return 'Stopped: fresh gyro heading required', 0., ''
        if not sensors.get('vision_ready'):
            return 'Stopped: fresh camera required for detour test', 0., ''
        if not 0 <= dt <= .5:
            return 'Stopped: obstacle course control timing gap', 0., ''
        rates = sensors.get('gyro_dps')
        # The frozen telemetry seen on the rover contained three exact zeros.
        # Parked time and samples without that signature reset the timer.
        motor = sensors.get('motor')
        driving = moving or (motor and motor[0] < 0)
        if driving and isinstance(rates, (list, tuple)) and len(rates) == 3 and all(rate == 0 for rate in rates):
            self.frozen_gyro_s += dt
            if self.frozen_gyro_s >= .8:
                return 'Stopped: gyro frozen while driving', 0., ''
        else:
            self.frozen_gyro_s = 0.
        if elapsed >= s.timeout:
            return f'Ended: course timed out at {self.y:.1f} of {s.route_m:.0f} m (estimated)', 0., ''
        if self.origin is None:
            self.origin = heading
        self.yaw = wrap_deg(heading - self.origin)
        if self.recovery is not None:
            if dt > .2:
                return 'Stopped: reverse recovery control timing gap', 0., PHASE_TEXT[self.phase]
            if motor and motor[0] < 0:
                travel = self.s.speed_mps * dt
                self.x -= travel * math.sin(math.radians(self.yaw))
                self.y -= travel * math.cos(math.radians(self.yaw))
            return self.step_recovery(sensors, elapsed)
        if s.reverse_recovery:
            while self.drive_history and elapsed-self.drive_history[0][0] > .8:
                self.drive_history.popleft()
            if motor and len(motor) >= 2 and motor[0] >= .12:
                if self.drive_history and elapsed-self.drive_history[-1][0] > .2:
                    self.drive_history.clear()
                self.drive_history.append((elapsed, motor[1]))
            else:
                self.drive_history.clear()
        if moving:
            travel = s.speed_mps * dt
            self.phase_distance += travel
            self.x += travel * math.sin(math.radians(self.yaw))
            self.y += travel * math.cos(math.radians(self.yaw))
        self.max_offset = max(self.max_offset, abs(self.x))

        if abs(self.x) > s.max_offset_m:
            return (f'Stopped: drifted {abs(self.x):.1f} m sideways of the line (limit {s.max_offset_m:.1f} m), '
                    f'phase {self.phase}'), 0., PHASE_TEXT[self.phase]

        if not self.waypoint_leg and self.y >= s.route_m:
            if self.phase == REJOIN and abs(self.x) <= .10 and abs(self.yaw) <= 4.:
                self.set_phase(FOLLOW, elapsed, "back on the original line")
            return self.finish(elapsed)

        range_cm = self.sonar_range(sensors)
        self.last_range_cm = range_cm
        measured = self.s.chassis is not None
        if measured:
            self.collecting_approach = range_cm is not None
        self.echo_history.append((elapsed, range_cm))
        rejoin_floor = self.ground_for_rejoin(sensors, elapsed)
        if measured and range_cm is not None:
            self.planner.sonar((self.x,self.y,self.yaw), range_cm/100., elapsed)
        obstacles, ahead, ground_sides = self.obstacle_evidence(sensors, range_cm, elapsed)
        # Sonar lost: log it, and do NOT lean on the camera for distance.
        if range_cm is None and not self.sonar_lost:
            self.sonar_lost = True
            self.event(elapsed, 'sonar has no echo: new detours require a valid echo')
        elif range_cm is not None and self.sonar_lost:
            self.sonar_lost = False
            self.event(elapsed, f'sonar echo back at {range_cm:.0f} cm')

        if not measured and self.ground_detour and self.phase != FOLLOW and sensors.get('ground_view') is None:
            return 'Stopped: fresh free-space segmentation required during detour', 0., PHASE_TEXT[self.phase]

        if self.phase == PASS and range_cm is None and abs(self.yaw) > s.blind_yaw_deg:
            if self.blind_since is None:
                self.blind_since = elapsed
            elif elapsed - self.blind_since > s.blind_s:
                return (f'Stopped: sonar blind for {elapsed - self.blind_since:.1f} s while angled {self.yaw:+.0f} deg '
                        f'(phase {self.phase}), cannot see ahead'), 0., PHASE_TEXT[self.phase]
        else:
            self.blind_since = None

        if self.phase in (SWERVE, PASS):
            if range_cm is not None and range_cm <= s.backstop_cm:
                return self.recover_or_stop(elapsed, f'Stopped: sonar {range_cm:.0f} cm during the detour')
        else:
            if range_cm is not None and range_cm <= s.stop_cm:
                what = ahead[0].label if ahead and ahead[0].label else 'object'
                return (f'Stopped: {what} {range_cm:.0f} cm ahead, too close to swerve around (sonar)'), 0., PHASE_TEXT[self.phase]
            if measured and self.phase == FOLLOW:
                if range_cm is not None and range_cm <= s.trigger_cm + GROUND_APPROACH_CM:
                    sonar_led = self.sonar_fallback(range_cm, sensors)
                    entry = self.plan_entry(range_cm, elapsed, sonar_led)
                    if sonar_led and not entry and rejoin_floor is None:
                        return self.hold_for_clearance(elapsed)
                    if entry:
                        self.side, self.lane_target, self.obstacle_y, steering = entry
                        self.straightening_target = self.clearance_target = abs(self.lane_target)
                        self.pass_end_y = self.obstacle_y - s.chassis.sonar_ahead_of_rear_axle_m + .90
                        self.detours += 1
                        self.waiting_since = None
                        self.set_phase(SWERVE, elapsed, f'verified short turn {"left" if self.side < 0 else "right"} at {range_cm:.0f} cm')
                        return None, steering, PHASE_TEXT[SWERVE]
                    if (ahead and range_cm <= s.trigger_cm and rejoin_floor is not None
                            and not rejoin_floor.floor.any()):
                        return 'Stopped: no observed clear curve around detected obstacle', 0., PHASE_TEXT[FOLLOW]
                    if range_cm <= FORWARD_SONAR_STOP_CM:
                        return self.hold_for_clearance(elapsed)
                self.waiting_since = None
                ahead = []
            ground_approach = self.phase == FOLLOW and ground_sides
            if range_cm is not None and ahead and (range_cm <= s.trigger_cm or ground_approach):
                ground_frame = sensors.get('ground_frame_id', elapsed)
                if ground_sides is None or ground_frame != self.last_ground_trigger_frame:
                    self.near_count += 1
                    self.last_ground_trigger_frame = ground_frame
                if self.near_count >= s.confirm_cycles:
                    reason = self.start_swerve(obstacles, ahead, range_cm, elapsed, ground_sides)
                    if reason:
                        return reason, 0., ''
            else:
                self.near_count = 0

        inner_angles = [(-o.right_deg if self.side > 0 else o.left_deg)
                        for o in obstacles if o.label == self.tracked_label
                        and self.side * (o.left_deg + o.right_deg) < 0
                        and (not self.edge_seen or (-o.left_deg if self.side > 0 else o.right_deg) >= 27.)]
        if self.phase == SWERVE:
            if inner_angles:
                self.edge_seen = max(inner_angles) >= 23.
            travelled = self.phase_distance
            outward_speed = s.speed_mps * max(0., self.side * math.sin(math.radians(self.yaw)))
            # Allow for some lateral travel while the wheels countersteer.
            expected_drift = min(.1, .35 * outward_speed)
            if measured:
                ready = (self.can_straighten() if self.straightening_target is not None
                         else self.side*self.x >= s.baseline_clearance_m)
            else:
                ready = self.side*self.x + expected_drift >= self.clearance_target
            if ready:
                self.gyro_check = None
                if measured:
                    self.pass_until_y = self.pass_end_y
                self.set_phase(PASS, elapsed, f'straightening at {abs(self.x):.2f} m of sideways offset')
            elif travelled >= 1. and self.side * self.yaw < 5.:
                return ('Stopped: heading did not follow the steering (check the gyro yaw sign or the steering '
                        'direction)'), 0., PHASE_TEXT[SWERVE]
            elif travelled >= s.swerve_max_m:
                return f'Stopped: detour did not clear the obstacle within {s.swerve_max_m:.0f} m', 0., PHASE_TEXT[SWERVE]
            else:
                if self.lane_target is not None:
                    horizon = max(1.25, min(2.7, self.obstacle_y-self.y+.35))
                    choice = self.planner.command((self.x,self.y,self.yaw), elapsed, self.side, horizon,
                                                  speed=s.speed_mps, mask_age=elapsed-self.mask_stamp,
                                                  lane_target=self.lane_target)
                    if choice is None:
                        desired = math.degrees(math.atan2(self.lane_target-self.x, horizon))
                        return self.checked_steering(self.steer(desired), elapsed, PHASE_TEXT[SWERVE])
                    self.waiting_since = None
                    return None, choice[1], PHASE_TEXT[SWERVE]
                remaining = self.clearance_target - self.side * self.x
                outward_angle = math.degrees(math.atan2(remaining, .55))
                return None, self.steer(self.side * (s.out_heading_deg if measured else min(s.out_heading_deg, max(12., outward_angle)))), PHASE_TEXT[SWERVE]
        if self.phase == PASS:
            if measured and self.poor_gyro_return(elapsed):
                return self.recover_or_stop(elapsed, 'Stopped: gyro shows insufficient heading correction while straightening')
            if not measured and abs(self.yaw) <= 8 and self.side * self.x < self.clearance_target - .03:
                return 'Stopped: lateral clearance was not reached while straightening', 0., PHASE_TEXT[PASS]
            if self.phase_distance >= s.return_check_m and abs(self.yaw) > s.return_yaw_deg:
                return (f'Stopped: heading not returning (still {self.yaw:+.0f} deg after {self.phase_distance:.1f} m '
                        f'of straightening up; check the steering both ways)'), 0., PHASE_TEXT[PASS]
            if self.phase_distance >= s.pass_max_m:
                return 'Stopped: could not verify the end of the obstacle', 0., PHASE_TEXT[PASS]
            frame = sensors.get('ground_frame_id' if self.ground_detour else 'frame_id', elapsed)
            if not measured and frame is not None and frame != self.last_frame:
                self.last_frame = frame
                if abs(self.yaw) > 12:
                    self.missing_frames = 0
                    self.pass_until_y = None
                else:
                    if self.ground_detour:
                        footprint = s.rover_half_width_m + s.lateral_margin_m
                        if (self.y >= self.obstacle_y and rejoin_floor is not None
                                and rejoin_floor.rejoin_clear(self.side, abs(self.x), footprint)):
                            self.missing_frames += 1
                            if self.missing_frames == 1:
                                self.pass_until_y = self.y + s.pass_margin_m
                                self.event(elapsed, 'ground view shows room to rejoin; starting forward buffer')
                        else:
                            self.missing_frames = 0
                            self.pass_until_y = None
                    elif inner_angles:
                        self.edge_seen = max(inner_angles) >= 23.
                        self.missing_frames = 0
                        self.pass_until_y = None
                    elif self.edge_seen and self.y >= self.obstacle_y:
                        self.missing_frames += 1
                        if self.missing_frames == 3:
                            self.pass_until_y = self.y + s.pass_margin_m
                            self.event(elapsed, f'obstacle left the side of the view; buffer to y {self.pass_until_y:.2f} m')
            if (self.pass_until_y is not None and self.y >= self.pass_until_y
                    and (abs(self.yaw) <= s.return_yaw_deg if measured else self.missing_frames >= 3)):
                self.rejoin_x0 = abs(self.x)
                self.set_phase(REJOIN, elapsed, 'finished the forward buffer, steering back to the line')
            else:
                return None, self.steer(0.), PHASE_TEXT[PASS]
        if self.phase == REJOIN:
            if abs(self.x) <= .10 and abs(self.yaw) <= 4.:
                self.set_phase(FOLLOW, elapsed, 'back on the original line')
            elif (self.phase_distance >= s.rejoin_check_m
                  and abs(self.x) > max(self.rejoin_x0 - s.rejoin_gain_m, s.line_tol_m)):
                return (f'Stopped: not rejoining the line (still {self.x:+.2f} m off after '
                        f'{self.phase_distance:.1f} m of rejoin)'), 0., PHASE_TEXT[REJOIN]
            else:
                # Aim ahead of the current position to account for steering lag.
                predicted_x = self.x + .30 * math.sin(math.radians(self.yaw))
                target = max(-25., min(25., -60. * predicted_x))
                if self.lane_target is not None:
                    radius = s.chassis.left_radius_m if self.x > 0 else s.chassis.right_radius_m
                    target = max(-25., min(25., math.degrees(math.atan2(-predicted_x, radius))))
                    # At gain 6 the steering is one degree per degree of heading error.
                    # Estimate remaining lateral travel until heading is within 4 degrees.
                    return_radius = s.chassis.left_radius_m if self.yaw > 0 else s.chassis.right_radius_m
                    residual = math.copysign(max(0., abs(self.yaw)-4.), self.yaw)
                    settle_x = self.x + return_radius*math.pi/6*math.radians(residual)
                    if abs(settle_x) <= .10:
                        target = 0.
                return None, self.steer(target, gain=6 if measured else 4), PHASE_TEXT[REJOIN]
        # follow the original line (heading 0), nudging back if it has drifted off
        target = 0. if abs(self.x) <= s.line_tol_m else math.degrees(math.atan2(-self.x, 1.))
        return None, self.steer(target), PHASE_TEXT[FOLLOW]

    def start_swerve(self, obstacles, ahead, range_cm, elapsed, ground_sides=None):
        self.ground_detour = ground_sides is not None
        if self.s.chassis and not self.ground_detour:
            left = sum(o.left_deg for o in ahead)
            right = sum(o.right_deg for o in ahead)
            self.side = self.s.force_side or (-1 if left+right > 0 else 1)
        elif self.ground_detour:
            allowed_sides = ((self.s.force_side,) if self.s.force_side in ground_sides else ()) if self.s.force_side else ground_sides
            self.side = self.choose_side(obstacles, allowed_sides, ahead=ahead, range_cm=range_cm)
        else:
            self.side = self.s.force_side or self.choose_side(obstacles, ahead=ahead, range_cm=range_cm)
        if not self.side:
            return 'Stopped: camera could not establish a clear side for the detour'
        edges = [self.side * (o.right_deg if self.side > 0 else o.left_deg) for o in ahead]
        edge = max(edges)
        if edge >= 30 and (not self.s.chassis or self.ground_detour):
            return 'Stopped: camera could not see the obstacle edge on the detour side'
        clearance_target = (self.s.baseline_clearance_m if self.s.chassis and not self.ground_detour
                            else self.clearance_for_side(ahead, range_cm, self.side))
        if clearance_target >= self.s.max_offset_m:
            return 'Stopped: required clearance exceeds the sideways limit'
        self.clearance_target = clearance_target
        self.obstacle_y = self.y + range_cm / 100.
        if self.s.chassis:
            # Preserve the original course distance convention for the rejoin trigger.
            self.pass_end_y = self.obstacle_y + .60 + .30
            self.obstacle_y = self.y + (range_cm/100. + self.s.chassis.sonar_ahead_of_rear_axle_m)*math.cos(math.radians(self.yaw))
        self.detours += 1
        self.near_count = 0
        self.pass_until_y = None
        self.edge_seen = False
        self.last_frame = None
        self.missing_frames = 0
        self.ground_edge = None
        self.straightening_target = None
        self.tracked_label = ahead[0].label
        label = self.tracked_label or 'object'
        self.set_phase(SWERVE, elapsed, f'{label} at {range_cm:.0f} cm by sonar, swerving '
                       f'{"right" if self.side > 0 else "left"}')
        return None

    def finish(self, elapsed):
        s = self.s
        if self.detours == 0:
            return (f'Ended: {s.route_m:.0f} m route finished but no obstacle was met, so no detour was tested'), 0., ''
        if self.phase != FOLLOW or abs(self.x) > s.finish_tol_m or abs(self.yaw) > 15:
            return (f'Ended: {s.route_m:.0f} m reached before rejoining the original line '
                    f'(off by {self.x:+.2f} m, phase {self.phase})'), 0., ''
        return (f'Passed: detoured around {self.detours} obstacle(s), rejoined the line and finished '
                f'{s.route_m:.0f} m (estimated), off by {self.x:+.2f} m'), 0., ''
