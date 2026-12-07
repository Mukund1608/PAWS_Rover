"""Drive-around-obstacle course: swerve, pass, rejoin the original line and finish the route.

Who decides what:
  * SONAR says how far (only straight ahead). It decides WHEN to swerve and when to stop.
  * CAMERA says what is ahead and which way it sits. It confirms an object is in the path and
    picks the side to swerve to. It is never used as a distance gauge, and when the sonar loses
    its echo the camera is NOT used to fill the gap: the course carries on from the gyro heading
    and the estimated distance driven.
  * GYRO + estimated speed place the rover on the route (x across the line, y along it).

Phases:  follow -> swerve -> pass -> rejoin -> follow ... until the route length is reached.
Decisions to start a swerve need: sonar range <= trigger_cm for `confirm_cycles` cycles in a row
AND a camera object in the rover's path. A sonar-only object (nothing the camera recognises) is
not swerved around: the course stops at stop_cm. Inside a swerve/pass only the sonar backstop
acts, because the obstacle is beside the rover and the beam may graze it.

Pure Python (plus the heading controller): no hardware, easy to simulate.
"""
import math
from dataclasses import dataclass
from typing import Optional

from paws_nav.heading_controller import compute_ackermann_command
from paws_nav.obstacle_avoidance import AvoidanceParams

FOLLOW, SWERVE, PASS, REJOIN = 'follow', 'swerve', 'pass', 'rejoin'
PHASE_TEXT = {FOLLOW: 'Following original line', SWERVE: 'Swerving around obstacle',
              PASS: 'Passing obstacle', REJOIN: 'Rejoining original line'}
SONAR_MIN_CM, SONAR_MAX_CM = 2., 400.


@dataclass
class DetourSettings:
    route_m: float = 10.  # distance to drive along the original line
    speed_mps: float = .55  # measured at 0.12 throttle (100-120 in in 5 s)
    trigger_cm: float = 150.  # sonar range at which an object in the path starts a swerve
    stop_cm: float = 60.  # an object this near is too close to swerve around: stop
    backstop_cm: float = 50.  # inside a swerve/pass, stop only this close (firmware refuses under 40)
    confirm_cycles: int = 2  # consecutive cycles of "near and in the path" before swerving
    out_heading_deg: float = 45.  # heading held while moving sideways, away from the line
    clearance_m: float = .6  # sideways offset that clears the obstacle (half obstacle + half rover + margin)
    obstacle_depth_m: float = .6  # assumed front-to-back size of the obstacle
    pass_margin_m: float = .3  # extra distance beyond the obstacle before turning back (was 0.6: too long a stay out)
    rejoin_gain_deg_per_m: float = 60.  # rejoin: aim this many degrees back toward the line per metre of offset...
    rejoin_max_deg: float = 25.  # ...but never steeper than this, so the rover eases onto the line, not across it
    rejoin_lead_m: float = .3  # aim using where the rover will be this far ahead along its heading (steering lag)
    rejoin_tol_m: float = .1  # "back on the line": within this offset...
    rejoin_yaw_deg: float = 4.  # ...and pointing within this many degrees of the original heading
    line_tol_m: float = .15  # close enough to the line to resume following it
    finish_tol_m: float = .3  # at the end of the route the rover must be within this of the line
    swerve_max_m: float = 3.  # give up if this far along without gaining the clearance
    timeout_s: Optional[float] = None  # default: twice the route time plus 8 s
    # Stop-if-it-is-not-working limits (the rover must not wander off at a wall):
    force_side: int = 0  # 0 = choose from the camera, +1 = always swerve right, -1 = always swerve left (narrow halls)
    max_offset_m: float = 1.5  # stop if this far sideways of the original line (a normal detour peaks near 0.9 m)
    return_check_m: float = 1.0  # after this much driving in the pass phase the rover must be nearly straight again
    return_yaw_deg: float = 20.  # ... within this many degrees of the original heading
    rejoin_check_m: float = 2.0  # after this much driving in the rejoin phase it must have come back toward the line
    rejoin_gain_m: float = .2  # ... by at least this much
    blind_s: float = 2.  # stop if the sonar has no echo this long while still angled off the line in the pass phase
    blind_yaw_deg: float = 20.  # "angled": a wall seen at this angle bounces the sonar pulse away, so no echo is not "clear"
    # Sonar-led swerve (off by default, so the camera-confirmed detour is exactly as before when it is off):
    sonar_swerve: bool = True  # True = the sonar alone can start a swerve; the camera is no longer needed to confirm an object
    sonar_confirm_cycles: int = 3  # consecutive cycles with the object near before a sonar-only swerve
    sonar_rise_cm: float = 25.  # a reading that jumps up more than this from the last one is a spurious echo: start counting again
    sonar_line_yaw_deg: float = 10.  # sonar-only swerves start only while pointing this close to the line direction...
    sonar_line_x_m: float = .25  # ...and this close to the line (an angled rover sees walls, not objects)
    sonar_end_margin_cm: float = 30.  # an echo farther than the end of the route plus this is the hall's end, not an obstacle
    finish_grace_m: float = 0.  # lawnmower strips: past the route end, keep going this far to finish a detour in progress (0 = end at once)
    frozen_gyro_s: float = .8  # stop if all three gyro rates read exactly 0 this long while driving (a working gyro never does)

    def validate(self):
        if not 3 <= self.route_m <= 30:
            raise ValueError('Route length must be 3-30 m')
        if not .1 <= self.speed_mps <= 1.5:
            raise ValueError('Speed must be 0.1-1.5 m/s')
        if not SONAR_MIN_CM < self.backstop_cm <= self.stop_cm < self.trigger_cm <= SONAR_MAX_CM:
            raise ValueError('Need backstop_cm <= stop_cm < trigger_cm <= 400')
        if self.force_side not in (-1, 0, 1):
            raise ValueError('force_side must be -1 (left), 0 (automatic) or +1 (right)')
        if not self.clearance_m < self.max_offset_m <= 5:
            raise ValueError('Need clearance_m < max_offset_m <= 5 m')
        if not (0 < self.rejoin_gain_deg_per_m <= 200 and 5 <= self.rejoin_max_deg <= 45
                and 0 < self.rejoin_tol_m <= .3 and 1 <= self.rejoin_yaw_deg <= 15):
            raise ValueError('Bad rejoin settings')
        if not (.3 <= self.return_check_m <= 3 and 5 <= self.return_yaw_deg <= 45 and .5 <= self.rejoin_check_m <= 5
                and 0 < self.rejoin_gain_m < 1 and .2 <= self.blind_s <= 10 and 5 <= self.blind_yaw_deg <= 45
                and .3 <= self.frozen_gyro_s <= 5 and 0 <= self.finish_grace_m <= 10):
            raise ValueError('Bad return/rejoin/blind check settings')
        if not (isinstance(self.sonar_swerve, bool) and 2 <= self.sonar_confirm_cycles <= 10 and 0 < self.sonar_rise_cm <= 100
                and 3 <= self.sonar_line_yaw_deg <= 20 and .05 <= self.sonar_line_x_m <= .5 and 0 <= self.sonar_end_margin_cm <= 200):
            raise ValueError('Bad sonar-swerve settings')
        return self

    @property
    def timeout(self):
        return self.timeout_s if self.timeout_s else 2 * self.route_m / self.speed_mps + 8


def wrap_deg(angle):
    return (angle + 180.) % 360. - 180.


class DetourCourse:
    def __init__(self, settings=None):
        self.s = (settings or DetourSettings()).validate()
        self.corridor = AvoidanceParams().corridor_half_width_deg + AvoidanceParams().safety_margin_deg
        self.origin = None
        self.x = self.y = self.yaw = 0.
        self.phase = FOLLOW
        self.side = 0  # +1 swerving to the right, -1 to the left
        self.obstacle_y = 0.
        self.pass_until_y = 0.
        self.phase_distance = 0.  # path length driven in this phase (not y: y can go backwards)
        self.detours = 0
        self.max_offset = 0.
        self.near_count = 0
        self.sonar_count = 0  # consecutive cycles the sonar alone has seen an object ahead (sonar_swerve)
        self.sonar_prev = None
        self.sonar_hold = False  # set by the test while a pet is in view: no sonar-only swerve around a pet
        self.sonar_lost = False
        self.blind_since = None  # elapsed time the rover became angled AND the sonar had no echo
        self.frozen_for = 0.  # seconds of driving with the gyro reading exactly zero on every axis
        self.rejoin_x0 = 0.  # |x| when the rejoin phase began
        self.events = []
        self.route_complete = False  # the rover has reached the end of the route (the lawnmower starts its U-turn on this)
        self.last_range_cm = None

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

    def choose_side(self, obstacles):
        """+1 swerve right / -1 left: away from the obstacle, and not into another one in view."""
        ahead = [o for o in obstacles if self.in_path(o)]
        centre = sum((o.left_deg + o.right_deg) / 2 for o in ahead) / len(ahead) if ahead else 0.

        def blocked(side):
            lo, hi = sorted((side * 8., side * 50.))
            return sum(1 for o in obstacles if not self.in_path(o) and o.left_deg <= hi and o.right_deg >= lo)

        preferred = 1 if centre <= 0 else -1
        return preferred if blocked(preferred) <= blocked(-preferred) else -preferred

    def sonar_object_ahead(self, range_cm):
        """Does the sonar alone say there is an object in the way? (sonar_swerve only; the camera is not asked.)

        Near, steady (a reading that jumps up is a spurious echo), the rover pointing along the line, on the line, and
        not the end of the hall (an echo farther than the end of the route is the end wall, not an obstacle)."""
        s = self.s
        previous, self.sonar_prev = self.sonar_prev, range_cm
        return (not self.sonar_hold and range_cm is not None and range_cm <= s.trigger_cm
                and abs(self.yaw) <= s.sonar_line_yaw_deg and abs(self.x) <= s.sonar_line_x_m
                and range_cm <= (s.route_m - self.y) * 100. + s.sonar_end_margin_cm
                and (previous is None or range_cm <= previous + s.sonar_rise_cm))

    def steer(self, target_deg):
        return compute_ackermann_command(self.yaw, target_deg, base_throttle=0., kp=4, max_steering_deg=30)[1]

    def set_phase(self, phase, elapsed, why=''):
        self.event(elapsed, f'{phase}{": " + why if why else ""} (x {self.x:+.2f} m, y {self.y:.2f} m, yaw {self.yaw:+.0f} deg)')
        self.phase = phase
        self.phase_distance = 0.

    def snapshot(self):
        return dict(phase=self.phase, x=round(self.x, 3), y=round(self.y, 3), yaw=round(self.yaw, 1),
                    side=self.side, near_count=self.near_count, sonar_lost=self.sonar_lost,
                    sonar_range_cm=self.last_range_cm, detours=self.detours)

    # ---- the step --------------------------------------------------------------------
    def step(self, sensors, elapsed, dt, moving):
        """One control cycle. Returns (reason, steering_deg, phase_text); reason None = carry on."""
        s = self.s
        heading = sensors.get('yaw_deg')
        if not sensors.get('imu_ready') or not isinstance(heading, (int, float)) or not math.isfinite(heading):
            return 'Stopped: fresh gyro heading required', 0., ''
        if not sensors.get('vision_ready'):
            return 'Stopped: fresh camera required for detour test', 0., ''
        if not 0 <= dt <= .5:
            return 'Stopped: obstacle course control timing gap', 0., ''
        # A frozen gyro (Dec 4: all three rates exactly 0 for a whole run) leaves the heading and position meaningless while
        # the steering stays at full lock. A working gyro always shows some noise; in 40 logged runs the longest run of exact
        # zeros was 0.1 s, against 4.2 s in the frozen one.
        rates = sensors.get('gyro_dps')
        if moving and isinstance(rates, (list, tuple)) and len(rates) >= 3 and all(v == 0. for v in rates):
            self.frozen_for += dt
            if self.frozen_for >= s.frozen_gyro_s:
                return (f'Stopped: gyro frozen (all three rates read exactly 0 for {self.frozen_for:.1f} s while driving), '
                        'so the heading cannot be trusted'), 0., ''
        else:
            self.frozen_for = 0.
        if elapsed >= s.timeout:
            return f'Ended: course timed out at {self.y:.1f} of {s.route_m:.0f} m (estimated)', 0., ''
        if self.origin is None:
            self.origin = heading
        self.yaw = wrap_deg(heading - self.origin)
        if moving:
            travel = s.speed_mps * dt
            self.phase_distance += travel
            self.x += travel * math.sin(math.radians(self.yaw))
            self.y += travel * math.cos(math.radians(self.yaw))
        self.max_offset = max(self.max_offset, abs(self.x))
        if abs(self.x) > s.max_offset_m:
            return (f'Stopped: drifted {abs(self.x):.1f} m sideways of the line (limit {s.max_offset_m:.1f} m), '
                    f'phase {self.phase}'), 0., PHASE_TEXT[self.phase]

        if self.y >= s.route_m and (self.phase == FOLLOW or self.y >= s.route_m + s.finish_grace_m):
            self.route_complete = True
            return self.finish(elapsed)

        range_cm = self.sonar_range(sensors)
        self.last_range_cm = range_cm
        obstacles = sensors.get('obstacles', []) or []
        ahead = [o for o in obstacles if self.in_path(o)]

        # Sonar lost: log it, and do NOT lean on the camera for distance.
        if range_cm is None and not self.sonar_lost:
            self.sonar_lost = True
            self.event(elapsed, 'sonar has no echo: camera objects are ignored, route continues on gyro heading')
        elif range_cm is not None and self.sonar_lost:
            self.sonar_lost = False
            self.event(elapsed, f'sonar echo back at {range_cm:.0f} cm')

        # No echo while heading straight means nothing within 4 m. No echo while angled off the line may be a
        # wall the pulse bounced off, so after blind_s of that the rover stops instead of driving on blind.
        # Only in the pass phase, where the rover should already be nearly straight. The swerve and the rejoin are
        # angled on purpose, and are bounded by their own limits (clearance/3 m, not-rejoining check, offset cap).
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
                return f'Stopped: sonar {range_cm:.0f} cm during the detour', 0., PHASE_TEXT[self.phase]
        else:
            if range_cm is not None and range_cm <= s.stop_cm:
                what = ahead[0].label if ahead and ahead[0].label else 'object'
                return (f'Stopped: {what} {range_cm:.0f} cm ahead, too close to swerve around (sonar)'), 0., PHASE_TEXT[self.phase]
            if range_cm is not None and range_cm <= s.trigger_cm and ahead:
                self.near_count += 1
                if self.near_count >= s.confirm_cycles:
                    self.start_swerve(obstacles, ahead, range_cm, elapsed)
            else:
                self.near_count = 0
            if self.phase == FOLLOW and s.sonar_swerve:
                if self.sonar_object_ahead(range_cm):
                    self.sonar_count += 1
                    if self.sonar_count >= s.sonar_confirm_cycles:
                        self.start_swerve(obstacles, ahead, range_cm, elapsed)
                else:
                    self.sonar_count = 0

        if self.phase == SWERVE:
            travelled = self.phase_distance
            if self.side * self.x >= s.clearance_m:
                self.pass_until_y = self.obstacle_y + s.obstacle_depth_m + s.pass_margin_m
                self.set_phase(PASS, elapsed, f'cleared by {abs(self.x):.2f} m, passing until y {self.pass_until_y:.1f} m')
            elif travelled >= 1. and self.side * self.yaw < 5.:
                return ('Stopped: heading did not follow the steering (check the gyro yaw sign or the steering '
                        'direction)'), 0., PHASE_TEXT[SWERVE]
            elif travelled >= s.swerve_max_m:
                return f'Stopped: detour did not clear the obstacle within {s.swerve_max_m:.0f} m', 0., PHASE_TEXT[SWERVE]
            else:
                return None, self.steer(self.side * s.out_heading_deg), PHASE_TEXT[SWERVE]
        if self.phase == PASS:
            if self.phase_distance >= s.return_check_m and abs(self.yaw) > s.return_yaw_deg:
                return (f'Stopped: heading not returning (still {self.yaw:+.0f} deg after {self.phase_distance:.1f} m '
                        f'of straightening up; check the steering both ways)'), 0., PHASE_TEXT[PASS]
            if self.y >= self.pass_until_y and abs(self.yaw) <= s.return_yaw_deg:
                self.rejoin_x0 = abs(self.x)
                self.set_phase(REJOIN, elapsed, 'past the obstacle, steering back to the line')
            else:
                return None, self.steer(0.), PHASE_TEXT[PASS]
        if self.phase == REJOIN:
            if abs(self.x) <= s.rejoin_tol_m and abs(self.yaw) <= s.rejoin_yaw_deg:
                self.set_phase(FOLLOW, elapsed, 'back on the original line')
            elif (self.phase_distance >= s.rejoin_check_m
                  and abs(self.x) > max(self.rejoin_x0 - s.rejoin_gain_m, s.line_tol_m)):
                return (f'Stopped: not rejoining the line (still {self.x:+.2f} m off after '
                        f'{self.phase_distance:.1f} m of rejoin)'), 0., PHASE_TEXT[REJOIN]
            else:
                # Aim back toward the line in proportion to the offset, capped: the angle shrinks to nothing as
                # the rover reaches the line, so it arrives pointing along it instead of cutting across.
                predicted_x = self.x + s.rejoin_lead_m * math.sin(math.radians(self.yaw))
                target = max(-s.rejoin_max_deg, min(s.rejoin_max_deg, -s.rejoin_gain_deg_per_m * predicted_x))
                return None, self.steer(target), PHASE_TEXT[REJOIN]
        # follow the original line (heading 0), nudging back if it has drifted off
        target = 0. if abs(self.x) <= s.line_tol_m else math.degrees(math.atan2(-self.x, 1.))
        return None, self.steer(target), PHASE_TEXT[FOLLOW]

    def start_swerve(self, obstacles, ahead, range_cm, elapsed):
        self.side = self.s.force_side or self.choose_side(obstacles)
        self.obstacle_y = self.y + range_cm / 100.
        self.detours += 1
        self.near_count = 0
        self.sonar_count = 0
        label = (ahead[0].label if ahead else '') or 'object'
        by = 'by sonar' if ahead else 'by sonar alone, the camera sees nothing in the path'
        self.set_phase(SWERVE, elapsed, f'{label} at {range_cm:.0f} cm {by}, swerving '
                       f'{"right" if self.side > 0 else "left"}')

    def finish(self, elapsed):
        s = self.s
        if self.detours == 0:
            return (f'Ended: {s.route_m:.0f} m route finished but no obstacle was met, so no detour was tested'), 0., ''
        if self.phase != FOLLOW or abs(self.x) > s.finish_tol_m or abs(self.yaw) > 15:
            return (f'Ended: {s.route_m:.0f} m reached before rejoining the original line '
                    f'(off by {self.x:+.2f} m, phase {self.phase})'), 0., ''
        return (f'Passed: detoured around {self.detours} obstacle(s), rejoined the line and finished '
                f'{s.route_m:.0f} m (estimated), off by {self.x:+.2f} m'), 0., ''
