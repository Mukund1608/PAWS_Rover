"""Lawnmower circuit: straight strips joined by U-turns, every strip driven by the detour logic.

Each strip is an ordinary DetourCourse (sonar-led swerve around obstacles, rejoin, fail-safes) whose route is the strip
length. When a strip ends back on its line the rover does a U-turn, closed on the gyro heading (not timed), and a fresh
DetourCourse starts along the new heading. The turns alternate left, right, left... so the strips march sideways across
the area. The pet rule lives in the dashboard test (dashboard_tests.pet_step) and works on this course exactly as on a
single detour course: this class offers the same attributes (phase, x, y, events, ...).

Nothing here changes how the demo / avoid tests behave."""
import math
from dataclasses import dataclass, replace

from paws_nav.detour import DetourCourse, FOLLOW, PHASE_TEXT, wrap_deg

UTURN = 'uturn'
UTURN_TEXT = 'U-turn at the end of the strip'


@dataclass
class LawnmowerSettings:
    strips: int = 4  # strips to drive (the old timed circuit had 4)
    strip_m: float = 6.  # length of each strip; long enough for a detour (the old timed strips were about 1.6 m)
    overrun_m: float = 4.  # a strip that reaches its end mid-detour keeps going this far to finish the detour (a detour takes about 7 m)
    turn_steer_deg: float = 30.  # steering held during the U-turn (full lock; the old timed circuit used 30 too)
    turn_deg: float = 170.  # the U-turn is over when the heading has changed this much; the strip logic straightens up
    turn_max_m: float = 4.  # give up if this far along without completing the turn (a full lock U-turn is about 1.6 m)
    turn_check_m: float = .5  # after this much driving in the turn the heading must have started to follow the steering...
    turn_check_deg: float = 10.  # ...by at least this much

    def validate(self):
        if not (isinstance(self.strips, int) and not isinstance(self.strips, bool) and 1 <= self.strips <= 12):
            raise ValueError('Strips must be a whole number from 1 to 12')
        if not 3 <= self.strip_m <= 30:
            raise ValueError('Strip length must be 3-30 m')
        if not (10 <= self.turn_steer_deg <= 30 and 90 <= self.turn_deg <= 175 and 1.5 <= self.turn_max_m <= 8
                and .2 <= self.turn_check_m < self.turn_max_m and 2 <= self.turn_check_deg <= 45
                and 0 <= self.overrun_m <= 10):
            raise ValueError('Bad U-turn settings')
        return self


class LawnmowerCourse:
    def __init__(self, detour_settings, lawn=None):
        self.lawn = (lawn or LawnmowerSettings()).validate()
        self.base = replace(detour_settings, route_m=self.lawn.strip_m, finish_grace_m=self.lawn.overrun_m).validate()
        self.strip_index = 0  # 0-based
        self.strip = DetourCourse(replace(self.base))
        self.strip_started = 0.
        self.events = []
        self.merged = 0  # how many of the strip's events are already in self.events
        self.turning = False
        self.turn_dir = -1  # -1 = left (steering and yaw go negative), +1 = right
        self.turned = 0.  # degrees turned so far, counted in the turn direction
        self.turn_travelled = 0.
        self.turn_started = 0.
        self.last_heading = None
        self.frozen_for = 0.
        self.past_detours = 0
        self.past_max_offset = 0.
        self._sonar_hold = False

    # ---- what the dashboard test reads (same names as DetourCourse) ------------------------------------------------
    @property
    def s(self):
        return self.strip.s

    @property
    def x(self):
        return self.strip.x

    @property
    def y(self):
        return self.strip.y

    @property
    def phase(self):
        return UTURN if self.turning else self.strip.phase

    @property
    def detours(self):
        return self.past_detours + self.strip.detours

    @property
    def max_offset(self):
        return max(self.past_max_offset, self.strip.max_offset)

    @property
    def sonar_hold(self):
        return self._sonar_hold

    @sonar_hold.setter
    def sonar_hold(self, value):
        self._sonar_hold = bool(value)
        self.strip.sonar_hold = self._sonar_hold

    def event(self, elapsed, text):
        self.events.append((round(elapsed, 2), text))

    def snapshot(self):
        row = self.strip.snapshot()
        row.update(phase=self.phase, detours=self.detours, strip=self.strip_index + 1, strips=self.lawn.strips)
        if self.turning:
            row.update(turned=round(self.turned, 1))
        return row

    # ---- internals ------------------------------------------------------------------------------------------------
    def merge_events(self):
        new = self.strip.events[self.merged:]
        self.merged = len(self.strip.events)
        for at, text in new:
            self.event(at + self.strip_started, f'strip {self.strip_index + 1}/{self.lawn.strips}: {text}')

    def finish_message(self):
        return (f'Ended: {self.lawn.strips} strip(s) of {self.lawn.strip_m:.0f} m finished with {self.detours} detour(s), '
                'no pet found')

    def begin_turn(self, sensors, elapsed):
        self.turning = True
        self.turn_dir = -1 if self.strip_index % 2 == 0 else 1
        self.turned = self.turn_travelled = 0.
        self.turn_started = elapsed
        self.last_heading = sensors.get('yaw_deg')
        self.event(elapsed, f'U-turn {"left" if self.turn_dir < 0 else "right"} after strip '
                            f'{self.strip_index + 1}/{self.lawn.strips} ({self.strip.detours} detour(s) in it)')

    def begin_strip(self, elapsed):
        self.past_detours += self.strip.detours
        self.past_max_offset = max(self.past_max_offset, self.strip.max_offset)
        self.strip_index += 1
        self.strip = DetourCourse(replace(self.base))
        self.strip.sonar_hold = self._sonar_hold
        self.strip_started = elapsed
        self.merged = 0
        self.turning = False
        self.event(elapsed, f'strip {self.strip_index + 1}/{self.lawn.strips} started')

    # ---- the step -------------------------------------------------------------------------------------------------
    def step(self, sensors, elapsed, dt, moving):
        """One control cycle. Returns (reason, steering_deg, phase_text); reason None = carry on."""
        if self.turning:
            return self.turn_step(sensors, elapsed, dt, moving)
        reason, steering, text = self.strip.step(sensors, elapsed - self.strip_started, dt, moving)
        self.merge_events()
        if not self.strip.route_complete:
            return reason, steering, text
        # The strip reached its end. Only a strip that finished back on its line continues; one that ended mid-detour
        # (or off the line) stops the test with the strip's own message, never starts a U-turn from a bad position.
        done = (self.strip.phase == FOLLOW and abs(self.strip.x) <= self.strip.s.finish_tol_m
                and abs(self.strip.yaw) <= 15)
        if not done:
            return f'{reason} (strip {self.strip_index + 1} of {self.lawn.strips})', 0., text
        if self.strip_index + 1 >= self.lawn.strips:
            return self.finish_message(), 0., ''
        self.begin_turn(sensors, elapsed)
        return None, self.turn_dir * self.lawn.turn_steer_deg, UTURN_TEXT

    def turn_step(self, sensors, elapsed, dt, moving):
        lawn, s = self.lawn, self.base
        heading = sensors.get('yaw_deg')
        if not sensors.get('imu_ready') or not isinstance(heading, (int, float)) or not math.isfinite(heading):
            return 'Stopped: fresh gyro heading required', 0., ''
        if not sensors.get('vision_ready'):
            return 'Stopped: fresh camera required for detour test', 0., ''
        if not 0 <= dt <= .5:
            return 'Stopped: obstacle course control timing gap', 0., ''
        rates = sensors.get('gyro_dps')
        if moving and isinstance(rates, (list, tuple)) and len(rates) >= 3 and all(v == 0. for v in rates):
            self.frozen_for += dt
            if self.frozen_for >= s.frozen_gyro_s:
                return (f'Stopped: gyro frozen (all three rates read exactly 0 for {self.frozen_for:.1f} s while driving), '
                        'so the heading cannot be trusted'), 0., ''
        else:
            self.frozen_for = 0.
        if elapsed - self.turn_started > 2 * lawn.turn_max_m / s.speed_mps + 5:
            return 'Stopped: the U-turn took too long', 0., UTURN_TEXT
        self.turned += wrap_deg(heading - self.last_heading) * self.turn_dir
        self.last_heading = heading
        if moving:
            self.turn_travelled += s.speed_mps * dt
        range_cm = DetourCourse.sonar_range(sensors)
        if range_cm is not None and range_cm <= s.backstop_cm:
            return f'Stopped: sonar {range_cm:.0f} cm during the U-turn', 0., UTURN_TEXT
        if self.turned >= lawn.turn_deg:
            self.event(elapsed, f'U-turn done after {self.turn_travelled:.1f} m, turned {self.turned:.0f} deg')
            self.begin_strip(elapsed)
            return None, 0., PHASE_TEXT[FOLLOW]
        if self.turn_travelled >= lawn.turn_check_m and self.turned < lawn.turn_check_deg:
            return ('Stopped: heading did not follow the steering in the U-turn (check the gyro yaw sign or the '
                    'steering direction)'), 0., UTURN_TEXT
        if self.turn_travelled >= lawn.turn_max_m:
            return f'Stopped: U-turn did not complete within {lawn.turn_max_m:.0f} m', 0., UTURN_TEXT
        return None, self.turn_dir * lawn.turn_steer_deg, UTURN_TEXT
