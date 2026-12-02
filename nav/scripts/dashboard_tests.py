"""Dashboard test sequences driven by the shared control loop."""
import math
import time
from paws_nav.heading_controller import compute_ackermann_command
from paws_nav.obstacle_avoidance import ObstacleAvoider
from paws_nav.ultrasonic import fresh_no_echo, sonar_stop_reason

MANUAL_THROTTLE_LIMIT = 0.15
DRIVE_TEST_THROTTLE = 0.12
MANUAL_THROTTLE_STEP = 0.03  # Per 100 ms control cycle.

def manual_throttle(target, previous):
    if target * previous < 0:
        return 0.0
    if abs(target) <= abs(previous):
        return target
    return math.copysign(min(abs(target), abs(previous) + MANUAL_THROTTLE_STEP), target)

class DashboardTests:
    def begin_test(self, name):
        self.test_name = name
        self.test_result = 'Checking sensors'
        self.test_avoider = ObstacleAvoider()
        if name == 'avoid':
            self.detour_origin = None
            self.detour_x = self.detour_y = 0.
            self.detour_rejoin_at = None
            self.detour_offset = 0.
        self.test_angles_seen = set()
        self.test_refused = 0
        self.test_tick = self.test_started
        self.course = []
        if name == 'box':
            self.course = [(2., 0., 'Straight'), (1.5, -30., 'Left turn')] * 4
        elif name.startswith('circuit'):
            for strip in range(4):
                self.course.append((3., 0., f'Strip {strip + 1}/4'))
                if strip < 3:
                    self.course.append((3., -30. if strip % 2 == 0 else 30., 'U-turn'))

    def obstacle_course_step(self, sensors, now):
        heading = sensors.get('yaw_deg')
        if not sensors.get('imu_ready') or heading is None or not math.isfinite(heading):
            return 'Stopped: fresh gyro heading required', 0., ''
        if not sensors.get('vision_ready'):
            return 'Stopped: fresh camera required for detour test', 0., ''
        if now - self.test_started >= 25:
            return 'Ended: 5 m obstacle course timed out', 0., ''
        if self.detour_origin is None:
            self.detour_origin = heading
        yaw = (heading - self.detour_origin + 180) % 360 - 180
        dt = now - self.test_tick
        if not 0 <= dt <= .5:
            return 'Stopped: obstacle course control timing gap', 0., ''
        motor = self.io.command if self.io.demo else sensors.get('motor')
        if motor and motor[0] >= DRIVE_TEST_THROTTLE:
            travel = self.auto.speed * dt
            self.detour_x += travel * math.sin(math.radians(yaw))
            self.detour_y += travel * math.cos(math.radians(yaw))
        if self.detour_rejoin_at is not None:
            self.detour_offset = max(self.detour_offset, abs(self.detour_x))
        if self.detour_y >= 5.:
            if self.detour_offset < .25:
                return 'Ended: 5 m reached without a verified detour', 0., ''
            if abs(self.detour_x) > .25 or abs(yaw) > 15:
                return 'Ended: 5 m reached before rejoining the original line', 0., ''
            return 'Passed: detoured and rejoined the original line at 5 m estimated', 0., ''

        decision = self.test_avoider.update(sensors.get('obstacles', []))
        if decision.state == 'STOP':
            return 'Stopped: ' + decision.reason, 0., ''
        if decision.state == 'AVOIDING':
            self.detour_rejoin_at = self.detour_y + 1.2
            return None, decision.steering_deg, 'Detouring'
        if self.detour_rejoin_at is not None and self.detour_y < self.detour_rejoin_at:
            target, phase = 0., 'Passing obstacle'
        else:
            target = math.degrees(math.atan2(-self.detour_x, 1.))
            phase = 'Rejoining original line' if abs(self.detour_x) > .25 else 'Following original line'
        _, steering = compute_ackermann_command(yaw, target, base_throttle=DRIVE_TEST_THROTTLE,
                                                kp=4, max_steering_deg=30)
        return None, steering, phase

    def test_step(self, sensors):
        elapsed = time.monotonic() - self.test_started
        distance = sensors.get('sonar_cm')
        camera = sensors.get('vision_ready')
        obstacles = sensors.get('obstacles', [])
        pet_detected = max(sensors.get('dog_confidence', 0), sensors.get('cat_confidence', 0)) >= .35
        phase = None
        reason = None
        steering = 0.0
        if not sensors.get('connected'):
            reason = 'Failed: ESP32 disconnected'
        elif self.test_name == 'preflight':
            sonar = 'no echo' if sensors.get('sonar_state') == 'no_echo' else (
                f'{distance:.0f} cm' if distance is not None and math.isfinite(distance) else 'unavailable')
            readiness = f'sonar: {sonar}, camera: {"ready" if camera else "unavailable"}'
            angles = (-10., 10., 0.)
            phase = min(int(elapsed / .8), 2)
            measured = sensors.get('motor')
            if self.io.demo:
                measured = self.io.command
            if measured and abs(measured[1] - angles[phase]) <= 2:
                self.test_angles_seen.add(angles[phase])
            if elapsed < 2.4:
                self.test_result = f'Preflight: checking steering at {angles[phase]:.0f} degrees, {readiness}'
                return 0., angles[phase]
            reason = (f'Passed: steering commands acknowledged, {readiness}'
                      if len(self.test_angles_seen) == 3 else 'Failed: missing steering acknowledgement')
        elif self.test_name == 'pet' and camera and pet_detected:
            reason = 'Passed: pet detected, stopped'
        if reason is None and self.test_name in ('box', 'circuit', 'circuit-camera'):
            for duration, angle, label in self.course:
                if elapsed < duration:
                    steering = angle
                    break
                elapsed -= duration
            else:
                reason = 'Passed: timed course complete'
        elif reason is None and self.test_name != 'avoid' and elapsed >= (5 if self.test_name == 'straight' else 10):
            reason = 'Passed: straight run complete' if self.test_name == 'straight' else 'Ended: target behavior not observed'
        clear_no_echo = fresh_no_echo(sensors)
        if reason is None:
            sonar_block = sonar_stop_reason(distance)
            if sonar_block:
                reason = 'Stopped: ' + sonar_block
            elif not clear_no_echo and (distance is None or not 2 <= distance <= 400):
                reason = 'Stopped: front sonar data unavailable'
            elif self.test_name == 'avoid':
                reason, steering, phase = self.obstacle_course_step(sensors, time.monotonic())
            elif self.test_name == 'circuit-camera' and camera and pet_detected:
                self.test_result = 'Course paused: pet detected'
                now = time.monotonic()
                self.test_started += max(0., now - self.test_tick)
                self.test_tick = now
                return 0., 0.
            elif self.test_name in ('pet', 'avoid', 'circuit-camera') and not camera and not clear_no_echo:
                reason = 'Failed: fresh camera detection required'
        self.test_tick = time.monotonic()
        motor = sensors.get('motor')
        refused = self.previous_manual_throttle > 0 and motor and motor[0] <= 0
        self.test_refused = self.test_refused + 1 if refused else 0
        if reason is None and self.test_refused >= 5:
            reason = 'Failed: ESP32 reports zero throttle'
        if reason:
            self.stop(reason)
            return 0., 0.
        front = 'no echo' if clear_no_echo else f'{distance:.0f} cm'
        if phase:
            self.test_result = f'{phase}: {self.detour_y:.1f}/5 m estimated, front {front}'
        else:
            self.test_result = f'{label if self.course else self.test_name}: {elapsed:.1f} s, front {front}'
        return manual_throttle(DRIVE_TEST_THROTTLE, self.previous_manual_throttle), steering

