"""Dashboard test sequences driven by the shared control loop."""
import math
import time
from paws_nav.obstacle_avoidance import ObstacleAvoider
from paws_nav.ultrasonic import clear_camera_with_no_echo, straight_path_obstructed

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
        self.test_swerved = False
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

    def test_step(self, sensors):
        elapsed = time.monotonic() - self.test_started
        distance = sensors.get('sonar_cm')
        camera = sensors.get('vision_ready')
        straight = self.test_name == 'straight'
        clear_no_echo = clear_camera_with_no_echo(sensors, straight=straight)
        obstacles = sensors.get('obstacles', [])
        pet_detected = max(sensors.get('dog_confidence', 0), sensors.get('cat_confidence', 0)) >= .35
        avoidance = None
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
        elif self.test_name == 'circuit-camera' and camera and (obstacles or pet_detected):
            self.test_result = 'Course paused: detection ahead'
            now = time.monotonic()
            self.test_started += max(0., now - self.test_tick)
            self.test_tick = now
            return 0., 0.
        elif self.test_name == 'avoid' and camera:
            avoidance = self.test_avoider.update(obstacles)
            if avoidance.state == 'STOP':
                reason = 'Stopped: ' + avoidance.reason
        if reason is None:
            if straight and camera and straight_path_obstructed(obstacles):
                reason = 'Stopped: camera obstacle in straight path'
            elif sensors.get('sonar_state') == 'no_echo' and not clear_no_echo:
                reason = 'Stopped: no sonar echo and camera path is not clear'
            elif not clear_no_echo and (distance is None or not math.isfinite(distance) or distance < 50):
                reason = 'Stopped: front sonar needs at least 50 cm clearance'
            elif self.test_name not in ('straight', 'box', 'circuit') and not camera:
                reason = 'Failed: fresh camera detection required'
        if reason is None and self.test_name in ('box', 'circuit', 'circuit-camera'):
            self.test_tick = time.monotonic()
            for duration, angle, label in self.course:
                if elapsed < duration:
                    steering = angle
                    break
                elapsed -= duration
            else:
                reason = 'Passed: timed course complete'
        elif reason is None and elapsed >= (5 if self.test_name == 'straight' else 10):
            reason = 'Passed: straight run complete' if self.test_name == 'straight' else 'Ended: target behavior not observed'
        elif reason is None and avoidance is not None:
            if avoidance.state == 'AVOIDING':
                self.test_swerved = True
                steering = avoidance.steering_deg
            elif self.test_swerved:
                reason = 'Passed: path clear after avoidance'
        motor = sensors.get('motor')
        refused = self.previous_manual_throttle > 0 and motor and motor[0] <= 0
        self.test_refused = self.test_refused + 1 if refused else 0
        if reason is None and self.test_refused >= 5:
            reason = 'Failed: ESP32 reports zero throttle'
        if reason:
            self.stop(reason)
            return 0., 0.
        front = 'no echo, camera clear' if clear_no_echo else f'{distance:.0f} cm'
        self.test_result = f'{label if self.course else self.test_name}: {elapsed:.1f} s, front {front}'
        return manual_throttle(DRIVE_TEST_THROTTLE, self.previous_manual_throttle), steering

