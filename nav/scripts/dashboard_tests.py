"""Dashboard test sequences driven by the shared control loop."""
import math
import time
from dataclasses import asdict
from paws_nav.detour import DetourCourse, DetourSettings
from paws_nav.obstacle_avoidance import ObstacleAvoider
from paws_nav.ultrasonic import fresh_no_echo, sonar_stop_reason
from frame_recorder import FrameRecorder
from run_logger import RunLogger

MANUAL_THROTTLE_LIMIT = 0.15
DRIVE_TEST_THROTTLE = 0.12
AVOID_TESTS = ('avoid', 'avoid-pet')  # avoid-pet = the avoid test that also stops when a pet is seen
PET_CONFIDENCE = .35
MANUAL_THROTTLE_STEP = 0.03  # Per 100 ms control cycle.

def manual_throttle(target, previous):
    if target * previous < 0:
        return 0.0
    if abs(target) <= abs(previous):
        return target
    return math.copysign(min(abs(target), abs(previous) + MANUAL_THROTTLE_STEP), target)

class DashboardTests:
    avoid_params = {}  # route_m, trigger_cm, stop_cm for the avoid test (rover_dashboard flags)
    test_log_dir = None  # where run logs go; None = do not log
    run_log = None
    frame_recorder = None
    record_frames_every = 1  # save every Nth camera frame of a logged run (0 = off); see frame_recorder.py

    def begin_test(self, name):
        self.test_name = name
        self.test_result = 'Checking sensors'
        self.test_avoider = ObstacleAvoider()
        self.detour = None
        settings = {}
        if name in AVOID_TESTS:
            self.detour = DetourCourse(DetourSettings(speed_mps=self.auto.speed, **self.avoid_params).validate())
            settings = asdict(self.detour.s)
        self.run_log = None
        self.frame_recorder = None
        if self.test_log_dir is not None and not getattr(self.io, 'demo', False):
            self.run_log = RunLogger(self.test_log_dir, name, settings, live=self.live_log_state)
            if self.record_frames_every and hasattr(self.io, 'recorder'):
                self.frame_recorder = FrameRecorder(self.run_log.path.with_name(self.run_log.path.stem + '_frames'),
                                                    self.test_started, every=self.record_frames_every)
                self.io.recorder = self.frame_recorder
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
        """One cycle of the drive-around-obstacle course (see paws_nav/detour.py)."""
        motor = self.io.command if self.io.demo else sensors.get('motor')
        moving = bool(motor and motor[0] >= DRIVE_TEST_THROTTLE)
        return self.detour.step(sensors, now - self.test_started, now - self.test_tick, moving)

    def log_sample(self, sensors, command, phase):
        if not self.run_log:
            return
        fields = dict(sonar_state=sensors.get('sonar_state'), sonar_cm=sensors.get('sonar_cm'),
                      motor=sensors.get('motor'), yaw_deg=sensors.get('yaw_deg'), cmd=list(command), phase=phase,
                      gyro_dps=sensors.get('gyro_dps'), accel=sensors.get('accel_mps2'), imu_ready=sensors.get('imu_ready'), frame_id=sensors.get('frame_id'),
                      dog=sensors.get('dog_confidence'), cat=sensors.get('cat_confidence'),
                      camera=[[o.label, round(o.left_deg, 1), round(o.right_deg, 1), round(o.closeness, 2)]
                              for o in sensors.get('obstacles', []) or []])
        if self.detour:
            fields.update(self.detour.snapshot())
        self.run_log.sample(time.monotonic() - self.test_started, **fields)

    def live_log_state(self):
        """(events, extra) saved with the run record, while it runs and when it ends."""
        course, recorder = self.detour, self.frame_recorder
        extra = dict(max_offset_m=round(course.max_offset, 2)) if course else {}
        if recorder:
            extra['frames'] = recorder.summary()
        return (list(course.events) if course else []), extra

    def end_test_log(self, reason):
        """Save the run record (once). Called whenever a test ends, however it ends."""
        log, self.run_log = self.run_log, None
        if log:
            recorder = self.frame_recorder
            if recorder:
                if getattr(self.io, 'recorder', None) is recorder:
                    self.io.recorder = None  # the camera thread stops handing over frames
                recorder.close()  # writes what is still queued; the summary saved below is then final
            events, extra = self.live_log_state()
            self.frame_recorder = None
            log.finish(reason, events=events, extra=extra)

    def test_step(self, sensors):
        elapsed = time.monotonic() - self.test_started
        distance = sensors.get('sonar_cm')
        camera = sensors.get('vision_ready')
        obstacles = sensors.get('obstacles', [])
        pet_detected = max(sensors.get('dog_confidence', 0), sensors.get('cat_confidence', 0)) >= PET_CONFIDENCE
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
        elif self.test_name in ('pet', 'avoid-pet') and camera and pet_detected:
            reason = 'Passed: pet detected, stopped'
            if self.detour:  # avoid-pet: say where in the detour it happened, and keep it in the log
                dog, cat = sensors.get('dog_confidence', 0), sensors.get('cat_confidence', 0)
                animal, confidence = ('dog', dog) if dog >= cat else ('cat', cat)
                phase = self.detour.phase
                reason = (f'Passed: pet detected ({animal} {confidence:.0%}), stopped during {phase}, '
                          f'{self.detour.y:.1f} m along the route, {self.detour.x:+.2f} m sideways')
                self.detour.event(elapsed, reason)
        if reason is None and self.test_name in ('box', 'circuit', 'circuit-camera'):
            for duration, angle, label in self.course:
                if elapsed < duration:
                    steering = angle
                    break
                elapsed -= duration
            else:
                reason = 'Passed: timed course complete'
        elif reason is None and self.test_name not in AVOID_TESTS and elapsed >= (5 if self.test_name == 'straight' else 10):
            reason = 'Passed: straight run complete' if self.test_name == 'straight' else 'Ended: target behavior not observed'
        clear_no_echo = fresh_no_echo(sensors)
        if reason is None:
            # The avoid test makes its own sonar decisions (trigger 150 cm, stop 60 cm); see paws_nav/detour.py.
            sonar_block = None if self.test_name in AVOID_TESTS else sonar_stop_reason(distance)
            if sonar_block:
                reason = 'Stopped: ' + sonar_block
            elif not clear_no_echo and (distance is None or not 2 <= distance <= 400):
                reason = 'Stopped: front sonar data unavailable'
            elif self.test_name in AVOID_TESTS:
                reason, steering, phase = self.obstacle_course_step(sensors, time.monotonic())
            elif self.test_name == 'circuit-camera' and camera and pet_detected:
                self.test_result = 'Course paused: pet detected'
                now = time.monotonic()
                self.test_started += max(0., now - self.test_tick)
                self.test_tick = now
                return 0., 0.
            elif self.test_name in ('pet', 'circuit-camera') + AVOID_TESTS and not camera and not clear_no_echo:
                reason = 'Failed: fresh camera detection required'
        self.test_tick = time.monotonic()
        motor = sensors.get('motor')
        refused = self.previous_manual_throttle > 0 and motor and motor[0] <= 0
        self.test_refused = self.test_refused + 1 if refused else 0
        if reason is None and self.test_refused >= 5:
            reason = 'Failed: ESP32 reports zero throttle'
        if reason:
            self.log_sample(sensors, (0., 0.), phase)
            self.stop(reason)
            return 0., 0.
        front = 'no echo' if clear_no_echo else f'{distance:.0f} cm'
        if phase:
            self.test_result = f'{phase}: {self.detour.y:.1f}/{self.detour.s.route_m:.0f} m estimated, front {front}'
        else:
            self.test_result = f'{label if self.course else self.test_name}: {elapsed:.1f} s, front {front}'
        command = (manual_throttle(DRIVE_TEST_THROTTLE, self.previous_manual_throttle), steering)
        self.log_sample(sensors, command, phase)
        return command

