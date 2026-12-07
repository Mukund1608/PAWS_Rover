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
AVOID_TESTS = ('demo', 'avoid', 'avoid-pet')
# avoid-pet = the avoid test that also stops when a pet is seen. demo = the main demo test: exactly avoid-pet (sonar-led
# swerve around obstacles, stop about 2 ft from a pet), under its own name so its logs are easy to find (*_demo.json).
PET_TESTS = ('demo', 'avoid-pet')
PET_CONFIDENCE = .5  # a pet counts as detected at this confidence (the camera's own floor is 35%, so weaker detections are still logged)
# avoid-pet: after the first sighting the rover keeps going until the pet is about 2 ft away, then stops.
PET_KEEP_CONFIDENCE = .35  # once a pet has been seen, any detection this strong keeps it "in view"
PET_STOP_CLOSENESS = .78  # the bottom edge of the pet's box at this fraction of the picture height = about 2 ft after braking
PET_LOST_S = .8  # stop if the pet has not been detected for this long after it was seen
PET_MAX_EXTRA_M = 1.0  # stop after driving this far (estimated) since it was first seen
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
    pet_seen = None  # avoid-pet: what we know about the pet once it has been seen
    record_frames_every = 1  # save every Nth camera frame of a logged run (0 = off); see frame_recorder.py

    def begin_test(self, name):
        self.test_name = name
        self.test_result = 'Checking sensors'
        self.test_avoider = ObstacleAvoider()
        self.detour = None
        settings = {}
        if name in AVOID_TESTS:
            params = dict(self.avoid_params)
            self.detour = DetourCourse(DetourSettings(speed_mps=self.auto.speed, **params).validate())
            settings = asdict(self.detour.s)
        self.run_log = None
        self.frame_recorder = None
        self.pet_seen = None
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
                      gyro_dps=sensors.get('gyro_dps'), accel=sensors.get('accel_mps2'), imu_ready=sensors.get('imu_ready'), frame_id=sensors.get('frame_id'), pets=sensors.get('pets'),
                      dog=sensors.get('dog_confidence'), cat=sensors.get('cat_confidence'),
                      camera=[[o.label, round(o.left_deg, 1), round(o.right_deg, 1), round(o.closeness, 2)]
                              for o in sensors.get('obstacles', []) or []])
        if self.detour:
            fields.update(self.detour.snapshot())
        self.run_log.sample(time.monotonic() - self.test_started, **fields)

    def pet_step(self, sensors, elapsed):
        """The pet rule of the avoid-pet test. Returns a stop reason, or None to keep driving.

        First sighting = a dog or cat at PET_CONFIDENCE or more. Then the rover keeps following the detour until the pet's
        box reaches PET_STOP_CLOSENESS (about 2 ft), the pet has not been seen for PET_LOST_S, or it has driven
        PET_MAX_EXTRA_M since the first sighting. A sighting during the swerve or pass (the phases that run along a wall)
        stops it at once. The distance comes from where the pet's feet sit in the picture: the sonar cannot be used,
        its single beam does not point at a pet that is off to one side."""
        course = self.detour
        pets = []
        if sensors.get('vision_ready'):
            if 'pets' in sensors:
                pets = [p for p in sensors['pets'] or [] if p.get('label') in ('dog', 'cat')]
            else:  # a source that only reports confidences: no distance, so only the lost / distance limits apply
                pets = [dict(label=name, conf=sensors.get(name + '_confidence', 0), closeness=None)
                        for name in ('dog', 'cat') if sensors.get(name + '_confidence', 0) > 0]
        best = max(pets, key=lambda p: p['conf'], default=None)
        seen = self.pet_seen
        if seen is None:
            if not best or best['conf'] < PET_CONFIDENCE:
                return None
            seen = self.pet_seen = dict(first_y=course.y)
            course.event(elapsed, f"pet sighted: {best['label']} {best['conf']:.0%} while {course.phase}")
        if best and best['conf'] >= PET_KEEP_CONFIDENCE:
            seen.update(at=elapsed, label=best['label'], conf=best['conf'], closeness=best.get('closeness'))
        seen.setdefault('at', elapsed)
        phase = course.phase
        what = f"{seen.get('label', 'pet')} {seen.get('conf', 0):.0%}"
        closeness = seen.get('closeness')
        if phase in ('swerve', 'pass'):
            why = f'it was seen during the {phase}'
        elif closeness is not None and closeness >= PET_STOP_CLOSENESS:
            why = f'it is close (feet at {closeness:.0%} of the picture height, about 2 ft)'
        elif elapsed - seen['at'] > PET_LOST_S:
            why = 'it left the camera view'
        elif course.y - seen['first_y'] >= PET_MAX_EXTRA_M:
            why = f'{PET_MAX_EXTRA_M:.1f} m driven since it was first seen'
        else:
            return None
        reason = (f'Passed: pet detected ({what}), stopped because {why}; {phase}, '
                  f'{course.y:.1f} m along the route, {course.x:+.2f} m sideways')
        course.event(elapsed, reason)
        return reason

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
        elif self.test_name == 'pet' and camera and pet_detected:
            reason = 'Passed: pet detected, stopped'
        elif self.test_name in PET_TESTS:
            reason = self.pet_step(sensors, elapsed)
            phase = self.detour.phase if reason else None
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
                self.detour.sonar_hold = bool(self.pet_seen)  # a pet in view: walk up to it, do not swerve around it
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
            if self.pet_seen:
                self.test_result += f" | pet in view: {self.pet_seen.get('label')} {self.pet_seen.get('conf', 0):.0%}"
        else:
            self.test_result = f'{label if self.course else self.test_name}: {elapsed:.1f} s, front {front}'
        command = (manual_throttle(DRIVE_TEST_THROTTLE, self.previous_manual_throttle), steering)
        self.log_sample(sensors, command, phase)
        return command

