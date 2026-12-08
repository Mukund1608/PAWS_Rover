"""Front sonar overrides camera decisions; no GPS needed. One sensor cannot see sides."""
import json
import math
import time
from paws_nav.obstacle_avoidance import AvoidanceCommand, AvoidanceParams

NO_ECHO_THROTTLE = .12
FORWARD_SONAR_STOP_CM = 120.


def sonar_stop_reason(distance_cm):
    if isinstance(distance_cm, (int, float)) and 2 <= distance_cm <= FORWARD_SONAR_STOP_CM:
        return f'Front sonar measured {distance_cm:.0f} cm (within {FORWARD_SONAR_STOP_CM:.0f} cm)'
    return None


def nearby_obstacles(sensors, obstacles, steering_deg=0.):
    if fresh_no_echo(sensors):
        return
    params = AvoidanceParams()
    ranges = sensors.get('recent_sonar_ranges', ())
    far_confirmed = (sensors.get('sonar_state') == 'range' and len(ranges) == 3
                     and all(distance > FORWARD_SONAR_STOP_CM for distance in ranges))
    for obstacle in obstacles:
        if obstacle.closeness < params.near_start:
            continue
        if obstacle.label == 'chair' and obstacle.fully_visible:
            width = obstacle.right_deg - obstacle.left_deg
            # Use long returns only for an ambiguous chair directly in front.
            if (far_confirmed and abs(steering_deg) <= 5 and width <= 12
                    and obstacle.closeness <= .75 and obstacle.left_deg <= 5
                    and obstacle.right_deg >= -5):
                continue
        yield obstacle


def path_obstacle(obstacles, steering_deg=0., *, sensors=None):
    params = AvoidanceParams()
    margin = params.corridor_half_width_deg + params.safety_margin_deg
    left = min(0., steering_deg) - margin
    right = max(0., steering_deg) + margin
    nearby = nearby_obstacles(sensors or {}, obstacles, steering_deg)
    return max((o for o in nearby if o.left_deg <= right and o.right_deg >= left),
               key=lambda o: o.closeness, default=None)


def camera_obstacle_reason(obstacle, sensors, steering_deg, *, log=True):
    label = obstacle.label or 'Obstacle'
    if log:
        print('CAMERA_BLOCK ' + json.dumps(dict(
            label=label, confidence=obstacle.confidence, box=obstacle.box,
            closeness=obstacle.closeness, sonar_state=sensors.get('sonar_state'),
            sonar_cm=sensors.get('sonar_cm'), steering_deg=steering_deg,
        )), flush=True)
    return f'{label} detected in the drive path'


def fresh_no_echo(sensors):
    return sensors.get('sonar_state') == 'no_echo' and sensors.get('sonar_cm') is None


class SonarAvoider:
    def __init__(self,clock=time.monotonic):
        self.clock=clock
        self.stopped=False
    def update(self,command,distance_cm,*,clear_no_echo=False):
        if self.stopped:return AvoidanceCommand(0,0,'STOP','Sonar stop latched; restart after inspection')
        if command.throttle<=0:return command
        if distance_cm is None and clear_no_echo:
            return AvoidanceCommand(min(command.throttle, NO_ECHO_THROTTLE), command.steering_deg,
                                    command.state, 'No echo; proceeding at limited throttle')
        if distance_cm is None or not math.isfinite(distance_cm) or not 2<=distance_cm<=400:
            self.stopped=True
            return AvoidanceCommand(0,0,'STOP','No fresh ultrasonic echo')
        reason = sonar_stop_reason(distance_cm)
        if reason:
            self.stopped = True
            return AvoidanceCommand(0, 0, 'STOP', reason)
        return command
