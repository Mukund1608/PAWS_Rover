"""Front sonar overrides camera decisions; no GPS needed. One sensor cannot see sides."""
import math
import time
from paws_nav.obstacle_avoidance import AvoidanceCommand, AvoidanceParams

NO_ECHO_THROTTLE = .12


def straight_path_obstructed(obstacles, steering_deg=0.):
    params = AvoidanceParams()
    limit = params.corridor_half_width_deg + params.safety_margin_deg
    left = min(0., steering_deg) - limit
    right = max(0., steering_deg) + limit
    return any(obstacle.left_deg <= right and obstacle.right_deg >= left
               for obstacle in obstacles)


def clear_camera_with_no_echo(sensors, *, straight=False, steering_deg=0.):
    obstacles = sensors.get('obstacles')
    return (sensors.get('sonar_state') == 'no_echo' and sensors.get('vision_ready')
            and obstacles is not None
            and (not straight_path_obstructed(obstacles, steering_deg) if straight else not obstacles))


class SonarAvoider:
    def __init__(self,clock=time.monotonic):
        self.clock=clock
        self.stopped=False
    def update(self,command,distance_cm,*,clear_no_echo=False):
        if self.stopped:return AvoidanceCommand(0,0,'STOP','Sonar stop latched; restart after inspection')
        if command.throttle<=0:return command
        if distance_cm is None and clear_no_echo:
            return AvoidanceCommand(min(command.throttle, NO_ECHO_THROTTLE), command.steering_deg,
                                    command.state, 'No echo; proceeding slowly with clear camera')
        if distance_cm is None or not math.isfinite(distance_cm) or not 2<=distance_cm<=400:
            self.stopped=True
            return AvoidanceCommand(0,0,'STOP','No fresh ultrasonic echo')
        if distance_cm<40:
            self.stopped=True
            return AvoidanceCommand(0,0,'STOP','Ultrasonic obstacle within 40cm')
        if distance_cm < 90:
            self.stopped = True
            return AvoidanceCommand(0, 0, 'STOP', 'Sonar obstacle within 90 cm; inspect path')
        return command
