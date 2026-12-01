"""Front sonar overrides camera decisions; no GPS needed. One sensor cannot see sides.

Sonar and camera together (used by the dashboard straight, avoid and pet tests):
the camera says WHAT and roughly WHICH WAY; the sonar says HOW FAR, but only straight
ahead (one narrow beam). So a camera obstacle in the rover's path counts only when the
sonar says it is near. An object the camera sees but the sonar does not read as near is
far away and is ignored. With no echo the camera's rough distance proxy ('closeness') is
the fallback. Thresholds live in THRESHOLDS and can be set with rover_dashboard flags.
"""
import math
import time
from dataclasses import dataclass, replace
from typing import List, Optional
from paws_nav.obstacle_avoidance import AvoidanceCommand, AvoidanceParams

NO_ECHO_THROTTLE = .12
SONAR_MIN_CM = 2.
SONAR_MAX_CM = 400.
BACKSTOP_CM = 50.  # the dashboard tests' own stop for anything the sonar sees, camera or not


@dataclass
class FusionThresholds:
    react_cm: float = 120.  # a camera obstacle in the path counts once the sonar reads it this near
    pet_stop_cm: float = 100.  # the pet test stops on a pet this near
    stop_cm: float = 60.  # an obstacle this near is too close to swerve around: stop

    def validate(self):
        if not BACKSTOP_CM <= self.stop_cm < self.react_cm <= SONAR_MAX_CM:
            raise ValueError(f'Need {BACKSTOP_CM:.0f} <= stop_cm < react_cm <= {SONAR_MAX_CM:.0f}')
        if not BACKSTOP_CM <= self.pet_stop_cm <= SONAR_MAX_CM:
            raise ValueError(f'pet_stop_cm must be {BACKSTOP_CM:.0f}-{SONAR_MAX_CM:.0f}')


THRESHOLDS = FusionThresholds()


def configure_thresholds(react_cm=None, pet_stop_cm=None, stop_cm=None):
    """Change the shared thresholds (command-line flags). Nothing changes if invalid."""
    new = replace(THRESHOLDS,
                  react_cm=THRESHOLDS.react_cm if react_cm is None else float(react_cm),
                  pet_stop_cm=THRESHOLDS.pet_stop_cm if pet_stop_cm is None else float(pet_stop_cm),
                  stop_cm=THRESHOLDS.stop_cm if stop_cm is None else float(stop_cm))
    new.validate()
    THRESHOLDS.react_cm, THRESHOLDS.pet_stop_cm, THRESHOLDS.stop_cm = new.react_cm, new.pet_stop_cm, new.stop_cm
    return THRESHOLDS


def obstacle_in_path(obstacle, steering_deg=0.):
    params = AvoidanceParams()
    limit = params.corridor_half_width_deg + params.safety_margin_deg
    left = min(0., steering_deg) - limit
    right = max(0., steering_deg) + limit
    return obstacle.left_deg <= right and obstacle.right_deg >= left


def straight_path_obstructed(obstacles, steering_deg=0.):
    return any(obstacle_in_path(obstacle, steering_deg) for obstacle in obstacles)


def clear_camera_with_no_echo(sensors, *, straight=False, steering_deg=0., obstacles=None):
    """No sonar echo is acceptable only while the camera sees a clear path.

    `obstacles` replaces the raw camera list (the tests pass the fused list, with far
    objects already dropped)."""
    if obstacles is None:
        obstacles = sensors.get('obstacles')
    return (sensors.get('sonar_state') == 'no_echo' and sensors.get('vision_ready')
            and obstacles is not None
            and (not straight_path_obstructed(obstacles, steering_deg) if straight else not obstacles))


def sonar_range_cm(sensors):
    """The sonar distance in cm, or None when there is no usable reading (no echo,
    unavailable, or out of range)."""
    if sensors.get('sonar_state') == 'no_echo':
        return None
    distance = sensors.get('sonar_cm')
    if isinstance(distance, bool) or not isinstance(distance, (int, float)) or not math.isfinite(distance):
        return None
    return float(distance) if SONAR_MIN_CM <= distance <= SONAR_MAX_CM else None


def range_closeness(range_cm, params, thresholds=None):
    """The camera 'closeness' that ObstacleAvoider would need to react the way we want
    at this sonar range: just reacting at react_cm, STOP at stop_cm or nearer."""
    t = thresholds or THRESHOLDS
    if range_cm <= t.stop_cm:
        return params.near_stop
    fraction = (t.react_cm - range_cm) / (t.react_cm - t.stop_cm)
    return min(params.near_start + fraction * (params.near_stop - params.near_start), params.near_stop - .001)


@dataclass(frozen=True)
class Fusion:
    obstacles: List  # what the straight check and ObstacleAvoider should react to
    range_cm: Optional[float]  # sonar reading used, None = no usable reading
    ignored: int  # camera obstacles in the path dropped because they are far


def fuse_obstacles(sensors, obstacles, *, params=None, thresholds=None):
    """Camera obstacles that matter right now, given the sonar.

    In the path: kept only if the sonar reads <= react_cm (its closeness is then replaced
    by one derived from the sonar range, which the camera proxy cannot match). With no
    sonar reading the camera's own closeness decides. Beside the path: unchanged, but
    low-closeness ones are dropped, as ObstacleAvoider would."""
    params = params or AvoidanceParams()
    t = thresholds or THRESHOLDS
    distance = sonar_range_cm(sensors)
    kept, ignored = [], 0
    for obstacle in obstacles:
        if obstacle_in_path(obstacle):
            if distance is None:
                if obstacle.closeness >= params.near_start:
                    kept.append(obstacle)
                else:
                    ignored += 1
            elif distance <= t.react_cm:
                kept.append(replace(obstacle, closeness=range_closeness(distance, params, t)))
            else:
                ignored += 1
        elif obstacle.closeness >= params.near_start:
            kept.append(obstacle)
    return Fusion(kept, distance, ignored)


def pet_close_enough(sensors, *, params=None, thresholds=None):
    """Whether a detected pet is near enough for the pet test to stop, and why.

    Returns a short text like '85 cm' when it should stop, or None to keep driving."""
    params = params or AvoidanceParams()
    t = thresholds or THRESHOLDS
    distance = sonar_range_cm(sensors)
    closeness = sensors.get('pet_closeness')
    if distance is not None and distance <= t.pet_stop_cm:
        return f'{distance:.0f} cm'
    if closeness is not None and closeness >= params.near_stop:
        return 'very close by camera'
    if distance is None and (closeness is None or closeness >= params.near_start):
        return 'no sonar echo, camera says close'
    return None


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
