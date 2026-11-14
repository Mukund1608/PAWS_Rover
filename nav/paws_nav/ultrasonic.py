"""Front sonar overrides camera decisions; no GPS needed. One sensor cannot see sides."""
import math
import time
from paws_nav.obstacle_avoidance import AvoidanceCommand

class SonarAvoider:
    def __init__(self,clock=time.monotonic):
        self.clock=clock
        self.turn_started=None
        self.stopped=False
    def update(self,command,distance_cm):
        if self.stopped:return AvoidanceCommand(0,0,'STOP','Sonar stop latched; restart after inspection')
        if command.throttle<=0:return command
        if distance_cm is None or not math.isfinite(distance_cm) or not 2<=distance_cm<=400:
            self.stopped=True
            return AvoidanceCommand(0,0,'STOP','No fresh ultrasonic echo')
        if distance_cm<40:
            self.stopped=True
            return AvoidanceCommand(0,0,'STOP','Ultrasonic obstacle within 40cm')
        if distance_cm<90 and self.turn_started is None:self.turn_started=self.clock()
        if self.turn_started is not None:
            if self.clock()-self.turn_started>3:
                self.stopped=True
                return AvoidanceCommand(0,0,'STOP','Obstacle did not clear within 3 seconds')
            if distance_cm>120:self.turn_started=None
            else:
                # Respect the camera's chosen gap; sonar cannot tell left from right.
                steer=command.steering_deg if command.state=='AVOIDING' else 21
                return AvoidanceCommand(min(command.throttle,.05),steer,'AVOIDING','Sonar: slow arc through camera gap; supervise side clearance')
        return command
