"""Radius-only lawnmower search with IMU yaw feedback and estimated distance.

Coordinates are local: +Y is the rover's nose when Start is pressed, +X right.
The route covers an inscribed square; the requested circle is a planning limit,
not a guaranteed physical fence when distance is dead reckoned.
"""
import math
import time
from paws_nav.detour import DetourCourse, DetourSettings, FOLLOW, wrap_deg
from paws_nav.lawnmower import generate_lawnmower_path
from paws_nav.heading_controller import compute_ackermann_command
from paws_nav.obstacle_avoidance import AvoidanceCommand
from paws_nav.ultrasonic import FORWARD_SONAR_STOP_CM, SonarAvoider, fresh_no_echo, sonar_stop_reason

def make_plan(radius, *, heading_trial=False, demo_route=False):
    if demo_route:
        return dict(radius=8., spacing=2, points=[[0., 7.]])
    if isinstance(radius,bool):raise ValueError('Radius must be a number')
    radius=float(radius)
    if not math.isfinite(radius) or not 3<=radius<=20:raise ValueError('Search radius must be 3–20 metres')
    if heading_trial:
        return dict(radius=5., spacing=2, points=[[2.5, 0.]])
    half=radius/math.sqrt(2)*.85 # leave a planning margin for curved turns
    spacing = 2*half/max(1, round(half))
    points=generate_lawnmower_path([(-half,-half),(half,-half),(half,half),(-half,half)],spacing).tolist()
    return dict(radius=radius,spacing=2,points=points)

class AutoSearch:
    def __init__(self,clock=time.monotonic,speed_mps=.3,wheelbase_m=.3,wheel_angle_deg=20,require_obstacles=True,require_imu=True,heading_trial=False,chassis=None):
        self.chassis = chassis
        if not .05<=speed_mps<=1 or not .1<=wheelbase_m<=1 or not 5<=wheel_angle_deg<=40:
            raise ValueError('Invalid speed/wheelbase/steering calibration')
        self.require_obstacles=require_obstacles;self.require_imu=require_imu;self.heading_trial=heading_trial
        self.clock=clock;self.speed=speed_mps;self.wheelbase=wheelbase_m;self.wheel_angle=wheel_angle_deg
        self.active=False;self.reason='Ready to preview';self.plan=make_plan(5, heading_trial=self.heading_trial)
        self.x=self.y=self.yaw=0.;self.index=0;self.previous=(0.,0.)
        self.heading_source='IMU' if require_imu else 'Estimated steering/time';self.last_frame=None;self.dog_hits=0;self.cat_hits=0;self.sighting=None
        self.avoidance='CLEAR';self.target_yaw=None
        self.detour = None
    def stop(self,reason='Operator stopped'):
        self.active=False;self.reason=reason;self.previous=(0.,0.)
        return 0.,0.
    def start(self,radius,sensors,*,demo_route=False):
        self.check(sensors)
        self.plan=make_plan(radius, heading_trial=self.heading_trial, demo_route=demo_route);self.x=self.y=self.yaw=0.;self.index=0
        self.yaw_origin=sensors['yaw_deg'] if self.require_imu else 0.;self.previous=(0.,0.)
        self.started=self.last_tick=self.progress_at=self.clock();self.best=float('inf')
        self.sonar=SonarAvoider(clock=self.clock)
        self.detour = None
        self.demo_route = demo_route
        self.pet_approach = None
        self.pet_capture = None
        self.row_turn = None
        self.row_turn_zero_s = 0.
        self.avoidance = 'CLEAR'
        self.rejoined = False
        self.heading_hold_since=None;self.active=True;self.target_yaw=None;self.reason='Searching';self.dog_hits=0;self.cat_hits=0;self.sighting=None;self.last_frame=None
    def check(self,s,*,detouring=False):
        if not s.get('connected'):raise ValueError('ESP32 is not connected')
        if self.require_imu and (not s.get('imu_ready') or not isinstance(s.get('yaw_deg'),(int,float)) or not math.isfinite(s['yaw_deg'])):
            raise ValueError('Keep rover still until BMI270 calibration completes')
        if not self.require_obstacles:return
        d=s.get('sonar_cm')
        reason = sonar_stop_reason(d)
        if reason and not detouring:
            raise ValueError(reason)
        if fresh_no_echo(s):
            return
        if not isinstance(d, (int, float)) or not 2 <= d <= 400:
            raise ValueError('Front sonar data unavailable')
        if not s.get('vision_ready'):
            raise ValueError('Fresh camera data required for pet detection')
    reverse_recovery = DetourSettings.reverse_recovery

    def step_detour(self, sensors, now, dt, travel, bearing=None):
        if self.chassis and bearing is not None and self.detour is not None and self.detour_leg != self.index:
            self.detour = None
        if self.detour is None:
            distance = DetourCourse.sonar_range(sensors)
            settings = DetourSettings(speed_mps=self.speed, chassis=self.chassis,
                                      reverse_recovery=self.reverse_recovery)
            if (distance is None or bearing is None
                    or abs(wrap_deg(bearing - self.yaw)) > 10
                    or not sensors.get('vision_ready')):
                return None
            candidate = DetourCourse(settings, waypoint_leg=True)
            if not self.chassis:
                _, ahead, ground_sides = candidate.obstacle_evidence(sensors, distance)
                if not ahead or (distance > settings.trigger_cm and not ground_sides):
                    return None
            self.detour = candidate
            self.detour_started = now
            self.detour_leg = self.index
            start = self.plan['points'][self.index-1] if self.index else (0., 0.)
            end = self.plan['points'][self.index]
            leg = math.atan2(end[0]-start[0], end[1]-start[1])
            self.detour.origin = self.yaw_origin + math.degrees(leg)
            self.detour.x = (self.x-start[0])*math.cos(leg) - (self.y-start[1])*math.sin(leg)
            dt = 0.
        course = self.detour
        reason, steering, phase = course.step(sensors, now - self.detour_started, dt, moving=travel > 0)
        if reason:
            self.avoidance = 'STOP'
            return self.stop(reason)
        if course.waiting_since is not None:
            self.avoidance = 'WAIT'
            self.reason = phase
            self.previous = (0., 0.)
            return self.previous
        if course.phase == FOLLOW:
            if course.detours:
                self.rejoined = True
                self.detour = None
                self.progress_at = now
                self.best = float('inf')
                self.avoidance = 'CLEAR'
                self.reason = 'Rejoined search line; resuming waypoint'
                self.previous = (.12, steering)
                return self.previous
            if self.chassis and not course.near_count:
                return None
            if not course.near_count:
                self.detour = None
                return None
            reason = sonar_stop_reason(sensors.get('sonar_cm'))
            if reason:
                self.avoidance = 'STOP'
                return self.stop(reason)
        self.avoidance = course.phase.upper()
        self.reason = phase
        self.previous = (course.recovery_command(.12), steering)
        return self.previous

    def step_row_turn(self, sensors, now, dt):
        direction, target, radius, started = self.row_turn
        error = wrap_deg(target-self.yaw)
        if abs(error) <= 4:
            self.index += 1
            self.row_turn = self.detour = None
            self.progress_at, self.best = now, float('inf')
            self.previous = (0., 0.)
            self.reason = 'Row turn complete'
            return self.previous
        if now-started > math.pi*radius/self.speed + 5:
            return self.stop('Stopped: gyro-controlled row turn did not complete')
        rates = sensors.get('gyro_dps')
        if self.previous[0] > 0 and isinstance(rates, (list, tuple)) and len(rates) == 3 and all(v == 0 for v in rates):
            self.row_turn_zero_s += dt
            if self.row_turn_zero_s >= .8:
                return self.stop('Stopped: gyro frozen during row turn')
        else:
            self.row_turn_zero_s = 0.
        if not sensors.get('vision_ready'):
            return self.stop('Stopped: fresh camera required during row turn')
        distance = DetourCourse.sonar_range(sensors)
        if distance is not None and distance <= FORWARD_SONAR_STOP_CM:
            return self.stop('Stopped: front obstacle during row turn')
        course = self.detour
        course.x, course.y, course.yaw = self.x, self.y, self.yaw
        course.ground_for_rejoin(sensors, now)
        if distance is not None:
            course.planner.sonar((self.x,self.y,self.yaw), distance/100, now)
        curvature = direction/radius
        if direction*error < 0 and abs(error) < 90:
            return self.stop('Stopped: row turn overshot its gyro target')
        self.avoidance = 'TURN'
        self.target_yaw = target
        if not course.planner.arc_clear((self.x,self.y,self.yaw), now, curvature,
                                        self.speed, now-course.mask_stamp):
            self.reason = 'Waiting for verified row-turn clearance'
            self.previous = (0., 0.)
        else:
            self.reason = 'Gyro-controlled row turn'
            body_radius = self.chassis.left_radius_m if direction < 0 else self.chassis.right_radius_m
            self.previous = (.12, 30*body_radius*curvature)
        return self.previous

    def approach_pet(self, sensors, now):
        animal, confidence, started, x, y, heading = self.pet_approach
        geometry = sensors.get('pet_geometry', {}).get(animal) if sensors.get('vision_ready') else None
        score = sensors.get(animal + '_confidence', 0)
        photo = sensors.get('sighting_jpeg')
        if geometry and score >= .5 and photo:
            self.pet_capture = (self.snapshot(), photo)
        if not geometry or score < .5:
            reason = 'pet left view'
        elif geometry[1] >= .78:
            reason = 'pet reached the camera stopping cue'
        elif not .35 <= geometry[0] <= .65:
            reason = 'pet moved away from the driving line'
        elif math.hypot(self.x-x, self.y-y) >= 1. or now-started >= 2.:
            reason = 'short approach limit reached'
        elif (sonar_stop_reason(sensors.get('sonar_cm'))
              or any(o.closeness >= .6 and o.left_deg <= 12 and o.right_deg >= -12
                     for o in sensors.get('obstacles', ()))):
            reason = 'forward clearance limit reached'
        else:
            self.reason = 'Approaching confirmed pet'
            self.previous = compute_ackermann_command(self.yaw, heading, base_throttle=.12, kp=4, max_steering_deg=15)
            return self.previous
        self.sighting = animal, max(confidence, score)
        return self.stop(f'{animal.title()} found - stopped: {reason}')

    def step(self,sensors):
        if not self.active:return 0.,0.
        try:
            self.check(sensors, detouring=self.detour is not None)
            now=self.clock();dt=now-self.last_tick;self.last_tick=now
            if not 0<=dt<=.5 or now-self.started>(15 if self.heading_trial else 3600):raise ValueError('Control timing or mission time limit')
            travel=self.speed*self.previous[0]/.12*dt if self.previous[0] >= .12 else 0.
            if self.detour and self.detour.recovery is not None and (sensors.get("motor") or (0,))[0] < 0:
                travel = -self.speed * dt
            if self.require_imu:
                self.yaw=(sensors['yaw_deg']-self.yaw_origin+180)%360-180
            else:
                wheel_radians=math.radians(self.previous[1]/30*self.wheel_angle)
                self.yaw=(self.yaw+math.degrees(travel/self.wheelbase*math.tan(wheel_radians))+180)%360-180
            self.x+=travel*math.sin(math.radians(self.yaw));self.y+=travel*math.cos(math.radians(self.yaw))
            if math.hypot(self.x,self.y)>self.plan['radius']:raise ValueError('Estimated radius boundary reached')
            if self.pet_approach is not None:
                return self.approach_pet(sensors, now)
            if not sensors.get('vision_ready'):
                self.dog_hits = self.cat_hits = 0
            frame=sensors.get('frame_id')
            if sensors.get('vision_ready') and frame is not None and frame!=self.last_frame:
                self.last_frame=frame
                self.dog_hits=self.dog_hits+1 if sensors.get('dog_confidence',0)>=.6 else 0
                self.cat_hits = self.cat_hits+1 if sensors.get('cat_confidence',0)>=.6 else 0
                if max(self.dog_hits, self.cat_hits) >= 3:
                    animal = 'dog' if self.dog_hits >= self.cat_hits else 'cat'
                    score = sensors[animal + '_confidence']
                    if (self.demo_route and self.rejoined
                            and (self.detour is None or self.detour.phase == FOLLOW)):
                        self.pet_approach = (animal, score, now, self.x, self.y, self.yaw)
                        return self.approach_pet(sensors, now)
                    self.sighting = (animal, score)
                    return self.stop(animal.title() + ' found - stopped for operator')
            if self.row_turn is not None:
                return self.step_row_turn(sensors, now, dt)
            if self.detour is not None and (not self.chassis or self.detour.phase != FOLLOW):
                command = self.step_detour(sensors, now, dt, travel)
                if command is not None:
                    return command
                reason = sonar_stop_reason(sensors.get('sonar_cm'))
                if reason:
                    return self.stop(reason)
            if self.heading_trial:
                bearing = 90.
            else:
                target=self.plan['points'][self.index];distance=math.hypot(target[0]-self.x,target[1]-self.y)
                row_end = (self.chassis and self.require_imu and self.require_obstacles
                           and self.index % 2 == 1 and self.index+2 < len(self.plan['points']))
                if row_end and distance < .15:
                    entry, end = self.plan['points'][self.index+1:self.index+3]
                    start = self.plan['points'][self.index-1]
                    leg = math.atan2(target[0]-start[0], target[1]-start[1])
                    across = (entry[0]-target[0])*math.cos(leg)-(entry[1]-target[1])*math.sin(leg)
                    direction = 1 if across > 0 else -1
                    minimum = self.chassis.right_radius_m if direction > 0 else self.chassis.left_radius_m
                    radius = abs(across)/2
                    if radius < minimum:
                        return self.stop('Stopped: next search row is too close for a forward U-turn')
                    next_yaw = math.degrees(math.atan2(end[0]-entry[0], end[1]-entry[1]))
                    self.row_turn = direction, next_yaw, radius, now
                    self.detour = DetourCourse(DetourSettings(chassis=self.chassis, speed_mps=self.speed))
                    self.detour.collecting_approach = True
                    self.row_turn_zero_s = 0.
                    return self.step_row_turn(sensors, now, dt)
                if distance<(.15 if row_end else .7):
                    self.index+=1;self.progress_at=now;self.best=float('inf')
                    if self.index>=len(self.plan['points']):return self.stop('Search route complete; position estimated')
                    target=self.plan['points'][self.index];distance=math.hypot(target[0]-self.x,target[1]-self.y)
                if distance<self.best-.1:self.best=distance;self.progress_at=now
                if now-self.progress_at>25:raise ValueError('No route progress; inspect steering or obstruction')
                bearing=math.degrees(math.atan2(target[0]-self.x,target[1]-self.y))
            self.target_yaw=bearing
            if self.require_obstacles and self.require_imu and not self.heading_trial:
                command = self.step_detour(sensors, now, dt, travel, bearing)
                if command is not None:
                    return command
            throttle,steer=compute_ackermann_command(self.yaw,bearing,base_throttle=.12,kp=4,max_steering_deg=30)
            cmd=AvoidanceCommand(throttle,steer,'CLEAR','Following estimated route without heading feedback' if not self.require_imu else 'Following lawnmower route with IMU heading correction')
            if self.require_obstacles:
                cmd = self.sonar.update(cmd, sensors['sonar_cm'], clear_no_echo=fresh_no_echo(sensors))
            self.avoidance=cmd.state;self.reason=cmd.reason
            if cmd.state=='STOP':return self.stop(cmd.reason)
            if self.heading_trial:
                error = abs((bearing - self.yaw + 180) % 360 - 180)
                if error > 6 or cmd.state != 'CLEAR' or cmd.throttle < .12:
                    self.heading_hold_since = None
                elif self.heading_hold_since is None:
                    self.heading_hold_since = now
                elif now - self.heading_hold_since >= 2:
                    self.index = len(self.plan['points'])
                    return self.stop('Heading trial passed: held 90 degrees for 2 seconds')
            self.previous=(cmd.throttle,cmd.steering_deg)
            return self.previous
        except (ValueError,TypeError,KeyError) as e:
            if self.pet_approach is not None:
                self.sighting = self.pet_approach[:2]
            return self.stop(str(e))
    def snapshot(self):
        return dict(active=self.active,reason=self.reason,plan=self.plan,position=[self.x,self.y],yaw=self.yaw,
                    waypoint=self.index,target_yaw=self.target_yaw,heading_source=self.heading_source,distance_source='Estimated speed',
                    avoidance=self.avoidance,dog_confirmations=self.dog_hits)

