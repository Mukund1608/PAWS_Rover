"""Radius-only lawnmower search with IMU yaw feedback and estimated distance.

Coordinates are local: +Y is the rover's nose when Start is pressed, +X right.
The route covers an inscribed square; the requested circle is a planning limit,
not a guaranteed physical fence when distance is dead reckoned.
"""
import math
import time
from paws_nav.lawnmower import generate_lawnmower_path
from paws_nav.heading_controller import compute_ackermann_command
from paws_nav.obstacle_avoidance import AvoidanceCommand,ObstacleAvoider,AvoidanceParams
from paws_nav.ultrasonic import SonarAvoider,clear_camera_with_no_echo

def make_plan(radius, *, heading_trial=False):
    if isinstance(radius,bool):raise ValueError('Radius must be a number')
    radius=float(radius)
    if not math.isfinite(radius) or not 3<=radius<=20:raise ValueError('Search radius must be 3–20 metres')
    if heading_trial:
        return dict(radius=5., spacing=2, points=[[2.5, 0.]])
    half=radius/math.sqrt(2)*.85 # leave a planning margin for curved turns
    points=generate_lawnmower_path([(-half,-half),(half,-half),(half,half),(-half,half)],2).tolist()
    return dict(radius=radius,spacing=2,points=points)

class AutoSearch:
    def __init__(self,clock=time.monotonic,speed_mps=.3,wheelbase_m=.3,wheel_angle_deg=20,require_obstacles=True,require_imu=True,heading_trial=False):
        if not .05<=speed_mps<=1 or not .1<=wheelbase_m<=1 or not 5<=wheel_angle_deg<=40:
            raise ValueError('Invalid speed/wheelbase/steering calibration')
        self.require_obstacles=require_obstacles;self.require_imu=require_imu;self.heading_trial=heading_trial
        self.clock=clock;self.speed=speed_mps;self.wheelbase=wheelbase_m;self.wheel_angle=wheel_angle_deg
        self.active=False;self.reason='Ready to preview';self.plan=make_plan(5, heading_trial=self.heading_trial)
        self.x=self.y=self.yaw=0.;self.index=0;self.previous=(0.,0.)
        self.heading_source='IMU' if require_imu else 'Estimated steering/time';self.last_frame=None;self.dog_hits=0;self.cat_hits=0;self.sighting=None
        self.avoidance='CLEAR';self.target_yaw=None
    def stop(self,reason='Operator stopped'):
        self.active=False;self.reason=reason;self.previous=(0.,0.)
        return 0.,0.
    def start(self,radius,sensors):
        self.check(sensors)
        self.plan=make_plan(radius, heading_trial=self.heading_trial);self.x=self.y=self.yaw=0.;self.index=0
        self.yaw_origin=sensors['yaw_deg'] if self.require_imu else 0.;self.previous=(0.,0.)
        self.started=self.last_tick=self.progress_at=self.clock();self.best=float('inf')
        self.sonar=SonarAvoider(clock=self.clock)
        self.vision=ObstacleAvoider(AvoidanceParams(cruise_throttle=.12),clock=self.clock)
        self.heading_hold_since=None;self.active=True;self.target_yaw=None;self.reason='Searching';self.dog_hits=0;self.cat_hits=0;self.sighting=None;self.last_frame=None
    def check(self,s,*,starting=True):
        if not s.get('connected'):raise ValueError('ESP32 is not connected')
        if self.require_imu and (not s.get('imu_ready') or not isinstance(s.get('yaw_deg'),(int,float)) or not math.isfinite(s['yaw_deg'])):
            raise ValueError('Keep rover still until BMI270 calibration completes')
        if not self.require_obstacles:return
        d=s.get('sonar_cm')
        if not (s.get('sonar_state') == 'no_echo' and (not starting or clear_camera_with_no_echo(s, straight=True))) and (not isinstance(d,(int,float)) or not math.isfinite(d) or not 40<=d<=400):
            if s.get('sonar_state') == 'no_echo':
                raise ValueError('No sonar echo and camera path is not clear')
            raise ValueError('Front sonar is unavailable or an obstacle is too close')
        if not s.get('vision_ready'):raise ValueError('Fresh camera obstacle detection required')
    def step(self,sensors):
        if not self.active:return 0.,0.
        try:
            self.check(sensors, starting=False)
            now=self.clock();dt=now-self.last_tick;self.last_tick=now
            if not 0<=dt<=.5 or now-self.started>(15 if self.heading_trial else 3600):raise ValueError('Control timing or mission time limit')
            travel=self.speed*self.previous[0]/.12*dt if self.previous[0] >= .12 else 0.
            if self.require_imu:
                self.yaw=(sensors['yaw_deg']-self.yaw_origin+180)%360-180
            else:
                wheel_radians=math.radians(self.previous[1]/30*self.wheel_angle)
                self.yaw=(self.yaw+math.degrees(travel/self.wheelbase*math.tan(wheel_radians))+180)%360-180
            self.x+=travel*math.sin(math.radians(self.yaw));self.y+=travel*math.cos(math.radians(self.yaw))
            if math.hypot(self.x,self.y)>self.plan['radius']:raise ValueError('Estimated radius boundary reached')
            if not sensors.get('vision_ready'):
                self.dog_hits = self.cat_hits = 0
            frame=sensors.get('frame_id')
            if sensors.get('vision_ready') and frame is not None and frame!=self.last_frame:
                self.last_frame=frame
                self.dog_hits=self.dog_hits+1 if sensors.get('dog_confidence',0)>=.6 else 0
                self.cat_hits = self.cat_hits+1 if sensors.get('cat_confidence',0)>=.6 else 0
                if max(self.dog_hits, self.cat_hits) >= 3:
                    animal = 'dog' if self.dog_hits >= self.cat_hits else 'cat'
                    self.sighting = (animal, sensors[animal + '_confidence'])
                    return self.stop(animal.title() + ' found - stopped for operator')
            if self.heading_trial:
                bearing = 90.
            else:
                target=self.plan['points'][self.index];distance=math.hypot(target[0]-self.x,target[1]-self.y)
                if distance<.7:
                    self.index+=1;self.progress_at=now;self.best=float('inf')
                    if self.index>=len(self.plan['points']):return self.stop('Search route complete; position estimated')
                    target=self.plan['points'][self.index];distance=math.hypot(target[0]-self.x,target[1]-self.y)
                if distance<self.best-.1:self.best=distance;self.progress_at=now
                if now-self.progress_at>25:raise ValueError('No route progress; inspect steering or obstruction')
                bearing=math.degrees(math.atan2(target[0]-self.x,target[1]-self.y))
            self.target_yaw=bearing
            throttle,steer=compute_ackermann_command(self.yaw,bearing,base_throttle=.12,kp=4,max_steering_deg=30)
            cmd=AvoidanceCommand(throttle,steer,'CLEAR','Following estimated route without heading feedback' if not self.require_imu else 'Following lawnmower route with IMU heading correction')
            if self.require_obstacles:
                camera=self.vision.update(sensors.get('obstacles',[]))
                if camera.state == 'AVOIDING' and camera.throttle < .12:
                    return self.stop('Camera obstacle requires a maneuver below the calibrated drive speed')
                if camera.state!='CLEAR':cmd=camera
                cmd=self.sonar.update(cmd,sensors['sonar_cm'],clear_no_echo=clear_camera_with_no_echo(sensors, straight=True, steering_deg=cmd.steering_deg))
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
        except (ValueError,TypeError,KeyError) as e:return self.stop(str(e))
    def snapshot(self):
        return dict(active=self.active,reason=self.reason,plan=self.plan,position=[self.x,self.y],yaw=self.yaw,
                    waypoint=self.index,target_yaw=self.target_yaw,heading_source=self.heading_source,distance_source='Estimated speed',
                    avoidance=self.avoidance,dog_confirmations=self.dog_hits)

