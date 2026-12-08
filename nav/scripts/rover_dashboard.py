"""Demo by default; --hardware enables real Pi camera/ESP32. Never auto-starts motors."""
import argparse
import json
import math
import os
import secrets
import sys
import threading
import time
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlsplit
from urllib.request import urlopen
NAV=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(NAV))
from paws_nav.local_planner import Chassis
from paws_nav.auto_search import AutoSearch, make_plan
from paws_nav.detour import DetourCourse, DetourSettings
from paws_nav.rover_limits import MAX_STEERING_DEG, MAX_THROTTLE, MIN_FORWARD_SONAR_CM
from auto_io import DemoIO,HardwareIO
from battery_telemetry import BatteryTelemetry
from sightings import Sightings

from dashboard_tests import DashboardTests, DRIVE_TEST_THROTTLE, manual_throttle
from paws_nav.ultrasonic import fresh_no_echo, path_obstacle, sonar_stop_reason

MANUAL_REVERSE_LIMIT = 0.20
WATER_PULSE_S = .4
NEUTRAL_SETTLE_S = .6

class Runtime(DashboardTests):
    def __init__(self,io,*,manual_without_sonar=False,imu_only_auto=False,open_loop_auto=False,obstacle_avoidance=False,battery=None,sightings=None,avoid_params=None,**calibration):
        self.test_name = None
        self.test_result = "Select a test."
        self.avoid_params = dict(avoid_params or {})  # route_m, trigger_cm, stop_cm for the avoid test
        if calibration.get('chassis') is not None:
            self.avoid_params['chassis'] = calibration['chassis']
        self.test_log_dir = NAV / 'test_runs'  # run records; only real-rover runs are written
        self.battery = battery
        self.sightings = sightings
        self.sighting_status = None
        self.sighting_latched = False
        self.sighting_clear_frames = 0
        self.sighting_last_frame = None
        self.shutdown_requested = False
        self.search_demo = False
        self.water_wait_until = None
        self.water_pulse_until = None
        self.manual_without_sonar=manual_without_sonar;self.imu_only_auto=imu_only_auto;self.open_loop_auto=open_loop_auto
        self.obstacle_avoidance=obstacle_avoidance
        self.io=io;self.auto=AutoSearch(require_obstacles=obstacle_avoidance or not (imu_only_auto or open_loop_auto),require_imu=not open_loop_auto,**calibration);self.lock=threading.RLock()
        self.token=secrets.token_urlsafe(24);self.owner=None;self.lease=0.;self.mode='off'
        self.pump_owner=None;self.pump_lease=0.;self.pump_requested=False
        self.manual=(0.,0.);self.sensors={};self.running=True;self.manual_feedback=None
        self.previous_manual_throttle = 0.0
        threading.Thread(target=self.run,daemon=True).start()
    def stop(self,reason='Operator stopped'):
        self.water_wait_until = self.water_pulse_until = None
        was_test = self.mode == "test"
        if was_test:
            self.test_result = reason
        self.pump_requested=False;self.pump_owner=None
        if hasattr(self.io,'pump'):
            try:self.io.pump(False)
            except Exception:pass
        self.auto.stop(reason);self.mode='off';self.owner=None;self.manual=(0.,0.)
        self.previous_manual_throttle = 0.0
        try:
            self.io.send(0,0)
        finally:
            self.update_ground_vision()
            if was_test:
                self.end_test_log(reason)
    def command(self,data):
        with self.lock:
            action=data.get('action');owner=data.get('owner')
            if not isinstance(owner,str) or not 8<=len(owner)<=80:raise ValueError('Reload the dashboard')
            if self.shutdown_requested and action != 'stop':
                raise ValueError('Shutdown requested')
            if action == 'shutdown':
                if self.mode != 'off' or self.pump_requested or self.sensors.get('motor') not in ([0, 0], (0, 0)):
                    raise ValueError('Stop the rover and release the pump before shutting down')
                if self.battery is None:
                    raise ValueError('Shutdown requires the rover power board')
                self.battery.request_shutdown()
                self.shutdown_requested = True
                return
            if action=='pump':
                on=data.get('on')
                if type(on) is not bool:raise ValueError('Pump command must be boolean')
                if on and (self.mode!='off' or not self.sensors.get('connected')):raise ValueError('Stop rover and connect ESP before using pump')
                if on and self.pump_owner not in (None,owner):raise ValueError('Pump controlled by another browser')
                if not hasattr(self.io,'pump'):raise ValueError('Pump is hardware-only')
                self.io.pump(on);self.pump_requested=on;self.pump_owner=owner if on else None;self.pump_lease=time.monotonic();return
            if action=='stop':self.stop();return
            if action=='preview':
                if self.mode!='off':raise ValueError('Stop before changing route')
                self.auto.plan=make_plan(data.get('radius'), heading_trial=self.auto.heading_trial, demo_route=data.get('demo_route') is True);return
            if action=='inject':
                if not self.io.demo:raise ValueError('Simulated sensors are demo-only')
                if data.get('value') not in ('clear','sonar','camera','dog','lost'):raise ValueError('Invalid demo event')
                self.io.inject=data['value'];return
            if self.owner is not None and owner!=self.owner:raise ValueError('Another browser has control')
            if self.pump_requested and action in ('start','manual','test'):raise ValueError('Release pump before driving')
            if action == 'test':
                name = data.get('test')
                if self.mode != 'off' or name not in ('preflight', 'straight', 'pet', 'avoid'):
                    raise ValueError('Stop the rover and select a test')
                self.mode = 'test'
                self.owner = owner
                self.lease = self.test_started = time.monotonic()
                self.begin_test(name)
                return
            if action=='start':
                if self.mode!='off':raise ValueError('Stop before starting a new search')
                self.sighting_status = None
                demo_route = data.get('demo_route') is True
                if demo_route and (not self.auto.require_obstacles or not self.auto.require_imu or self.auto.heading_trial):
                    raise ValueError('The full search demo requires normal obstacle avoidance and gyro heading')
                self.auto.start(data.get('radius'), self.sensors, demo_route=demo_route)
                self.search_demo = demo_route
                self.mode='auto';self.owner=owner;self.lease=time.monotonic();return
            if action=='heartbeat':
                if self.owner!=owner or self.mode=='off' or time.monotonic()-self.lease>1:
                    raise ValueError('Control ended; press Start again')
                self.lease=time.monotonic();return
            if action=='manual':
                if self.mode not in ('off','manual'):raise ValueError('Stop the active run before manual control')
                if not self.sensors.get('connected'):raise ValueError('ESP32 disconnected')
                t = float(data.get('throttle', 0))
                s = float(data.get('steering', 0))
                if not (math.isfinite(t) and math.isfinite(s) and abs(t) <= MAX_THROTTLE and abs(s) <= MAX_STEERING_DEG):
                    raise ValueError('Invalid control values')
                t = max(-MANUAL_REVERSE_LIMIT, min(DRIVE_TEST_THROTTLE, t))
                self.mode = 'manual'
                self.owner = owner
                self.manual = (t, s)
                self.lease = time.monotonic()
                self.manual_feedback = {'requested': [t, s], 'reported': None}
                return
            raise ValueError('Unknown action')
    def observe_sighting_clearance(self, sensors):
        if not self.sighting_latched:
            return
        if not sensors.get('vision_ready'):
            self.sighting_clear_frames = 0
            return
        frame = sensors.get('frame_id')
        if frame is None or frame == self.sighting_last_frame:
            return
        self.sighting_last_frame = frame
        confidence = max(sensors.get('dog_confidence', 0), sensors.get('cat_confidence', 0))
        self.sighting_clear_frames = self.sighting_clear_frames + 1 if confidence < .35 else 0
        if self.sighting_clear_frames >= 3:
            self.sighting_latched = False

    def update_ground_vision(self, sensors=None):
        request = getattr(self.io, 'request_ground_vision', None)
        if request is None:
            return
        if sensors is not None and sensors.get('connected'):
            if self.mode == 'auto' and self.auto.active and self.auto.require_obstacles and self.auto.require_imu and not self.auto.heading_trial:
                request(DetourCourse.needs_ground_vision(sensors, self.auto.detour))
                return
            if self.mode == 'test' and self.test_name == 'avoid' and self.detour is not None:
                request(DetourCourse.needs_ground_vision(sensors, self.detour))
                return
        request(False)

    def water_step(self, sensors, now):
        motor = sensors.get('motor')
        if not sensors.get('connected') or (self.water_pulse_until is not None and motor not in ([0, 0], (0, 0))):
            self.stop('Water stopped: ESP32 link lost or drive no longer neutral')
        elif self.water_pulse_until is not None:
            if now >= self.water_pulse_until:
                self.stop('Dog sighting saved; water pulse finished')
        elif now >= self.water_wait_until:
            if motor not in ([0, 0], (0, 0)) or sensors.get('pump_reported') != 0:
                self.stop('Water skipped: neutral drive and pump off were not confirmed')
            else:
                self.io.pump(True)
                self.water_pulse_until = now + WATER_PULSE_S
                self.auto.reason = 'Dispensing water'

    def run(self):
        while self.running:
            try:
                pending_sighting = None
                sensors=self.io.snapshot()
                with self.lock:
                    self.sensors=sensors
                    self.observe_sighting_clearance(sensors)
                    if self.pump_requested and (time.monotonic()-self.pump_lease>.5 or not sensors.get('connected')):
                        self.io.pump(False);self.pump_requested=False;self.pump_owner=None
                    if self.mode!='off' and time.monotonic()-self.lease>1:self.stop('Browser heartbeat lost')
                    command=(0.,0.)
                    if self.mode == 'auto' and self.water_wait_until is not None:
                        self.water_step(sensors, time.monotonic())
                    elif self.mode=='auto':
                        command=self.auto.step(sensors)
                        if self.auto.sighting and self.sightings:
                            photo = sensors.get('sighting_jpeg')
                            if self.sighting_latched:
                                self.sighting_status = 'Pet still in view. Existing sighting kept.'
                            elif photo:
                                pending_sighting = (*self.auto.sighting, self.auto.snapshot(), photo)
                            else:
                                self.sighting_status = 'Pet detected, but no photo was available.'
                        if not self.auto.active and pending_sighting is None:
                            self.mode='off';self.owner=None
                    elif self.mode == 'test':
                        command = self.test_step(sensors)
                    elif self.mode=='manual':
                        throttle, steering = self.manual
                        command = (manual_throttle(throttle, self.previous_manual_throttle), steering)
                        if self.manual_feedback is not None:self.manual_feedback['reported']=sensors.get('motor')
                        d=sensors.get('sonar_cm')
                        if not sensors.get('connected') or (command[0]>0 and not self.manual_without_sonar and (d is None or d < MIN_FORWARD_SONAR_CM)):
                            self.stop('Manual forward blocked: no echo or obstacle');command=(0.,0.)
                    if (self.mode=='manual' and self.manual_without_sonar) or (self.mode=='auto' and not self.auto.require_obstacles and (self.imu_only_auto or self.open_loop_auto)):
                        actual=self.io.send(*command,manual_sonar_bypass=True)
                    elif self.mode in ('test','auto') and command[0] > 0 and fresh_no_echo(sensors):
                        actual=self.io.send(*command,allow_no_echo=True)
                    else:actual=self.io.send(*command)
                    if self.mode == 'auto':
                        self.auto.previous = actual
                    elif self.mode in ('manual','test'):
                        self.previous_manual_throttle = actual[0]
                    self.update_ground_vision(sensors)
                if pending_sighting:
                    try:
                        self.sightings.save(*pending_sighting)
                        with self.lock:
                            self.sighting_latched = True
                            self.sighting_clear_frames = 0
                            self.sighting_last_frame = sensors.get('frame_id')
                            self.sighting_status = 'Sighting saved.'
                            if self.mode == 'auto' and not self.auto.active:
                                if (self.search_demo and self.auto.rejoined and pending_sighting[0] == 'dog'
                                        and hasattr(self.io, 'pump')):
                                    self.water_wait_until = time.monotonic() + NEUTRAL_SETTLE_S
                                    self.auto.reason = 'Dog sighting saved; waiting for neutral drive'
                                else:
                                    self.mode = 'off'
                                    self.owner = None
                                    if self.search_demo and not self.auto.rejoined:
                                        self.auto.reason = 'Sighting saved; water skipped because the rover had not rejoined'
                    except Exception as error:
                        print(f'Could not save sighting: {error}', flush=True)
                        with self.lock:
                            self.sighting_status = 'Pet detected, but the sighting could not be saved.'
                            if self.mode == 'auto' and not self.auto.active:
                                self.stop('Water skipped: sighting could not be saved')
            except Exception as e:
                with self.lock:
                    was_test = self.mode == "test"
                    if was_test:
                        self.test_result = "Failed: " + str(e)
                    try:self.stop(self.test_result if was_test else str(e))
                    except Exception:pass
            time.sleep(.1)
    def snapshot(self):
        with self.lock:
            sensors={k:v for k,v in self.sensors.items() if k not in ('obstacles', 'sighting_jpeg', 'ground_view', 'ground_history_view')}
            sensors['camera_obstacles']=len(self.sensors.get('obstacles',[]))
            blocker = path_obstacle(self.sensors.get('obstacles', []), sensors=self.sensors) if sensors.get('vision_ready') else None
            sensors['camera_path_obstacle'] = (blocker.label or 'Obstacle') if blocker else None
            sensors['sonar_stop_reason'] = sonar_stop_reason(sensors.get('sonar_cm'))
            sensors['clear_no_echo_for_start']=bool(fresh_no_echo(self.sensors))
            return dict(sighting_status=self.sighting_status,test_result=self.test_result,test_name=self.test_name,pump_requested=self.pump_requested,obstacle_avoidance=self.auto.require_obstacles,manual_feedback=self.manual_feedback,open_loop_auto=self.open_loop_auto,imu_only_auto=self.imu_only_auto,manual_without_sonar=self.manual_without_sonar,demo=self.io.demo,mode=self.mode,owner=self.owner,search=self.auto.snapshot(),sensors=sensors)
    def close(self):
        with self.lock:
            self.running=False
            try:self.stop('Server stopping')
            finally:self.io.close()

def handler(runtime):
    class Handler(BaseHTTPRequestHandler):
        def send(self,code,body,kind='application/json'):
            if kind=='application/json':body=json.dumps(body,allow_nan=False).encode()
            self.send_response(code);self.send_header('Content-Type',kind);self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
        def do_GET(self):
            try:
                path=urlsplit(self.path).path
                if path=='/':return self.send(200,(NAV.parent/'paws-dashboard'/'auto-dashboard.html').read_bytes(),'text/html; charset=utf-8')
                if path == '/api/status':
                    status = runtime.snapshot()
                    status['shutdown_requested'] = runtime.shutdown_requested
                    status['battery'] = runtime.battery.snapshot() if runtime.battery else None
                    return self.send(200, status)
                if path=='/api/audio-status':
                    try:
                        with urlopen('http://127.0.0.1:8080/status',timeout=1) as response:
                            audio=json.loads(response.read(16384))
                        try:
                            with urlopen('http://127.0.0.1:8083/status',timeout=1) as result:
                                audio.update(json.loads(result.read(16384)))
                        except Exception:
                            audio.update(detection_ready=False,detection_error='Audio detector unavailable')
                        return self.send(200,audio)
                    except Exception:
                        return self.send(503,{'audio_capturing':False,'audio_error':'Microphone service unavailable','detection_ready':False})
                if path=='/api/token':return self.send(200,{'token':runtime.token})
                if path == '/api/sightings':
                    return self.send(200, runtime.sightings.list() if runtime.sightings else [])
                if path.startswith('/api/sightings/'):
                    key = path.rsplit('/', 1)[-1]
                    photo = runtime.sightings.photo(key) if runtime.sightings and key.isascii() and key.isdigit() and len(key) <= 18 else None
                    return self.send(200, photo, 'image/jpeg') if photo else self.send(404, {'error':'Sighting not found'})
                if path=='/camera.jpg':
                    if runtime.io.demo:return self.send(404,{'error':'Demo uses illustrated sensor view'})
                    with runtime.io.lock:jpeg=runtime.io.jpeg;age=time.monotonic()-runtime.io.frame_at
                    if jpeg and age<.5:return self.send(200,jpeg,'image/jpeg')
                    return self.send(503,{'error':'Camera unavailable'})
                self.send(404,{'error':'Not found'})
            except (BrokenPipeError,ConnectionResetError):pass
        def do_POST(self):
            try:
                if self.path!='/api/control':return self.send(404,{'error':'Not found'})
                origin=self.headers.get('Origin')
                if origin and urlsplit(origin).netloc!=self.headers.get('Host'):return self.send(403,{'error':'Origin rejected'})
                if self.headers.get('X-Rover-Token')!=runtime.token:return self.send(403,{'error':'Reload dashboard'})
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=1024:raise ValueError('Invalid request')
                self.connection.settimeout(2)
                data=json.loads(self.rfile.read(length))
                if not isinstance(data,dict):raise ValueError('Expected an object')
                runtime.command(data);self.send(200,{'accepted':True})
            except (ValueError,TypeError) as e:self.send(400,{'error':str(e)})
            except (BrokenPipeError,ConnectionResetError):pass
        def log_message(self,*args):pass
    return Handler

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--open-loop-auto',action='store_true',help='Auto with estimated steering/time heading; no IMU/camera/sonar feedback')
    p.add_argument('--obstacle-avoidance',action='store_true',help='Require fresh camera and sonar avoidance even with estimated heading')
    p.add_argument('--imu-only-auto',action='store_true',help='Auto requires connected ESP32 and calibrated fresh IMU only; no camera/sonar avoidance')
    p.add_argument('--manual-without-sonar',action='store_true',help='Temporary hardware manual test: sonar bypassed, 12%% forward and 20%% reverse manual throttle caps')
    p.add_argument('--hardware',action='store_true',help='Real Pi/ESP32. Default is simulation with no hardware access.')
    p.add_argument('--port',type=int,default=8082);p.add_argument('--host',default='0.0.0.0')
    p.add_argument('--heading-trial',action='store_true',help='Turn right and hold heading for checking IMU heading correction')
    p.add_argument('--speed-mps',type=float,default=.55,help='Measured speed at 12%% throttle (Dec 2 straight test: 100-120 in in 5 s)')
    p.add_argument('--route-m',type=float,default=5.,help='Avoid test: distance to drive along the original line (default 5 m)')
    p.add_argument('--avoid-trigger-cm',type=float,default=150.,help='Avoid test: swerve when the sonar reads an object in the path this near (default 150)')
    p.add_argument('--avoid-stop-cm',type=float,default=60.,help='Avoid test: stop instead of swerving at this sonar range (default 60)')
    p.add_argument('--wheelbase-m',type=float,default=.3);p.add_argument('--wheel-angle-deg',type=float,default=20)
    p.add_argument('--avoid-side', choices=('auto', 'left', 'right'), default='auto')
    p.add_argument('--avoid-max-offset-m', type=float, default=1.5)
    p.add_argument('--chassis-profile', default=os.environ.get('PAWS_CHASSIS_PROFILE'),
                   help='Measured chassis JSON for shared swept-footprint planning')
    p.add_argument('--supervised-reverse-recovery', action=argparse.BooleanOptionalAction, default=DetourSettings.reverse_recovery,
                   help='Allow one short reverse recovery with an operator watching the rear')
    args=p.parse_args()
    try:
        chassis = Chassis.load(args.chassis_profile) if args.chassis_profile else None
    except (OSError, ValueError, TypeError) as error:
        p.error(f'Invalid chassis profile: {error}')
    avoid_params=dict(reverse_recovery=args.supervised_reverse_recovery, route_m=args.route_m,trigger_cm=args.avoid_trigger_cm,stop_cm=args.avoid_stop_cm,
                      force_side={'auto': 0, 'left': -1, 'right': 1}[args.avoid_side],
                      max_offset_m=args.avoid_max_offset_m)
    try:DetourSettings(speed_mps=args.speed_mps,**avoid_params).validate()
    except ValueError as e:p.error(str(e))
    print(f"Avoid test: route {args.route_m:.0f} m, swerve at {args.avoid_trigger_cm:.0f} cm, stop at {args.avoid_stop_cm:.0f} cm, speed {args.speed_mps} m/s",flush=True)
    battery = BatteryTelemetry() if args.hardware else None
    sightings = Sightings(Path.home() / '.local/share/paws-rover/sightings.sqlite3') if args.hardware else None
    runtime=Runtime(HardwareIO() if args.hardware else DemoIO(),manual_without_sonar=args.manual_without_sonar and args.hardware,imu_only_auto=args.imu_only_auto and args.hardware,open_loop_auto=args.open_loop_auto and args.hardware,obstacle_avoidance=args.obstacle_avoidance,speed_mps=args.speed_mps,avoid_params=avoid_params,chassis=chassis,heading_trial=args.heading_trial,wheelbase_m=args.wheelbase_m,wheel_angle_deg=args.wheel_angle_deg,battery=battery,sightings=sightings)
    runtime.auto.reverse_recovery = args.supervised_reverse_recovery
    server=ThreadingHTTPServer((args.host,args.port),handler(runtime))
    print(f"PAWS {'HARDWARE — motors require explicit Start' if args.hardware else 'DEMO — no hardware access'} on http://localhost:{args.port}",flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        if battery:
            battery.close()
        runtime.close()
        server.server_close()

if __name__=='__main__':main()
