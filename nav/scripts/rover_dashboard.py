"""Demo by default; --hardware enables real Pi camera/ESP32. Never auto-starts motors."""
import argparse
import json
import math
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
from paws_nav.auto_search import AutoSearch,make_plan
from auto_io import DemoIO,HardwareIO

class Runtime:
    def __init__(self,io,*,manual_without_sonar=False,imu_only_auto=False,open_loop_auto=False,obstacle_avoidance=False,**calibration):
        self.manual_without_sonar=manual_without_sonar;self.imu_only_auto=imu_only_auto;self.open_loop_auto=open_loop_auto
        self.obstacle_avoidance=obstacle_avoidance
        self.io=io;self.auto=AutoSearch(require_obstacles=obstacle_avoidance or not (imu_only_auto or open_loop_auto),require_imu=not open_loop_auto,**calibration);self.lock=threading.RLock()
        self.token=secrets.token_urlsafe(24);self.owner=None;self.lease=0.;self.mode='off'
        self.pump_owner=None;self.pump_lease=0.;self.pump_requested=False
        self.manual=(0.,0.);self.sensors={};self.running=True;self.manual_feedback=None
        threading.Thread(target=self.run,daemon=True).start()
    def stop(self,reason='Operator stopped'):
        self.pump_requested=False;self.pump_owner=None
        if hasattr(self.io,'pump'):
            try:self.io.pump(False)
            except Exception:pass
        self.auto.stop(reason);self.mode='off';self.owner=None;self.manual=(0.,0.)
        self.io.send(0,0)
    def command(self,data):
        with self.lock:
            action=data.get('action');owner=data.get('owner')
            if not isinstance(owner,str) or not 8<=len(owner)<=80:raise ValueError('Reload the dashboard')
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
                self.auto.plan=make_plan(data.get('radius'));return
            if action=='inject':
                if not self.io.demo:raise ValueError('Simulated sensors are demo-only')
                if data.get('value') not in ('clear','sonar','camera','dog','lost'):raise ValueError('Invalid demo event')
                self.io.inject=data['value'];return
            if self.owner is not None and owner!=self.owner:raise ValueError('Another browser has control')
            if self.pump_requested and action in ('start','manual'):raise ValueError('Release pump before driving')
            if action=='start':
                if self.mode!='off':raise ValueError('Stop before starting a new search')
                self.auto.start(data.get('radius'),self.sensors)
                self.mode='auto';self.owner=owner;self.lease=time.monotonic();return
            if action=='heartbeat':
                if self.owner!=owner or self.mode=='off' or time.monotonic()-self.lease>1:
                    raise ValueError('Control ended; press Start again')
                self.lease=time.monotonic();return
            if action=='manual':
                if self.mode=='auto':raise ValueError('Stop Auto before manual control')
                if not self.sensors.get('connected'):raise ValueError('ESP32 disconnected')
                t=float(data.get('throttle',0));s=float(data.get('steering',0))
                if not math.isfinite(t) or not math.isfinite(s) or abs(t)>.2 or abs(s)>30:raise ValueError('Invalid control values')
                self.mode='manual';self.owner=owner;self.manual=(t,s);self.lease=time.monotonic();self.manual_feedback={'requested':[t,s],'reported':None};return
            raise ValueError('Unknown action')
    def run(self):
        while self.running:
            try:
                sensors=self.io.snapshot()
                with self.lock:
                    self.sensors=sensors
                    if self.pump_requested and (time.monotonic()-self.pump_lease>.5 or not sensors.get('connected')):
                        self.io.pump(False);self.pump_requested=False;self.pump_owner=None
                    if self.mode!='off' and time.monotonic()-self.lease>1:self.stop('Browser heartbeat lost')
                    command=(0.,0.)
                    if self.mode=='auto':
                        command=self.auto.step(sensors)
                        if not self.auto.active:self.mode='off';self.owner=None
                    elif self.mode=='manual':
                        command=self.manual
                        if self.manual_feedback is not None:self.manual_feedback['reported']=sensors.get('motor')
                        d=sensors.get('sonar_cm')
                        if not sensors.get('connected') or (command[0]>0 and not self.manual_without_sonar and (d is None or d<40)):
                            self.stop('Manual forward blocked: no echo or obstacle');command=(0.,0.)
                    if (self.mode=='manual' and self.manual_without_sonar) or (self.mode=='auto' and not self.auto.require_obstacles and (self.imu_only_auto or self.open_loop_auto)):
                        command=(max(-.2,min(.2,command[0])),command[1])
                        actual=self.io.send(*command,manual_sonar_bypass=True)
                    else:actual=self.io.send(*command)
                    if self.mode=='auto':self.auto.previous=actual
            except Exception as e:
                with self.lock:
                    self.auto.stop(str(e));self.mode='off';self.owner=None
                    try:self.io.send(0,0)
                    except Exception:pass
            time.sleep(.1)
    def snapshot(self):
        with self.lock:
            sensors={k:v for k,v in self.sensors.items() if k!='obstacles'}
            sensors['camera_obstacles']=len(self.sensors.get('obstacles',[]))
            return dict(pump_requested=self.pump_requested,obstacle_avoidance=self.auto.require_obstacles,manual_feedback=self.manual_feedback,open_loop_auto=self.open_loop_auto,imu_only_auto=self.imu_only_auto,manual_without_sonar=self.manual_without_sonar,demo=self.io.demo,mode=self.mode,owner=self.owner,search=self.auto.snapshot(),sensors=sensors)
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
                if path=='/api/status':return self.send(200,runtime.snapshot())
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
    p.add_argument('--manual-without-sonar',action='store_true',help='Temporary hardware manual test: sonar bypassed, 20% throttle cap')
    p.add_argument('--hardware',action='store_true',help='Real Pi/ESP32. Default is simulation with no hardware access.')
    p.add_argument('--port',type=int,default=8082);p.add_argument('--host',default='0.0.0.0')
    p.add_argument('--speed-mps',type=float,default=.3,help='Measured speed at 10%% throttle; default is an estimate')
    p.add_argument('--wheelbase-m',type=float,default=.3);p.add_argument('--wheel-angle-deg',type=float,default=20)
    args=p.parse_args()
    runtime=Runtime(HardwareIO() if args.hardware else DemoIO(),manual_without_sonar=args.manual_without_sonar and args.hardware,imu_only_auto=args.imu_only_auto and args.hardware,open_loop_auto=args.open_loop_auto and args.hardware,obstacle_avoidance=args.obstacle_avoidance,speed_mps=args.speed_mps,wheelbase_m=args.wheelbase_m,wheel_angle_deg=args.wheel_angle_deg)
    server=ThreadingHTTPServer((args.host,args.port),handler(runtime))
    print(f"PAWS {'HARDWARE — motors require explicit Start' if args.hardware else 'DEMO — no hardware access'} on http://localhost:{args.port}",flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:runtime.close();server.server_close()

if __name__=='__main__':main()
