"""Hardware and explicit simulation backends for the radius-search dashboard."""
import io
import math
import threading
import time
from pathlib import Path

class DemoIO:
    demo=True
    def __init__(self):
        self.yaw=0.;self.command=(0.,0.);self.last=time.monotonic();self.started=self.last
        self.inject='clear';self.frame=0;self.jpeg=None
    def snapshot(self):
        now=time.monotonic();dt=min(.2,now-self.last);self.last=now
        t,s=self.command
        self.yaw=(self.yaw+math.degrees((.3*t/.1)/.3*math.tan(math.radians(s/30*20))*dt))%360
        self.frame+=1
        from paws_nav.obstacle_avoidance import Obstacle
        obstacle=[Obstacle(-8,8,.72,'Demo obstacle')] if self.inject=='camera' else []
        return dict(connected=True,imu_ready=True,yaw_deg=self.yaw,sonar_cm=70 if self.inject=='sonar' else 200,
                    vision_ready=self.inject!='lost',frame_id=self.frame,
                    dog_confidence=.9 if self.inject=='dog' else 0,obstacles=obstacle,
                    pets=[dict(label='dog',conf=.9,closeness=.7,left_deg=-5.,right_deg=5.)] if self.inject=='dog' else [],
                    camera_error=None,demo=True)
    def send(self,t,s):self.command=(t,s);return self.command
    def close(self):self.command=(0,0)

class HardwareIO:
    demo=False
    def __init__(self):
        self.lock=threading.Lock();self.link=None;self.jpeg=None;self.frame_at=0;self.recorder=None  # recorder: frame_recorder.FrameRecorder while a test is being logged
        self.vision={};self.error='Camera detector starting';self.running=True
        threading.Thread(target=self._vision,daemon=True).start()
    def _vision(self):
        cam=None
        try:
            import numpy as np
            from PIL import Image
            from detector_backends import YOLO, HailoYolo, detect, DEFAULT_OBSTACLE_CLASSES
            from frame_recorder import describe
            from picamera2 import Picamera2
            from picamera2.encoders import JpegEncoder
            from picamera2.outputs import FileOutput
            from libcamera import controls
            model_path=Path(__file__).resolve().parents[2]/'paws-dashboard'/'yolov8n.pt'
            model=YOLO(str(model_path), backend="auto", validate=False)
            owner=self
            class Frames(io.BufferedIOBase):
                def write(self,data):
                    with owner.lock:owner.jpeg=bytes(data);owner.frame_at=time.monotonic()
                    return len(data)
            if not Picamera2.global_camera_info():
                raise RuntimeError('No camera detected: power off Pi and check CSI ribbon, then restart service')
            cam=Picamera2()
            cam.configure(cam.create_video_configuration(main={'size':(1280,720)},controls={'FrameRate':20}))
            if 'AfMode' in cam.camera_controls:
                cam.set_controls({'AfMode':controls.AfModeEnum.Continuous})
            cam.start_recording(JpegEncoder(),FileOutput(Frames()))
            frame_id=0;last_captured=0;started=time.monotonic()
            while self.running:
                with self.lock:jpeg=self.jpeg;captured=self.frame_at
                now=time.monotonic()
                if now-(captured or started)>5:
                    raise RuntimeError('Camera capture stalled: no frames for 5 seconds; check CSI cable and Pi power')
                if not jpeg or now-captured>.5 or captured==last_captured:
                    time.sleep(.05);continue
                last_captured=captured
                frame=np.asarray(Image.open(io.BytesIO(jpeg)).convert('RGB'))[:,:,::-1].copy()
                pets,obstacles=detect(model,frame,.35,640,set(DEFAULT_OBSTACLE_CLASSES.split(',')),66)
                frame_id+=1
                with self.lock:
                    self.vision=dict(backend="AI HAT+" if isinstance(model,HailoYolo) and not model._using_fallback else "CPU fallback",at=captured,sighting_jpeg=jpeg if pets else None,frame_id=frame_id,obstacles=[d['obstacle'] for d in obstacles],
                        dog_confidence=max([d['conf'] for d in pets if d['label']=='dog'] or [0]),
                        cat_confidence=max([d['conf'] for d in pets if d['label']=='cat'] or [0]),
                        pets=[dict(label=d['label'],conf=round(d['conf'],3),closeness=round(d['obstacle'].closeness,3),left_deg=round(d['obstacle'].left_deg,1),right_deg=round(d['obstacle'].right_deg,1)) for d in pets])
                    self.error=None
                recorder=self.recorder
                if recorder:
                    try:recorder.offer(frame_id,jpeg,captured,describe(pets,obstacles),self.vision.get('backend'))
                    except Exception:pass  # data collection must never take the camera or the rover down
                time.sleep(.1)
        except Exception as e:
            with self.lock:self.error=str(e);self.vision={}
        finally:
            if cam:
                try:cam.stop_recording();cam.close()
                except Exception:pass
    def snapshot(self):
        import esp32_link
        try:
            self.link=esp32_link.get_link()
            status=self.link.status();att=self.link.latest_attitude();acc=status.get('accel')
            with self.lock:v=dict(self.vision);error=self.error;camera_age=time.monotonic()-self.frame_at
            ready=not error and camera_age<.5 and 0<=time.monotonic()-v.get('at',0)<1.5
            imu = self.link.latest_imu() if acc and acc[0] == 270 else None
            return dict(connected=status['motor'] is not None,pump_reported=(self.link._latest('PUMP',.5) or (None,))[0],motor=status['motor'],transport=self.link.port,imu_ready=bool(att and att[1]),
                        accel_ready=acc is not None,accel_model=('BMI270' if acc[0] == 270 else 'KX'+str(int(acc[0]))) if acc else None,accel_mps2=list(acc[1:]) if acc else None,
                        gyro_dps=list(imu[3:]) if imu else None, yaw_deg=att[0] if att else None,sonar_cm=status['sonar_cm'], recent_sonar_ranges=status['recent_sonar_ranges'], sonar_state=status.get('sonar_state', 'unavailable'),
                        detector_backend=v.get('backend') if ready else None,vision_ready=ready,frame_id=v.get('frame_id'),sighting_jpeg=v.get('sighting_jpeg') if ready else None,dog_confidence=v.get('dog_confidence',0),cat_confidence=v.get('cat_confidence',0),pets=v.get('pets',[]) if ready else [],
                        obstacles=v.get('obstacles',[]),camera_error=error or (None if ready else 'Camera/inference stale'),demo=False)
        except Exception as e:
            with self.lock:v=dict(self.vision);error=self.error;camera_age=time.monotonic()-self.frame_at
            ready=not error and camera_age<.5 and 0<=time.monotonic()-v.get('at',0)<1.5
            return dict(connected=False,imu_ready=False,motor=None,yaw_deg=None,sonar_cm=None,sonar_state='unavailable',
                        detector_backend=v.get('backend') if ready else None,vision_ready=ready,frame_id=v.get('frame_id'),sighting_jpeg=v.get('sighting_jpeg') if ready else None,dog_confidence=v.get('dog_confidence',0),cat_confidence=v.get('cat_confidence',0),pets=v.get('pets',[]) if ready else [],
                        obstacles=v.get('obstacles',[]),camera_error=error or (None if ready else 'Camera/inference stale'),
                        error=str(e),demo=False)
    def send(self,t,s,*,manual_sonar_bypass=False,allow_no_echo=False):
        if self.link:return self.link.send_command(t,s,manual_sonar_bypass=manual_sonar_bypass,allow_no_echo=allow_no_echo)
        if t or s:raise RuntimeError('ESP32 unavailable')
        return 0,0
    def pump(self,on):
        if not self.link:raise RuntimeError('ESP32 unavailable')
        self.link.send_pump(on)
    def close(self):
        self.running=False
        if self.link:self.link.close()
