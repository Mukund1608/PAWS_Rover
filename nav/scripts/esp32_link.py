"""One exclusive UART owner; fresh CSV sensors. no automatic drive keepalive."""
from collections import deque
import math
import os
import threading
import time
import serial
import socket
from urllib.parse import urlsplit
DEFAULT_PORT=os.environ.get('PAWS_ESP32_PORT','/dev/ttyAMA0')
BAUD_RATE=115200
_link=None
_link_lock=threading.Lock()
_candidate=0

class WifiTransport:
    """Authenticated TCP stream with the same bounded read contract as UART."""
    in_waiting=1
    def __init__(self,url,token):
        if not token:raise RuntimeError('Wi-Fi link token missing')
        addr=urlsplit(url)
        self.sock=socket.create_connection((addr.hostname,addr.port or 3333),timeout=1)
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
            self.sock.sendall(('AUTH,'+token+'\n').encode('ascii'))
            reply=b''
            while not reply.endswith(b'\n') and len(reply)<100:reply+=self._handshake_byte()
            if reply.strip()!=b'READY,PAWS_WIFI_1':raise RuntimeError('Wi-Fi authentication failed')
            self.sock.settimeout(.1)
        except Exception:
            self.sock.close();raise
    def _handshake_byte(self):
        b=self.sock.recv(1)
        if not b:raise ConnectionError('ESP32 closed authentication')
        return b
    def read(self,n):
        try:data=self.sock.recv(4096)
        except socket.timeout:return b''
        if not data:raise ConnectionError('ESP32 Wi-Fi disconnected')
        return data
    def write(self,data):self.sock.sendall(data);return len(data)
    def close(self):self.sock.close()

class Esp32Link:
    def __init__(self,port=None,baud=BAUD_RATE,*,transport=None,clock=time.monotonic):
        self._clock=clock
        self._state_lock=threading.RLock()
        self._write_lock=threading.Lock()
        self._samples={}
        self._sonar_ranges=deque(maxlen=3)
        self._started=clock();self._last_motor=self._started;self.port=port or os.environ.get('PAWS_ESP32_PORT') or DEFAULT_PORT
        self._running=True
        if transport is None:
            port=port or os.environ.get('PAWS_ESP32_PORT') or DEFAULT_PORT
            try:
                if port.startswith('tcp://'):
                    self._ser=WifiTransport(port,os.environ.get('PAWS_ESP32_TOKEN',''))
                else:
                    self._ser=serial.Serial(port=None,baudrate=baud,timeout=.1,write_timeout=.2,exclusive=True)
                    self._ser.port=port;self._ser.dtr=False;self._ser.rts=False;self._ser.open()
            except serial.SerialException as e:
                raise RuntimeError(f'Cannot open ESP32 at {port}: {e}. Stop other serial owners first.') from e
        else:self._ser=transport
        self._reader_thread=threading.Thread(target=self._read_loop,daemon=True)
        self._reader_thread.start()
    def _read_loop(self):
        pending=b''
        while self._running:
            try:
                pending+=self._ser.read(min(max(self._ser.in_waiting,1),4096))
                while b'\n' in pending:
                    raw,pending=pending.split(b'\n',1)
                    if len(raw)<=256:self._handle_line(raw.decode('ascii',errors='replace').strip())
                if len(pending)>256:pending=b''
                if self._clock()-self._last_motor>1.5:
                    with self._state_lock:self._samples.clear()
                    self._running=False
            except Exception:
                with self._state_lock:self._samples.clear()
                self._running=False
    def _handle_line(self,line):
        fields=line.split(',');kind=fields[0]
        if kind=='READY':
            with self._state_lock:
                self._samples.clear()
                self._sonar_ranges.clear()
            return
        sizes={'IMU':6,'SONAR':1,'MOTOR':2,'ATT':2,'ACC':4,'PUMP':1}
        if kind not in sizes:return
        values=None
        if len(fields) == 2 and kind == 'SONAR' and fields[1] in ('NO_ECHO', 'NO_RANGE'):
            with self._state_lock:
                self._samples[kind] = ((), self._clock())
                self._sonar_ranges.clear()
            return
        try:
            if len(fields)!=sizes[kind]+1:raise ValueError()
            values=tuple(float(v) for v in fields[1:])
            if not all(math.isfinite(v) for v in values):raise ValueError()
            if kind=='ATT' and not(0<=values[0]<360 and values[1] in (0,1)):raise ValueError()
            if kind=='SONAR' and not 2<=values[0]<=400:raise ValueError()
            if kind=='PUMP' and values[0] not in (0,1):raise ValueError()
            if kind=='ACC':
                limit={132:2,134:8,270:16}.get(values[0],0)*9.80665
                if values[0] not in (132,134,270) or any(abs(v)>limit+.01 for v in values[1:]):raise ValueError()
        except ValueError:values=None
        with self._state_lock:
            now = self._clock()
            self._samples[kind]=(values, now)
            if kind == 'SONAR':
                if values is None:
                    self._sonar_ranges.clear()
                else:
                    if self._sonar_ranges and now - self._sonar_ranges[-1][1] >= .35:
                        self._sonar_ranges.clear()
                    self._sonar_ranges.append((values[0], now))
            if kind=='MOTOR' and values is not None:self._last_motor=self._clock()
    def _latest(self,kind,ttl):
        with self._state_lock:
            sample=self._samples.get(kind)
            if not self._running or not sample or not 0<=self._clock()-sample[1]<ttl:return None
            return sample[0]
    def latest_accel(self):return self._latest('ACC',.5)
    def latest_imu(self):return self._latest('IMU',.5)
    def latest_attitude(self):return self._latest('ATT',.5)
    def latest_sonar(self):
        value=self._latest('SONAR',.35)
        return value[0] if value else None
    def status(self):
        with self._state_lock:
            sonar = self._latest('SONAR', .35)
            now = self._clock()
            timestamps = {}
            for kind, ttl in (('SONAR', .35), ('IMU', .5), ('ATT', .5), ('MOTOR', .5)):
                sample = self._samples.get(kind)
                if self._running and sample and sample[0] is not None and 0 <= now-sample[1] < ttl:
                    timestamps[kind.lower()+'_received_s'] = sample[1]
            recent = tuple(cm for cm, at in self._sonar_ranges if 0 <= now-at < .6) if sonar else ()
        return dict(accel=self.latest_accel(),attitude=self.latest_attitude(),imu=self.latest_imu(),
                    sonar_cm=sonar[0] if sonar else None, recent_sonar_ranges=recent,
                    sonar_state='no_echo' if sonar == () else 'range' if sonar else 'unavailable',
                    motor=self._latest('MOTOR',.5), **timestamps)
    def send_command(self,throttle,steering_deg,*,manual_sonar_bypass=False,allow_no_echo=False):
        t,s=float(throttle),float(steering_deg)
        if not math.isfinite(t) or not math.isfinite(s):
            self.send_command(0,0);raise ValueError('Motor command must be finite')
        t=max(-.2,min(.2,t));s=max(-30,min(30,s))
        sonar = self._latest('SONAR', .35)
        clear_no_echo = t > 0 and allow_no_echo and sonar == ()
        if t>0 and not manual_sonar_bypass and not clear_no_echo and (not sonar or sonar[0]<40):
            t=s=0
        if clear_no_echo:
            from paws_nav.ultrasonic import NO_ECHO_THROTTLE
            t = min(t, NO_ECHO_THROTTLE)
        with self._write_lock:
            if not self._running:raise RuntimeError('ESP32 disconnected; reopen the link')
            kind='MTEST' if manual_sonar_bypass else 'CNO' if clear_no_echo else 'CMD'
            self._ser.write(f'{kind},{t:.3f},{s:.2f}\n'.encode('ascii'))
        return t,s
    def send_pump(self,on):
        if type(on) is not bool:raise ValueError('Pump command must be boolean')
        with self._write_lock:
            if not self._running:raise RuntimeError('ESP32 disconnected')
            self._ser.write(('PUMP,1\n' if on else 'PUMP,0\n').encode('ascii'))
    def close(self):
        try:
            if self._running:self.send_command(0,0)
        finally:
            self._running=False;self._ser.close();self._reader_thread.join(timeout=.5)

def get_link(port=None,baud=BAUD_RATE):
    global _link,_candidate
    with _link_lock:
        primary=port or os.environ.get('PAWS_ESP32_PORT') or DEFAULT_PORT
        backup=os.environ.get('PAWS_ESP32_BACKUP')
        ports=[primary]+([backup] if backup and backup!=primary else [])
        if _link is None or not _link._running:
            if _link is not None:
                try:_link.close()
                except Exception:pass
                _link=None;_candidate=(_candidate+1)%len(ports)
            selected=ports[_candidate%len(ports)]
            try:_link=Esp32Link(port=selected,baud=baud)
            except Exception:
                _candidate=(_candidate+1)%len(ports);raise
        return _link

if __name__=='__main__':
    link=get_link()
    try:
        while True:print(link.status());time.sleep(.5)
    except KeyboardInterrupt:pass
    finally:link.close()
