import math
import sys
import threading
from pathlib import Path
from unittest.mock import patch
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from esp32_link import Esp32Link
from paws_nav.auto_search import AutoSearch,make_plan
from paws_nav.obstacle_avoidance import AvoidanceCommand,Obstacle
from paws_nav.ultrasonic import SonarAvoider

@pytest.mark.parametrize('explicit,environment,expected',[
    (None,None,'/dev/ttyAMA0'),
    (None,'/dev/ttyAMA1','/dev/ttyAMA1'),
    ('/dev/ttyAMA2','/dev/ttyAMA1','/dev/ttyAMA2'),
])
def test_uart_port_selection(monkeypatch,explicit,environment,expected):
    import esp32_link
    if environment is None:monkeypatch.delenv('PAWS_ESP32_PORT',raising=False)
    else:monkeypatch.setenv('PAWS_ESP32_PORT',environment)
    class Port:
        def __init__(self,**kwargs):self.options=kwargs;self.opened=False
        def open(self):self.opened=True
    monkeypatch.setattr(esp32_link,'DEFAULT_PORT','/dev/ttyAMA0')
    with patch.object(threading.Thread,'start'),patch.object(esp32_link.serial,'Serial',Port):
        obj=Esp32Link(port=explicit)
    assert obj._ser.port==expected
    assert obj._ser.opened
    assert obj._ser.options['baudrate']==115200
    assert obj._ser.options['exclusive'] is True

class Wire:
    def __init__(self):self.sent=[]
    def write(self,data):self.sent.append(data)
    def close(self):pass

@pytest.fixture
def link():
    now=[100.]
    with patch.object(threading.Thread,'start'):obj=Esp32Link(transport=Wire(),clock=lambda:now[0])
    return obj,now

def test_forward_requires_sonar(link):
    obj,_=link
    assert obj.send_command(.1,0)==(0,0)
    obj._handle_line('SONAR,200')
    assert obj.send_command(.1,0)==(.1,0)
    assert obj._ser.sent[-1]==b'CMD,0.100,0.00\n'

def test_stale_and_invalid_sensors(link):
    obj,now=link
    obj._handle_line('SONAR,200');obj._handle_line('ATT,35,1')
    assert obj.latest_attitude()==(35,1)
    now[0]+=.4
    assert obj.latest_sonar() is None
    assert obj.send_command(.2,0)==(0,0)
    now[0]+=2;assert obj.latest_attitude() is None
    for bad in ('SONAR,nan','SONAR,inf','SONAR,INVALID','SONAR,500','SONAR,1','SONAR,2,3'):
        obj._handle_line(bad);assert obj.latest_sonar() is None

def test_restart_drops_samples_and_bad_command_stops(link):
    obj,_=link;obj._handle_line('SONAR,200');obj._handle_line('READY,PAWS_CSV_2')
    assert obj.latest_sonar() is None
    with pytest.raises(ValueError):obj.send_command(float('nan'),0)
    assert obj._ser.sent[-1]==b'CMD,0.000,0.00\n'
    obj._handle_line('SONAR,200');assert obj.send_command(1,80)==(.2,30)

def sensors(**extra):
    return dict(connected=True,imu_ready=True,yaw_deg=0,sonar_cm=200,vision_ready=True,
                frame_id='one',dog_confidence=0,obstacles=[],**extra)

def test_radius_plan_and_gps_free_start():
    for radius in (3,5,20):
        p=make_plan(radius)
        assert all(math.hypot(x,y)<=radius for x,y in p['points'])
        nav=AutoSearch();nav.start(radius,sensors());assert nav.active
    for radius in (True,0,21,float('nan'),float('inf')):
        with pytest.raises(ValueError):make_plan(radius)

def test_imu_corrects_askew_heading():
    now=[100.];nav=AutoSearch(clock=lambda:now[0]);s=sensors();nav.start(5,s)
    nav.plan['points']=[[0,3]];s['yaw_deg']=10;now[0]+=.1
    throttle,steer=nav.step(s)
    assert throttle>0 and steer<0 # nose drifted right; command left correction

@pytest.mark.parametrize('key,value',[('connected',False),('imu_ready',False),('vision_ready',False),('sonar_cm',None),('sonar_cm',20)])
def test_sensor_loss_stops_auto(key,value):
    now=[100.];nav=AutoSearch(clock=lambda:now[0]);s=sensors();nav.start(5,s)
    s[key]=value;now[0]+=.1
    assert nav.step(s)==(0,0);assert not nav.active

def test_close_sonar_stops_instead_of_commanding_a_stalled_turn():
    nav = AutoSearch()
    s = sensors()
    nav.start(5, s)
    s['sonar_cm'] = 70
    assert nav.step(s) == (0, 0)
    assert 'within 90 cm' in nav.reason


def test_close_sonar_stop_latches():
    avoid = SonarAvoider()
    command = AvoidanceCommand(.12, 0, 'CLEAR', 'route')
    assert avoid.update(command, 70).state == 'STOP'
    assert avoid.update(command, 200).state == 'STOP'


def test_no_echo_checks_corridor_in_direction_of_turn():
    nav = AutoSearch()
    s = sensors(sonar_state='no_echo')
    s.update(sonar_cm=None, obstacles=[Obstacle(25, 31, .5, 'suitcase')])
    nav.start(5, s)
    nav.plan['points'] = [[0, 3]]
    assert nav.step(s) == (.12, 0)
    nav.plan['points'] = [[3, 0]]
    assert nav.step(s) == (0, 0)


def test_dog_requires_distinct_frames():
    now=[100.];nav=AutoSearch(clock=lambda:now[0]);s=sensors();nav.start(5,s);s['dog_confidence']=.9
    for _ in range(5):now[0]+=.1;nav.step(s)
    assert nav.dog_hits==1 and nav.active
    for frame in ('two','three'):s['frame_id']=frame;now[0]+=.1;nav.step(s)
    assert not nav.active and 'Dog found' in nav.reason

def test_control_timing_stops():
    now=[100.];nav=AutoSearch(clock=lambda:now[0]);nav.start(5,sensors());now[0]+=1
    assert nav.step(sensors())==(0,0);assert not nav.active

def test_complete_simulated_lawnmower_route():
    now=[100.];nav=AutoSearch(clock=lambda:now[0]);s=sensors();nav.start(5,s)
    throttle=steer=0
    for _ in range(6000):
        now[0]+=.1
        s['yaw_deg']=(s['yaw_deg']+math.degrees((.3*throttle/.1)/.3*math.tan(math.radians(steer/30*20))*.1))%360
        throttle,steer=nav.step(s)
        if not nav.active:break
    assert 'route complete' in nav.reason
    assert nav.index==len(nav.plan['points'])

def test_runtime_owner_and_stop():
    from auto_io import DemoIO
    from rover_dashboard import Runtime
    with patch.object(threading.Thread,'start'):runtime=Runtime(DemoIO())
    runtime.sensors=runtime.io.snapshot()
    runtime.command(dict(action='start',owner='browser-one',radius=5))
    with pytest.raises(ValueError):runtime.command(dict(action='heartbeat',owner='browser-two'))
    runtime.command(dict(action='stop',owner='browser-two'))
    assert runtime.mode=='off' and not runtime.auto.active
    assert runtime.io.command==(0,0)

def test_manual_sonar_bypass_is_explicit_and_capped(link):
    obj,_=link
    assert obj.send_command(.1,0)==(0,0)
    assert obj.send_command(.8,10,manual_sonar_bypass=True)==(.2,10)
    assert obj._ser.sent[-1]==b'MTEST,0.200,10.00\n'
    assert obj.send_command(-.8,0,manual_sonar_bypass=True)==(-.2,0)
    obj._handle_line('SONAR,20')
    assert obj.send_command(.1,0,manual_sonar_bypass=True)==(.1,0)
    assert obj.send_command(.1,0)==(0,0)

@pytest.mark.parametrize('bypass,distance,expected',[(False,None,0),(True,None,.03),(True,20,.03)])
def test_manual_runtime_sonar_mode(bypass,distance,expected):
    import rover_dashboard
    class IO:
        demo=False
        def __init__(self):self.sent=[]
        def snapshot(self):return dict(connected=True,sonar_cm=distance)
        def send(self,t,s,**kw):self.sent.append((t,s,kw));return t,s
    io=IO()
    with patch.object(threading.Thread,'start'):runtime=rover_dashboard.Runtime(io,manual_without_sonar=bypass)
    runtime.sensors=io.snapshot()
    runtime.command(dict(action='manual',owner='test-browser',throttle=.2,steering=0))
    with patch.object(rover_dashboard.time,'sleep',side_effect=lambda _:setattr(runtime,'running',False)):
        runtime.run()
    assert io.sent[-1][0]==expected
    if expected:assert io.sent[-1][2]=={'manual_sonar_bypass':True}


def test_imu_only_auto_accepts_no_camera_sonar_or_gps_and_stops_on_imu_loss():
    now=[100.]
    nav=AutoSearch(clock=lambda:now[0],require_obstacles=False)
    s=dict(connected=True,imu_ready=True,yaw_deg=0.,vision_ready=False,sonar_cm=None,gps=None)
    nav.start(5,s);now[0]+=.1
    assert nav.step(s)[0]>.0
    s['imu_ready']=False;now[0]+=.1
    assert nav.step(s)==(0.,0.)
    assert not nav.active

def test_imu_only_runtime_routes_commands_with_sonar_bypass():
    import rover_dashboard
    class IO:
        demo=False
        def snapshot(self):return dict(connected=True,imu_ready=True,yaw_deg=0.,vision_ready=False,sonar_cm=None)
        def send(self,t,s,**kw):self.sent=(t,s,kw);return t,s
    io=IO()
    with patch.object(threading.Thread,'start'):r=rover_dashboard.Runtime(io,imu_only_auto=True)
    r.sensors=io.snapshot();r.command(dict(action='start',owner='test-browser',radius=5))
    with patch.object(rover_dashboard.time,'sleep',side_effect=lambda _:setattr(r,'running',False)):r.run()
    assert io.sent[0]>0 and io.sent[2]=={'manual_sonar_bypass':True}

@pytest.mark.parametrize('steering',[-30,0,30])
def test_open_loop_auto_estimates_heading_without_sensor_data(steering):
    now=[100.]
    nav=AutoSearch(clock=lambda:now[0],require_obstacles=False,require_imu=False)
    s={'connected':True}
    nav.start(5,s);nav.previous=(.12,steering);now[0]+=.1
    command=nav.step(s)
    expected=math.degrees(.03/.3*math.tan(math.radians(steering/30*20)))
    assert nav.yaw==pytest.approx(expected)
    assert nav.active and command[0]>0
    assert nav.snapshot()['heading_source']=='Estimated steering/time'
    assert math.hypot(nav.x,nav.y)==pytest.approx(.03)
    s['connected']=False;now[0]+=.1
    assert nav.step(s)==(0.,0.) and not nav.active

def test_open_loop_runtime_uses_bypass_without_imu():
    import rover_dashboard
    class IO:
        demo=False
        def snapshot(self):return {'connected':True}
        def send(self,t,s,**kw):self.sent=(t,s,kw);return t,s
    io=IO()
    with patch.object(threading.Thread,'start'):r=rover_dashboard.Runtime(io,open_loop_auto=True)
    r.sensors=io.snapshot();r.command(dict(action='start',owner='test-browser',radius=5))
    with patch.object(rover_dashboard.time,'sleep',side_effect=lambda _:setattr(r,'running',False)):r.run()
    assert io.sent[0]>0 and io.sent[2]=={'manual_sonar_bypass':True}
    assert r.snapshot()['open_loop_auto'] is True


def test_wifi_transport_authentication_command_and_disconnect():
    import socket
    from esp32_link import WifiTransport
    server=socket.socket();server.bind(('127.0.0.1',0));server.listen(1)
    received=[]
    def peer():
        conn,_=server.accept()
        with conn:
            auth=b''
            while not auth.endswith(b'\n'):auth+=conn.recv(1)
            received.append(auth)
            conn.sendall(b'READY,PAWS_WIFI_1\nMOTOR,0.000,0.00\n')
            command=b''
            while not command.endswith(b'\n'):command+=conn.recv(1)
            received.append(command)
        server.close()
    worker=threading.Thread(target=peer);worker.start()
    transport=WifiTransport(f'tcp://127.0.0.1:{server.getsockname()[1]}','test-token')
    assert transport.read(4096)==b'MOTOR,0.000,0.00\n'
    transport.write(b'CMD,0.000,0.00\n')
    worker.join(timeout=2)
    with pytest.raises(ConnectionError):transport.read(4096)
    transport.close()
    assert received==[b'AUTH,test-token\n',b'CMD,0.000,0.00\n']


def test_wifi_transport_requires_token():
    from esp32_link import WifiTransport
    with pytest.raises(RuntimeError,match='token missing'):
        WifiTransport('tcp://127.0.0.1:3333','')


def test_uart_primary_wifi_backup_and_return_after_failure(monkeypatch):
    import esp32_link as m
    monkeypatch.setenv('PAWS_ESP32_PORT','/dev/ttyAMA0')
    monkeypatch.setenv('PAWS_ESP32_BACKUP','tcp://paws-esp32.local:3333')
    monkeypatch.setattr(m,'_link',None);monkeypatch.setattr(m,'_candidate',0)
    opened=[]
    class FakeLink:
        def __init__(self,port,baud):self.port=port;self._running=True;opened.append(port)
        def close(self):self._running=False
    monkeypatch.setattr(m,'Esp32Link',FakeLink)
    primary=m.get_link();assert primary.port=='/dev/ttyAMA0'
    assert m.get_link() is primary
    primary._running=False
    backup=m.get_link();assert backup.port=='tcp://paws-esp32.local:3333'
    assert m.get_link() is backup
    backup._running=False
    assert m.get_link().port=='/dev/ttyAMA0'
    assert len(opened)==3


def test_kx134_acceleration_is_not_gyro_or_yaw_readiness(link):
    obj,now=link
    obj._handle_line('ACC,134,0.0,0.0,-9.80665')
    assert obj.latest_accel()==(134.,0.,0.,-9.80665)
    assert obj.latest_imu() is None
    assert obj.latest_attitude() is None
    now[0]+=.6
    assert obj.latest_accel() is None


@pytest.mark.parametrize('packet',['ACC,INVALID','ACC,134,nan,0,0','ACC,134,inf,0,0',
    'ACC,271,0,0,0','ACC,132,40,0,0','ACC,134,0,0','ACC,134,0,0,0,0'])
def test_invalid_acceleration_clears_reading(link,packet):
    obj,_=link
    obj._handle_line('ACC,132,0,0,9.80665')
    assert obj.latest_accel() is not None
    obj._handle_line(packet)
    assert obj.latest_accel() is None


def test_estimated_heading_avoidance_requires_camera_and_sonar():
    import threading
    from unittest.mock import patch
    from rover_dashboard import Runtime
    from auto_io import DemoIO
    with patch.object(threading.Thread, 'start'):
        r=Runtime(DemoIO(),open_loop_auto=True,obstacle_avoidance=True)
    s=dict(connected=True,imu_ready=False,sonar_cm=100,vision_ready=True)
    r.auto.check(s)
    assert r.snapshot()['obstacle_avoidance'] is True
    with pytest.raises(ValueError,match='camera'):
        r.auto.check(dict(s,vision_ready=False))
    with pytest.raises(ValueError,match='sonar'):
        r.auto.check(dict(s,sonar_cm=None))

@pytest.mark.parametrize("message", ["SONAR,NO_ECHO", "SONAR,NO_RANGE"])
def test_no_echo_command_requires_permission_and_fresh_telemetry(link, message):
    obj, now = link
    obj._handle_line(message)
    assert obj.status()['sonar_state'] == 'no_echo'
    assert obj.send_command(.15, 0) == (0, 0)
    assert obj.send_command(.15, 0, allow_no_echo=True) == (.12, 0)
    assert obj._ser.sent[-1] == b'CNO,0.120,0.00\n'
    now[0] += .4
    assert obj.status()['sonar_state'] == 'unavailable'
    assert obj.send_command(.15, 0, allow_no_echo=True) == (0, 0)
    obj._handle_line('SONAR,20')
    assert obj.send_command(.15, 0, allow_no_echo=True) == (0, 0)


def test_auto_search_allows_no_echo_until_camera_clearance_is_lost():
    nav = AutoSearch()
    data = sensors(sonar_state='no_echo')
    data['sonar_cm'] = None
    nav.start(5, data)
    assert nav.step(data)[0] == .12
    data['vision_ready'] = False
    assert nav.step(data) == (0, 0)
    assert not nav.active
