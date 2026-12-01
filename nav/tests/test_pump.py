import threading
from unittest.mock import patch
import pytest
from rover_dashboard import Runtime

class IO:
    demo=False
    def __init__(self):self.calls=[]
    def send(self,*args):return args
    def pump(self,on):self.calls.append(on)
    def snapshot(self):return dict(connected=True,sonar_cm=100)

def runtime():
    io=IO()
    with patch.object(threading.Thread,'start'):r=Runtime(io)
    r.sensors=io.snapshot()
    return r,io

def test_pump_on_requires_connected_stationary_rover():
    r,io=runtime()
    r.command(dict(action='pump',on=True,owner='browser-one'))
    assert io.calls==[True] and r.pump_requested
    r.stop()
    assert io.calls[-1] is False
    r.mode='manual'
    with pytest.raises(ValueError):r.command(dict(action='pump',on=True,owner='browser-one'))

def test_pump_off_remains_allowed():
    r,io=runtime()
    r.command(dict(action='pump',on=False,owner='browser-one'))
    assert io.calls==[False]
