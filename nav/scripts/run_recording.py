"""Bounded, asynchronous camera and telemetry capture for real rover runs."""
import json
import queue
import subprocess
import threading
import time
from collections import deque
from pathlib import Path
from uuid import uuid4


class RunRecording:
    def __init__(self, directory, name, started):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.path = Path(directory) / f'{stamp}_{name}_{uuid4().hex[:8]}'
        self.started = started
        self.pending = queue.Queue(maxsize=64)
        self.done = threading.Event()
        self.dropped = 0
        self.stop_at = None
        self.result = None
        self.worker = threading.Thread(target=self.write, daemon=True)
        self.worker.start()

    def submit(self, row, jpeg):
        if self.done.is_set():
            return
        try:
            self.pending.put_nowait((row, jpeg))
        except queue.Full:
            self.dropped += 1

    def write(self):
        last_power = float('-inf')
        power_available = True
        try:
            self.path.mkdir(parents=True)
            with (self.path / 'telemetry.jsonl').open('w', encoding='utf-8', buffering=1) as stream:
                def emit(row):
                    stream.write(json.dumps(dict(t=round(row['monotonic_s']-self.started, 6), **row))+'\n')

                while not self.done.is_set() or not self.pending.empty():
                    now = time.monotonic()
                    if power_available and not self.done.is_set() and now-last_power >= 1.:
                        last_power = now
                        try:
                            output = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True,
                                                    text=True, timeout=.3, check=True).stdout
                            bits = int(output.strip().split('=', 1)[1], 16)
                            emit(dict(kind='power', monotonic_s=time.monotonic(), flags=bits,
                                      undervoltage=bool(bits & 1), throttled=bool(bits & 4),
                                      undervoltage_since_boot=bool(bits & (1 << 16))))
                        except (OSError, subprocess.SubprocessError, ValueError, IndexError):
                            power_available = False
                            emit(dict(kind='power', monotonic_s=time.monotonic(), unavailable=True))
                    try:
                        row, jpeg = self.pending.get(timeout=.1)
                    except queue.Empty:
                        continue
                    if jpeg:
                        filename = 'frame_' + str(round(row['camera_capture_s']*1e6)) + '.jpg'
                        (self.path / filename).write_bytes(jpeg)
                        row = dict(row, frame_file=filename)
                    emit(row)
                emit(dict(kind='end', monotonic_s=time.monotonic(), stop_at=self.stop_at,
                          result=self.result, dropped_samples=self.dropped))
        except OSError as error:
            print(f'Could not record rover run: {error}', flush=True)
        finally:
            self.done.set()


class RunCapture:
    """Keep two seconds in memory before Start and two seconds after neutral."""
    def __init__(self):
        self.recent = deque(maxlen=30)
        self.last_capture = None
        self.run = None

    def start(self, directory, name, now):
        self.close()
        self.run = RunRecording(directory, name, now)
        for row, jpeg in self.recent:
            if now-row['monotonic_s'] <= 2.:
                self.run.submit(row, jpeg)

    def stopped(self, now, reason):
        if self.run and self.run.stop_at is None:
            self.run.stop_at, self.run.result = now, reason

    def close(self):
        if self.run:
            self.run.done.set()
            self.run = None

    def sample(self, now, sensors, frame, requested, sent, mode, phase, reason):
        captured, jpeg = frame
        if (not captured or captured == self.last_capture
                or not jpeg or len(jpeg) > 512_000):
            jpeg = None
        else:
            self.last_capture = captured
        row = dict(kind='control', monotonic_s=now, mode=mode, phase=phase, reason=reason,
                   camera_capture_s=captured or None, requested=list(requested),
                   sent=list(sent) if sent is not None else None)
        for key in ('frame_id', 'vision_capture_s', 'sonar_cm', 'sonar_state', 'sonar_received_s', 'imu_received_s', 'att_received_s', 'motor_received_s',
                    'motor', 'yaw_deg', 'gyro_dps', 'imu_ready', 'ground_frame_id',
                    'ground_age_s', 'ground_inference_s', 'ground_completed_s'):
            row[key] = sensors.get(key)
        row['mask_usable'] = sensors.get('ground_view') is not None
        self.recent.append((row, jpeg))
        if self.run is None:
            return
        self.run.submit(row, jpeg)
        if mode == 'off':
            self.stopped(now, reason)
        if self.run.stop_at is not None and now-self.run.stop_at >= 2.:
            self.close()
