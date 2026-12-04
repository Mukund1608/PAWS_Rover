"""Save the camera frames of a test run next to its log, for data collection.

For every run that is logged (real rover only) the folder  nav/test_runs/<run>_frames/  gets:
  * one JPEG per recorded frame, named by frame_id (the exact image the detector ran on);
  * frames.jsonl, one line per frame: frame_id, t (seconds since the test started, the same clock as the
    'samples' in the run log), the file, the detector backend and every detection (kind, label, confidence,
    box in pixels, bearing left/right in degrees).
The run log's samples carry the same frame_id, plus the gyro, yaw, sonar and steering, so a frame can be
joined to the sensor readings around it (or by t, to interpolate between control cycles).

Nothing here may slow or stop the rover: offer() never blocks and never raises, the files are written by a
background thread from a small queue (frames are dropped, and counted, if the disk cannot keep up), and
recording stops by itself when the disk is nearly full or the run has recorded `max_frames`.
"""
import json
import os
import queue
import shutil
import threading
import time
from pathlib import Path


class FrameRecorder:
    def __init__(self, directory, started, every=1, queue_size=40, min_free_bytes=1 << 30, max_frames=3000):
        self.directory = Path(directory)
        self.started = started  # time.monotonic() when the test started (frame times are relative to it)
        self.every = max(1, int(every))
        self.min_free_bytes = min_free_bytes
        self.max_frames = max_frames
        self.queue = queue.Queue(maxsize=queue_size)
        self.offered = self.recorded = self.dropped = self.bytes = 0
        self.stopped = None  # why recording ended early, if it did
        self.closed = False
        self.last_frame_id = None
        self.thread = None
        self.lock = threading.Lock()
        self.index = None
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            self.index = (self.directory / 'frames.jsonl').open('a')
            self.thread = threading.Thread(target=self._writer, daemon=True)
            self.thread.start()
        except OSError as error:
            self.stopped = f'could not create the frames folder: {error}'

    # ---- called from the camera thread (never blocks, never raises) --------------------------
    def offer(self, frame_id, jpeg, captured_at, detections=(), backend=None):
        try:
            if self.closed or self.stopped or not jpeg or frame_id is None or frame_id == self.last_frame_id:
                return False
            self.last_frame_id = frame_id
            self.offered += 1
            if (self.offered - 1) % self.every:
                return False
            item = (frame_id, bytes(jpeg), round(captured_at - self.started, 3), list(detections), backend)
            self.queue.put_nowait(item)
            return True
        except queue.Full:
            self.dropped += 1
            return False
        except Exception:
            return False

    # ---- background writer -------------------------------------------------------------------
    def _writer(self):
        while True:
            item = self.queue.get()
            if item is None:
                return
            try:
                self._write(*item)
            except Exception as error:  # a full disk or a vanished folder must not stop anything
                self.stopped = self.stopped or f'write failed: {error}'

    def _write(self, frame_id, jpeg, t, detections, backend):
        if self.stopped:
            return
        if self.recorded >= self.max_frames:
            self.stopped = f'frame limit {self.max_frames} reached'
            return
        if self.recorded % 20 == 0 and shutil.disk_usage(self.directory).free < self.min_free_bytes:
            self.stopped = 'disk nearly full'
            return
        name = f'{frame_id:06d}.jpg'
        with (self.directory / name).open('wb') as handle:
            handle.write(jpeg)
        line = dict(frame_id=frame_id, t=t, file=name, backend=backend, detections=detections)
        self.index.write(json.dumps(line, default=str) + '\n')
        self.index.flush()
        with self.lock:
            self.recorded += 1
            self.bytes += len(jpeg)
            if self.recorded % 10 == 0:
                os.fsync(self.index.fileno())

    # ---- reporting ---------------------------------------------------------------------------
    def summary(self):
        with self.lock:
            return dict(folder=self.directory.name, recorded=self.recorded, dropped=self.dropped, every=self.every,
                        megabytes=round(self.bytes / 1e6, 1), stopped=self.stopped)

    def close(self):
        """Write everything still queued, close the files and return the summary."""
        if not self.closed:
            self.closed = True
            if self.thread:
                try:
                    self.queue.put(None, timeout=5)
                except queue.Full:
                    pass
                self.thread.join(timeout=10)
            if self.index:
                try:
                    self.index.flush()
                    os.fsync(self.index.fileno())
                    self.index.close()
                except (OSError, ValueError):
                    pass
        return self.summary()


def describe(pets, obstacles):
    """Detections (as returned by detector_backends.detect) in a form that can be written as JSON."""
    out = []
    for kind, items in (('pet', pets), ('obstacle', obstacles)):
        for item in items:
            row = dict(kind=kind, label=item['label'], conf=round(item['conf'], 3), box=[round(v, 1) for v in item['box']])
            obstacle = item.get('obstacle')
            if obstacle is not None:
                row.update(left_deg=round(obstacle.left_deg, 1), right_deg=round(obstacle.right_deg, 1),
                           closeness=round(obstacle.closeness, 2))
            out.append(row)
    return out
