"""Write one record per dashboard test run, so results can be read after a testing session.

Each run saves  nav/test_runs/<date>_<time>_<test>.json  (settings, events, a sample every
control cycle, the outcome) and adds one row to  nav/test_runs/SUMMARY.md.
While the test runs the file is rewritten every couple of seconds (marked "in progress") and
forced onto the disk, so a crash or power loss keeps everything up to the last few seconds.
Only real-rover runs are logged (the simulator is skipped by the caller). Logging never
raises: a full disk or a missing folder must not stop a drive test.
"""
import json
import os
import time
from pathlib import Path

SUMMARY_HEADER = ('| Run | Test | Result | Seconds | Route y (m) | Detours | Max offset (m) | Min sonar (cm) |\n'
                  '|---|---|---|---|---|---|---|---|\n')


class RunLogger:
    IN_PROGRESS = 'in progress (the test did not finish cleanly if this is still shown)'

    def __init__(self, directory, name, settings=None, wall_clock=time.time, save_every=2.0, live=None):
        self.directory = Path(directory)
        self.name = name
        self.settings = dict(settings or {})
        self.wall_clock = wall_clock
        self.started = wall_clock()
        self.save_every = save_every
        self.live = live  # optional callable returning (events, extra) to include in the running saves
        self.last_save = self.started
        self.samples = []
        self.events = []
        self.closed = False

    @property
    def path(self):
        stamp = time.strftime('%Y%m%d_%H%M%S', time.localtime(self.started))
        return self.directory / f'{stamp}_{self.name}.json'

    def sample(self, t, *, checkpoint=True, **fields):
        if not self.closed:
            self.samples.append(dict(t=round(t, 2), **fields))
            if checkpoint and self.wall_clock() - self.last_save >= self.save_every:
                self.last_save = self.wall_clock()
                self.save(self.IN_PROGRESS)

    def save(self, result, events=None, extra=None):
        """Write the record now (atomically, forced to disk). Returns the path, or None on failure."""
        if events is None and extra is None and self.live:
            try:
                events, extra = self.live()
            except Exception:  # the course must never be stopped by its own logging
                events, extra = None, None
        record = dict(test=self.name, started=time.strftime('%Y%m%d_%H%M%S', time.localtime(self.started)),
                      result=result, seconds=round(self.wall_clock() - self.started, 1), settings=self.settings,
                      events=self.events + [list(e) for e in (events or [])], extra=extra or {}, samples=self.samples)
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            path = self.path
            temp = path.with_suffix('.json.tmp')
            with temp.open('w') as handle:
                handle.write(json.dumps(record, indent=1, default=str))
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temp, path)
            self._sync_directory()
            return record, path
        except OSError as error:
            print(f'Could not save the test log: {error}', flush=True)
            return None

    def _sync_directory(self):
        try:
            fd = os.open(self.directory, os.O_RDONLY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        except OSError:
            pass

    def event(self, t, text):
        if not self.closed:
            self.events.append([round(t, 2), text])

    def finish(self, result, events=None, extra=None):
        """Save the record once. Returns the file path, or None if it could not be written."""
        if self.closed:
            return None
        self.closed = True
        saved = self.save(result, events if events is not None else [], extra if extra is not None else {})
        if saved is None:
            return None
        record, path = saved
        try:
            self._summary(record)
        except OSError as error:
            print(f'Could not save the test log: {error}', flush=True)
        return path

    def _summary(self, record):
        sonar = [s['sonar_cm'] for s in self.samples if isinstance(s.get('sonar_cm'), (int, float))]
        last = self.samples[-1] if self.samples else {}
        row = (f"| {record['started']} | {self.name} | {record['result'].replace('|', '/')} | {record['seconds']} | "
               f"{last.get('y', '')} | {last.get('detours', '')} | {record['extra'].get('max_offset_m', '')} | "
               f"{round(min(sonar)) if sonar else ''} |\n")
        summary = self.directory / 'SUMMARY.md'
        with summary.open('a') as handle:
            if summary.stat().st_size == 0:
                handle.write(SUMMARY_HEADER)
            handle.write(row)
            handle.flush()
            os.fsync(handle.fileno())
