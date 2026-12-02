"""Write one record per dashboard test run, so results can be read after a testing session.

Each run saves  nav/test_runs/<date>_<time>_<test>.json  (settings, events, a sample every
control cycle, the outcome) and adds one row to  nav/test_runs/SUMMARY.md.
Only real-rover runs are logged (the simulator is skipped by the caller). Logging never
raises: a full disk or a missing folder must not stop a drive test.
"""
import json
import time
from pathlib import Path

SUMMARY_HEADER = ('| Run | Test | Result | Seconds | Route y (m) | Detours | Max offset (m) | Min sonar (cm) |\n'
                  '|---|---|---|---|---|---|---|---|\n')


class RunLogger:
    def __init__(self, directory, name, settings=None, wall_clock=time.time):
        self.directory = Path(directory)
        self.name = name
        self.settings = dict(settings or {})
        self.wall_clock = wall_clock
        self.started = wall_clock()
        self.samples = []
        self.events = []
        self.closed = False

    def sample(self, t, **fields):
        if not self.closed:
            self.samples.append(dict(t=round(t, 2), **fields))

    def event(self, t, text):
        if not self.closed:
            self.events.append([round(t, 2), text])

    def finish(self, result, events=None, extra=None):
        """Save the record once. Returns the file path, or None if it could not be written."""
        if self.closed:
            return None
        self.closed = True
        stamp = time.strftime('%Y%m%d_%H%M%S', time.localtime(self.started))
        record = dict(test=self.name, started=stamp, result=result, seconds=round(self.wall_clock() - self.started, 1),
                      settings=self.settings, events=self.events + [list(e) for e in (events or [])],
                      extra=extra or {}, samples=self.samples)
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            path = self.directory / f'{stamp}_{self.name}.json'
            path.write_text(json.dumps(record, indent=1, default=str))
            self._summary(record)
            return path
        except OSError as error:
            print(f'Could not save the test log: {error}', flush=True)
            return None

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
