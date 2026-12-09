import json
import time
from threading import Event
from types import SimpleNamespace

from run_recording import RunCapture


def test_recording_keeps_before_and_after_samples_and_syncs_frame(tmp_path, monkeypatch):
    polled = Event()

    def power(*args, **kwargs):
        polled.set()
        return SimpleNamespace(stdout='throttled=0x50005')

    monkeypatch.setattr('run_recording.subprocess.run', power)
    capture = RunCapture()
    start = time.monotonic()
    sensors = dict(sonar_received_s=start-.02, sonar_cm=135., gyro_dps=[0, 1, 2],
                   ground_frame_id=start-.6, ground_completed_s=start-.1,
                   ground_inference_s=.48, ground_age_s=.6, ground_view=object())

    def sample(t, frame, mode, reason):
        capture.sample(t, sensors, frame, (.12, -16), (0., 0.), mode, 'swerve', reason)

    sample(start-.5, (start-.55, b'first'), 'off', 'Ready')
    capture.start(tmp_path, 'demo', start)
    run = capture.run
    assert polled.wait(timeout=2)
    sample(start+.1, (start+.02, b'second'), 'auto', 'Swerving')
    sample(start+.15, (start+.12, b'third'), 'auto', 'Swerving')
    capture.stopped(start+.2, 'Waiting for verified clearance')
    sample(start+.3, (start+.12, b'third'), 'off', 'Waiting')
    sample(start+2.3, (start+2.2, b'last'), 'off', 'Waiting')
    run.worker.join(timeout=3)
    assert not run.worker.is_alive()
    rows = [json.loads(line) for line in (run.path / 'telemetry.jsonl').read_text().splitlines()]
    samples = [row for row in rows if row['kind'] == 'control']
    assert [row['t'] for row in samples] == [-.5, .1, .15, .3, 2.3]
    assert (run.path / samples[1]['frame_file']).read_bytes() == b'second'
    assert (run.path / samples[2]['frame_file']).read_bytes() == b'third'
    assert 'frame_file' not in samples[3]
    assert samples[1]['camera_capture_s'] == start+.02
    assert samples[1]['sonar_received_s'] == start-.02
    assert samples[1]['ground_completed_s'] == start-.1 and samples[1]['mask_usable']
    assert samples[1]['gyro_dps'] == [0, 1, 2]
    assert samples[1]['requested'] == [.12, -16] and samples[1]['sent'] == [0., 0.]
    assert any(row.get('undervoltage') for row in rows)
    assert rows[-1]['result'] == 'Waiting for verified clearance'
