"""compare_runs.py: heading comparison between avoid-test logs."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import compare_runs


def make_run(tmp_path, name, bias=0., right_gain=1.2, left_gain=1.2, gyro_scale=1.):
    """A synthetic run: still for 0.5 s, then a right turn out, a left turn back, then straight."""
    samples, yaw, t = [], 0., 0.
    script = [('follow', 0., 5), ('swerve', 30., 15), ('pass', -10., 10), ('rejoin', -25., 15), ('follow', 0., 20)]
    index = 0
    for phase, steer, count in script:
        for _ in range(count):
            moving = index >= 5
            gain = right_gain if steer > 0 else left_gain
            rate = steer * gain if moving else 0.
            samples.append(dict(t=round(t, 2), phase=phase, yaw=round(yaw, 2), yaw_deg=100. + yaw,
                                motor=[.12 if moving else 0., steer if moving else 0.],
                                gyro_dps=[0., 0., rate * gyro_scale + bias], x=0., y=0.))
            yaw += rate * .1
            t += .1
            index += 1
    record = dict(test='avoid', started=name, result='Passed: test', seconds=round(t, 1), settings={}, events=[],
                  extra={}, samples=samples)
    path = tmp_path / f'{name}_avoid.json'
    path.write_text(json.dumps(record))
    return path


def test_stationary_gyro_bias_is_found(tmp_path):
    path = make_run(tmp_path, '20260101_000001', bias=.8)
    row, _ = compare_runs.analyse(path, False)
    assert abs(row['bias'] - .8) < .01


def test_left_and_right_turn_gains_are_measured_separately(tmp_path):
    path = make_run(tmp_path, '20260101_000002', right_gain=1.0, left_gain=1.5)
    row, _ = compare_runs.analyse(path, False)
    assert abs(row['gain_right'] - 1.0) < .05 and abs(row['gain_left'] - 1.5) < .05


def test_gyro_sum_is_compared_with_the_reported_yaw_change(tmp_path):
    good, _ = compare_runs.analyse(make_run(tmp_path, '20260101_000003'), False)
    drifting, _ = compare_runs.analyse(make_run(tmp_path, '20260101_000004', gyro_scale=.7), False)
    assert abs(good['gyro_ratio'][0] - good['gyro_ratio'][1]) < 3
    assert drifting['gyro_ratio'][0] < .8 * drifting['gyro_ratio'][1]  # the gyro saw 30% less turning than the yaw


def test_old_logs_without_gyro_columns_still_work(tmp_path):
    path = make_run(tmp_path, '20260101_000005')
    record = json.loads(path.read_text())
    for sample in record['samples']:
        del sample['gyro_dps']
    path.write_text(json.dumps(record))
    row, lines = compare_runs.analyse(path, True)
    assert row['bias'] is None and row['gyro_ratio'] is None and lines


def test_the_summary_table_prints(tmp_path):
    make_run(tmp_path, '20260101_000006')
    assert compare_runs.main([str(tmp_path), '--phases']) == 0
