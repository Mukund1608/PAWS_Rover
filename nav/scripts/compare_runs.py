"""Compare the heading behaviour of avoid-test runs, run after run.

    python3 nav/scripts/compare_runs.py                     # every avoid run in nav/test_runs
    python3 nav/scripts/compare_runs.py path/to/logs        # another folder (e.g. copied off the Pi)
    python3 nav/scripts/compare_runs.py path/to/logs --phases   # also the per-phase breakdown of each run

For every run it reports (all from the JSON files written by run_logger.py):
  * how it ended;
  * gyro bias: the mean gyro z rate (deg/s) while the rover was still before it moved. A rover that is not
    turning should read about 0; a steady offset turns into heading error over a 20 s run;
  * the yaw swing out (swerve) and back (rejoin), and the heading when it declared "back on the line";
  * turn gain: how many deg/s of yaw per degree of steering, measured separately for the right turn (swerve) and
    the left turn (rejoin). If left and right differ, the return is not the mirror image of the swerve;
  * gyro check: the total turning (left and right both counted) of the ESP32's integrated yaw vs the same total
    from adding up the gyro z rate while moving. The two should agree. If not, the integrated heading is not
    trustworthy;
  * heading drift while "following": yaw change per second in the follow phase (a straight line should be 0).
Runs logged before gyro rates were recorded show '-' for the gyro columns.
"""
import json
import statistics
import sys
from pathlib import Path


def load(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def gz(sample):
    rates = sample.get('gyro_dps')
    return rates[2] if isinstance(rates, list) and len(rates) >= 3 else None


def steer_applied(sample):
    motor = sample.get('motor')
    return motor[1] if isinstance(motor, list) and len(motor) >= 2 else None


def phases(samples):
    """Contiguous runs of samples with the same phase: [(phase, [samples])]."""
    out = []
    for sample in samples:
        if out and out[-1][0] == sample.get('phase'):
            out[-1][1].append(sample)
        else:
            out.append((sample.get('phase'), [sample]))
    return out


def gyro_bias(samples):
    """Mean gz while the motors have not yet moved (first samples with zero throttle)."""
    still = []
    for sample in samples:
        motor = sample.get('motor')
        if motor and motor[0] > 0:
            break
        value = gz(sample)
        if value is not None:
            still.append(value)
    return (statistics.mean(still), len(still)) if len(still) >= 3 else (None, len(still))


def integrate_gz(samples, absolute=False):
    """Sum of gz*dt over the samples (deg); with absolute=True the total turning, left and right both counted.
    None without gyro data."""
    total, count = 0., 0
    for before, after in zip(samples, samples[1:]):
        value = gz(before)
        if value is not None:
            total += (abs(value) if absolute else value) * (after['t'] - before['t'])
            count += 1
    return total if count >= 3 else None


def total_turning(samples):
    """Sum of the size of every yaw change between samples (deg): how much the reported heading turned in all."""
    total = 0.
    for before, after in zip(samples, samples[1:]):
        if before.get('yaw_deg') is not None and after.get('yaw_deg') is not None:
            total += abs((after['yaw_deg'] - before['yaw_deg'] + 180) % 360 - 180)
    return total


def turn_gain(samples, sign):
    """Median of (yaw rate)/(applied steering) over the samples where the wheels are well over to one side.

    `sign` +1 = right turn, -1 = left. Yaw rate is measured over about 0.3 s."""
    gains = []
    for i in range(len(samples) - 3):
        a, b = samples[i], samples[i + 3]
        steer = steer_applied(a)
        dt = b['t'] - a['t']
        if steer is None or sign * steer < 15 or dt < .2 or None in (a.get('yaw_deg'), b.get('yaw_deg')):
            continue
        delta = (b['yaw_deg'] - a['yaw_deg'] + 180) % 360 - 180
        gains.append(delta / dt / steer)
    return statistics.median(gains) if len(gains) >= 3 else None


def fmt(value, spec='{:+.1f}', none='-'):
    return none if value is None else spec.format(value)


def analyse(path, show_phases):
    run = load(path)
    if not run or not run.get('samples'):
        return None
    samples = run['samples']
    bias, bias_n = gyro_bias(samples)
    by_phase = phases(samples)
    row = dict(run=Path(path).name[:15], result=run['result'][:46], seconds=run['seconds'], bias=bias,
               swerve_peak=None, rejoin_peak=None, handover=None, final_yaw=samples[-1].get('yaw'),
               gain_right=turn_gain(samples, +1), gain_left=turn_gain(samples, -1), gyro_ratio=None, follow_drift=None,
               final_x=samples[-1].get('x'), final_y=samples[-1].get('y'))
    swerve = [s['yaw'] for s in samples if s.get('phase') == 'swerve' and 'yaw' in s]
    rejoin = [s['yaw'] for s in samples if s.get('phase') == 'rejoin' and 'yaw' in s]
    row['swerve_peak'] = max(swerve) if swerve else None
    row['rejoin_peak'] = min(rejoin) if rejoin else None
    follow_after = [s for s in samples if s.get('phase') == 'follow' and rejoin and s['t'] > run_time_of_last(samples, 'rejoin')]
    if follow_after:
        row['handover'] = follow_after[0].get('yaw')
        span = follow_after[-1]['t'] - follow_after[0]['t']
        if span > 1:
            row['follow_drift'] = (follow_after[-1]['yaw'] - follow_after[0]['yaw']) / span
    moving = [s for s in samples if (s.get('motor') or [0])[0] > 0]
    if len(moving) > 5:
        integrated = integrate_gz(moving, absolute=True)
        if integrated is not None:
            row['gyro_ratio'] = (integrated, total_turning(moving))
    phase_lines = []
    if show_phases:
        for name, chunk in by_phase:
            if len(chunk) < 2:
                continue
            start, end = chunk[0], chunk[-1]
            dyaw = end.get('yaw', 0) - start.get('yaw', 0)
            note = f"    {name or '-':8} {start['t']:5.1f}-{end['t']:5.1f} s  yaw {start.get('yaw', 0):+5.1f} -> {end.get('yaw', 0):+5.1f} ({dyaw:+5.1f} deg)"
            integrated = integrate_gz(chunk)
            if integrated is not None:
                note += f"  gyro sum {integrated:+6.1f} deg"
            phase_lines.append(note)
    return row, phase_lines


def run_time_of_last(samples, phase):
    times = [s['t'] for s in samples if s.get('phase') == phase]
    return times[-1] if times else 0.


def main(argv):
    show_phases = '--phases' in argv
    args = [a for a in argv if not a.startswith('--')]
    folder = Path(args[0]) if args else Path(__file__).resolve().parents[1] / 'test_runs'
    files = sorted(set(folder.glob('*_avoid*.json')) | set(folder.glob('*_demo.json')))
    if not files:
        print(f'No avoid runs found in {folder}')
        return 1
    rows = []
    print(f'{len(files)} avoid log(s) in {folder}\n')
    for path in files:
        result = analyse(path, show_phases)
        if result is None:
            continue
        rows.append(result[0])
        if show_phases:
            print(f"{result[0]['run']}  {result[0]['result']}")
            print('\n'.join(result[1]) or '    (too short)')
    print('\n' + ' run              | result                                         | sec  | gyro bias | swerve peak | rejoin peak | handover yaw | follow drift | turn gain R / L | total turn: gyro vs yaw | end x, y')
    print('-' * 225)
    for r in rows:
        ratio = '-' if r['gyro_ratio'] is None else f"{r['gyro_ratio'][0]:+6.1f} vs {r['gyro_ratio'][1]:+6.1f}"
        print(f" {r['run']:16} | {r['result']:46} | {r['seconds']:4.1f} | {fmt(r['bias'], '{:+.2f} dps'):>9} | "
              f"{fmt(r['swerve_peak'], '{:+.0f} deg'):>11} | {fmt(r['rejoin_peak'], '{:+.0f} deg'):>11} | "
              f"{fmt(r['handover'], '{:+.1f} deg'):>12} | {fmt(r['follow_drift'], '{:+.2f} dps'):>12} | "
              f"{fmt(r['gain_right'], '{:.2f}')} / {fmt(r['gain_left'], '{:.2f}'):<6} | {ratio:>23} | "
              f"{fmt(r['final_x'], '{:+.2f}')}, {fmt(r['final_y'], '{:.1f}')}")
    print('\nHow to read it: turn gain R and L should be about the same size (left is negative, so compare the sizes).'
          ' A gyro bias above about 0.3 dps, a gyro total that does not match the yaw total, or a follow drift away from 0'
          ' means the heading the course relies on is not trustworthy.')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
