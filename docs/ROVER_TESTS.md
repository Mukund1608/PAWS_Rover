# Rover tests (nodes 0-3)

The software is validated in simulation and the hardware works. These tests find
out what works on the real rover, **one behaviour at a time**, in order. Do not
combine them. Set-up first: [first-step-after-merge.md](first-step-after-merge.md).

| Node | Script (in `nav/`) | What the rover does | PASS means |
|---|---|---|---|
| 0 | `scripts/node0_preflight.py` | Nothing drives. Checks ESP32 link, front sonar, steering (a person confirms the front wheels turn), camera + detector speed | every check passes |
| 1 | `scripts/node1_straight.py` | When triggered, drives straight for `--seconds` (5), then stops | ran the full time |
| 2 | `scripts/node2_pet_stop.py` | Drives straight; stops when a dog/cat is seen in 3 frames in a row (`--seconds` 15) | stopped on a pet |
| 3 | `scripts/node3_avoid.py` | Drives straight; when the camera sees an obstacle it steers around it slowly, then goes straight again (`--seconds` 20) | swerved and got past |

Each script: no flag = **dry run** (nothing is sent; nodes 2 and 3 still run the
camera and show decisions). Add `--drive` to move. Trigger = press Enter, then a
3 s countdown (`--no-wait` = 5 s countdown, for SSH without a keyboard). Ctrl+C
stops the rover at any time. Live view for nodes 2 and 3: `http://<Pi IP>:8081`.

```bash
python scripts/node0_preflight.py            # every session, first
python scripts/node1_straight.py --drive
python scripts/node2_pet_stop.py --drive
python scripts/node3_avoid.py --drive
```

## Scene (set up before each run)

- Node 1: a clear line of about 3 m or more, nothing within 50 cm ahead.
- Node 2: a pet (or a photo that COCO sees as a dog/cat) on the line, in the camera's view.
- Node 3: a chair or person on the line. The camera only knows COCO classes (chair,
  person, couch, ...). It does **not** see walls, boxes or cones.

## Rules that are always on

- Throttle is capped at 0.2 (firmware). Steering is within 30 degrees (+ = right).
- The ESP32 refuses forward motion without a fresh sonar echo of at least 40 cm.
  The scripts end a run at under 50 cm ("sonar backstop", counted as FAIL).
- A start-up check that fails stops the run before the rover moves.
- No heading sensor: "straight" is open loop and drifts. Fix it with `--trim <degrees>`
  after measuring the drift. Node 3 does not steer back to the original line.

## How a run ends

Every run stops the rover at the end, whatever the reason. Ctrl+C is never scored.

| Node | PASS | FAIL |
|---|---|---|
| 1 | `--seconds` elapsed | sonar under 50 cm, firmware refused forward motion, link lost |
| 2 | a pet confirmed in 3 frames in a row | `--seconds` elapsed with no pet, sonar under 50 cm, firmware refused, link lost |
| 3 | swerved, then 2 s of clear path (it stops there; it does not carry on) | obstacle too close or no gap (STOP), no obstacle ever close enough before `--seconds`, still swerving at `--seconds`, sonar under 50 cm, firmware refused, link lost |

## Assumptions (defaults chosen, change them if wrong)

1. **"Secondary tests"** = node 0, the automatic start-up checks, and the tape-measure
   questions asked after a live run.
2. **Trigger** = Enter at the terminal, then a 3 s countdown. `--no-wait` = 5 s countdown.
   A dashboard button is not built.
3. **Run lengths** = 5 s (node 1), 15 s (node 2), 20 s (node 3). The speed at throttle 0.2
   is unmeasured, so node 1's first run shows how far 5 s goes. Set `--seconds` to fit the room.
4. **Node 2 stops at the first confirmed sighting** (3 frames in a row), which may be far
   from the pet. `--stop-closeness 0.75` makes it stop only when the pet is close.
5. **Node 3 ends 2 s after the path is clear** (`--after-pass-s`) and does not rejoin the
   original line. Swerve-and-rejoin is a later build.
6. **Node 3 swerves at throttle 0.15** (`--slow-factor 0.75` of 0.2). The ESC's minimum
   throttle that moves the rover is unmeasured; if it stalls while swerving, raise it.
7. **The 50 cm sonar backstop ends the run as a FAIL** (the older lawnmower script paused
   and waited instead). The firmware's own limit is 40 cm.
8. **Straight = steering `--trim` (default 0)**, open loop. There is no heading sensor.
9. **Start-up checks are strict:** a missing sonar reading, anything under 50 cm ahead,
   or a front wheel that does not turn (node 3) stops the run before the rover moves.
10. **The steering pin is GPIO18** on the rover. This branch's firmware source and wiring
    docs still say GPIO26 until the hardware team pushes their change.
11. **Results are git-ignored.** Send the JSON files back by hand.

## Results

Every run saves `nav/test_runs/<time>_<node>.json` (git-ignored): the checks, events,
a sample every 0.1 s, the outcome, FPS and first-sighting data (nodes 2-3), the
stopping distance from the sonar when something is ahead, and the tape-measure
numbers you type in afterwards (distance, drift, gap to the pet or obstacle).
Send these files back after each session. The speed at throttle 0.2 comes out of
node 1's distance answer.

## Later

The older tests are in `nav/scripts/later_tests/` (`box_test.py`,
`lawnmower_circuit.py`, `lawnmower_with_detection.py`; see
[later_tests/LAWNMOWER_WITH_DETECTION.md](later_tests/LAWNMOWER_WITH_DETECTION.md)).
Run them only after nodes 1-3 pass. Their timings were guessed at throttle 0.3 and
need re-tuning at 0.2. Unit tests for the nodes: `nav/tests/test_node_kit.py`.
