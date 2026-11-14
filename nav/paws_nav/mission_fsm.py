"""Mission state machine for the PAWS rover.

Pure Python, no ROS dependency. The FSM owns its own state: current
MissionState, the active Target (if any), and how long it's been in the
current state. A future ROS node advances it by translating incoming
messages (CV detections, GPS proximity checks, actuator "done" signals)
into MissionEvent calls, and publishes `.state` on its own topic.
"""

import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional


class MissionState(Enum):
    INITIALIZING = auto()
    SEARCHING = auto()
    APPROACHING = auto()
    COMFORTING = auto()
    DELIVERING = auto()
    REPORTING = auto()
    RETURNING = auto()


class MissionEvent(Enum):
    INIT_COMPLETE = auto()
    TARGET_DETECTED = auto()
    TARGET_LOST = auto()
    TARGET_REACHED = auto()
    COMFORT_COMPLETE = auto()
    DELIVERY_COMPLETE = auto()
    REPORT_SENT = auto()


@dataclass
class Target:
    """A detection from the CV pipeline (e.g. a dog) that the rover is tracking."""

    label: str
    confidence: float
    distance_m: Optional[float] = None


# (from_state, event) -> to_state. Any (state, event) pair not listed here
# is an illegal transition and raises ValueError -- e.g. TARGET_REACHED
# while still SEARCHING, or TARGET_DETECTED while COMFORTING.
_TRANSITIONS = {
    (MissionState.INITIALIZING, MissionEvent.INIT_COMPLETE): MissionState.SEARCHING,
    (MissionState.SEARCHING, MissionEvent.TARGET_DETECTED): MissionState.APPROACHING,
    (MissionState.APPROACHING, MissionEvent.TARGET_LOST): MissionState.SEARCHING,
    (MissionState.APPROACHING, MissionEvent.TARGET_REACHED): MissionState.COMFORTING,
    (MissionState.COMFORTING, MissionEvent.COMFORT_COMPLETE): MissionState.DELIVERING,
    (MissionState.DELIVERING, MissionEvent.DELIVERY_COMPLETE): MissionState.REPORTING,
    (MissionState.REPORTING, MissionEvent.REPORT_SENT): MissionState.RETURNING,
}


class MissionFSM:
    """Enum-based mission state machine, advanced one event at a time.

    Locked-in decisions:
    - The FSM does not gate on confidence/distance thresholds itself --
      TARGET_DETECTED is trusted as already-filtered by whatever publishes
      it (the CV node decides what counts as a real detection). The FSM
      just records the Target and moves to APPROACHING.
    - No transition out of RETURNING is defined yet -- what happens after
      the rover gets home (idle? re-arm for another mission?) isn't decided,
      so RETURNING is currently terminal. Add a transition here once that's
      decided rather than guessing.
    - `clock` is injectable (defaults to time.monotonic) so tests can control
      elapsed time in `time_in_state()` without real sleeps.
    """

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self.state = MissionState.INITIALIZING
        self.target: Optional[Target] = None
        self._state_entered_at = self._clock()

    def time_in_state(self) -> float:
        return self._clock() - self._state_entered_at

    def handle_event(self, event: MissionEvent, target: Optional[Target] = None) -> MissionState:
        """Advance the FSM on `event`, returning the new state.

        Raises ValueError if `event` isn't a legal transition from the
        current state. `target` is required for TARGET_DETECTED (the newly
        detected Target) and ignored for every other event.
        """
        key = (self.state, event)
        if key not in _TRANSITIONS:
            raise ValueError(f"Event {event.name} is not valid in state {self.state.name}")

        if event == MissionEvent.TARGET_DETECTED:
            if target is None:
                raise ValueError("TARGET_DETECTED requires a target")
            self.target = target
        elif event == MissionEvent.TARGET_LOST:
            self.target = None

        self.state = _TRANSITIONS[key]
        self._state_entered_at = self._clock()
        return self.state
