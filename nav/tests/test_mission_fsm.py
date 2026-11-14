import pytest

from paws_nav.mission_fsm import MissionEvent, MissionFSM, MissionState, Target


def test_starts_in_initializing():
    fsm = MissionFSM()
    assert fsm.state is MissionState.INITIALIZING
    assert fsm.target is None


def test_init_complete_moves_to_searching():
    fsm = MissionFSM()
    assert fsm.handle_event(MissionEvent.INIT_COMPLETE) is MissionState.SEARCHING
    assert fsm.state is MissionState.SEARCHING


def test_target_detected_moves_to_approaching_and_stores_target():
    fsm = MissionFSM()
    fsm.handle_event(MissionEvent.INIT_COMPLETE)
    target = Target(label="dog", confidence=0.9, distance_m=12.0)

    assert fsm.handle_event(MissionEvent.TARGET_DETECTED, target=target) is MissionState.APPROACHING
    assert fsm.target is target


def test_target_detected_without_target_raises():
    fsm = MissionFSM()
    fsm.handle_event(MissionEvent.INIT_COMPLETE)
    with pytest.raises(ValueError):
        fsm.handle_event(MissionEvent.TARGET_DETECTED)


def test_target_lost_returns_to_searching_and_clears_target():
    fsm = MissionFSM()
    fsm.handle_event(MissionEvent.INIT_COMPLETE)
    fsm.handle_event(MissionEvent.TARGET_DETECTED, target=Target(label="dog", confidence=0.8))

    assert fsm.handle_event(MissionEvent.TARGET_LOST) is MissionState.SEARCHING
    assert fsm.target is None


def test_illegal_transition_raises_and_leaves_state_unchanged():
    fsm = MissionFSM()
    with pytest.raises(ValueError):
        fsm.handle_event(MissionEvent.TARGET_REACHED)
    assert fsm.state is MissionState.INITIALIZING


def test_full_happy_path_reaches_returning():
    fsm = MissionFSM()
    fsm.handle_event(MissionEvent.INIT_COMPLETE)
    fsm.handle_event(MissionEvent.TARGET_DETECTED, target=Target(label="dog", confidence=0.95))
    fsm.handle_event(MissionEvent.TARGET_REACHED)
    assert fsm.state is MissionState.COMFORTING

    fsm.handle_event(MissionEvent.COMFORT_COMPLETE)
    assert fsm.state is MissionState.DELIVERING

    fsm.handle_event(MissionEvent.DELIVERY_COMPLETE)
    assert fsm.state is MissionState.REPORTING

    fsm.handle_event(MissionEvent.REPORT_SENT)
    assert fsm.state is MissionState.RETURNING


def test_returning_has_no_defined_outgoing_transition():
    fsm = MissionFSM()
    fsm.handle_event(MissionEvent.INIT_COMPLETE)
    fsm.handle_event(MissionEvent.TARGET_DETECTED, target=Target(label="dog", confidence=0.9))
    fsm.handle_event(MissionEvent.TARGET_REACHED)
    fsm.handle_event(MissionEvent.COMFORT_COMPLETE)
    fsm.handle_event(MissionEvent.DELIVERY_COMPLETE)
    fsm.handle_event(MissionEvent.REPORT_SENT)

    with pytest.raises(ValueError):
        fsm.handle_event(MissionEvent.INIT_COMPLETE)


def test_time_in_state_uses_injectable_clock():
    fake_time = [0.0]
    fsm = MissionFSM(clock=lambda: fake_time[0])

    fake_time[0] = 5.0
    assert fsm.time_in_state() == pytest.approx(5.0)

    fsm.handle_event(MissionEvent.INIT_COMPLETE)
    assert fsm.time_in_state() == pytest.approx(0.0)

    fake_time[0] = 8.0
    assert fsm.time_in_state() == pytest.approx(3.0)
