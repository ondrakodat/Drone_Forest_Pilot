import pytest

from forestpilot_exploration.mission import Mission
from forestpilot_interfaces.msg import MissionStatus as State


def test_invalid_transitions_leave_state_unchanged():
    mission = Mission()
    with pytest.raises(ValueError):
        mission.transition(State.NAVIGATING)
    assert mission.state == State.IDLE
    mission.transition(State.INITIALIZING)
    mission.transition(State.EXPLORING)
    with pytest.raises(ValueError):
        mission.transition(State.TARGET_SELECTED)
    assert mission.state == State.EXPLORING


def test_pause_revokes_target_and_forces_reinitialization():
    mission = Mission()
    mission.transition(State.INITIALIZING)
    mission.transition(State.EXPLORING)
    mission.transition(State.TARGET_SELECTED, target_id=7)
    mission.transition(State.NAVIGATING)
    assert mission.target_id == 7
    mission.transition(State.PAUSED)
    assert mission.target_id == 0
    mission.transition(State.INITIALIZING)
    mission.transition(State.ABORTED)
    mission.transition(State.IDLE)
