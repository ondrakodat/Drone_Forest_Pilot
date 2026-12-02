from forestpilot_interfaces.msg import SafetyStatus as State
from forestpilot_safety.machine import SafetyMachine


def step(machine, now, *, faulty=False, emergency="", active=False, stopped=True):
    return machine.step(now, faulty=faulty, emergency=emergency, active=active, stopped=stopped)


def test_recovery_requires_continuous_readiness_and_exit_from_offboard():
    machine = SafetyMachine(10, 20)
    assert step(machine, 0, faulty=True) == State.DEGRADED
    assert step(machine, 1) == State.RECOVERY_PENDING
    assert step(machine, 9, faulty=True) == State.DEGRADED
    assert step(machine, 10) == State.RECOVERY_PENDING
    assert step(machine, 19) == State.RECOVERY_PENDING
    assert step(machine, 20) == State.NORMAL
    assert step(machine, 21, faulty=True, active=True, stopped=False) == State.STOP_REQUESTED
    assert step(machine, 22, active=True, stopped=False) == State.STOP_REQUESTED
    assert step(machine, 23, stopped=True) == State.RECOVERY_PENDING
    assert step(machine, 33) == State.NORMAL


def test_unconfirmed_stop_escalates_and_emergency_requires_explicit_reset():
    machine = SafetyMachine(10, 20)
    assert step(machine, 1, faulty=True, active=True, stopped=False) == State.STOP_REQUESTED
    assert step(machine, 20, active=True, stopped=False) == State.STOP_REQUESTED
    assert step(machine, 21, active=True, stopped=False) == State.EMERGENCY
    assert "deadline" in machine.emergency_reason
    assert step(machine, 30) == State.EMERGENCY
    assert not machine.reset(30, stopped=False, emergency="")
    assert not machine.reset(30, stopped=True, emergency="armed failsafe")
    assert machine.reset(31, stopped=True, emergency="")
    assert step(machine, 40) == State.RECOVERY_PENDING
    assert step(machine, 41) == State.NORMAL
    assert step(machine, 42, emergency="link lost", stopped=False) == State.EMERGENCY
    assert machine.emergency_reason == "link lost"
