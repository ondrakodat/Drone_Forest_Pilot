"""State transitions for the safety supervisor, independent of ROS I/O."""

from dataclasses import dataclass

from forestpilot_interfaces.msg import SafetyStatus as State


@dataclass
class SafetyMachine:
    recovery_ns: int
    response_ns: int
    state: int = State.UNKNOWN
    since: int = 0
    emergency_reason: str = ""

    def transition(self, state, now):
        if self.state != state:
            self.state, self.since = state, now

    def step(self, now, *, faulty, emergency, active, stopped):
        if self.state == State.EMERGENCY:
            return self.state
        if emergency:
            self.emergency_reason = emergency
            self.transition(State.EMERGENCY, now)
        elif self.state == State.STOP_REQUESTED and not stopped:
            if now - self.since >= self.response_ns:
                self.emergency_reason = "safe vehicle mode was not confirmed before the response deadline"
                self.transition(State.EMERGENCY, now)
        elif active and (faulty or self.state != State.NORMAL):
            self.transition(State.STOP_REQUESTED, now)
        elif faulty:
            self.transition(State.DEGRADED, now)
        elif self.state == State.RECOVERY_PENDING:
            if now - self.since >= self.recovery_ns:
                self.transition(State.NORMAL, now)
        elif self.state != State.NORMAL:
            self.transition(State.RECOVERY_PENDING, now)
        return self.state

    def reset(self, now, *, stopped, emergency):
        if self.state != State.EMERGENCY or not stopped or emergency:
            return False
        self.emergency_reason = ""
        self.transition(State.RECOVERY_PENDING, now)
        return True
