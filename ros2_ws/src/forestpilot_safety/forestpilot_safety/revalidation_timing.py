"""Opt-in steady-clock measurements for one map-revalidation attempt."""

import json
from time import monotonic_ns

from std_msgs.msg import String

from forestpilot_health.relay import stamp_ns


class RevalidationTiming:
    def __init__(self, node):
        self.output = node.create_publisher(String, "safety/revalidation_timing", 10)
        self.sample = None

    def begin(self, revision, grant, received_at):
        self.finish("superseded")
        permission = grant.value
        self.sample = {
            "trajectory_id": permission.trajectory_id,
            "map_revision": revision,
            "map_received_ns": received_at,
            "map_decoded_ns": monotonic_ns(),
            "previous_deadline_ns": grant.steady + stamp_ns(permission.expires_at) - stamp_ns(permission.header.stamp),
            "local_checks_ns": [],
            "requests": [],
        }

    def local_check(self, started):
        if self.sample is not None:
            self.sample["local_checks_ns"].append(monotonic_ns() - started)

    def request(self, sent_at):
        if self.sample is not None:
            self.sample["requests"].append({"sent_ns": sent_at})

    def reply(self):
        if self.sample is not None and self.sample["requests"]:
            self.sample["requests"][-1].setdefault("reply_ns", monotonic_ns())

    def finish(self, outcome, detail="", *, published_at=None):
        if self.sample is None:
            return
        self.sample.update(outcome=outcome, detail=detail,
                           finished_ns=monotonic_ns() if published_at is None else published_at)
        self.output.publish(String(data=json.dumps(self.sample)))
        self.sample = None
