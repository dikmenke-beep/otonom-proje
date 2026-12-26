"""Exercise lost, late and recovered replies without launching ROS."""
from pathlib import Path
from types import SimpleNamespace
import json
import sys

from lifecycle import LifecycleQueries


class Future:
    reply = None
    cancelled = False

    def done(self):
        return self.reply is not None

    def result(self):
        return SimpleNamespace(current_state=SimpleNamespace(label=self.reply))

    def cancel(self):
        self.cancelled = True


class Client:
    removed = []

    def service_is_ready(self):
        return True

    def call_async(self, _):
        return Future()

    def remove_pending_request(self, future):
        self.removed.append(future)


client=Client()
events=[]
q=LifecycleQueries({'slam_toolbox':client},object,lambda name,**data:events.append((name,data)))
q.poll(0)
lost=q.pending['slam_toolbox'][0]
q.poll(350_000_000)
assert q.pending['slam_toolbox'][0] is lost and not q.all_active(350_000_000)
q.poll(400_000_000)
assert lost.cancelled and client.removed==[lost] and not q.pending
lost.reply='active'
q.poll(410_000_000)
new=q.pending['slam_toolbox'][0]
assert new is not lost and not q.all_active(410_000_000)
new.reply='active'
q.poll(420_000_000)
assert q.all_active(420_000_000) and not q.all_active(920_000_001)
Path(sys.argv[1]).write_text(json.dumps(dict(passed=True,events=events,
    validated=['single_pending','detach_timeout','ignore_late_reply','requery','active_recovery','stale_answer_reject']),indent=2)+'\n')
