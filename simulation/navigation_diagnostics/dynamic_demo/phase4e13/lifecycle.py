"""Bounded nonblocking lifecycle reads, shared by startup and runtime."""
class LifecycleQueries:
    def __init__(self, clients, request, event):
        self.clients = clients
        self.request = request
        self.event = event
        self.pending = {}
        self.health = {}
        self.next = {}

    def poll(self, now):
        for name, client in self.clients.items():
            entry = self.pending.get(name)
            if entry is not None:
                future, deadline = entry
                if future.done() and now <= deadline:
                    del self.pending[name]
                    try:
                        state = future.result().current_state.label
                    except Exception as exc:
                        self.health.pop(name,None)
                        self.event('lifecycle_response_failed',node=name,error=str(exc))
                    else:
                        previous = self.health.get(name)
                        self.health[name] = (now,state)
                        if previous is None or previous[1]!=state:
                            self.event('lifecycle_response',node=name,state=state)
                elif now >= deadline:
                    del self.pending[name]
                    client.remove_pending_request(future)
                    future.cancel()
                    self.event('lifecycle_response_timeout',node=name)
                continue
            if now >= self.next.get(name,0) and client.service_is_ready():
                self.next[name] = now+200_000_000
                try:
                    self.pending[name] = (client.call_async(self.request()),now+400_000_000)
                except Exception as exc:
                    self.health.pop(name,None)
                    self.event('lifecycle_request_failed',node=name,error=str(exc))

    def all_active(self, now):
        return set(self.health)==set(self.clients) and all(
            label=='active' and 0<=now-stamp<=500_000_000 for stamp,label in self.health.values())
