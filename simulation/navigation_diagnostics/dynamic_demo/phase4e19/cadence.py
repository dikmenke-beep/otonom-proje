"""A monotonic, skip-missed-slots observation schedule."""
class Cadence:
    def __init__(self, interval_ns):
        self.interval_ns = interval_ns
        self.due_ns = 0

    def take(self, now_ns):
        if now_ns < self.due_ns:
            return False
        if not self.due_ns:
            self.due_ns = now_ns
        self.due_ns += ((now_ns-self.due_ns)//self.interval_ns+1)*self.interval_ns
        return True
