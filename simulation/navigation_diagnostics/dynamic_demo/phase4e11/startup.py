"""Require observed native progress before authoring a first lease request."""


class Startup:
    def __init__(self):
        self.samples = []

    def ready(self, status):
        if not all(status.get(field) == 1 for field in ('healthy','fenced','acknowledged','stationary')):
            self.samples.clear()
            return False
        point = (status['sequence'],status['sample_wall_ns'],status['sim_s'])
        if self.samples:
            previous = self.samples[-1]
            if point[0] == previous[0]:
                return False
            if (point[0] < previous[0] or point[2] <= previous[2] or
                    not 0 < point[1]-previous[1] <= 100_000_000):
                self.samples.clear()
        self.samples.append(point)
        return (len(self.samples) >= 4 and self.samples[-1][2]-self.samples[0][2] >= .20 and
                self.samples[-1][1]-self.samples[0][1] >= 100_000_000)
