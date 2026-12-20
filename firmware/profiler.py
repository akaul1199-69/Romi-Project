"""profiler.py: per-task timing wrapper used by main.py (moved out of main.py in Lab 0x08, behavior unchanged).

Profiled(name, generator, priority, period_ms) wraps a task generator. Each time the scheduler runs it, it records
how long the task's pass took (run time) and how long since the previous pass started (gap). print_profile()
prints one table row per task.  Units: run time in us, gap in ms, period in ms.
"""
from time import ticks_us, ticks_diff


class Profiled:
    def __init__(self, name, gen, priority, period_ms):
        self.name, self.gen = name, gen
        self.priority, self.period_ms = priority, period_ms
        self.runs = 0
        self.run_sum = 0
        self.run_max = 0
        self.gap_sum = 0
        self.gap_max = 0
        self.last = None

    def run(self):
        while True:
            t0 = ticks_us()
            if self.last is not None:
                gap = ticks_diff(t0, self.last)
                self.gap_sum += gap
                if gap > self.gap_max:
                    self.gap_max = gap
            self.last = t0
            state = next(self.gen)
            dt = ticks_diff(ticks_us(), t0)
            self.runs += 1
            self.run_sum += dt
            if dt > self.run_max:
                self.run_max = dt
            yield state

    def row(self):
        n = max(self.runs, 1)
        m = max(self.runs - 1, 1)
        return "{:<9}{:>4}{:>9}{:>7}{:>11.0f}{:>10}{:>12.2f}{:>11.2f}".format(
            self.name, self.priority, self.period_ms, self.runs,
            self.run_sum / n, self.run_max,
            self.gap_sum / m / 1000, self.gap_max / 1000)


def print_profile(plist):
    print("Task     Pri  Per(ms)   Runs  AveRun(us)  MaxRun(us)  AveGap(ms)  MaxGap(ms)")
    for p in plist:
        print(p.row())
