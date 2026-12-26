from bisect import bisect_left
import csv
import json
import os
from pathlib import Path
from statistics import mean, median


def read(path):
    with path.open() as file:
        return list(csv.DictReader(file))


def intervals_ns(timestamps):
    return [(b-a)/1e9 for a,b in zip(timestamps, timestamps[1:])]


def cpu_busy(a, b):
    keys = ('user', 'nice', 'system', 'idle', 'iowait', 'irq', 'softirq', 'steal')
    delta = {key: int(b[key])-int(a[key]) for key in keys}
    return 100*sum(delta[key] for key in ('user','nice','system','irq','softirq'))/sum(delta.values())


def summarize(folder):
    cpu = read(folder/'cpu.csv')
    low, high = (int(row['monotonic_ns']) for row in (cpu[0],cpu[-1]))
    elapsed = (high-low)/1e9
    stats = read(folder/'gazebo-stats.csv')
    t = [int(row['monotonic_ns']) for row in stats]
    sim = [int(row['simulation_ns']) for row in stats]

    def interpolate(timestamp):
        i = bisect_left(t, timestamp)
        if not 0 < i < len(t):
            raise RuntimeError('Gazebo statistics do not bracket the measurement window')
        return sim[i-1] + (sim[i]-sim[i-1])*(timestamp-t[i-1])/(t[i]-t[i-1])

    marks = [low+(high-low)*i//9 for i in range(10)]
    rtf_bins = [(interpolate(b)-interpolate(a))/(b-a) for a,b in zip(marks, marks[1:])]
    scan = read(folder/'scan.csv')
    window = [r for r in scan if low <= int(r['monotonic_ns']) <= high]
    arrivals = [int(r['monotonic_ns']) for r in window]
    wall_intervals = intervals_ns(arrivals)
    scan_dt = intervals_ns([int(r['scan_stamp_ns']) for r in window])
    kernel_ticks = os.sysconf('SC_CLK_TCK')

    def process_cpu(column):
        if not cpu[0][column]:
            return None
        return 100*(int(cpu[-1][column])-int(cpu[0][column]))/(kernel_ticks*elapsed)

    return dict(
        wall_seconds=elapsed,
        overall_rtf=(interpolate(high)-interpolate(low))/(high-low),
        rtf_10_second_bins=rtf_bins,
        rtf_30_second_means=[mean(rtf_bins[i:i+3]) for i in range(0,9,3)],
        scan_messages=len(arrivals),
        scan_wall_mean_s=mean(wall_intervals),
        scan_wall_median_s=median(wall_intervals),
        scan_wall_max_s=max(wall_intervals),
        scan_max_s_including_partial_boundaries=max(intervals_ns([low,*arrivals,high])),
        scan_wall_gaps_above_3s=sum(gap > 3 for gap in wall_intervals),
        scan_sim_median_s=median(scan_dt),
        scan_sim_max_s=max(scan_dt),
        guest_cpu_avg_pct=cpu_busy(cpu[0],cpu[-1]),
        guest_cpu_peak_pct=max(cpu_busy(a,b) for a,b in zip(cpu,cpu[1:])),
        probe_cpu_pct_of_one_vcpu=process_cpu('probe_ticks'),
        recorder_cpu_pct_of_one_vcpu=process_cpu('recorder_ticks'),
        stats_samples=sum(low <= timestamp <= high for timestamp in t),
        paused_stats=sum(int(r['paused']) for r in stats if low <= int(r['monotonic_ns']) <= high),
    )


if __name__ == '__main__':
    print(json.dumps({label:summarize(Path(label)) for label in ('A','B')}, indent=2))
