from collections import defaultdict
import csv
import json
import os
from pathlib import Path

folder = Path('stationary')
with (folder/'process-cpu.csv').open() as source:
    rows = list(csv.DictReader(source))
with (folder/'cpu.csv').open() as source:
    cpu = list(csv.DictReader(source))
measurements = defaultdict(list)
for row in rows:
    measurements[(row['group'],row['command'],row['pid'])].append(
        (int(row['monotonic_ns']),int(row['ticks'])))
elapsed = (int(cpu[-1]['monotonic_ns'])-int(cpu[0]['monotonic_ns']))/1e9
hz = os.sysconf('SC_CLK_TCK')
groups = defaultdict(float)
processes = []
for (group,command,pid), samples in measurements.items():
    if len(samples)<2:
        continue
    used = (samples[-1][1]-samples[0][1])/hz/elapsed*100
    groups[group]+=used
    processes.append(dict(group=group,command=command,pid=int(pid),cpu_pct_one_vcpu=used))
keys = ('user','nice','system','idle','iowait','irq','softirq','steal')
delta = {key:int(cpu[-1][key])-int(cpu[0][key]) for key in keys}
print(json.dumps(dict(group_cpu_pct_one_vcpu=groups,
                      processes=sorted(processes,key=lambda r:r['cpu_pct_one_vcpu'],reverse=True),
                      guest_steal_pct=100*delta['steal']/sum(delta.values()),
                      guest_iowait_pct=100*delta['iowait']/sum(delta.values())),indent=2))
