"""Read-only VM and owned-process-group telemetry."""
import json
import os
from pathlib import Path
import shutil
import time

GIB=1024**3


def atomic_json(path,item):
    staging=path.with_suffix('.pending')
    staging.write_text(json.dumps(item)+'\n')
    staging.replace(path)


def sample(folder,children):
    fields=Path('/proc/stat').read_text().splitlines()[0].split()
    memory={k:int(v.split()[0]) for k,v in
            (line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())}
    group={p.pid:k for k,p in children.items()}
    processes={name:dict(cpu_ticks=0,rss_kib=0,pids=[]) for name in group.values()}
    page=os.sysconf('SC_PAGE_SIZE')//1024
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            stat=(proc/'stat').read_text().rsplit(')',1)[1].split()
            name=group.get(int(stat[2]))
            if name and stat[0]!='Z':
                data=processes[name]
                data['cpu_ticks']+=int(stat[11])+int(stat[12])
                data['rss_kib']+=int(stat[21])*page
                data['pids'].append(int(proc.name))
        except (FileNotFoundError,ProcessLookupError,PermissionError):
            continue
    psi=Path('/proc/pressure/memory')
    pressure=float(psi.read_text().splitlines()[1].split()[1].split('=')[1]) if psi.is_file() else None
    return dict(wall_ns=time.monotonic_ns(),cpu_ticks=list(map(int,fields[1:9])),
                vcpus=len(os.sched_getaffinity(0)),memory_available_kib=memory['MemAvailable'],
                memory_total_kib=memory['MemTotal'],memory_full_avg10=pressure,
                disk_free_bytes=shutil.disk_usage(folder).free,process_groups=processes)


def cpu_busy(first,last):
    delta=[b-a for a,b in zip(first['cpu_ticks'],last['cpu_ticks'])]
    return 100*sum(delta[i] for i in (0,1,2,5,6))/max(sum(delta),1)
