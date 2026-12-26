"""Compare wheel-joint rotation from archived TF with native chassis travel."""
import csv
import json
from math import atan2,cos,hypot,remainder,sin,tau
from pathlib import Path
import sys

from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
from analyze import read_csv, yaw


def replay(folder,start):
    wheels={}
    physics={}
    with read_csv(folder,'poses.csv') as f:
        for r in csv.DictReader(f):
            if r['kind']=='robot':
                t=round(float(r['sim_s'])*1000)
                physics[t]=(float(r['x']),float(r['y']),yaw(*(float(r['q'+a]) for a in 'wxyz')))
    c,s=cos(-1.57/2),sin(-1.57/2)
    with (folder/'ros-index.jsonl').open() as index,(folder/'ros-messages.cdr').open('rb') as raw:
        for line in index:
            r=json.loads(line)
            if r['topic']!='/tf':
                continue
            raw.seek(r['offset'])
            for tf in deserialize_message(raw.read(r['length']),TFMessage).transforms:
                link=tf.child_frame_id.lstrip('/')
                if link in ('wheel_left_link','wheel_right_link'):
                    t=tf.header.stamp.sec*1000+round(tf.header.stamp.nanosec/1e6)
                    q=tf.transform.rotation
                    a=2*atan2(c*q.z-s*q.y,c*q.w+s*q.x)
                    wheels.setdefault(t,{})[link]=a

    sums={'quiet':[], 'motion':[]}
    previous=None
    for time,v in sorted(wheels.items()):
        if len(v)!=2 or time not in physics:
            continue
        x,y,h=physics[time]
        values=(v['wheel_left_link'],v['wheel_right_link'])
        if previous is not None:
            old_t,old_x,old_y,old_h,old_values=previous
            if 0<time-old_t<=100 and not old_t<round(start*1000)<=time:
                left,right=(.033*remainder(b-a,tau) for a,b in zip(old_values,values))
                move=(left+right)/2
                turn=(right-left)/.160
                dh=remainder(h-old_h,tau)
                mid=old_h+dh/2
                dx,dy=x-old_x,y-old_y
                sums['quiet' if time<round(start*1000) else 'motion'].append(
                    (move,cos(mid)*dx+sin(mid)*dy,-sin(mid)*dx+cos(mid)*dy,turn,dh,hypot(dx,dy)))
        previous=time,x,y,h,values
    return {label:dict(intervals=len(rows),ideal_wheel_forward_m=sum(r[0] for r in rows),
                       native_forward_m=sum(r[1] for r in rows),native_lateral_m=sum(r[2] for r in rows),
                       native_path_m=sum(r[5] for r in rows),wheel_yaw_rad=sum(r[3] for r in rows),
                       native_yaw_rad=sum(r[4] for r in rows))
            for label,rows in sums.items()}


if __name__=='__main__':
    output=Path(sys.argv[1])
    root=Path(__file__).resolve().parents[1]
    from analyze import RUNS
    result={name:replay(root/f'phase{name.lower().replace(".","")}_evidence'/folder,start)
            for name,(folder,start) in RUNS.items()}
    (output/'wheel-native-summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
