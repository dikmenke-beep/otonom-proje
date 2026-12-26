"""Read the prior CDR/physics archives and compare exact simulation timestamps."""
from collections import Counter
import csv
import gzip
import json
from math import atan2, cos, degrees, hypot, remainder, sin, tau
from pathlib import Path
import sys

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

ROOT=Path(__file__).resolve().parents[1]
RUNS={'4E.2':('live-first',21.32),'4E.3':('live-retry',20.411),'4E.4':('g1-g2-diagnostic',20.337)}


def yaw(w,x,y,z):
    return atan2(2*(w*z+x*y),1-2*(y*y+z*z))


def angle(q):
    return yaw(q.w,q.x,q.y,q.z)


def read_csv(directory,name):
    path=directory/name
    return path.open() if path.exists() else gzip.open(path.with_suffix('.csv.gz'),'rt')


def read_run(directory,start):
    physics={}
    distance=0.
    previous=None
    with read_csv(directory,'poses.csv') as f:
        for row in csv.DictReader(f):
            if row['kind']!='robot' or row['paused']!='0':
                continue
            stamp=round(float(row['sim_s'])*1e9)
            x,y=(float(row[k]) for k in ('x','y'))
            if previous and stamp>=round(start*1e9):
                distance+=hypot(x-previous[0],y-previous[1])
            previous=(x,y)
            physics[stamp]=(x,y,yaw(*(float(row['q'+v]) for v in 'wxyz')),distance)
    tf={}
    odom={}
    with (directory/'ros-index.jsonl').open() as index,(directory/'ros-messages.cdr').open('rb') as payload:
        for line in index:
            r=json.loads(line)
            if r['topic'] not in ('/tf','/odom'):
                continue
            payload.seek(r['offset'])
            if r['topic']=='/odom':
                msg=deserialize_message(payload.read(r['length']),Odometry)
                stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                p=msg.pose.pose
                odom[stamp]=(p.position.x,p.position.y,angle(p.orientation),
                             msg.twist.twist.linear.x,msg.twist.twist.angular.z)
            else:
                msg=deserialize_message(payload.read(r['length']),TFMessage)
                for e in msg.transforms:
                    if (e.header.frame_id,e.child_frame_id)==('odom','base_footprint'):
                        stamp=e.header.stamp.sec*10**9+e.header.stamp.nanosec
                        p=e.transform
                        tf[stamp]=(p.translation.x,p.translation.y,angle(p.rotation),r['receipt_ns'])
    results=[]
    previous=None
    for stamp in sorted(physics.keys() & odom.keys() & tf.keys()):
        p=physics[stamp]
        o=odom[stamp]
        t=tf[stamp]
        dx,dy=t[0]-2-p[0],t[1]-.5-p[1]
        acc=(o[3]-previous[1])/(stamp/1e9-previous[0]) if previous else 0.
        previous=(stamp/1e9,o[3])
        mode=('acceleration' if acc>.15 else 'deceleration' if acc<-.15 else
              'rotation' if abs(o[4])>.15 else 'straight' if abs(o[3])>.03 and abs(o[4])<=.08 else 'other')
        results.append(dict(sim_s=stamp/1e9,receipt_ns=t[3],distance_m=p[3],gazebo_x=p[0],gazebo_y=p[1],
            gazebo_yaw_rad=p[2],odom_x=t[0],odom_y=t[1],odom_yaw_rad=t[2],dx_m=dx,dy_m=dy,
            position_error_m=hypot(dx,dy),yaw_error_rad=remainder(t[2]-p[2],tau),
            longitudinal_m=cos(p[2])*dx+sin(p[2])*dy,lateral_m=-sin(p[2])*dx+cos(p[2])*dy,
            odom_v_mps=o[3],odom_omega_rps=o[4],odom_acc_mps2=acc,mode=mode,
            odom_tf_position_error_m=hypot(t[0]-o[0],t[1]-o[1]),
            odom_tf_yaw_error_rad=abs(remainder(t[2]-o[2],tau))))
    with read_csv(directory,'contacts.csv') as f:
        contacts=Counter()
        for r in csv.DictReader(f):
            joined=r['collision']+' '+r['other']
            if '/model/burger/' in joined and '/model/ground_plane/' in joined:
                for part in ('wheel_left','wheel_right','caster'):
                    if part in joined:
                        contacts[part]+=1
    return results,contacts


def summarize(rows,start,contacts):
    moving=[r for r in rows if r['sim_s']>=start]
    initial=moving[0]
    def worst(key,subset=moving):
        return max((abs(r[key]) for r in subset),default=None)
    invalid=[]
    interval=[]
    for r in moving:
        if r['position_error_m']>.025:
            interval.append(r)
        elif interval:
            invalid.append(interval)
            interval=[]
    if interval:
        invalid.append(interval)
    gaps=[dict(first_sim_s=g[0]['sim_s'],last_sim_s=g[-1]['sim_s'],samples=len(g),
               span_sim_s=g[-1]['sim_s']-g[0]['sim_s'],
               receipt_span_wall_s=(g[-1]['receipt_ns']-g[0]['receipt_ns'])/1e9) for g in invalid]
    modes={}
    for label in ('straight','rotation','acceleration','deceleration','other'):
        group=[r for r in moving if r['mode']==label]
        modes[label]=dict(samples=len(group),max_position_m=worst('position_error_m',group),
                          max_longitudinal_m=worst('longitudinal_m',group),max_lateral_m=worst('lateral_m',group))
    return dict(pairs=len(rows),moving_pairs=len(moving),first=rows[0],first_moving=initial,
                last=moving[-1],max_position_m=worst('position_error_m'),max_yaw_rad=worst('yaw_error_rad'),
                max_dx_m=worst('dx_m'),max_dy_m=worst('dy_m'),max_longitudinal_m=worst('longitudinal_m'),
                max_lateral_m=worst('lateral_m'),max_odom_tf_position_m=worst('odom_tf_position_error_m'),
                max_odom_tf_yaw_rad=worst('odom_tf_yaw_error_rad'),
                max_after_subtracting_once_m=max(hypot(r['dx_m']-initial['dx_m'],r['dy_m']-initial['dy_m']) for r in moving),
                modes=modes,position_limit_violations=sum(len(g) for g in invalid),violation_spans=gaps,
                ground_contact_records=dict(contacts))


def plots(directory,data):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(10,6),layout='constrained')
    for name,rows in data.items():
        r=[x for x in rows if x['sim_s']>=RUNS[name][1]]
        d=[x['distance_m'] for x in r]
        axes[0,0].plot(d,[1000*x['position_error_m'] for x in r],label=name)
        axes[0,1].plot(d,[degrees(x['yaw_error_rad']) for x in r],label=name)
        if name=='4E.4':
            for axis,k in zip(axes[1],(('dx_m','dy_m'),('longitudinal_m','lateral_m'))):
                for key in k:
                    axis.plot(d,[1000*x[key] for x in r],label=key.removesuffix('_m').capitalize())
                for event,marker in (('rotation','.'),('acceleration','^'),('deceleration','v')):
                    g=[x for x in r if x['mode']==event]
                    axis.scatter([x['distance_m'] for x in g],[1000*x[k[0]] for x in g],
                                 s=8,marker=marker,alpha=.4,label=event)
    axes[0,0].axhline(25,color='firebrick',linestyle='--',label='25 mm limit')
    for axis,title,units in zip(axes.flat,('Position discrepancy','Yaw difference','World axes · 4E.4',
                                          'Robot axes · 4E.4'),('mm','degrees','mm','mm')):
        axis.set(title=title,xlabel='Native travel since first goal (m)',ylabel=units)
        axis.legend(fontsize=7)
        axis.grid(alpha=.2)
    fig.savefig(directory/'odometry-drift.png',dpi=160)


def main(output):
    data={}
    summary={}
    for name,(folder,start) in RUNS.items():
        prior=ROOT/f'phase{name.lower().replace(".","")}_evidence'/folder
        rows,contacts=read_run(prior,start)
        data[name]=rows
        summary[name]=summarize(rows,start,contacts)
        with (output/(name.replace('.','')+'-matched.csv')).open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    (output/'drift-summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    plots(output,data)


if __name__=='__main__':
    main(Path(sys.argv[1]))
