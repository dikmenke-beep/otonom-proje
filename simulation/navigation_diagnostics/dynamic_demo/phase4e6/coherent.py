"""Timestamped TF insertion and planar Gazebo/ROS pose consistency."""
from bisect import bisect_left
from dataclasses import dataclass
from math import atan2, dist, isfinite, remainder, tau
from time import monotonic_ns

AGE_LIMIT_S = .10
MAX_NATIVE_BRACKET_S = .050


def yaw(q):
    return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def valid_pose(position, rotation):
    return (all(isfinite(v) for v in (position.x,position.y,position.z,
                                      rotation.w,rotation.x,rotation.y,rotation.z))
            and abs(sum(v*v for v in (rotation.w,rotation.x,rotation.y,rotation.z))-1) <= .01)


class TransformIngress:
    def __init__(self, buffer):
        self.buffer=buffer
        self.edges={}
        self.static={}
        self.bounds={}
        self.max_processing_ns=0
        self.rejected=0
        self.duplicates=0

    def ingest(self, message, is_static, receipt_ns):
        for tf in message.transforms:
            parent, child = tf.header.frame_id, tf.child_frame_id
            stamp=tf.header.stamp.sec*1_000_000_000+tf.header.stamp.nanosec
            t,q=tf.transform.translation,tf.transform.rotation
            if not parent or not child or parent==child or not valid_pose(t,q):
                self.rejected+=1
                continue
            if is_static:
                key=(parent,t.x,t.y,t.z,q.w,q.x,q.y,q.z)
                if child in self.static:
                    if self.static[child]==key:
                        self.duplicates+=1
                    else:
                        self.rejected+=1
                    continue
                if child in self.edges:
                    self.rejected+=1
                    continue
                self.buffer.set_transform_static(tf,'phase4e4')
                self.static[child]=key
            else:
                previous=self.edges.get(child)
                if (stamp<=0 or child in self.static or
                        (previous is not None and (stamp<previous[1] or parent!=previous[0]))):
                    self.rejected+=1
                    continue
                if previous is not None and stamp==previous[1]:
                    self.duplicates+=1
                    continue
                self.buffer.set_transform(tf,'phase4e4')
                self.edges[child]=(parent,stamp,receipt_ns)
                if (parent,child) in (('odom','base_footprint'),('map','odom')):
                    self.bounds[parent]=(stamp/1e9,receipt_ns)
            self.max_processing_ns=max(self.max_processing_ns,monotonic_ns()-receipt_ns)


@dataclass(frozen=True)
class NativePose:
    stamp: float
    receipt_ns: int
    xy: tuple
    yaw: float


def interpolate(samples, stamp):
    if not samples or not isfinite(stamp):
        return None
    i=bisect_left(samples,stamp,key=lambda s:s.stamp)
    if i==len(samples):
        return None
    b=samples[i]
    if b.stamp==stamp:
        if not all(isfinite(v) for v in (*b.xy,b.yaw)):
            return None
        return b.xy,b.yaw,b,b
    if not i:
        return None
    a=samples[i-1]
    if (not 0 < b.stamp-a.stamp <= MAX_NATIVE_BRACKET_S or
            not all(isfinite(v) for p in (a,b) for v in (*p.xy,p.yaw))):
        return None
    u=(stamp-a.stamp)/(b.stamp-a.stamp)
    xy=tuple(x+u*(y-x) for x,y in zip(a.xy,b.xy))
    angle=remainder(a.yaw+u*remainder(b.yaw-a.yaw,tau),tau)
    return xy,angle,a,b


def consistency(odom_transform, matched):
    t=odom_transform.translation
    q=odom_transform.rotation
    if not valid_pose(t,q):
        return None
    xy,angle,_,_=matched
    position_error=dist((t.x-2.,t.y-.5),xy)
    yaw_error=abs(remainder(yaw(q)-angle,tau))
    return position_error,yaw_error,position_error<=.025 and yaw_error<=.035
