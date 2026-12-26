"""One-time environment-only planar registration before mission authorization."""
from dataclasses import dataclass
from math import cos, hypot, isfinite, remainder, sin, tau


@dataclass(frozen=True)
class Registration:
    x: float=-2.
    y: float=-.5
    heading: float=0.

    def point(self, point):
        a,b=point
        c,s=cos(self.heading),sin(self.heading)
        return self.x+c*a-s*b,self.y+s*a+c*b

    def residual(self, odom_xy, odom_yaw, world_xy, world_yaw):
        x,y=self.point(odom_xy)
        return hypot(x-world_xy[0],y-world_xy[1]),abs(remainder(self.heading+odom_yaw-world_yaw,tau))


def estimate(odom_xy,odom_yaw,world_xy,world_yaw):
    if not all(isfinite(v) for v in (*odom_xy,odom_yaw,*world_xy,world_yaw)):
        return None
    nominal=Registration()
    pos,yaw=nominal.residual(odom_xy,odom_yaw,world_xy,world_yaw)
    if pos>.025 or yaw>.035:
        return None
    heading=remainder(world_yaw-odom_yaw,tau)
    dx,dy=Registration(0.,0.,heading).point(odom_xy)
    return Registration(world_xy[0]-dx,world_xy[1]-dy,heading)


class StationaryWindow:
    def __init__(self):
        self.first=None
        self.latest=None

    def add(self, stamp, odom_xy, odom_yaw, world_xy, world_yaw, v, omega):
        if not all(isfinite(value) for value in (stamp,v,omega)) or abs(v)>.001 or abs(omega)>.001:
            self.first=self.latest=None
            return None
        candidate=estimate(odom_xy,odom_yaw,world_xy,world_yaw)
        if candidate is None:
            self.first=self.latest=None
            return None
        if self.latest is not None and stamp<=self.latest:
            return None
        self.latest=stamp
        if self.first and (hypot(candidate.x-self.first[1].x,candidate.y-self.first[1].y)>.001
                           or abs(remainder(candidate.heading-self.first[1].heading,tau))>.002):
            self.first=None
        if self.first is None:
            self.first=(stamp,candidate)
        return candidate if stamp-self.first[0]>=.50 else None
