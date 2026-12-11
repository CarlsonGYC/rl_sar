"""Planar point-goal navigation; no ROS, motor, or policy dependencies."""
from dataclasses import dataclass
import math


def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


def yaw_of(q):
    if len(q)!=4 or not all(math.isfinite(x) for x in q):raise ValueError('Invalid mocap quaternion')
    norm=math.sqrt(sum(x*x for x in q))
    if abs(norm-1)>.05:raise ValueError('Mocap quaternion is not normalized')
    w,x,y,z=[x/norm for x in q]
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))


@dataclass(frozen=True)
class NavConfig:
    yaw_offset: float
    max_vx: float=.35
    min_vx: float=.25
    max_wz: float=.5
    min_wz: float=.35
    position_tolerance: float=.12
    yaw_tolerance: float=.10
    hold_s: float=2.
    timeout_s: float=180.
    stall_s: float=20.
    bounds_forward: float=2.
    bounds_lateral: float=2.

    def __post_init__(self):
        vals=list(self.__dict__.values())
        if not all(math.isfinite(x) for x in vals):raise ValueError('Navigation parameters must be finite')
        if not 0<self.min_vx<=self.max_vx<=.35 or not 0<self.min_wz<=self.max_wz<=.5:raise ValueError('Navigation speed limits invalid')
        if min(self.position_tolerance,self.yaw_tolerance,self.hold_s,self.timeout_s,self.stall_s,self.bounds_forward,self.bounds_lateral)<=0:raise ValueError('Navigation tolerances/timeouts must be positive')


def pose_of(status,now,max_age=5.):
    p=status.get('latest_valid_pose') or {}
    xyz=p.get('position_xyz',[]);q=p.get('quaternion_wxyz',[]);stamp=p.get('monotonic_s')
    if not status.get('io_ok') or not p.get('valid_pose') or len(xyz)!=3 or not all(math.isfinite(x) for x in xyz):raise ValueError('No valid mocap pose')
    if stamp is None or not 0<=now-stamp<max_age:raise ValueError('Mocap stale/lost')
    return dict(x=xyz[0],y=xyz[1],z=xyz[2],yaw=yaw_of(q),frame_id=p.get('frame_id'),monotonic_s=stamp)


def home_error(pose,home,cfg):
    if pose['frame_id']!=home['frame_id']:raise ValueError('Mocap world frame changed')
    dx=pose['x']-home['x'];dy=pose['y']-home['y'];heading=home['yaw']+cfg.yaw_offset
    forward=math.cos(heading)*dx+math.sin(heading)*dy
    lateral=-math.sin(heading)*dx+math.cos(heading)*dy
    if abs(forward)>cfg.bounds_forward or abs(lateral)>cfg.bounds_lateral:raise ValueError('Mocap geofence exceeded')
    return math.hypot(dx,dy),wrap(home['yaw']-pose['yaw'])


class PointGoal:
    def __init__(self,home,cfg,now):
        self.home,self.cfg=home,cfg;self.started=now;self.holding=None;self.best=None;self.progress_at=now;self.stage='position'

    def update(self,pose,now):
        c=self.cfg;distance,yaw_error=home_error(pose,self.home,c)
        if now-self.started>c.timeout_s:raise ValueError('Return-to-origin timeout')
        stage='heading' if distance<=c.position_tolerance else 'position'
        score=abs(yaw_error) if stage=='heading' else distance
        if stage!=self.stage:self.stage=stage;self.best=None;self.progress_at=now
        if self.best is None or score<self.best-(.02 if stage=='position' else .04):self.best=score;self.progress_at=now
        if now-self.progress_at>c.stall_s:raise ValueError('Return navigation stalled')
        if stage=='position':
            self.holding=None
            bearing=math.atan2(self.home['y']-pose['y'],self.home['x']-pose['x'])
            error=wrap(bearing-pose['yaw']-c.yaw_offset)
            wz=0. if abs(error)<.08 else math.copysign(min(c.max_wz,max(c.min_wz,1.2*abs(error))),error)
            vx=min(c.max_vx,max(c.min_vx,.8*distance)) if abs(error)<.35 else 0.
            return [vx,0.,wz],False,dict(distance_m=distance,yaw_error_rad=yaw_error,stage=stage)
        if abs(yaw_error)>c.yaw_tolerance:
            self.holding=None
            return [0.,0.,math.copysign(min(c.max_wz,max(c.min_wz,abs(yaw_error))),yaw_error)],False,dict(distance_m=distance,yaw_error_rad=yaw_error,stage=stage)
        if self.holding is None:self.holding=now
        self.progress_at=now
        return [0.,0.,0.],now-self.holding>=c.hold_s,dict(distance_m=distance,yaw_error_rad=yaw_error,stage='settle')


def limited_command(previous,requested,dt):
    """Normal navigation acceleration limits; emergency zero bypasses this."""
    dt=max(0.,min(dt,.1))
    return [old+max(-rate*dt,min(rate*dt,new-old)) for old,new,rate in zip(previous,requested,[.5,.5,.8])]
