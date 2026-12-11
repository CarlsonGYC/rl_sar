#!/usr/bin/env python3
"""Estimate tracker-to-body planar yaw from recorded straight forward/backward motion."""
import argparse,datetime,hashlib,json,math
from pathlib import Path
import numpy as np
from scipy.signal import savgol_filter
from analyze import lines,sample,write
from navigation import yaw_of


def estimate(policy,mocap):
    pt=np.array([r['monotonic_s'] for r in policy]);cmd=np.array([r['command'] for r in policy]);gyro=np.array([r['gyro_used'] for r in policy])
    rows=np.array([[r['monotonic_s'],*r['position_xyz'][:2],yaw_of(r['quaternion_wxyz'])] for r in mocap if r.get('valid_pose')],float)
    rows[:,-1]=np.unwrap(rows[:,-1]);grid=np.arange(max(pt[0],rows[0,0]),min(pt[-1],rows[-1,0]),.02)
    if len(grid)<100:raise ValueError('Insufficient overlapping capture')
    pose,valid=sample(rows[:,0],rows[:,1:],grid,.05)
    commands=np.column_stack([np.interp(grid,pt,cmd[:,j]) for j in range(3)])
    omega=np.column_stack([np.interp(grid,pt,gyro[:,j]) for j in range(3)])
    velocity=np.full((len(grid),2),np.nan);edges=np.diff(np.r_[False,valid,False].astype(int))
    for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
        if b-a<21:valid[a:b]=False;continue
        velocity[a:b]=savgol_filter(pose[a:b,:2],11,3,deriv=1,delta=.02,axis=0)
        valid[a:a+5]=False;valid[b-5:b]=False
    # Fit plateau means rather than instantaneous stride velocities.
    straight=(abs(commands[:,0])>=.35)&(abs(commands[:,1])<.01)&(abs(commands[:,2])<.01)
    samples=[];diagnostics=[];edges=np.diff(np.r_[False,straight,False].astype(int))
    sign_cuts=np.flatnonzero(straight[1:]&straight[:-1]&(np.sign(commands[1:,0])!=np.sign(commands[:-1,0])))+1
    starts=np.sort(np.r_[np.flatnonzero(edges==1),sign_cuts]);ends=np.sort(np.r_[np.flatnonzero(edges==-1),sign_cuts])
    for a,b in zip(starts,ends):
        diagnostics.append(dict(duration_s=(b-a)*.02,command=float(commands[a,0])))
        if b-a<=75:continue
        ids=np.arange(a+35,b-20);ids=ids[valid[ids]]
        diagnostics[-1].update(valid_s=len(ids)*.02,mean_wz=float(np.mean(omega[ids,2])) if len(ids) else None)
        if len(ids)<20 or abs(float(np.mean(omega[ids,2])))>.15:continue
        v=velocity[ids].mean(axis=0)*np.sign(commands[ids,0].mean())
        diagnostics[-1]['speed']=float(np.linalg.norm(v))
        if np.linalg.norm(v)<.12:continue
        theta=float(np.angle(np.exp(1j*pose[ids,2]).mean()))
        samples.append(dict(angle=math.atan2(v[1],v[0])-theta,seconds=len(ids)*.02,forward=bool(commands[ids,0].mean()>0)))
    seconds=sum(x['seconds'] for x in samples)
    forward=np.array([x['angle'] for x in samples if x['forward']]);backward=np.array([x['angle'] for x in samples if not x['forward']])
    if seconds<2 or len(forward)<1 or len(backward)<1 or len(samples)<4:raise ValueError('Insufficient heading evidence: '+json.dumps(diagnostics))
    z=np.exp(1j*np.array([x['angle'] for x in samples]));weights=np.array([x['seconds'] for x in samples])
    center=float(np.angle(np.average(z,weights=weights)));errors=np.angle(z*np.exp(-1j*center));p95=float(np.percentile(abs(errors),95))
    separation=abs(float(np.angle(np.exp(1j*forward).mean()/np.exp(1j*backward).mean())))
    passed=p95<math.radians(12) and separation<math.radians(8)
    return dict(passed=passed,yaw_offset_deg=math.degrees(center),p95_residual_deg=math.degrees(p95),forward_backward_difference_deg=math.degrees(separation),valid_seconds=seconds,
                plateaus=samples,forward_seconds=sum(x['seconds'] for x in samples if x['forward']),backward_seconds=sum(x['seconds'] for x in samples if not x['forward']),
                method='Plateau mean translation direction minus circular mean tracker yaw; backward command sign corrected. >=4 plateaus, measured mean speed>.12m/s, |vx_cmd|>=.35, mean gyro yaw<.15rad/s, trimmed phase edges, receive gaps masked.',
                boundary='Planar forward-axis calibration only, no marker lever-arm/GT/latency calibration. Must keep the same tracker rigid body mounting and world frame; recalibrate after remounting.')


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--telemetry',type=Path,required=True,action='append');ap.add_argument('--mocap',type=Path,required=True,action='append');ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    p=[r for file in a.telemetry for r in lines(file) if r.get('type')=='policy' and r.get('playback_elapsed_s',[-1])[0]>=0];m=[r for file in a.mocap for r in lines(file) if r.get('type')=='mocap_pose']
    p.sort(key=lambda r:r['monotonic_s']);m.sort(key=lambda r:r['monotonic_s'])
    try:result=estimate(p,m)
    except ValueError as exc:result=dict(passed=False,error=str(exc))
    result.update(schema=1,tracker=m[0]['tracker'],frame_id=m[0]['frame_id'],source_policies=sorted({r['policy'] for r in p}),
        created_at=datetime.datetime.now().astimezone().isoformat(),source_unix_s=max(r['unix_s'] for r in m),
        telemetry_sha256={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in a.telemetry},mocap_sha256={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in a.mocap})
    a.output.parent.mkdir(parents=True,exist_ok=True);write(a.output,result);print(json.dumps(result,indent=2))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
