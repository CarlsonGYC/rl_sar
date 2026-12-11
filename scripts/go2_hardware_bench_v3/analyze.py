#!/usr/bin/env python3
"""Offline hardware summary; mocap-derived tracking is a reference, not accepted GT."""
import argparse,csv,hashlib,json,math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.signal import butter,sosfiltfilt,savgol_filter
from navigation import yaw_of
from motion_metrics import compute as smoothness


def write(path,data):
    tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n');tmp.replace(path)


def lines(path):
    with path.open() as f:
        for index,line in enumerate(f,1):
            try:yield json.loads(line)
            except ValueError:yield dict(type='invalid_json',line=index)


def sample(times,values,grid,max_gap,margin=.15):
    """Host-time interpolation; anti-alias before 50 Hz analysis, never fill gaps."""
    times=np.asarray(times,float);values=np.asarray(values,float)
    if len(times)<3:return np.full((len(grid),values.shape[-1]),np.nan),np.zeros(len(grid),bool)
    keep=np.r_[True,np.diff(times)>0]&np.isfinite(times)&np.isfinite(values).all(-1)
    times,values=times[keep],values[keep]
    out=np.full((len(grid),values.shape[-1]),np.nan);valid=np.zeros(len(grid),bool)
    cuts=np.r_[0,np.flatnonzero(np.diff(times)>max_gap)+1,len(times)]
    for a,b in zip(cuts[:-1],cuts[1:]):
        if b-a<3 or times[b-1]-times[a]<2*margin:continue
        t,v=times[a:b],values[a:b];rate=1/max(.002,min(.02,float(np.median(np.diff(t)))))
        u=np.arange(t[0],t[-1],1/rate)
        if len(u)<20:continue
        z=np.column_stack([np.interp(u,t,v[:,j]) for j in range(v.shape[1])])
        if rate>50:
            z=sosfiltfilt(butter(4,20,fs=rate,output='sos'),z,axis=0)
        mask=(grid>=u[0]+margin)&(grid<=u[-1]-margin)
        out[mask]=np.column_stack([np.interp(grid[mask],u,z[:,j]) for j in range(z.shape[1])]);valid[mask]=True
    return out,valid


def contacts(force,mask,dt=.02,threshold=20.):
    c=force>threshold;freq=[];cv=[];duty=[];sync=[]
    for foot in range(4):
        periods=[]
        for env in range(1):
            edges=np.diff(np.r_[False,mask,False].astype(int))
            for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
                rises=np.flatnonzero(np.diff(c[a:b,foot].astype(int))==1)
                periods.extend(np.diff(rises)*dt)
        freq.append(float(1/np.mean(periods)) if periods else None)
        cv.append(float(np.std(periods)/np.mean(periods)) if periods else None)
        duty.append(float(c[mask,foot].mean()) if mask.any() else None)
    for i,j in [(0,3),(1,2)]:
        errors=[];edges=np.diff(np.r_[False,mask,False].astype(int))
        for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
            left=np.flatnonzero(np.diff(c[a:b,i].astype(int))==1);right=np.flatnonzero(np.diff(c[a:b,j].astype(int))==1)
            if len(right):errors.extend(float(np.min(abs(right-t)))*dt for t in left)
        sync.append(float(np.mean(errors)) if errors else None)
    return dict(achieved_frequency_hz=freq,period_cv=cv,duty_factor=duty,diagonal_onset_error_s=sync,seconds=float(mask.sum()*dt),contact_threshold_sensor_units=threshold,
                foot_clearance_m=None,foot_slip_m_s=None,boundary='Thresholded Go2 raw foot-force sensors; uncalibrated contact proxy. No foot mocap or validated FK; clearance/slip unavailable.')


def analyze_run(batch,run,mocap,protocol,offset):
    dest=Path(run['directory'])
    if not dest.exists():dest=batch/dest.name
    files=list(dest.glob('*/telemetry.jsonl'))
    if len(files)!=1:return dict(policy=run['policy'],status=run['status'],error='Expected one controller telemetry file')
    policies=[];low=[];malformed=0
    for row in lines(files[0]):
        if row.get('type')=='invalid_json':malformed+=1
        elif row.get('type')=='policy' and row.get('policy')==run['policy'] and row.get('playback_elapsed_s',[-1])[0]>=0:policies.append(row)
        elif row.get('type')=='lowstate':low.append([row['monotonic_s'],*row['dq'],*row['tau_est'],*row['gyro'],*row['quat_wxyz'],*row['foot_force']])
    if len(policies)<20 or len(low)<20:return dict(policy=run['policy'],status=run['status'],error='Insufficient telemetry')
    elapsed=np.array([x['playback_elapsed_s'][0] for x in policies]);pt=np.array([x['monotonic_s'] for x in policies]);origin=float(np.median(pt-elapsed))
    end=min(protocol['duration_s'],float(elapsed.max()));grid=np.arange(0,end,.02);absolute=grid+origin
    # The last sample may have clamped elapsed during get-down; use playback-only data.
    keep=elapsed<protocol['duration_s'];pt,policies=pt[keep],[r for r,k in zip(policies,keep) if k]
    command=np.column_stack([np.interp(absolute,pt,[r['command'][j] for r in policies]) for j in range(3)])
    target=np.column_stack([np.interp(absolute,pt,[r['q_target'][j] for r in policies]) for j in range(12)])
    target_valid=(absolute>=pt[0])&(absolute<=pt[-1]);gap=np.diff(pt)
    for a,b in zip(pt[:-1][gap>.05],pt[1:][gap>.05]):target_valid&=~((absolute>=a)&(absolute<=b))
    # C++ callback stores lowstate channels in SDK motor order; map to policy order.
    import yaml
    cfg_path=files[0].parent/run['policy']/'config.yaml'
    cfg=next(iter(yaml.safe_load(cfg_path.read_text()).values()));mapping=np.array(cfg.get('joint_mapping',list(range(12))),int)
    low=np.array(low,float)
    # Quaternion double-cover sign changes must not be low-pass filtered into zero.
    signs=np.cumprod(np.where(np.sum(low[1:,28:32]*low[:-1,28:32],axis=1)<0,-1.,1.))
    low[1:,28:32]*=signs[:,None]
    feedback,feedback_valid=sample(low[:,0],low[:,1:],absolute,.02)
    dq=feedback[:,:12][:,mapping];torque=feedback[:,12:24][:,mapping];gyro=feedback[:,24:27];quat=feedback[:,27:31];force=feedback[:,31:35]
    pose,pose_valid=sample(mocap[:,0],mocap[:,1:],absolute,.05)
    xyz=pose[:,:3];heading=pose[:,3]+offset
    velocity=np.full((len(grid),3),np.nan)
    edges=np.diff(np.r_[False,pose_valid,False].astype(int))
    for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
        if b-a<11:pose_valid[a:b]=False;continue
        world=savgol_filter(xyz[a:b,:2],11,3,deriv=1,delta=.02,axis=0)
        velocity[a:b,0]=np.cos(heading[a:b])*world[:,0]+np.sin(heading[a:b])*world[:,1]
        velocity[a:b,1]=-np.sin(heading[a:b])*world[:,0]+np.cos(heading[a:b])*world[:,1]
    velocity[:,2]=gyro[:,2];valid=pose_valid&feedback_valid&target_valid
    phase=np.zeros(len(grid),int);age=np.full(len(grid),-1.)
    for i,s in enumerate(protocol['segments']):
        mask=(grid>=s['start_s'])&(grid<s['end_s']);phase[mask]=i;age[mask]=grid[mask]-s['start_s']
    age[~valid]=-1
    qnorm=np.sum(quat*quat,axis=1);vertical=1-2*(quat[:,1]**2+quat[:,2]**2)/np.maximum(qnorm,1e-8)
    unsafe=feedback_valid&(vertical<math.cos(math.pi/4))
    trace=dict(dt=np.array(.02),unsafe=unsafe[:,None],phase=phase[:,None],phase_age=age[:,None],command=command[:,None],velocity=velocity[:,None],
               pos=xyz[:,None],target=target[:,None],torque=torque[:,None],joint_velocity=dq[:,None],base_ang_velocity=gyro[:,None])
    motion=smoothness(trace,SimpleNamespace(steady_after_s=.75));survival=np.cumsum(unsafe)==0;steady=valid&survival&(age>=.75)
    moving=np.linalg.norm(command,axis=1)>.01;tracking={}
    for label,mask in [('all',steady),('moving',steady&moving),('stand',steady&~moving)]:
        err=velocity[mask]-command[mask]
        tracking[label]=dict(seconds=float(mask.sum()*.02),axis_rmse=np.sqrt(np.mean(err**2,axis=0)).tolist() if mask.any() else None,
                            planar_rmse=float(np.sqrt(np.mean(np.sum(err[:,:2]**2,axis=1)))) if mask.any() else None,
                            actual_velocity_mean=np.mean(velocity[mask],axis=0).tolist() if mask.any() else None)
    result=dict(policy=run['policy'],status=run['status'],telemetry_sha256=hashlib.sha256(files[0].read_bytes()).hexdigest(),playback_s=end,
        capture_complete=run['status']=='complete' and malformed==0,malformed_telemetry_rows=malformed,tilt_unsafe_observed=bool(unsafe.any()),tracking=tracking,smoothness=motion,
        gait=contacts(force,steady&moving),torque_rms_nm=np.sqrt(np.mean(torque[steady]**2,axis=0)).tolist() if steady.any() else None,
        mechanical_absolute_power_w=float(np.sum(abs(torque[steady]*dq[steady]),axis=1).mean()) if steady.any() else None,
        unavailable={'disturbance_recovery':'No labeled external push protocol; not measured','foot_clearance_slip':'No foot tracking or validated FK'})
    write(dest/'hardware_metrics.json',result);np.savez_compressed(dest/'hardware_analysis_trace.npz',time=grid,valid=steady,**trace)
    return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('batch',type=Path);a=ap.parse_args();batch=a.batch.resolve();report=json.loads((batch/'batch.json').read_text());protocol=json.loads((batch/'protocol.json').read_text())
    rows=[]
    for r in lines(batch/'mocap/mocap.jsonl'):
        if r.get('type')=='mocap_pose' and r.get('valid_pose'):
            try:rows.append([r['monotonic_s'],*r['position_xyz'],yaw_of(r['quaternion_wxyz'])])
            except ValueError:pass
    if len(rows)<20:raise SystemExit('Insufficient valid mocap data; preserve raw recordings')
    mocap=np.array(rows,float);mocap[:,-1]=np.unwrap(mocap[:,-1]);results=[]
    for run in report['runs']:
        try:results.append(analyze_run(batch,run,mocap,protocol,math.radians(report['mocap_yaw_offset_deg'])))
        except (ValueError,KeyError,OSError) as exc:results.append(dict(policy=run['policy'],status=run['status'],error=str(exc)))
    # Compare only shared playback-time exposures across clean completed captures.
    eligible=[]
    for result,run in zip(results,report['runs']):
        dest=Path(run['directory'])
        if not dest.exists():dest=batch/dest.name
        file=dest/'hardware_analysis_trace.npz'
        if result.get('capture_complete') and file.exists():
            with np.load(file) as data:eligible.append((result,dest,{k:data[k].copy() for k in ('time','valid','velocity','command')}))
    matched_seconds=0.
    if eligible:
        length=min(len(data['time']) for _,_,data in eligible);common=np.ones(length,bool)
        for _,_,data in eligible:
            if not np.allclose(data['time'][:length],eligible[0][2]['time'][:length]):raise ValueError('Playback analysis grids differ')
            common&=data['valid'][:length]
        matched_seconds=float(common.sum()*.02)
        for result,dest,data in eligible:
            command=data['command'][:length,0];velocity=data['velocity'][:length,0]
            for label,mask in [('matched_all',common),('matched_moving',common&(np.linalg.norm(command,axis=1)>.01))]:
                err=velocity[mask]-command[mask]
                result['tracking'][label]=dict(seconds=float(mask.sum()*.02),axis_rmse=np.sqrt(np.mean(err**2,axis=0)).tolist() if mask.any() else None,
                    planar_rmse=float(np.sqrt(np.mean(np.sum(err[:,:2]**2,axis=1)))) if mask.any() else None,
                    actual_velocity_mean=np.mean(velocity[mask],axis=0).tolist() if mask.any() else None)
            write(dest/'hardware_metrics.json',result)
    out=dict(schema=3,matched_policies=[r['policy'] for r,_,_ in eligible],matched_valid_seconds=matched_seconds,reference='Raw tracker-origin position plus configured yaw offset, receive-monotonic timing. No lever-arm or acquisition-latency calibration; exploratory reference, NOT accepted GT.',
        method='50Hz,4th-order20Hz anti-alias on dense channels;210ms Savitzky-Golay XY derivative; exclude gaps>50ms pose/>20ms DDS with150ms edges;750ms phase settling; censor first45deg tilt. Return runs excluded.',runs=results,returns=report['returns'])
    write(batch/'hardware_summary.json',out)
    table=['# Hardware benchmark summary','',out['reference'],'','Return-to-origin motion is excluded. Tracking rows use the common valid playback-time mask of clean completed captures when available; per-policy coverage also remains in JSON.','', '| Policy | Capture | Moving planar RMSE m/s | Yaw RMSE rad/s | Valid moving s |','|---|---|---:|---:|---:|']
    for r in results:
        m=r.get('tracking',{}).get('matched_moving',r.get('tracking',{}).get('moving',{}));v=m.get('axis_rmse');table.append('| %s | %s | %s | %s | %s |'%(r['policy'],r['status'],m.get('planar_rmse'),v[2] if v else None,m.get('seconds')))
    (batch/'REPORT.md').write_text('\n'.join(table)+'\n')
    with (batch/'hardware_summary.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['policy','capture_status','moving_planar_rmse_m_s','moving_yaw_rmse_rad_s','valid_moving_seconds'])
        for r in results:
            m=r.get('tracking',{}).get('matched_moving',r.get('tracking',{}).get('moving',{}));v=m.get('axis_rmse');w.writerow([r['policy'],r['status'],m.get('planar_rmse'),v[2] if v else None,m.get('seconds')])
    print(batch/'REPORT.md')


if __name__=='__main__':main()
