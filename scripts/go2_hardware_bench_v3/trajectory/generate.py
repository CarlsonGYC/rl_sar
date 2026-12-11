"""Regenerate the V3 protocol; no robot processes are launched."""
from pathlib import Path
import json,csv,math
r=Path(__file__).resolve().parent;segments=[];t=0

def add(label,duration,cmd):
 global t
 segments.append({'start_s':t,'end_s':t+duration,'label':label,'command':cmd});t+=duration

def pair(name,duration,cmd):
 add(name+'_out',duration,cmd);add(name+'_settle_out',2,[0,0,0]);add(name+'_return',duration,[-v for v in cmd]);add(name+'_settle_return',2,[0,0,0])
add('stand_initial',5,[0,0,0])
pair('vx_020',4,[.2,0,0]);pair('vx_040',3,[.4,0,0]);pair('vx_060',2,[.6,0,0])
pair('vy_020',2,[0,.2,0]);pair('yaw_030',3,[0,0,.3]);pair('yaw_060',2.5,[0,0,.6])
pair('vx_vy',2.5,[.35,.15,0]);pair('vx_yaw',2.5,[.35,0,.4]);pair('vy_yaw',2.5,[0,.15,.4]);pair('vx_vy_yaw',2.5,[.3,.12,.35])
add('stand_final',10,[0,0,0])
rows=[]
for i in range(round(t/.02)+1):
 x=round(i*.02,8);s=next((s for s in segments if s['start_s']<=x<s['end_s']),segments[-1]);a,b=s['start_s'],s['end_s'];f=max(0,min(1,(x-a)/.5,(b-x)/.5)) if any(s['command']) else 0
 rows.append([x,*[round(v*f,8) for v in s['command']],s['label']])
with (r/'commands.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['t_s','vx_m_s','vy_m_s','wz_rad_s','segment']);w.writerows(rows)
(r/'protocol.json').write_text(json.dumps({'name':'go2_five_policy_auto_return_v3_pause2s','duration_s':t,'dt_s':.02,'ramp_s':.5,'inter_command_pause_s':2,'initial_stand_s':5,'segments':segments,'boundary':'Body-frame commands, not odometry-controlled positions. Each constant-twist pulse has a symmetric opposite return. Actual drift and slip are uncorrected; operator may abort at any time.'},indent=2)+'\n')
# Integrate commanded ideal SE(2) motion: ensure the entire nominal path fits a centered 4x2m field with robot-size margin.
x=y=theta=0.;xs=[0.];ys=[0.]
for _,vx,vy,w,_ in rows:
 mid=theta+w*.01;x+=(math.cos(mid)*vx-math.sin(mid)*vy)*.02;y+=(math.sin(mid)*vx+math.cos(mid)*vy)*.02;theta+=w*.02;xs.append(x);ys.append(y)
assert max(abs(v) for v in xs)<1.05 and max(abs(v) for v in ys)<.5
assert abs(x)+abs(y)+abs(theta)<1e-5
for axis,limit in zip([1,2,3],[.6,.2,.6]):
 assert max(abs(row[axis]) for row in rows)<=limit
 assert max(abs(rows[i+1][axis]-rows[i][axis]) for i in range(len(rows)-1))<=limit*.02/.5+1e-7
(r/'nominal_geometry_check.json').write_text(json.dumps({'duration_s':t,'max_abs_x_m':max(map(abs,xs)),'max_abs_y_m':max(map(abs,ys)),'end_x_y_yaw':[x,y,theta],'note':'Ideal commanded kinematics only, not a measured or guaranteed robot envelope.'},indent=2)+'\n')
print('duration',t,'ideal center excursion',max(map(abs,xs)),max(map(abs,ys)))
