#!/usr/bin/env python3
"""Human teleoperation/disturbance review; no prescribed motion or automatic scoring."""
import argparse,datetime,fcntl,hashlib,json,math,os,select,signal,subprocess,sys,time
from pathlib import Path
from navigation import NavConfig,home_error
from run_compare import POLICIES,CommandFile,MocapSession,controller_running,read,write


class ReviewInput:
    def __init__(self):self.reviewing=False;self.opened=None
    def feed(self,line,now):
        if line=='':raise RuntimeError('Operator terminal closed')
        if not self.reviewing:
            if line.strip():return None
            self.reviewing=True;self.opened=now
            print('REVIEW> 输入本 policy 的操作体验/抗扰观察，Enter 提交并切换（留空表示未填写）：',flush=True)
            return None
        return dict(text=line.rstrip('\r\n'),review_started_monotonic_s=self.opened,submitted_monotonic_s=now)


def run_session(root,interface,batch,order,mocap,cfg,report,save_report):
    if controller_running():raise RuntimeError('Another rl_real_go2 is running')
    dest=batch/'session';dest.mkdir();status=dest/'playback_status.json'
    order_file=dest/'policy_order.txt';order_file.write_text('\n'.join(order)+'\n')
    # Existing guarded playback enters standing joystick handoff after a 20ms zero pulse.
    # That handoff has no duration limit; Enter/review is the only normal advance.
    trajectory=dest/'handoff.csv';trajectory.write_text('t_s,vx_m_s,vy_m_s,wz_rad_s\n0,0,0,0\n0.02,0,0,0\n')
    guard=CommandFile(dest/'guard_command.txt');guard.send()
    env={**os.environ,'RL_SAR_GO2_POLICY':order[0],'RL_SAR_MANUAL_ORDER':str(order_file),
         'RL_SAR_EXPERIENCE_RECOVERY':'1','RL_SAR_TRAJECTORY':str(trajectory),'RL_SAR_PLAYBACK_STATUS':str(status),
         'RL_SAR_RECORD':'1','RL_SAR_RECORD_DIR':str(dest),'RL_SAR_COMMAND_FILE':str(guard.path)}
    env.pop('RL_SAR_POINT_GOAL',None)
    log=(dest/'console.log').open('w')
    child=subprocess.Popen([str(root/'cmake_build/bin/rl_real_go2'),interface],cwd=root,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report['controller_pid']=child.pid;report.setdefault('events',[]);save_report()
    latest={};error=None;home=None;index=-1;entry=None;accepted=False;prompted=False;input_state=ReviewInput();writer_cache={};started=time.monotonic();paused=None;resume_requested=False;pause_event=None
    try:
        while child.poll() is None:
            latest=read(status) or latest;now=time.monotonic();outcome=latest.get('outcome',0)
            current=latest.get('round_index',0)
            if current!=index:
                if not 0<=current<len(order):raise RuntimeError('Invalid controller round index')
                index=current;accepted=False;prompted=False;input_state=ReviewInput();started=now
                entry=dict(policy=order[index],status='starting',switch_observed_monotonic_s=now,attempts=[])
                report['runs'].append(entry);save_report()
            if outcome==2 and latest.get('passive'):break
            pose=None;pose_error=None
            try:
                pose=mocap.pose()
                if home is not None:home_error(pose,home,cfg)
            except ValueError as exc:pose_error=str(exc)
            if (outcome==3 or pose_error) and paused is None:
                paused=pose_error or 'Controller/gamepad/watchdog protection'
                accepted=False;resume_requested=False;entry['status']='paused';report['status']='paused'
                pause_event=dict(kind='protection_pause',policy=order[index],round_index=index,monotonic_s=now,reason=paused,pose=pose)
                report['events'].append(pause_event);save_report()
                if outcome!=3:
                    try:child.send_signal(signal.SIGUSR1)
                    except ProcessLookupError:pass
                print('\n[PAUSED] %s | %s\n保持当前 policy 和录制。请扶正并按起步姿态趴稳、松开摇杆；输入 RESUME 再 Enter 重新站起，继续当前 policy。不会自动切换。输入 Q 或 Ctrl+C 结束。'%(order[index],paused),flush=True)
            if paused is not None:
                if pose_error and outcome!=3:
                    resume_requested=False
                    try:child.send_signal(signal.SIGUSR1)
                    except ProcessLookupError:pass
                if resume_requested and outcome!=3 and pose_error is None:
                    pause_event.update(resumed_monotonic_s=now,resume_pose=pose)
                    paused=None;resume_requested=False;prompted=False;input_state=ReviewInput();started=now
                    report['status']='running';entry['status']='starting';save_report()
                    print('[RESUMING] 继续同一 policy：'+order[index],flush=True)
                else:
                    if select.select([sys.stdin],[],[],0)[0]:
                        line=sys.stdin.readline()
                        if line=='':raise RuntimeError('Operator terminal closed')
                        command=line.strip().upper()
                        if command=='Q':raise RuntimeError('Operator ended paused session')
                        if command=='RESUME':
                            if outcome!=3 or not latest.get('passive'):print('尚未收到 passive 确认，请等待后重试 RESUME。',flush=True)
                            elif pose_error or pose is None or now-pose['monotonic_s']>.2:print('Mocap 不新鲜或仍在围栏外，请调整后重试 RESUME。',flush=True)
                            elif not latest.get('resume_ready'):print('尚未就绪：需扶正至倾角<20°、摇杆回中、松开 A/B/LB+X 且反馈新鲜；调整后重试 RESUME。',flush=True)
                            else:
                                resume_requested=True;pause_event['resume_requested_monotonic_s']=now;save_report()
                        else:print('暂停中：输入 RESUME 继续当前 policy，Q 结束；Enter 不切换。',flush=True)
                    guard.send(restart=resume_requested and pose_error is None and pose is not None and now-pose['monotonic_s']<=.2)
                    for file in dest.glob('*/writer_status.json'):
                        snapshot=read(file)
                        if 'io_ok' in snapshot:writer_cache[str(file)]=snapshot
                    if any(not x.get('io_ok') or x.get('dropped',0)>0 for x in writer_cache.values()):raise RuntimeError('Recorder disk error or dropped records')
                    time.sleep(.05);continue
            waiting=latest.get('manual_reset',False)
            if outcome in (1,2) and latest.get('started_monotonic_s',-1)>=0:
                attempt=latest.get('resume_count',0)
                if not any(a['resume_count']==attempt for a in entry['attempts']):
                    entry['attempts'].append(dict(resume_count=attempt,active_start_monotonic_s=latest['started_monotonic_s'],active_start_pose=pose))
                    entry['status']='active'
                    if 'active_start_monotonic_s' not in entry:entry.update(active_start_monotonic_s=latest['started_monotonic_s'],active_start_pose=pose)
                    if home is None:home=dict(pose);report['home']=home
                    save_report()
            if waiting:
                if not prompted:
                    print('\n[%d/%d] %s\n摇杆自由体验；可由人类施加扰动。松开摇杆后按 Enter 输入 review。%s A/B/LB+X 触发可恢复暂停；Ctrl+C 结束。'%(index+1,len(order),order[index],'最后一个 policy，提交 review 后趴下结束。' if index+1==len(order) else '提交 review 后切换下一个 policy。'),flush=True)
                    prompted=True
                if not accepted and select.select([sys.stdin],[],[],0)[0]:
                    review=input_state.feed(sys.stdin.readline(),now)
                    if review is not None:
                        review.update(policy=order[index],round_index=index,pose=pose,kind='human_qualitative_review',review_id=len(report['reviews'])+1)
                        report['reviews'].append(review);write(batch/'reviews.json',report['reviews']);save_report()
                        accepted=True;entry.update(status='reviewed',review_id=review['review_id'],review_submitted_monotonic_s=now);save_report()
                        print('Review 已保存；松开摇杆，等待新鲜 mocap 和切换。',flush=True)
            # Keep watchdog alive while the operator thinks/types; no blocking input().
            guard.send(done=accepted and now-pose['monotonic_s']<=.2)
            if outcome==2 and latest.get('passive'):break
            for file in dest.glob('*/writer_status.json'):
                snapshot=read(file)
                if 'io_ok' in snapshot:writer_cache[str(file)]=snapshot
            if (now-started>10 and not writer_cache) or any(not x.get('io_ok') or x.get('dropped',0)>0 for x in writer_cache.values()):raise RuntimeError('Recorder absent, disk error or dropped records')
            if not waiting and now-started>65:raise RuntimeError('Controller startup/switch timeout')
            if waiting:started=now
            time.sleep(.05)
    except (KeyboardInterrupt,RuntimeError,ValueError,OSError) as exc:
        error=str(exc) or 'Operator interrupted'
        if child.poll() is None:
            try:child.send_signal(signal.SIGUSR1)
            except ProcessLookupError:pass
        deadline=time.monotonic()+20
        while child.poll() is None and time.monotonic()<deadline:
            guard.send();latest=read(status) or latest
            if latest.get('passive'):break
            time.sleep(.05)
    finally:
        latest=read(status) or latest
        if child.poll() is None and latest.get('passive'):
            child.send_signal(signal.SIGINT);deadline=time.monotonic()+15
            while child.poll() is None and time.monotonic()<deadline:guard.send();time.sleep(.05)
        if child.poll() is None:error=(error or 'Shutdown incomplete')+'; process left running; use gamepad passive'
        writers=[read(f) for f in dest.glob('*/writer_status.json')]
        writer_ok=bool(writers) and all(x.get('io_ok') and x.get('dropped',1)==0 for x in writers)
        if not writer_ok:error=error or 'Incomplete writer receipt'
        success=child.poll()==0 and latest.get('outcome')==2 and latest.get('passive') and len(report['runs'])==len(order) and all(x['status']=='reviewed' for x in report['runs']) and not error
        report.update(status='complete' if success else 'aborted',error=error,controller_exit_code=child.poll(),playback=latest,recording_status=writers)
        if entry is not None and entry['status']!='reviewed':entry.update(status='aborted',error=error)
        write(batch/'reviews.json',report['reviews']);save_report();log.close()
    if not success:raise RuntimeError(error or 'Experience session failed')


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--root',type=Path,required=True);ap.add_argument('--interface',default='eth1')
    ap.add_argument('--order',nargs='+',choices=POLICIES,default=POLICIES);ap.add_argument('--dry-run',action='store_true')
    ap.add_argument('--bounds-forward',type=float,default=2.);ap.add_argument('--bounds-lateral',type=float,default=2.)
    ap.add_argument('--mocap-yaw-offset-deg',type=float,default=-90.);a=ap.parse_args();root=a.root.resolve();bundle=Path(__file__).resolve().parent
    if len(set(a.order))!=len(a.order):ap.error('Each policy may appear once')
    cfg=NavConfig(math.radians(a.mocap_yaw_offset_deg),bounds_forward=a.bounds_forward,bounds_lateral=a.bounds_lateral)
    print('Human experience order:',*a.order,sep='\n  ')
    print('Joystick control; no fixed duration or automatic return. Enter → review → Enter submits/switches; final review ends batch and gets down.')
    print('Protection pause: right robot, release sticks, type RESUME to restart SAME policy; Q/Ctrl+C ends.')
    print('Bounds:',a.bounds_forward,a.bounds_lateral,'m; yaw offset:',a.mocap_yaw_offset_deg,'deg; mocap loss:5s; guards retained.')
    if a.dry_run:print('DRY RUN: no processes, ROS, DDS or motors started');return 0
    if not sys.stdin.isatty():raise SystemExit('Run in an interactive supervised terminal')
    if controller_running():raise SystemExit('An rl_real_go2 is already running')
    lock=open(root/'.go2_fixed_batch.lock','w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    binary=root/'cmake_build/bin/rl_real_go2'
    if b'GO2_EXPERIENCE_RECOVERY_V1' not in binary.read_bytes():raise SystemExit('Experience recovery binary missing; rebuild first; old binary was NOT executed')
    capabilities=subprocess.check_output([str(binary),'--bench-capabilities'],cwd=root,text=True,timeout=10)
    if 'GO2_EXPERIENCE_RECOVERY_V1' not in capabilities:raise SystemExit('Experience recovery capabilities missing')
    for name in a.order:
        for file in ['config.yaml','policy.onnx']:
            if not (root/'policy/go2'/name/file).is_file():raise SystemExit('Missing '+name+'/'+file)
        subprocess.run([str(root/'cmake_build/bin/policy_smoke'),str(root/'policy/go2'/name)],cwd=root,check=True)
    if input('在场地起点趴下，确认 tracker/yaw 偏置和场地安全。输入 START 开始人工体验测评：').strip()!='START':return 0
    batch=root/'recordings'/datetime.datetime.now().strftime('experience_%Y%m%d_%H%M%S_%f');batch.mkdir(parents=True)
    report=dict(schema=1,kind='human_experience',status='running',order=a.order,runs=[],reviews=[],home=None,mocap_yaw_offset_deg=a.mocap_yaw_offset_deg,nav_config=cfg.__dict__,review_semantics='Human qualitative observations; no standardized push magnitude/timing, no automatic robustness score')
    identity={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in [binary,*bundle.glob('*.py'),*bundle.glob('*.sh'),*bundle.glob('include/*.hpp'),*[root/'policy/go2'/name/file for name in a.order for file in ['policy.onnx','config.yaml']]] if f.is_file()}
    write(batch/'runtime_manifest.json',dict(files=identity,host=__import__('platform').node()))
    def save_report():write(batch/'experience.json',report)
    save_report();write(batch/'reviews.json',[]);mocap=MocapSession(batch)
    try:
        mocap.start();run_session(root,a.interface,batch,a.order,mocap,cfg,report,save_report)
    except (RuntimeError,ValueError,OSError,KeyboardInterrupt) as exc:
        report.update(status='aborted',error=str(exc) or 'Operator interrupted');print('Session stopped:',report['error'])
    finally:
        mocap.close();save_report();print('Experience data:',batch,flush=True)
    return 0 if report['status']=='complete' else 1


if __name__=='__main__':sys.exit(main())
