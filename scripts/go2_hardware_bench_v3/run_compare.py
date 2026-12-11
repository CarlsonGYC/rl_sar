#!/usr/bin/env python3
"""Supervised five-policy capture with human joystick return between runs."""
import argparse,datetime,fcntl,hashlib,json,math,os,shutil,signal,subprocess,sys,time
from pathlib import Path
from navigation import NavConfig,PointGoal,home_error,pose_of,limited_command

POLICIES=['robot_lab_go2_newton_gait_r6_p_old_kd_only_s42','robot_lab_go2_q_action_rate_s42_1111',
          'robot_lab_go2_r_action_rate_clearance06_s42_1111','robot_lab_go2_m0_mjlab_style_s42_1111',
          'robot_lab_go2_m1_mjlab_robust_s42_1111']
RETURN_POLICY=POLICIES[0]


def write(path,obj):
    tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n');tmp.replace(path)


def read(path):
    try:return json.loads(path.read_text())
    except (OSError,ValueError):return {}


def controller_running():
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():continue
        try:
            if (path/'exe').resolve().name=='rl_real_go2' or Path((path/'cmdline').read_bytes().split(b'\0')[0].decode()).name=='rl_real_go2':return True
        except (OSError,UnicodeError):pass
    return False


class MocapSession:
    def __init__(self,batch):self.directory=batch/'mocap';self.directory.mkdir();self.proc=None;self.log=None
    def snapshot(self):return read(self.directory/'status.json')
    def pose(self):
        if self.proc is None or self.proc.poll() is not None:raise ValueError('Mocap recorder exited')
        status=self.snapshot()
        if status.get('pose_count',0)-status.get('invalid_poses',0)<20:raise ValueError('Mocap not ready')
        return pose_of(status,time.monotonic())
    def start(self):
        self.log=(self.directory/'console.log').open('w')
        self.proc=subprocess.Popen(['bash',str(Path(__file__).with_name('start_mocap_record.sh')),'--output',str(self.directory)],stdin=subprocess.DEVNULL,stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+25
        while time.monotonic()<deadline:
            try:return self.pose()
            except ValueError:
                if self.proc.poll() is not None:break
                time.sleep(.05)
        raise RuntimeError('Mocap unavailable; no controller launched')
    def close(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:self.proc.send_signal(signal.SIGTERM);self.proc.wait(timeout=15)
        if self.log:self.log.close()


class CommandFile:
    def __init__(self,path):self.path=path;self.sequence=0
    def send(self,velocity=(0.,0.,0.),done=False,restart=False):
        if done and restart:raise ValueError('Cannot advance and restart together')
        self.sequence+=1;tmp=self.path.with_suffix('.tmp')
        tmp.write_text('%.9f %d %.9f %.9f %.9f %d\n'%(time.monotonic(),self.sequence,*velocity,2 if restart else int(done)));tmp.replace(self.path)


class LiveStatus:
    """Bounded telemetry tail: show the recorded policy input, including ramps."""
    def __init__(self,dest,name,navigate):
        self.dest=dest;self.name=name;self.navigate=navigate;self.last=-1.;self.phase=None
        protocol=read(dest.parent/'protocol.json');self.segments=protocol.get('segments',[]);self.duration=protocol.get('duration_s',0.)

    def update(self,status,now,force=False):
        try:self._update(status,now,force)
        except (OSError,ValueError,TypeError,KeyError):
            print('[STATUS] %s | display unavailable; see console.log / telemetry.jsonl'%self.name,flush=True)

    def _update(self,status,now,force):
        elapsed=status.get('elapsed_s',0.)
        outcome=status.get('outcome',0)
        phase={0:'waiting/get-up',2:'completed/get-down',3:'aborted'}.get(outcome,'return-to-origin' if self.navigate else 'running')
        if outcome==1 and not self.navigate:
            phase=next((s['label'] for s in self.segments if s['start_s']<=elapsed<s['end_s']),phase)
        if not force and now-self.last<.5 and phase==self.phase:return
        self.last=now;self.phase=phase
        row=None
        for path in self.dest.glob('*/telemetry.jsonl'):
            with path.open('rb') as stream:
                stream.seek(0,2);size=stream.tell();offset=max(0,size-131072);stream.seek(offset)
                lines=stream.read().splitlines()
            if offset:lines=lines[1:]
            for line in reversed(lines):
                try:sample=json.loads(line)
                except ValueError:continue  # Writer may be in the middle of a row.
                if sample.get('type')=='policy' and sample.get('policy')==self.name:
                    row=sample;break
            if row is not None:break
        command='command unavailable (waiting for fresh policy telemetry)'
        if outcome==1 and row is not None and 0<=now-row.get('monotonic_s',-1)<.5:
            vx,vy,wz=row['command']
            command='vx=%+.3f m/s  vy=%+.3f m/s  wz=%+.3f rad/s'%(vx,vy,wz)
        elif outcome!=1:command='policy command inactive'
        duration='return' if self.navigate else '%.1fs'%self.duration
        print('[%s] %s | %s | %.1fs / %s | %s'%('RETURN' if self.navigate else 'TEST',self.name,phase,elapsed,duration,command),flush=True)


def run_controller(root,interface,dest,name,trajectory,mocap,home,cfg,report,save_report,navigate=False):
    if controller_running():raise RuntimeError('Another rl_real_go2 is running; refusing to start')
    initial_pose=mocap.pose()
    if home is not None:home_error(initial_pose,home,cfg)
    dest.mkdir();status=dest/'playback_status.json';guard=CommandFile(dest/'guard_command.txt');guard.send()
    env={**os.environ,'RL_SAR_GO2_POLICY':name,'RL_SAR_PLAYBACK_STATUS':str(status),'RL_SAR_RECORD':'1',
         'RL_SAR_RECORD_DIR':str(dest),'RL_SAR_COMMAND_FILE':str(guard.path)}
    if navigate:env.pop('RL_SAR_TRAJECTORY',None);env['RL_SAR_POINT_GOAL']='1'
    else:env['RL_SAR_TRAJECTORY']=str(trajectory);env.pop('RL_SAR_POINT_GOAL',None)
    entry=dict(policy=name,directory=str(dest),initial_mocap_pose=initial_pose,kind='return' if navigate else 'benchmark',status='starting')
    (report['returns'] if navigate else report['runs']).append(entry);save_report()
    display=LiveStatus(dest,name,navigate)
    log=(dest/'console.log').open('w');navlog=(dest/'navigation.jsonl').open('w') if navigate else None
    child=subprocess.Popen([str(root/'cmake_build/bin/rl_real_go2'),interface],cwd=root,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    entry['pid']=child.pid;save_report();started=time.monotonic();latest={};error=None;nav=None;writer_cache={};nav_command=[0.,0.,0.];nav_command_at=started
    try:
        while child.poll() is None:
            latest=read(status) or latest;now=time.monotonic()
            if latest.get('outcome')==3:raise RuntimeError('Controller/gamepad/watchdog aborted this round')
            pose=mocap.pose()
            if latest.get('outcome')==1 and 'active_start_pose' not in entry:
                entry['active_start_pose']=pose;save_report()
            if home is None and latest.get('outcome')==1:
                # First policy's actual start, before the 30 s initial zero-command stand.
                home=dict(pose);report['home']=home;save_report()
            if home is not None:home_error(pose,home,cfg)
            command=[0.,0.,0.];done=False
            if navigate and latest.get('outcome')==1:
                if nav is None:nav=PointGoal(home,cfg,now)
                if now-pose['monotonic_s']>.2:
                    nav.holding=None;command=[0.,0.,0.];diag=dict(stage='waiting_for_fresh_pose')
                else:
                    requested,done,diag=nav.update(pose,now)
                    command=limited_command(nav_command,requested,now-nav_command_at)
                    if done:command=[0.,0.,0.]
                nav_command=command;nav_command_at=now
                navlog.write(json.dumps(dict(monotonic_s=now,pose=pose,command=command,done=done,**diag))+'\n');navlog.flush()
            guard.send(command,done)
            display.update(latest,now)
            if latest.get('outcome')==2 and latest.get('passive'):break
            writer_files=list(dest.glob('*/writer_status.json'))
            for file in writer_files:
                snapshot=read(file)
                if 'io_ok' in snapshot:writer_cache[str(file)]=snapshot
            writers=list(writer_cache.values())
            if (now-started>10 and not writers) or any(not x.get('io_ok') or x.get('dropped',0)>0 for x in writers):raise RuntimeError('Recorder absent, disk error or dropped records')
            if now-started>(cfg.timeout_s+65 if navigate else report['duration_s']+65):raise RuntimeError('Controller startup/round timeout')
            time.sleep(.05)
    except (KeyboardInterrupt,RuntimeError,ValueError) as exc:
        error=str(exc) or 'Operator interrupted';entry['error']=error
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
        display.update(latest,time.monotonic(),force=True)
        if child.poll() is None and latest.get('passive'):
            child.send_signal(signal.SIGINT)
            shutdown_deadline=time.monotonic()+15
            while child.poll() is None and time.monotonic()<shutdown_deadline:
                guard.send();time.sleep(.05)
            if child.poll() is None:error='Controller shutdown timeout; process left running; use gamepad passive'
        elif child.poll() is None:error=(error or 'Round ended')+'; passive acknowledgement missing; process left running; use gamepad passive'
        writers=[read(f) for f in dest.glob('*/writer_status.json')]
        if not writers or any(not x.get('io_ok') or x.get('dropped',1)!=0 for x in writers):error=error or 'Incomplete writer receipt'
        success=child.poll()==0 and latest.get('outcome')==2 and latest.get('passive') and not error
        entry.update(status='complete' if success else 'aborted',exit_code=child.poll(),playback=latest,recording_status=writers,error=error,mocap_status=mocap.snapshot())
        if home is not None:
            try:
                pose=mocap.pose();dist,yaw=home_error(pose,home,cfg);entry['end_error']=dict(distance_m=dist,yaw_rad=yaw)
            except ValueError:pass
        save_report();log.close()
        if navlog:navlog.close()
    if not success:raise RuntimeError(error or 'Controller failed; no next policy')
    return home


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--interface',default='eth1')
    ap.add_argument('--dry-run',action='store_true');ap.add_argument('--order',nargs='+',choices=POLICIES,default=POLICIES)
    alignment=ap.add_mutually_exclusive_group();alignment.add_argument('--mocap-yaw-offset-deg',type=float,default=-90.,help='Tracker-to-body yaw offset; Simon selected -90 degrees')
    alignment.add_argument('--heading-calibration',type=Path,help='Passing recorded-data heading calibration JSON')
    ap.add_argument('--bounds-forward',type=float,default=2.);ap.add_argument('--bounds-lateral',type=float,default=2.)
    ap.add_argument('--analysis-python',default=sys.executable);a=ap.parse_args();root=a.root.resolve();bundle=Path(__file__).resolve().parent
    if len(set(a.order))!=len(a.order):ap.error('Each policy may appear once')
    print('Benchmark order:',*a.order,sep='\n  ');print('Human joystick return between policies; terminal Enter confirms alignment and continues. Last Enter ends batch and gets down.')
    print('Trajectory duration:',read(bundle/'trajectory/protocol.json')['duration_s'],'s; yaw offset:',a.mocap_yaw_offset_deg,'deg; bounds:',a.bounds_forward,a.bounds_lateral,'m')
    if a.dry_run:print('DRY RUN: no processes, ROS, DDS or motors started');return
    calibration=None
    if a.heading_calibration is not None:
        calibration=read(a.heading_calibration)
        if not calibration.get('passed') or calibration.get('tracker')!='go2_2':ap.error('Heading calibration failed or tracker does not match')
        age=time.time()-calibration.get('source_unix_s',0)
        if not -5<=age<86400:ap.error('Heading source data is older than24h; recalibrate after checking tracker mounting')
        a.mocap_yaw_offset_deg=calibration['yaw_offset_deg']
    if a.mocap_yaw_offset_deg is None:ap.error('Provide --heading-calibration or an explicitly verified --mocap-yaw-offset-deg; no assumed axes')
    cfg=NavConfig(math.radians(a.mocap_yaw_offset_deg),bounds_forward=a.bounds_forward,bounds_lateral=a.bounds_lateral)
    if not sys.stdin.isatty():raise SystemExit('Run in an interactive supervised terminal')
    if controller_running():raise SystemExit('An rl_real_go2 is already running')
    lock=open(root/'.go2_fixed_batch.lock','w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    binary=root/'cmake_build/bin/rl_real_go2'
    if b'GO2_BENCH_V3 guarded_command point_goal feedback_watchdog tilt_guard' not in binary.read_bytes():raise SystemExit('V3 binary marker missing; old binary was NOT executed')
    if b'GO2_BENCH_MANUAL_RESET_V1' not in binary.read_bytes():raise SystemExit('Manual-reset binary marker missing; rebuild before use')
    capabilities=subprocess.check_output([str(binary),'--bench-capabilities'],cwd=root,text=True,timeout=10)
    if 'GO2_BENCH_V3 guarded_command point_goal feedback_watchdog tilt_guard' not in capabilities:raise SystemExit('Rebuild V3 controller first; refusing old executable')
    subprocess.run([a.analysis_python,'-c','import numpy,scipy,yaml'],check=True)
    for name in set(a.order):
        for file in ['config.yaml','policy.onnx']:
            if not (root/'policy/go2'/name/file).is_file():raise SystemExit('Missing '+name+'/'+file)
        subprocess.run([str(root/'cmake_build/bin/policy_smoke'),str(root/'policy/go2'/name)],cwd=root,check=True)
    if input('首次在原点趴下并确认场地无人、tracker安装未改变且同意使用当前yaw偏置。输入 START 启动首轮；以后每轮遥控回正、终端 Enter 继续（其他输入取消）：').strip()!='START':return
    batch=root/'recordings'/datetime.datetime.now().strftime('benchmark_v3_%Y%m%d_%H%M%S_%f');batch.mkdir(parents=True)
    for file in ['commands.csv','protocol.json']:shutil.copy2(bundle/'trajectory'/file,batch/file)
    protocol=read(batch/'protocol.json');report=dict(schema=3,order=a.order,return_policy=None,reset_mode='human_joystick',duration_s=protocol['duration_s'],home=None,
        heading_calibration=calibration,mocap_yaw_offset_deg=a.mocap_yaw_offset_deg,nav_config=cfg.__dict__,runs=[],returns=[],status='running',trajectory_sha256=hashlib.sha256((batch/'commands.csv').read_bytes()).hexdigest())
    source_files=[binary,root/'cmake_build/bin/policy_smoke',*bundle.glob('*.py'),*bundle.glob('*.sh'),*bundle.glob('include/*.hpp')]
    identity={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in source_files if f.is_file()}
    write(batch/'runtime_manifest.json',dict(files=identity,host=__import__('platform').node(),clock=str(time.get_clock_info('monotonic'))))
    def save_report():write(batch/'batch.json',report)
    save_report();mocap=MocapSession(batch);home=None
    try:
        anchor=mocap.start()
        if calibration is not None and anchor['frame_id']!=calibration['frame_id']:raise RuntimeError('Mocap world frame differs from heading calibration')
        from manual_batch import run_manual_batch
        run_manual_batch(root,a.interface,batch,a.order,mocap,cfg,report,save_report)
        report['status']='complete'
    except (RuntimeError,ValueError,OSError,KeyboardInterrupt) as exc:report.update(status='aborted',error=str(exc) or 'Operator interrupted');print('Batch stopped:',report['error'])
    finally:
        mocap.close();save_report();print('Batch data:',batch)
        result=subprocess.run([a.analysis_python,str(bundle/'analyze.py'),str(batch)],check=False)
        if result.returncode:print('Offline analysis incomplete; preserve data and rerun analyze.py locally')
    return 0 if report['status']=='complete' else 1


if __name__=='__main__':sys.exit(main())
