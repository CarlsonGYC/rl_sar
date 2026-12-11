#!/usr/bin/env python3
"""One controller process per policy; explicit physical reset between rounds."""
import argparse,datetime,fcntl,hashlib,json,os,signal,subprocess,sys,time,shutil
from pathlib import Path
POLICIES=['robot_lab_go2_newton_gait_r5_n_linear_clearance_s42','robot_lab_go2_newton_gait_r6_p_old_kd_only_s42','robot_lab_go2_mjlab_20260926_s42_i2400']
def write(path,obj):
 temp=path.with_suffix('.tmp');temp.write_text(json.dumps(obj,indent=2)+'\n');temp.replace(path)
def controller_running():
 for p in Path('/proc').iterdir():
  if p.name.isdigit():
   try:
    exe=(p/'exe').resolve();cmd=(p/'cmdline').read_bytes().split(b'\0')[0]
    if Path(cmd.decode()).name=='rl_real_go2' or exe.name=='rl_real_go2':return True
   except (OSError,UnicodeError):pass
 return False

class MocapSession:
 def __init__(self,directory):
  self.directory=directory/'mocap';self.directory.mkdir();self.proc=None;self.log=None
 def snapshot(self):
  try:return json.loads((self.directory/'status.json').read_text())
  except (FileNotFoundError,json.JSONDecodeError):return {}
 def healthy(self):
  a=self.snapshot();last=a.get('last_valid_monotonic_s')
  return self.proc is not None and self.proc.poll() is None and a.get('io_ok') and a.get('pose_count',0)-a.get('invalid_poses',0)>=20 and last is not None and time.monotonic()-last<1.0
 def start(self):
  self.log=(self.directory/'recorder_console.log').open('w');helper=Path(__file__).with_name('start_mocap_record.sh')
  self.proc=subprocess.Popen(['bash',str(helper),'--output',str(self.directory)],stdin=subprocess.DEVNULL,stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
  try:
   deadline=time.monotonic()+25
   while time.monotonic()<deadline:
    if self.healthy():print('Mocap ready: /vrpn_mocap/go2_2/pose');return
    if self.proc.poll() is not None:break
    time.sleep(.1)
   raise RuntimeError('Mocap unavailable or stale; controller was NOT started. See '+str(self.directory))
  except BaseException:self.close();raise
 def close(self):
  if self.proc is not None and self.proc.poll() is None:
   self.proc.send_signal(signal.SIGINT)
   try:self.proc.wait(timeout=15)
   except subprocess.TimeoutExpired:
    # Stop only this sidecar process. A VRPN client it owns is handled by its finally block.
    self.proc.send_signal(signal.SIGTERM);self.proc.wait(timeout=15)
  if self.log:self.log.close()
 def __enter__(self):return self
 def __exit__(self,*args):self.close()

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--interface',default='eth1');ap.add_argument('--dry-run',action='store_true');ap.add_argument('--order',nargs=3,choices=POLICIES,default=POLICIES);args=ap.parse_args();root=args.root.resolve();bundle=Path(__file__).resolve().parents[1];trajectory=bundle/'trajectory/commands.csv';protocol=json.loads((bundle/'trajectory/protocol.json').read_text())
 if len(set(args.order))!=3:raise SystemExit('Each policy must appear once')
 print('Order:',*args.order,sep='\n  ');print('Each trajectory:',protocol['duration_s'],'s; return to origin and same heading before EVERY policy.')
 if args.dry_run:return
 if not sys.stdin.isatty():raise SystemExit('Run from an interactive terminal (ssh -t if remote).')
 if controller_running():raise SystemExit('An rl_real_go2 is already running. Exit it from the现场 terminal first.')
 lock=open(root/'.go2_fixed_batch.lock','w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 for name in args.order:
  for file in ['config.yaml','policy.onnx']:
   if not (root/'policy/go2'/name/file).is_file():raise SystemExit('Missing '+name+'/'+file)
  subprocess.run([str(root/'cmake_build/bin/policy_smoke'),str(root/'policy/go2'/name)],check=True)
 batch=root/'recordings'/('fixed_batch_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'));batch.mkdir(parents=True)
 shutil.copy2(trajectory,batch/'commands.csv');shutil.copy2(bundle/'trajectory/protocol.json',batch/'protocol.json')
 report={'trajectory_sha256':hashlib.sha256(trajectory.read_bytes()).hexdigest(),'order':args.order,'runs':[]};write(batch/'batch.json',report)
 for index,name in enumerate(args.order,1):
  answer=input(f'\n[{index}/3] {name}\n请人工回到场地中心，朝向一致，机器人处于趴下姿态。输入 START 后自动起立并执行（输入 q 结束）：').strip()
  if answer!='START':print('Stopped before next policy.');break
  if controller_running():raise SystemExit('Another controller appeared; refusing to start.')
  dest=batch/f'{index}_{name}';dest.mkdir();status=dest/'playback_status.json'
  env={**os.environ,'RL_SAR_GO2_POLICY':name,'RL_SAR_TRAJECTORY':str(trajectory),'RL_SAR_PLAYBACK_STATUS':str(status),'RL_SAR_RECORD':'1','RL_SAR_RECORD_DIR':str(dest)}
  entry={'policy':name,'directory':str(dest),'status':'starting'};report['runs'].append(entry);write(batch/'batch.json',report)
  print('Launching. Gamepad LB+X or B aborts this round. Ctrl+C requests passive and aborts the whole batch. Log:',dest/'console.log')
  mocap=MocapSession(dest)
  try:mocap.start()
  except (RuntimeError,KeyboardInterrupt) as exc:
   entry.update(status='mocap_unavailable',error=str(exc));write(batch/'batch.json',report);print('Batch stopped before motor control:',exc);return
  with mocap, (dest/'console.log').open('w') as log:
   child=subprocess.Popen([str(root/'cmake_build/bin/rl_real_go2'),args.interface],cwd=root,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   entry['pid']=child.pid;write(batch/'batch.json',report);started=time.monotonic();aborting=False;abort_started=None;latest={};error=None
   try:
    while child.poll() is None:
     try:latest=json.loads(status.read_text())
     except (FileNotFoundError,json.JSONDecodeError):pass
     elapsed=time.monotonic()-started
     if latest.get('outcome') in [2,3] and latest.get('passive'):break
     # A missing writer or disk error invalidates this capture; request passive.
     writer_files=list(dest.glob('*/writer_status.json'))
     unhealthy=False
     for file in writer_files:
      try:unhealthy|=not json.loads(file.read_text()).get('io_ok',False)
      except json.JSONDecodeError:pass
     if (elapsed>10 and not writer_files) or unhealthy or not mocap.healthy() or elapsed>protocol['duration_s']+60:
      if not aborting:aborting=True;abort_started=time.monotonic();error='Mocap stale/lost' if not mocap.healthy() else 'Recording/startup/trajectory timeout';child.send_signal(signal.SIGUSR1)
     if aborting and time.monotonic()-abort_started>20:
      error=(error or 'Interrupted')+'; passive acknowledgement missing. Use现场 gamepad passive. Process left running; no next policy.';break
     time.sleep(.1)
   except KeyboardInterrupt:
    aborting=True;error='Operator interrupted';child.send_signal(signal.SIGUSR1)
    deadline=time.monotonic()+20
    while time.monotonic()<deadline and child.poll() is None:
     try:latest=json.loads(status.read_text())
     except (FileNotFoundError,json.JSONDecodeError):pass
     if latest.get('passive'):break
     time.sleep(.1)
   safe=bool(latest.get('passive'))
   if child.poll() is None and safe:
    child.send_signal(signal.SIGINT)
    try:child.wait(timeout=15)
    except subprocess.TimeoutExpired:error='Controller shutdown timed out; process left running.'
   capture=[]
   for f in dest.glob('*/writer_status.json'):
    try:capture.append(json.loads(f.read_text()))
    except (OSError,json.JSONDecodeError):pass
   if not capture or any(not x.get('io_ok') or x.get('dropped',1)!=0 for x in capture):error=error or 'Recording incomplete, disk error or dropped records; inspect this capture'
   success=latest.get('outcome')==2 and safe and child.poll()==0 and not error
   entry.update(status='complete' if success else 'aborted',exit_code=child.poll(),playback=latest,recording_status=capture,mocap_status=mocap.snapshot(),error=error);write(batch/'batch.json',report)
   if not success:print('Batch stopped:',entry);break
   print('Trajectory complete; controller returned to passive and exited. Now manually return the robot to origin.')
 print('Batch data:',batch)
if __name__=='__main__':main()
