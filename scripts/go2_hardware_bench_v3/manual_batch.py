"""One persistent controller; human joystick return between measured policies."""
import json,os,select,shutil,signal,subprocess,sys,time
from pathlib import Path
from navigation import home_error
from run_compare import CommandFile,LiveStatus,controller_running,read


def run_manual_batch(root,interface,batch,order,mocap,cfg,report,save_report):
    if controller_running():raise RuntimeError('Another rl_real_go2 is running')
    dest=batch/'session';dest.mkdir();status=dest/'playback_status.json'
    order_file=dest/'policy_order.txt';order_file.write_text('\n'.join(order)+'\n')
    guard=CommandFile(dest/'guard_command.txt');guard.send()
    env={**os.environ,'RL_SAR_GO2_POLICY':order[0],'RL_SAR_MANUAL_ORDER':str(order_file),
         'RL_SAR_TRAJECTORY':str(batch/'commands.csv'),'RL_SAR_PLAYBACK_STATUS':str(status),
         'RL_SAR_RECORD':'1','RL_SAR_RECORD_DIR':str(dest),'RL_SAR_COMMAND_FILE':str(guard.path)}
    env.pop('RL_SAR_POINT_GOAL',None)
    log=(dest/'console.log').open('w')
    child=subprocess.Popen([str(root/'cmake_build/bin/rl_real_go2'),interface],cwd=root,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report.update(controller_pid=child.pid,reset_mode='human_joystick',manual_resets=[]);save_report()
    latest={};error=None;home=None;index=-1;entry=None;display=None;accepted=False;prompted=False;started=time.monotonic();last_hint=0.;writer_cache={}
    try:
        while child.poll() is None:
            latest=read(status) or latest;now=time.monotonic();outcome=latest.get('outcome',0)
            if outcome==3:raise RuntimeError('Controller/gamepad/watchdog aborted this round')
            pose=mocap.pose()
            current=latest.get('round_index',0)
            if current!=index:
                if not 0<=current<len(order):raise RuntimeError('Invalid controller round index')
                index=current;accepted=False;prompted=False;started=now
                entry=dict(policy=order[index],directory=str(batch/('%d_%s'%(index+1,order[index]))),kind='benchmark',status='starting')
                report['runs'].append(entry);display=LiveStatus(dest,order[index],False);save_report()
                print('[%d/%d] %s'%(index+1,len(order),order[index]),flush=True)
            if outcome==1 and 'active_start_pose' not in entry:
                entry.update(active_start_pose=pose,status='running',started_monotonic_s=latest['started_monotonic_s'])
                if home is None:home=dict(pose);report['home']=home
                save_report()
            if home is not None:distance,yaw=home_error(pose,home,cfg)
            waiting=latest.get('manual_reset',False)
            if waiting:
                if home is None:raise RuntimeError('Manual reset requested before first playback established home')
                if accepted and (now-pose['monotonic_s']>.2 or distance>cfg.position_tolerance+.04 or abs(yaw)>cfg.yaw_tolerance+.04):
                    accepted=False;print('确认后位置/朝向或mocap新鲜度发生变化，请重新回正并按 Enter。',flush=True)
                if not prompted:
                    entry.update(status='complete',playback=dict(latest));save_report();prompted=True
                    print('\n测评结束，保持站立；请用遥控器摇杆回原点并回正。松开摇杆后在终端按 Enter '+('切换下一个 policy。' if index+1<len(order) else '结束整批并趴下。')+' A/B/LB+X 或 Ctrl+C 中止整批。',flush=True)
                if now-last_hint>=1:
                    print('[MANUAL RESET] %s | distance=%.3f m | yaw_error=%+.3f rad | 等待终端 Enter'%(order[index],distance,yaw),flush=True);last_hint=now
                if not accepted and select.select([sys.stdin],[],[],0)[0]:
                    line=sys.stdin.readline()
                    if line=='':raise RuntimeError('Operator terminal closed')
                    if line.strip():print('请回正后按 Enter；Ctrl+C 中止。',flush=True)
                    elif now-pose['monotonic_s']>.2:print('Mocap 暂不新鲜，松开摇杆并等待更新后再按 Enter。',flush=True)
                    elif distance>cfg.position_tolerance+.04 or abs(yaw)>cfg.yaw_tolerance+.04:
                        print('尚未回正：需距离≤%.2fm、yaw误差≤%.2frad；请调整后再次按 Enter。'%(cfg.position_tolerance+.04,cfg.yaw_tolerance+.04),flush=True)
                    else:
                        accepted=True;report['manual_resets'].append(dict(after_policy=order[index],monotonic_s=now,pose=pose,distance_m=distance,yaw_error_rad=yaw));save_report()
            guard.send(done=accepted)
            if display and not waiting:display.update(latest,now)
            if outcome==2 and latest.get('passive'):break
            for file in dest.glob('*/writer_status.json'):
                snapshot=read(file)
                if 'io_ok' in snapshot:writer_cache[str(file)]=snapshot
            if (now-started>10 and not writer_cache) or any(not x.get('io_ok') or x.get('dropped',0)>0 for x in writer_cache.values()):raise RuntimeError('Recorder absent, disk error or dropped records')
            if not waiting and now-started>report['duration_s']+65:raise RuntimeError('Controller startup/round timeout')
            if waiting:started=now  # Human repositioning has no automatic advance/timeout.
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
        success=child.poll()==0 and latest.get('outcome')==2 and latest.get('passive') and len(report['runs'])==len(order) and not error
        for run in report['runs']:
            run.update(exit_code=child.poll(),recording_status=writers,mocap_status=mocap.snapshot(),shared_session=str(dest))
            if run['status']!='complete':run.update(status='aborted',error=error or 'Incomplete policy')
            elif not writer_ok or child.poll()!=0:run.update(status='incomplete',error=error or 'Unclean shared recording shutdown')
            # Hardlinks preserve one continuous raw stream; analyzer selects policy/playback rows.
            run_dest=Path(run['directory']);run_dest.mkdir(exist_ok=True)
            for recording in dest.iterdir():
                if recording.is_dir():shutil.copytree(recording,run_dest/recording.name,copy_function=os.link)
        report['controller_exit_code']=child.poll();save_report();log.close()
    if not success:raise RuntimeError(error or 'Manual-reset controller failed')
