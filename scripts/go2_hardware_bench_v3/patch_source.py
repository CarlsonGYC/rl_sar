"""Upgrade installed V2 recorder/playback hooks; never launch a controller."""
import datetime,shutil,sys
from pathlib import Path


def patch(root):
    root=Path(root).resolve();base=Path(__file__).resolve().parent
    cpp=root/'src/rl_sar/src/rl_real_go2.cpp';hdr=root/'src/rl_sar/include/rl_real_go2.hpp'
    s=cpp.read_text();h=hdr.read_text()
    if 'GO2_FIXED_BATCH_V2' not in s or 'Go2Playback playback' not in h:raise ValueError('Existing V2 playback/recorder hooks required; no implicit rewrite')
    def once(text,old,new):
        if text.count(old)!=1:raise ValueError('Missing or ambiguous patch anchor: '+old[:90])
        return text.replace(old,new)
    if 'GO2_BENCH_V3_CAPABILITIES' not in s:
        s=once(s,'int main(int argc, char **argv)\n{','''int main(int argc, char **argv)
{
    // GO2_BENCH_V3_CAPABILITIES: no DDS or motor initialization on this path.
    if(argc==2 && std::string(argv[1])=="--bench-capabilities") {
        std::cout<<"GO2_BENCH_V3 guarded_command point_goal feedback_watchdog tilt_guard"<<std::endl;return 0;
    }''')
        s=once(s,'if (manual || go2_batch_abort)', 'if (manual || go2_batch_abort || playback.outcome.load()==3)')
        anchor='    this->StateController(&this->robot_state, &this->robot_command);'
        s=once(s,anchor,'''    if(playback.needsHeartbeat() && (!playback.heartbeatHealthy(Go2Playback::now()) ||
       (playback.phase>0 && Go2Playback::now()-bench_feedback_mono.load()>.1))) {
        playback.abort();this->fsm.RequestStateChange("RLFSMStatePassive");
    }
    if(playback.guarded() && this->fsm.current_state_ &&
       this->fsm.current_state_->GetStateName()=="RLFSMStateRLLocomotion") {
        const auto& q=this->robot_state.imu.quaternion;
        double norm=0;bool finite=true;for(double x:q){finite=finite&&std::isfinite(x);norm+=x*x;}
        const double vertical=finite&&norm>.9?1-2*(q[1]*q[1]+q[2]*q[2])/norm:-1;
        if(!finite || norm<.9 || norm>1.1 || vertical<std::cos(.7853981633974483) ||
           Go2Playback::now()-bench_feedback_mono.load()>.1) {
            playback.abort();this->fsm.RequestStateChange("RLFSMStatePassive");
        }
    }

'''+anchor)
        callback='void RL_Real::LowStateMessageHandler(const void *message)\n{'
        s=once(s,callback,callback+'\n    bench_feedback_mono=Go2Playback::now();')
        h=once(h,'    Go2Playback playback;', '    std::atomic<double> bench_feedback_mono{0};\n    Go2Playback playback;')
    if 'GO2_BENCH_MANUAL_RESET_V1' not in s:
        s=once(s,'GO2_BENCH_V3 guarded_command point_goal feedback_watchdog tilt_guard"',
            'GO2_BENCH_V3 guarded_command point_goal feedback_watchdog tilt_guard GO2_BENCH_MANUAL_RESET_V1"')
        s=once(s,'void RL_Real::RobotControl()\n{','void RL_Real::RobotControl()\n{\n    std::unique_lock<std::mutex> bench_lock(bench_cycle_mutex,std::defer_lock);\n    if(playback.manualMode)bench_lock.lock();')
        s=once(s,'void RL_Real::RunModel()\n{','void RL_Real::RunModel()\n{\n    std::unique_lock<std::mutex> bench_lock(bench_cycle_mutex,std::defer_lock);\n    if(playback.manualMode)bench_lock.lock();')
        h=once(h,'    Go2Playback playback;','    std::mutex bench_cycle_mutex;\n    Go2Playback playback;')
        s=once(s,'if(result==2 && normal && state=="RLFSMStateRLLocomotion") this->fsm.RequestStateChange("RLFSMStateGetDown");','''if(result==2 && normal && state=="RLFSMStateRLLocomotion") {
            if(playback.manualMode && !playback.manualFinished) {
                playback.waitingManual=true;
                if(playback.advanceRequested()) {
                    if(playback.nextManualPolicy()) this->fsm.RequestStateChange("RLFSMStateGetUp");
                    else this->fsm.RequestStateChange("RLFSMStateGetDown");
                }
            } else this->fsm.RequestStateChange("RLFSMStateGetDown");
        }''')
        s=once(s,'if (playback.enabled()) {\n            const auto command=playback.sample',
            'if (playback.enabled() && !playback.waitingManual.load()) {\n            const auto command=playback.sample')
        s=once(s,'playback.enabled()?playback.elapsed.load():-1.0','playback.enabled()?playback.recordedElapsed():-1.0')
    if 'GO2_BENCH_MANUAL_NEUTRAL' not in s:
        s=once(s,'if(playback.advanceRequested()) {', '''// GO2_BENCH_MANUAL_NEUTRAL: do not change policy while sticks are held.
                if(playback.advanceRequested() && std::abs(this->control.x)<.05 &&
                   std::abs(this->control.y)<.05 && std::abs(this->control.yaw)<.05) {''')
    if 'GO2_EXPERIENCE_RECOVERY_V1' not in s:
        s=once(s,'GO2_BENCH_MANUAL_RESET_V1"','GO2_BENCH_MANUAL_RESET_V1 GO2_EXPERIENCE_RECOVERY_V1"')
        s=once(s,'        if (manual || go2_batch_abort || playback.outcome.load()==3) {','''        // GO2_EXPERIENCE_RECOVERY_V1: only an explicit operator restart can clear a pause.
        playback.resumeReady=false;
        if(playback.recoveryMode && playback.outcome.load()==3 && playback.passive.load()) {
            const auto& q=this->robot_state.imu.quaternion;double norm=0;bool finite=true;
            for(double x:q){finite=finite&&std::isfinite(x);norm+=x*x;}
            const double vertical=finite&&norm>.9?1-2*(q[1]*q[1]+q[2]*q[2])/norm:-1;
            const bool ready=!manual && finite && norm>.9 && norm<1.1 && vertical>std::cos(.3490658503988659) &&
                std::abs(this->control.x)<.05 && std::abs(this->control.y)<.05 && std::abs(this->control.yaw)<.05 &&
                Go2Playback::now()-bench_feedback_mono.load()<.1 && playback.heartbeatHealthy(Go2Playback::now());
            playback.resumeReady=ready;
            if(ready && playback.restartRequested()){go2_batch_abort=0;playback.resumeSamePolicy();}
        }
        if (manual || go2_batch_abort || playback.outcome.load()==3) {''')
    if 'GO2_BENCH_ADVANCE_LATCH_V1' not in s:
        s=once(s,'GO2_EXPERIENCE_RECOVERY_V1"','GO2_EXPERIENCE_RECOVERY_V1 GO2_BENCH_ADVANCE_LATCH_V1"')
    target=root/'src/rl_sar/include/go2_playback.hpp'
    backup=root/'recording_source_backups'/datetime.datetime.now().strftime('bench_v3_%Y%m%d_%H%M%S_%f');backup.mkdir(parents=True)
    for path,text in [(cpp,s),(hdr,h)]:shutil.copy2(path,backup/path.name);path.write_text(text)
    if target.exists():shutil.copy2(target,backup/target.name)
    shutil.copy2(base/'include/go2_playback.hpp',target)
    print('Installed V3 guarded playback hooks; backup:',backup)


if __name__=='__main__':patch(sys.argv[1])
