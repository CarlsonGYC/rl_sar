"""Apply the optional playback hooks to the existing Go2 controller, preserving unrelated code."""
from pathlib import Path
import shutil,datetime,sys
root=Path(sys.argv[1]).resolve();bundle=Path(__file__).resolve().parents[1]
cpp=root/'src/rl_sar/src/rl_real_go2.cpp';hdr=root/'src/rl_sar/include/rl_real_go2.hpp';fsm=root/'src/rl_sar/fsm_robot/fsm_go2.hpp'
texts={p:p.read_text() for p in [cpp,hdr,fsm]}
if 'GO2_FIXED_BATCH_V2' in texts[cpp]:print('Playback hooks already installed');sys.exit(0)
def replace(s,old,new):
 assert s.count(old)==1,('patch anchor missing/ambiguous',old);return s.replace(old,new)
h=replace(texts[hdr],'#include "rl_sdk.hpp"','#include "rl_sdk.hpp"\n#include "go2_playback.hpp"')
h=replace(h,'    // rl functions','    Go2Playback playback; // GO2_FIXED_BATCH_V2\n    // rl functions')
s=replace(texts[cpp],'#include "rl_real_go2.hpp"','#include "rl_real_go2.hpp"\n\n// GO2_FIXED_BATCH_V2: set only from SIGUSR1; handled in RobotControl.\nvolatile sig_atomic_t go2_batch_abort=0;\nvoid go2BatchAbortHandler(int){go2_batch_abort=1;}')
s=replace(s,'    this->loop_keyboard->start();','    if (!playback.enabled()) this->loop_keyboard->start();')
# Preserve all existing keyboard/gamepad FSM semantics. All automation runs on the control thread.
control='''    if (playback.enabled()) {
        const bool manual = this->control.current_keyboard==Input::Keyboard::P ||
            this->control.current_keyboard==Input::Keyboard::Num9 ||
            this->control.current_keyboard==Input::Keyboard::Num0 ||
            this->control.current_gamepad==Input::Gamepad::LB_X ||
            this->control.current_gamepad==Input::Gamepad::B ||
            this->control.current_gamepad==Input::Gamepad::A;
        if (manual || go2_batch_abort) {
            playback.abort();
            this->fsm.RequestStateChange("RLFSMStatePassive");
            this->control.ClearInput();
        }
    }

    this->StateController(&this->robot_state, &this->robot_command);

    if (playback.enabled() && this->fsm.current_state_) {
        const auto state=this->fsm.current_state_->GetStateName();
        const bool normal=this->fsm.mode_==FSM::Mode::NORMAL;
        playback.passive=(normal && state=="RLFSMStatePassive");
        const int result=playback.outcome.load();
        if(result==0 && normal) {
            if(playback.phase==0 && state=="RLFSMStatePassive" && feedback_sequence.load()>10) {
                playback.phase=1;this->fsm.RequestStateChange("RLFSMStateGetUp");
            } else if(playback.phase==1 && state=="RLFSMStateGetUp") {
                auto stand=std::dynamic_pointer_cast<go2_fsm::RLFSMStateGetUp>(this->fsm.current_state_);
                if(stand && stand->percent_getup>=1.f){playback.phase=2;this->fsm.RequestStateChange("RLFSMStateRLLocomotion");}
            } else if(playback.phase==2 && state=="RLFSMStateRLLocomotion" && this->rl_init_done) {
                playback.begin(Go2Playback::now());
            } else if(playback.phase>0 && state=="RLFSMStatePassive") playback.abort();
        }
        if(result==1 && normal && state!="RLFSMStateRLLocomotion") playback.abort();
        if(result==2 && normal && state=="RLFSMStateRLLocomotion") this->fsm.RequestStateChange("RLFSMStateGetDown");
    }'''
s=replace(s,'    this->StateController(&this->robot_state, &this->robot_command);',control)
s=replace(s,'        this->obs.base_quat = this->robot_state.imu.quaternion;','''        if (playback.enabled()) {
            const auto command=playback.sample(Go2Playback::now());
            for(int j=0;j<3;++j)this->obs.commands[j]=command[j];
        }
        this->obs.base_quat = this->robot_state.imu.quaternion;''')
s=replace(s,'            {"inference_sequence", {double(inference_sequence.load())}},','            {"playback_elapsed_s", {playback.enabled()?playback.elapsed.load():-1.0}},\n            {"inference_sequence", {double(inference_sequence.load())}},')
s=replace(s,'    ChannelFactory::Instance()->Init(0, argv[1]);','    signal(SIGUSR1,go2BatchAbortHandler);\n    ChannelFactory::Instance()->Init(0, argv[1]);')
f=texts[fsm]
anchor='            rl.config_name = rl.params.Get<std::string>("policy_config", "himloco");'
f=replace(f,anchor,anchor+'\n            if(const char* policy=std::getenv("RL_SAR_GO2_POLICY")) if(*policy) rl.config_name=policy;')
# Recorder is a prerequisite; no fallback to an unrecorded control run.
assert 'recorder->record("policy"' in s and 'recorded_policy_input' in h
recordhdr=root/'src/rl_sar/include/go2_recorder.hpp'
recordtext=recordhdr.read_text()
if 'bool enabled()const' not in recordtext:
 recordtext=replace(recordtext,'    ~Go2Recorder() {','    bool enabled()const{return active.load();}\n    ~Go2Recorder() {')
s=replace(s,'    // auto load FSM by robot_name','    if(playback.enabled() && !recorder->enabled()) throw std::runtime_error("Recording unavailable; fixed playback refused");\n    // auto load FSM by robot_name')
backup=root/'recording_source_backups'/datetime.datetime.now().strftime('%Y%m%d_%H%M%S');backup.mkdir(parents=True)
for p,text in [(cpp,s),(hdr,h),(fsm,f),(recordhdr,recordtext)]:
 shutil.copy2(p,backup/p.name);p.write_text(text)
shutil.copy2(bundle/'include/go2_playback.hpp',root/'src/rl_sar/include/go2_playback.hpp')
print('Applied optional fixed-command playback; backups:',backup)
