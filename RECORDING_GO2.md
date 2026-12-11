# Go2 inference and DDS recording

Enabled by default in rl_real_go2. Each new program invocation writes recordings/YYYYMMDD_HHMMSS_PID under the rl_sar repository. Startup prints [RECORD] with the absolute directory. RL_SAR_RECORD=0 disables recording; RL_SAR_RECORD_DIR overrides the parent directory.

telemetry.jsonl contains one JSON object per event with type, policy, monotonic_s (host steady clock), unix_s (host wall clock), and named numeric arrays. Scalar fields are represented as one-element arrays. Nonfinite numbers are null. writer_status.json is refreshed approximately once per second and on clean close: written, dropped, io_ok. The bounded 8192-event queue drops on overflow; no disk writes occur under its short queue mutex. SIGINT cleanly drains the queue. Abrupt termination can lose queued/unflushed data.

Events:
- policy: nominal50Hz while the existing inference loop is enabled. command is the exact command used by this inference; input is the exact vector passed to ONNX, after SDK observation construction/scales/clipping/history. Normalization embedded inside the model is not expanded into a separate logged vector. output_raw is the network output; output_clipped is the SDK action; q_target/dq_target/tau_target are computed outputs. *_used records the feedback used to construct observations. inference_ran=0 marks model-mutex reinitialization fallback, with empty input/output_raw; the previous action is reused. inference_sequence increments only on actual inference. latest_feedback_sequence is the latest received DDS sequence at logging time, not an assertion that every observation field came from exactly that callback.
- lowstate: at the received DDS callback rate, including while passive. feedback_sequence and robot_tick; first12 SDK motor q,dq,ddq,tau_est,temperature,mode; quaternion WXYZ, gyro, accelerometer, RPY and raw SDK foot_force. Joint angles are rad, velocities rad/s, gyro rad/s; other fields retain SDK units. Motor order is SDK order FR/FL/RR/RL, hip/thigh/calf. This channel provides no world pose or base linear velocity.
- lowcmd: nominal200Hz after invoking the DDS publisher. q_target,dq_target,kp,kd,tau_feedforward are the command arrays in controller order. joint_mapping in the copied config maps them to SDK motors. latest_inference_sequence is a temporal association, not a unique action-consumption acknowledgement. This event proves the publisher was called, not that the motor executed it.
- joystick: raw lx,ly,rx,ry axes and keys bitfield at received callback rate. policy.command records any later command selection/transformation actually used.

base.yaml and all currently installed Go2 model/config/export-receipt files are copied at startup to preserve identities. policy event names identify which model configuration is used. Do not replace model files during a capture; start a new program session after replacing models.

Start after safely exiting the old controller from the现场 terminal:

```bash
cd ~/Projects/Locomotion/rl_sar
./scripts/run_go2_policy.sh eth1
```

Validation: remote native build and existing ONNX policy_smoke, plus a separate synthetic three-producer recorder test validating JSON, timestamps, exact row/drop accounting and nonfinite serialization. The test did not connect DDS or send motor commands. Existing running process remains the old executable until manually restarted; the code deployment itself did not restart it.
