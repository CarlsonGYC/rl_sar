# Go2 three-policy fixed-command task

Installed launcher: `~/Projects/Locomotion/rl_sar/scripts/run_go2_fixed_compare.sh eth1`.

The existing controller must first be exited from the现场 terminal. This launcher refuses to coexist with another rl_real_go2. Before each of the three rounds, manually put the robot back at the center with the same heading and in its crouched starting posture, then type START. It automatically gets up using the existing FSM, waits for its interpolation to finish, enters RL, plays the163-second body-frame command trajectory, gets down and reaches passive. The next round waits for another START; typing anything else stops before motion. The default order is N, P (only Kd), September mjlab recipe. Nothing changes the global default policy: an environment override is scoped to each controller process.

Trajectory: three forward/backward pairs at0.2,0.4,0.6m/s; lateral pair at0.2m/s; yaw pairs at0.3 and0.6rad/s; and four mixed command pairs: vx+vy=(0.35,0.15), vx+yaw=(0.35,0.4), vy+yaw=(0.15,0.4), vx+vy+yaw=(0.3,0.12,0.35). Each return reverses all active components. Every pulse has0.5s linear rise/fall. Rest windows4–5s separate pulses, with10s initial and final stands. Read trajectory/protocol.json for exact timings.

Nominal commanded SE(2) center excursions are within x=±1.00m and y=±0.423m, returning to origin ideally. These are center positions, not robot footprint bounds, and exclude slip/tracking drift. This is open-loop motion, not a position/geofence controller. Use the现场 abort if the robot approaches a boundary. No external pushes are included in this protocol.

A/B/LB+X on the robot gamepad aborts playback into passive and stops the batch; Ctrl+C in the launcher requests passive using SIGUSR1, waits for its acknowledgement, then gracefully stops that controller. This automation reserves these inputs for abort. It never retries or resumes an aborted trajectory. The final normal state is crouched/passive, not an automatic jump to the next policy. If passive acknowledgement is missing, the process is left running for现场 intervention and the batch stops.

Recordings: rl_sar/recordings/fixed_batch_DATE_TIME/{1_POLICY,2_POLICY,3_POLICY}/DATE_TIME_PID/telemetry.jsonl. Batch root contains the exact CSV, protocol and CSV hash; batch.json records order, completion/abort, process exit, playback state and writer drop/I/O counters. Each policy row adds playback_elapsed_s, using host monotonic time rather than iteration count. Recording is forced on; no writer, disk error, drops, timeout or controller error stops progression. Existing logs retain commands, actual network input/output, lowstate feedback, lowcmd and model/config snapshots.

Preview with no DDS or motion: `./scripts/run_go2_fixed_compare.sh eth1 --dry-run`.

Installation from the bundle, if needed: `bash install.sh ~/Projects/Locomotion/rl_sar`. It patches only optional playback/selection hooks, backs up the changed source files, installs scripts and builds the existing native targets. No automatic controller restart. Building is not a live motion test.

Validation performed: trajectory slew/limits and ideal SE(2) envelope/inverse-return checks; native compilation; standalone playback timing/interpolation/end/abort test; synthetic orchestration checks for three completed rounds and abort blocking later rounds. These do not establish live automatic FSM motion safety or physical field confinement; first live run remains现场 supervised.

## Mocap recording (go2_2)

Each batch round now starts a separate ROS2 recorder BEFORE motor control. It reuses an existing pose publisher on ROS domain42 or starts `ros2 launch vrpn_mocap client.launch.yaml server:=192.168.1.60 port:=3883` itself on that domain. The subscriber and owned client are isolated from robot-control DDS domain0; domain0 ROS node creation was observed to trigger abnormal allocation/OOM on this robot. This is a process-local setting, not a global ROS or robot-control configuration change. The sidecar has a2GiB virtual-memory cap. Override only with a deliberate change to RL_SAR_MOCAP_DOMAIN_ID/RL_SAR_MOCAP_RMW. ROS environment is sourced from /opt/ros/foxy and ~/Projects/Locomotion/ros2_ws/install.

Topic `/vrpn_mocap/go2_2/pose`, geometry_msgs/PoseStamped, best-effort volatile subscription. Optional twist/accel topics are also captured if the server supplies them. Each round writes `mocap/mocap.jsonl`, `mocap/status.json`, `mocap/metadata.json`, the client config reference and logs. Pose records preserve raw position XYZ, quaternion WXYZ, frame_id, exact header sec/nanosec, receive host monotonic_s and unix_s, and ROS receive time. This shares the host monotonic clock basis with motor/policy telemetry. Raw tracker axes/origin must still be calibrated to robot base/IMU before body-frame velocity comparison; no online filtering or marker-offset assumption is applied. Default vrpn_mocap uses client ROS time, so header time must not be treated as camera/server acquisition time without confirming that configuration. PoseStamped has no packet sequence/tracking-quality field; counts/gaps do not prove zero upstream losses or valid tracking at every frame.

The round requires20 valid recent poses before launching its motor process. During motion, pose age exceeding0.5s, recorder exit or disk error requests passive and stops the batch. Failed preflight starts no motor controller. Sidecar cleanup stops only its own VRPN client; existing publishers are left untouched. The supervisor stops the sidecar after the native controller exits so the mocap capture covers startup and shutdown as well as policy inference. For standalone mocap capture without motors:

```bash
bash scripts/go2_fixed_batch/scripts/start_mocap_record.sh --output /tmp/go2_mocap_test --duration 10
```

Live subscriber validation on this host received1085 finite unit-quaternion world-frame poses at about119.8Hz, maximum observed receive gap0.069s. This verified ROS reception and file writing, not a live autonomous three-policy motion trial.
