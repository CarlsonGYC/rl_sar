# Go2 hardware benchmark V3

Supervised execution only. The agent has not run a motor controller. The package
builds on the deployed V2 recorder/FSM hooks and keeps the legacy launcher intact.
No default policy or robot DDS domain is changed.

## Behavior

Default benchmark order (full names are stored throughout):

1. robot_lab_go2_newton_gait_r6_p_old_kd_only_s42
2. robot_lab_go2_q_action_rate_s42_1111
3. robot_lab_go2_r_action_rate_clearance06_s42_1111
4. robot_lab_go2_m0_mjlab_style_s42_1111
5. robot_lab_go2_m1_mjlab_robust_s42_1111

One initial human START from a crouched pose starts the first policy. The first policy's
mocap XY and tracker yaw at RL start become the fixed origin/heading. The current
velocity protocol lasts **108s**: inter-command pauses are **2s** (previously4–5s),
with5s initial and10s final stand. The shorter initial stand no longer supports
the previous low-frequency standing diagnostics. Motion pulse lengths,
command amplitudes and0.5s ramps are unchanged. Regenerate it using
`python3 scripts/go2_hardware_bench/trajectory/generate.py`.

The terminal refreshes every0.5s with the full policy name, TEST/RETURN mode,
protocol phase, elapsed/total time and vx/vy/wz in m/s and rad/s. Command values
come from fresh policy telemetry, including ramps. Missing/stale telemetry is
explicitly unavailable; get-up/get-down is labeled inactive. The controller's
legacy joystick x/y/yaw output is not the automated playback command.

After each clean candidate completion, the robot **stays standing under the
current policy** and joystick velocity control resumes. The terminal prompts the
operator to drive back to the first-run origin and restore the original heading.
Release the sticks, then press **Enter in the terminal**. A fresh mocap pose
(age≤0.2s), distance≤0.16m and yaw error≤0.14rad are required before proceeding;
otherwise the prompt remains active. No timer advances to the next policy.
The next policy loads via the standing GetUp transition in the **same process**,
without a get-down/passive/process-restart gap. Model switching and inference are
serialized in this mode. After the final policy, the same manual-return prompt
appears; the final Enter gets down, acknowledges passive and ends the batch.

The human drives the return; no automatic P-policy navigation process starts.
A/B/LB+X or Ctrl+C still aborts the batch and requests passive. Command heartbeat,
feedback/tilt, mocap age and geofence checks remain active while returning.
The origin-frame geofence is±2m forward and±2m lateral (a4×4m square).

The legacy point-goal implementation remains in the source for historical tests;
it is not invoked by the current launcher.

Simon explicitly selected a fixed yaw offset of **-90 degrees**. This is the
runtime default for both navigation and tracking statistics. The recorded-data
estimate was-86.73deg (four independent forward/backward plateaus,4.08valid seconds,
95th-percentile residual4.39deg); it is retained separately as supporting evidence,
not silently substituted for the chosen-90deg. Recalibrate after tracker remounting.

## Install (does not move the robot)

Prepare a portable directory on the workstation:

```sh
python3 scripts/go2_hardware_bench/package.py \
  --policy-root /home/simon/Projects/Research/References/Locomotion/rl_sar/policy/go2 \
  --output /tmp/go2_hardware_bench_v3
rsync -a /tmp/go2_hardware_bench_v3/ corelab-go2-2-lan:/home/unitree/go2_hardware_bench_v3/
ssh corelab-go2-2-lan 'python3 /home/unitree/go2_hardware_bench_v3/install.py --root /home/unitree/Projects/Locomotion/rl_sar'
```

Install validates every package hash and refuses an active controller, changed
existing ONNX/config packages or an existing V3 runtime. Source backups are kept
under `recording_source_backups/bench_v3_*`. It requires the project's existing
`scripts/build_go2.sh` and V2 hooks. It builds but never starts motor control.
`--no-build` is only for offline source-install tests; the launcher refuses an
old executable before trying the non-actuating capabilities flag.
The source was independently compiled/linked locally against the installed SDK;
remote architecture build and live FSM/navigation validation remain required.

The analysis interpreter needs NumPy, SciPy and PyYAML. For example on the robot:

```sh
python3 -m venv ~/go2_bench_analysis
~/go2_bench_analysis/bin/python -m pip install numpy scipy pyyaml
```

The motion supervisor itself uses only the standard library. ROS2/Foxy mocap runs
in the existing separate system interpreter/workspace with process-local domain42
and a2GiB cap. The existing VRPN ownership fix is not changed.

## Run (human-supervised motor operation)

```sh
cd /home/unitree/Projects/Locomotion/rl_sar
./scripts/run_go2_fixed_compare_v3.sh eth1 --dry-run
./scripts/run_go2_fixed_compare_v3.sh eth1 \
  --mocap-yaw-offset-deg -90 \
  --analysis-python /home/unitree/go2_bench_analysis/bin/python
```

The second command is for the operator, not for an autonomous agent to run.
It requires an interactive terminal, checks the V3 ELF marker/capabilities,
all five policies via policy_smoke, analysis dependencies and healthy mocap.
Between policies, use the joystick sticks to return; Enter means the terminal
keyboard, not a gamepad button. A/B/LB+X or Ctrl+C stops the batch. Ctrl+C requests passive; shutdown only occurs
after passive acknowledgement. If acknowledgement is missing the process is left
running and the terminal instructs the operator to use gamepad passive; no next
policy starts.

The independent controller command heartbeat expires after350ms, including during
get-up. Feedback age>100ms or45deg tilt in RL requests passive. Mocap age>=5s
aborts; manual confirmation requires pose age≤200ms. Joystick return stays human-controlled
until confirmation or an abort.
Geofence, frame changes and disk/record drops also stop the batch. Human return
has no automatic timeout or next-policy advance. Fresh stamped poses do not provide a vendor tracking-quality
signal: occlusion/frozen tracking still needs operator supervision.

## Statistics and data

Each batch is a new `recordings/benchmark_v3_*` directory. Raw mocap is recorded
continuously; each candidate has its own analysis directory. A persistent controller writes one continuous raw
`session/*/telemetry.jsonl` and writer receipt; per-policy directories hardlink
that raw stream and model/config snapshots. Policy names and nonnegative
`playback_elapsed_s` select measured intervals. Manual-return policy rows have
`playback_elapsed_s=-1` and are excluded from metrics. `batch.json` records each
manual confirmation pose; there are no automatic-return runs. Failed trials
remain labeled incomplete. The optional estimator below consumes prior captures
without moving the robot:

```sh
python3 calibrate_heading.py --telemetry TELEMETRY --mocap MOCAP_JSONL --output heading.json
# Repeat --telemetry and --mocap to cross-check independent straight plateaus.
```

After capture, analyze.py generates `hardware_summary.json`,CSV,REPORT.md and
per-policy `hardware_metrics.json`/`hardware_analysis_trace.npz`. It can be rerun
locally on an rsync copy (recorded absolute paths fall back to the local basename):

```sh
python3 analyze.py /path/to/benchmark_v3_TIMESTAMP
```

Tracking uses raw tracker-origin position and the fixed yaw offset, with host
receive-monotonic timestamps. It is an exploratory reference, **not accepted
high-precision base-state GT**: marker lever arm and acquisition latency are not
calibrated.50Hz analysis uses20Hz anti-alias filtering on dense streams and a210ms
Savitzky-Golay position derivative. Pose gaps>50ms and DDS gaps>20ms are excluded
with150ms edge padding; phase settling excludes750ms. All policies retain the
same protocol, with valid exposure reported separately.

Statistics include velocity RMSE, measured standing/moving context, physical leg
target velocity/acceleration, sampled estimated-torque rate, body/joint vibration
bands, vertical motion, estimated torque/power, and raw-foot-force-proxy gait
frequency/CV/duty/diagonal timing. Motion-metric definitions are vendored verbatim
from legged_manip_bench/metrics/smoothness.py with their source hash in provenance.
Foot clearance/slip are unavailable without foot tracking or validated kinematics.
No external-push recovery score is produced from unlabeled nominal hardware runs.
Returns never enter candidate statistics. No composite score is computed.
