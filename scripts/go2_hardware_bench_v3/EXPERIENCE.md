# Human policy experience and disturbance review

Run on the robot in a supervised terminal, starting crouched at the field origin:

```sh
cd /home/unitree/Projects/Locomotion/rl_sar
./scripts/run_go2_policy_experience.sh eth1 --dry-run
./scripts/run_go2_policy_experience.sh eth1
```

The first START gets up and selects the first policy. Use the joystick sticks to
assess locomotion, overall handling and any human-applied disturbances. There is
no prescribed command sequence, fixed duration, automatic disturbance or return.
The native controller uses a20ms zero pulse to enter the existing standing
joystick handoff; this is not a fixed-command benchmark interval.

Release the sticks and press terminal **Enter** to open `REVIEW>`. Type a single
line such as `响应灵敏；转向略抖；侧推后两步恢复；无摔倒` and press **Enter** to save
and switch. An empty review is saved as an explicit empty string. Keep the sticks
released until the next policy is announced. The native stick-neutral check and
fresh-mocap gate apply before switching. There is no requirement to return to the
origin between policies; the original origin remains the geofence center.
The current policy remains active while review is being typed, with heartbeat
and guards running. After the last review the robot gets down and the session ends.
A/B/LB+X or a controller protection trigger requests passive and pauses the session.
Ctrl+C or Q at the paused prompt ends it. No automatic restart.

Defaults: the same five named policies and order as the fixed comparison;
`--order FULL_POLICY_NAME ...` selects a subset/order. Fixed yaw offset-90deg,
origin-frame bounds±2m forward/lateral, mocap loss≥5s, native heartbeat350ms,
feedback100ms and RL tilt45deg guards remain. Review typing has no time limit.
Existing controllers/shared benchmark lock prevent concurrent sessions.

Each run creates `recordings/experience_TIMESTAMP/`:

- `experience.json`: full policy identities, observed switch/start times, poses,
  status, final writer/controller receipts and review associations.
- `reviews.json`: reviews with full policy, round index, review entry/submission
  monotonic timestamps and submission pose. Saved after each submission.
- `session/*/telemetry.jsonl`: one continuous policy input/output, joint targets,
  lowstate and lowcmd stream; model/config snapshots and writer receipt alongside.
- `mocap/`: continuous mocap data/status. `session/console.log`: controller log.
- `runtime_manifest.json`: executable, scripts and selected model/config SHA256.

Identify qualitative policy intervals using `experience.json` start/switch times
and telemetry policy names. Joystick handoff rows deliberately have
`playback_elapsed_s=-1`; do not run the fixed-protocol `analyze.py` on this session.
Reviews are human observations, not a standardized push-recovery score: force,
direction, duration and timing of disturbances are not automatically measured.
Record them in the free-text review when useful. Raw data survives interruption;
unfinished runs remain labeled aborted. Pull recordings locally before power-off.

The launcher requires the installed `GO2_EXPERIENCE_RECOVERY_V1` binary.
Preparation and synthetic tests do not operate motors.

## Recovering after a fall or protection stop

The experience program and recorder stay alive in PAUSED mode, retaining the
current policy/index and prior reviews. Native control remains passive while the
operator rights the robot. Position-boundary/mocap errors also pause; restore the
original field conditions before requesting recovery. No policy advances while
paused, and a plain Enter never starts motors.

Place the robot upright in its normal crouched starting pose, release all sticks
and A/B/LB+X, then type **RESUME** and press Enter. The native controller requires
passive acknowledgement, body tilt<20deg, fresh feedback<100ms, neutral sticks
and a healthy heartbeat. The supervisor also requires fresh mocap≤200ms and the
original geofence. It then gets up and resumes the **same policy**, with a new
attempt recorded under that policy. Resume is a distinct guarded command (2),
never a next-policy command (1), and is enabled only for this experience mode.
Fixed comparison runs retain their existing stop behavior.

`experience.json.events` records each protection pause, reason, policy, time,
pose and explicit resume; `runs[].attempts` records the inference restart times.
The original mocap origin and continuous raw telemetry are retained. A review
already submitted before a pause is preserved; a pending automatic advance is
cancelled, and the resumed policy needs a new review confirmation before switching.
Recorder/disk failures, terminal closure, or an actual controller-process crash
end the session with an error. Resume does not repair those failures.
