# Go2 mjlab recipe export: 2026-09-26, seed 42, iteration 2400

Source: robot_lab/logs/rsl_rl/unitree_go2_mjlab_flat/2026-09-26_00-38-27_isaaclab_go2flat_s42_n4096_20260926_003757/model_2400.pt (latest available checkpoint in this directory).

Older Isaac Lab policy with 47 observations, including 0.6-second gait phase. Observation normalization is embedded. The models adapt SDK joint order FR/FL/RR/RL to training order FL/FR/RL/RR and restore SDK action order. Original L2 command norm phase gate at 0.1 is embedded too.

Action scale: 0.25. PD gains: 20/1 hip and thigh, 40/2 calf. The config preserves training default pose and uses identity SDK mapping. See export_receipt.json for hashes and numerical equivalence checks.

Launch from rl_sar:

```bash
./scripts/play_go2_mjlab_20260926.sh
```

The launcher selects this policy for its process without changing the global default.

Validation: 256-input TorchScript/ONNX parity against the checkpoint actor, plus native rl_sar MuJoCo smoke tests (stand, forward 0.5 m/s, yaw 0.5 rad/s; 20 seconds each, seed 0). Results: mujoco_smoke.json. This is not a convergence claim, full evaluation, GUI/gamepad validation, or real-robot validation. Existing rl_sar Go2 plant is used rather than an exact reconstruction of training physics parameters.
