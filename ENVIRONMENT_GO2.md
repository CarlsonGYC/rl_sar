# Go2 本机环境与运行
路径：/home/unitree/Projects/Locomotion/rl_sar
配置时间：2026-11-10

## 环境
Ubuntu 20.04 / aarch64 / Jetson R35.3.1，使用 ONNX Runtime 1.16.3 CPU 后端。
运行库位于 library/inference_runtime/onnxruntime（链接至带版本目录）。
已初始化所有 Git 子模块。使用系统 Python /usr/bin/python3 及现有 C++ 依赖。
未安装 LibTorch，policy.pt 不在本次验证范围内。

## 编译
```bash
./scripts/build_go2.sh
```
生成 cmake_build/bin/rl_real_go2 和 cmake_build/bin/policy_smoke。
ENABLE_ONNX_ON_JETSON=ON 显式启用 CPU ONNX 后端。

## 离线推理（无 DDS、无电机命令）
```bash
./cmake_build/bin/policy_smoke
```
默认加载 policy/go2/robot_lab_go2_mjlab_20260926_s42_i2400。
也可将另一个含 config.yaml 的策略目录作为第一个参数。
以静止姿态构造 47 维观测（包含步态相位），100 次预热后运行 1000 次，并反馈上一动作，
检查每步输出为 12 维有限数值。此检查验证模型加载与推理，不验证真机步态。

## 真机运行（会接管运动控制）
在机器人已做好实机测试准备、有人现场操作时执行：
```bash
cd /home/unitree/Projects/Locomotion/rl_sar
./scripts/run_go2_policy.sh eth1
```
eth1 是本机 192.168.123.18/24 的机器人网口。
默认策略 robot_lab_go2_mjlab_20260926_s42_i2400。
修改 policy/go2/base.yaml 中 go2.policy_config 来选择策略目录。
每次进入 RL 模式都会重新读取 base.yaml；直接运行 rl_real_go2 也使用该配置。

程序启动会 ReleaseMode 关闭原运动控制并进入 passive 状态：
- 0 / 手柄 A：起立
- 1 / RB + 十字键上：进入 policy
- P / LB + X：passive
- 9 / B：趴下

本次未启动真机控制程序、未发送电机命令。

## 与 simon-5090-lan 参考版本核对（2026-11-10）
参考：/home/simon/Projects/Research/References/Locomotion/rl_sar
- 本策略目录全部六个文件 SHA256 与参考一致，包括 ONNX、PT、config 和仿真记录。
- policy/go2/base.yaml、inference_runtime.cpp 与参考完全一致。
- 本策略使用的 gated_phase 实现与参考一致；47 维观测、周期 0.6 s，原训练 L2 命令门控已嵌入导出模型。
- 参考启动器使用 RL_SAR_GO2_POLICY；本机使用 base.yaml 的 policy_config 选择策略，环境变量不再控制选择。请使用本机 scripts/run_go2_policy.sh。
- 参考中的 height_command、gait_posture_command 等扩展不被本策略使用，未引入。
- 机器人端离线复测 1000 次通过，平均约 0.068 ms；此前真实 RL 观测管线静止/前进/转向各 1000 步通过。
本次核对未运行真机控制，参考 MuJoCo 记录不代表真机步态验证。

策略选择示例：在 policy/go2/base.yaml 的 go2 下设置 policy_config: robot_lab_go2_mjlab_20260926_s42_i2400。修改后重新进入 RL 模式生效，无需重新编译。
