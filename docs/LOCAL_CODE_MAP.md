# 本机遥操代码梳理

更新：2026-11-28。对应分支 `feat-base-yaw-hand-azimuth`。本文只写真机遥操和数据采集这一路；`start.bat` 的仿真包和历史审计见文末。

## 1. 一眼看懂：真机遥操的调用链

```
PICO 头显 (XRoboToolkit)  ──局域网──►  XRoboToolkit PC Service (software/)
                                              │
start_real_trial.bat / .ps1  ─ 启动前检查 ─►  vr_teleop/example/teleop_sim.py   （遥操主程序，2051 行）
                                              │  读手柄/头显   util/xrtoolkit_input.py
                                              │  底座跟随手    util/base_yaw.py
                                              │  逆解          util/ik.py (+ wrist_tracker.py)
                                              ▼
                              real_bridge.py  （RealBridge：启动回示教位姿、扳机→夹爪）
                                              ▼
                              scripts/latest_bridge.py  （LatestTransport：50 Hz 发送、状态查询、夹爪、保持）
                                              ▼
                              ../vdo-rm65b/real/*  （json_link、json_codec 等：TCP JSON 链路）
                                              ▼
                              RM65 控制器 192.168.1.18:8080
```

旁路：独立守护（保持不动）`scripts/real_pico_guard.py`，经 `scripts/launch_vdo_pico_real.py` 的 `install_guard_wrapper` 在 `RealBridge` 启动时装上。

## 2. 真机遥操各文件作用

位置：`experiments/vr_teleop_rm65_pico_sim/`

| 文件 | 作用 |
|---|---|
| `start_real_trial.bat` / `.ps1` | **真机遥操入口。** 检查没有别的程序连着控制器、没有残留守护进程；必要时启动 PC Service；以 `--bridge-real` 运行 `teleop_sim.py`；退出后自动导出 CSV。参数：`-BaseYaw hand\|ik`（默认 hand）、`-RotWeight`、`-Forward +x\|-x`、`-RealAddress`。 |
| `vr_teleop/example/teleop_sim.py` | 遥操主程序。读 PICO、做逆解、驱动仿真模型和 `RealBridge`。本地改动：左握把按一下开始/再按一下停止跟随、底座跟随手方位、工作空间限制、写 `follow_state.flag`（见 §4）。 |
| `vr_teleop/util/xrtoolkit_input.py` | 新增。通过 XRoboToolkit SDK 读左手柄、头显。 |
| `vr_teleop/util/base_yaw.py` | 新增。`hand-azimuth` 模式：关节 1 按手绕基座的水平摆动角直接设，其余关节由 IK 解。 |
| `vr_teleop/util/ik.py`、`wrist_tracker.py` | 改动：关节限位钳制、起始姿态拉力、腕部姿态。 |
| `real_bridge.py` | `RealBridge`：启动时先回示教位姿并核对，再放开 PICO 跟随；`trigger_to_gripper_position`、`gripper_command_for_trigger`（扳机 0–0.02 全开；0.9 以上力控夹紧，0.8 以下回位置控制）。 |
| `../../scripts/latest_bridge.py` | `LatestTransport`：50 Hz `movej_canfd`（`follow=False`）、状态查询、夹爪发送（0.15 s 等待、0.5 s 补发一次，`pick_on` 不补发）、保持与退出保持、控制器乱码/夹爪回复被拆开的恢复。 |
| `export_teleop_data.py` | 把一次 `logs/real/transport_logs/latest_*.jsonl` 导出成 `logs/real/datasets/*.csv`。 |
| `replay_real.py` | 在真机上回放一次采集（关节+夹爪）。建议 `--no-gripper`。 |
| `replay_recording.py` | 只在 MuJoCo 里回放记录，不连硬件。 |
| `vr_teleop_local/` | 上游 `vr_teleop` 克隆（被 `.gitignore` 忽略）相对上游的全部本地改动：`teleop_sim.patch`、`files/` 完整文件、恢复步骤见其 README。 |

## 3. 其他辅助与测试

| 文件 | 作用 |
|---|---|
| `follow_latch.py` | 边沿触发的跟随锁存，不连机器人。 |
| `bridge_supervisor.py`、`loopback_bridge.py`、`offline_bridge_preview.py`、`bridge_mapping.py` | 离线/回环验证桥接，不连真机。 |
| `hardware_preflight.py`、`model_alignment_audit.py`、`real_readonly_inventory.json` | 对照只读盘点数据检查仿真模型与真机是否一致。 |
| `readonly_preflight.bat/.ps1` | 只读预检，不发运动命令。 |
| `test_real_bridge.py`、`test_follow_latch.py`、`test_bridge_supervisor.py`、`test_hardware_preflight.py`、`test_sim_loopback.py`；`scripts/test_latest_bridge.py` | 单元/回环测试。运行方式：`.venv\Scripts\python.exe -m unittest test_real_bridge`。 |

已知状态：`test_real_bridge` 里 `test_controller_protocol_pause_recovers_only_after_hold_and_release` 在本分支的夹爪改动之前就失败，未处理。

## 4. 示教位姿、配置与日志

- 示教（初始）位姿：`logs/real/taught_pose.json`，存 MDH 关节角 `[-6.424, 29.915, 31.696, 0.828, 96.681, -4.909]`，控制器原始角需要乘符号 `[1,-1,-1,1,-1,1]`，即 `[-6.424, -29.915, -31.696, 0.828, -96.681, -4.909]`。重新示教用 `scripts/teach_real_pose.py`。
- 全 0 位：关节全 0，不是启动位。启动时程序会从当前位置回示教位姿。
- 控制器地址：`config/sim_real_bridge.local.json` 的 `real_addr`（`192.168.1.18:8080`，被 `.gitignore` 忽略）。
- 日志：`experiments/.../logs/real/`：`transport_logs/`（原始 jsonl，含 `gripper_sent`、`gripper_timeout`、`invalid_rx`、`protocol_pause`、`hold_*`）、`bridge_*.jsonl`（每拍决策）、`datasets/`；守护日志在 `RM65_PICO/logs/real/guard_*.log`。
- 夹爪命令：位置 `set_gripper_position`（1 闭合、1000 张开，`block:false`）、力控 `set_gripper_pick_on`（速度/力 500）。控制器对位置命令不回复，对 `pick_on` 迟到 0.3–0.9 s 回复且可能插入状态消息中间。

## 5. 数据采集（不在仓库主线，快照在 `data_collection/`）

工作副本：`E:\SDG-VLA\数据\`

| 文件 | 作用 |
|---|---|
| `开始采集.bat` → `start_collect.py` → `采集工具/collect.py` | 老入口，数据存 `会话\`。 |
| `开始采集_新任务.bat` | 数据存 `任务\<task_name.txt 里的名字>\`，改名字只要改 `task_name.txt`。 |
| `采集工具/collect.py` | D405（会话根目录）+ D435i（`d435i/`），只录彩色，30 fps 取流、每 3 帧存 1 帧（10 fps），每路 4 个写盘线程；**机械臂开始跟随才录，停止跟随就停**，每段跟随是一个 `episode`；输出 `camera.csv`、`robot.csv`、`aligned.csv`、`transport.jsonl`、`session.json`。 |
| `采集工具/replay_session.py` | 在 MuJoCo 里回放一次采集的 `aligned.csv`；`--check` 只打印统计。 |
| `task_name.txt` | 新任务的文件夹名，2026-11-28 时是 `任务2`（11 月 8 日前用的是 `任务1`）。 |

跟随状态靠 `follow_state.flag` 文件传递：`collect.py` 设环境变量 `COLLECT_TRIGGER_FILE`，`teleop_sim.py` 的 `publish_follow_state` 在跟随开关变化时写 `1` / `0`。不设该变量时遥操完全不受影响。

## 6. 机器上还有、但不是当前真机遥操的

- `start.bat` / `start.ps1`：11 月 2 日的**仿真包**，`-Mode teleop` 是 MuJoCo 里的遥操，**不连真机**。其中“松开左手 Grip → 指向前方 → 按摇杆”的设前方流程已淘汰；真机遥操用头显朝向定前方（日志里 `reference=head_view`）。
- `start_real.bat` / `start_real.ps1`：同日的旧真机入口（`launch_vdo_pico_real.py`），没有后来的跟随、夹爪改动，不要用。
- `scripts/*`（`teleop_rm65_xrt.py`、`jog_rm65_mujoco.py`、`sim_control.py`、`real_pico.py` 等）、`docs/*`、`audit/`、`archives/`、`assets/`、`patches/`：仿真包与历史审计、事故记录。保留作参考。
- 工作区里和遥操无关的其他文件夹：`vdo-rm65b/`（真机底层，**遥操依赖它**）、`vdo-sim/`、`pico_delivery_20261102/`、`pico_verify_20261102/`（11 月 2 日交付/验证副本）、`RM65/`、`rm65_run/` 等。

## 7. GitHub 与备份

- 仓库 `sdg123-SDG/RM65_PICO`，工作分支 `feat-base-yaw-hand-azimuth`，`main` 没动。
- 快照分支：`snapshot-20261106-before-base-yaw`、`snapshot-20261107-before-collect-trigger`、`snapshot-20261107-before-gripper-latency`，每次改动前留的回退点。
- 不在仓库里的：采集数据（`数据\会话`、`数据\任务`）、`vr_teleop/` 上游克隆本身（改动在 `vr_teleop_local/`）、`software/` 下的 PC Service 和 APK、`.venv`。
