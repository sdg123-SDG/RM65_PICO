# RM65_PICO

用 **PICO 4 Ultra 左手柄 + 头显**遥操**真实 RM65-B 机械臂和 EG2 夹爪**，并同步采集两路 RealSense 相机（D405、D435i）与机械臂数据，用于具身智能模仿学习。

> 当前主线是**真机遥操**（下面第一部分）。第二部分的 `start.bat` 是 11 月 2 日的 **MuJoCo 仿真包**，不连真机。本机代码逐个文件的作用见 [本机代码梳理](docs/LOCAL_CODE_MAP.md)。

## 第一部分：真机遥操与数据采集

### 系统组成

```
PICO（XRoboToolkit）──局域网──► PC Service ──► teleop_sim.py ──► real_bridge.py ──► latest_bridge.py ──► RM65 控制器 192.168.1.18:8080
                                  手柄/头显        逆解+底座跟随      启动回位、夹爪映射    50 Hz 发送、保持、容错
```

- 前方由**头显朝向**确定（`head-forward → 机械臂 +x`），不需要再按摇杆设前方。
- 底座关节 1 直接跟随手绕基座的水平摆动（`hand-azimuth`，方案 B），其余关节由 IK 解；带关节限位钳制和工作空间限制（半径 0.25–0.68 m）。
- 启动时先以 10% 速度回到示教位姿并核对（`logs/real/taught_pose.json`），确认后才放开 PICO 跟随。

### 操作

| 操作 | 效果 |
|---|---|
| 左握把按一下 | 开始跟随 |
| 左握把再按一下 | 停止跟随，机械臂保持原位 |
| 右扳机 | 按压深度按比例闭合夹爪，松开全开 |
| 右扳机按过 90% | 力控夹紧（`set_gripper_pick_on`，持续施力），回到 80% 以下恢复位置控制 |

### 启动

只遥操（不采集）：

```powershell
cd experiments\vr_teleop_rm65_pico_sim
.\start_real_trial.bat
```

遥操 + 双相机采集（工作目录 `E:\SDG-VLA\数据\`，快照在 [`data_collection/`](data_collection/README.md)）：

- `开始采集.bat`：数据存 `会话\`。
- `开始采集_新任务.bat`：数据存 `任务\<task_name.txt 里的名字>\`，换任务只改 `task_name.txt`。

启动前要求：没有别的程序连着控制器（示教器软件、上次没关的窗口）；PICO 里开头部追踪、手柄追踪和 Send。

### 数据采集要点

- 相机：D405 存会话根目录，D435i 存 `d435i/`；只录彩色，640×480，30 fps 取流，每 3 帧存 1 帧（10 fps）。
- **机械臂开始跟随才录，停止跟随就停**，每段跟随为一个 `episode`；靠 `follow_state.flag` 传递（环境变量 `COLLECT_TRIGGER_FILE`，不设则遥操不受影响）。
- 每次会话：`camera.csv`、`robot.csv`、`aligned.csv`（按相机帧对齐最近的关节反馈，差超过 150 ms 记 `robot_valid=0`）、`transport.jsonl`、`session.json`。结束时让遥操窗口自己退出，等到 `[data] saved` 才算整理完成。
- 回放检查：`replay_session.py <会话目录> --check`（MuJoCo，不连真机）；真机回放 `experiments/vr_teleop_rm65_pico_sim/replay_real.py`，建议加 `--no-gripper`。

### 夹爪与控制器的已知特性

- 控制器**不回复** `set_gripper_position`；`set_gripper_pick_on` 的回复会迟到 0.3–0.9 s，并可能被插进状态消息中间。程序只等 0.15 s，停手 0.5 s 后补发一次位置命令，并能识别被拆开的回复；`pick_on` 不补发。
- 控制器对关节命令偶尔不回复，启动回示教位姿时可能超时退出；此时机械臂可能已动了大半，用低速 `movej` 补到位后重启即可。

### 备份与分支

工作分支 `feat-base-yaw-hand-azimuth`，`main` 未改动；每次改动前的回退点是 `snapshot-*` 分支。上游 `vr_teleop` 克隆被忽略，本地改动在 `experiments/vr_teleop_rm65_pico_sim/vr_teleop_local/`（含恢复步骤）。采集数据和 `software/` 里的安装包不进仓库。

### 已知问题

`test_real_bridge` 的 `test_controller_protocol_pause_recovers_only_after_hold_and_release` 在夹爪改动之前就失败，未处理。

## 第二部分：仿真包（11 月 2 日，不连真机）

以下内容来自旧版 README，只描述 `start.bat` 的仿真遥操。

用 **PICO 4 Ultra 左手柄**控制最新 **vdo-rm65b / vdo-sim** 的桌面 RM65-B / EG2 MuJoCo 仿真。保留新版 CLI、HTTP、轨迹与相机功能；默认 D435i，相机可配置为 Gemini335。

**2026-10-19 已切换新版后端。** 同级目录的 vdo-rm65b、vdo-sim 才是当前运行环境，仓库原有 assets 和旧入口仅保留作历史回归参考，不是默认遥操后端。详见 [新版适配说明](docs/VDO_MIGRATION.md)。

**遥操通过局域网传输：PICO 连接 Wi-Fi，电脑与它在同一可互访网络，通过电脑 IP 连接 XRoboToolkit PC Service。运行时无需 USB 连接。**

提供遥操、摇杆移动、场景预览、输入诊断、录制和离线回放。安装目录可放在任意盘符；启动器按自身位置寻找代码、模型、虚拟环境和软件，自动显示电脑当前网络 IPv4，不绑定作者电脑的路径或 IP。

**当前范围：Windows x64 + MuJoCo；另有独立的实验性真机入口。相机是场景模型，不包含真实相机视频采集。真机必须先阅读 [仿真驱动真机说明](docs/SIM_REAL_BRIDGE.md)，普通 start.bat 仍只启动仿真。start_real.bat 已改成 PICO → 仿真模型 → 原版真机关节接口，尚未完成这版桥接的真机联动验收。**

### 第一次使用（仿真包）

1. 安装 [Python 3.10–3.12 x64](https://www.python.org/downloads/windows/)（建议 3.11）和 Git，配置给定 GitLab 仓库的读取权限。准备 PICO 4 Ultra，让电脑与头显在同一可互访局域网。
2. GitHub **Code → Download ZIP** 并解压，或执行：

   ~~~powershell
   git clone https://github.com/sdg123-SDG/RM65_PICO.git
   Set-Location RM65_PICO
   ~~~

3. 双击 install.bat。建立 .venv，安装依赖（含新版视觉需要的 OpenCV），获取同级 vdo-rm65b / vdo-sim 并安装小型控制器接入补丁，下载并校验软件。GitLab 读取权限不随仓库分发；已有完整新版环境时可离线使用。
4. 若头显已安装 XRoboToolkit，直接跳过。否则用**头显浏览器**打开[官方 APK 发布页](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1)，下载 XRoboToolkit-PICO-1.1.1.apk 并安装；按头显提示允许应用安装。另有可选的 USB/ADB 安装方式，见[安装说明](docs/INSTALL.md)，仅用于装应用。

5. 双击 start.bat，选 **T**（遥操）或 **J**（摇杆）。一次只开一个模式。
6. 电脑与头显连接同一局域网。头显打开 XRoboToolkit，选择启动窗口显示的电脑物理网络 IPv4，等待 **WORKING**，打开 **Head Tracking、Controller Tracking、Send**。
7. 旧的“按下左摇杆设置前方”流程在真机遥操中已淘汰（真机用头显朝向定前方）；仿真包是否仍需要这一步没有重新验证，`start.ps1` 里还保留着对应的提示文字。
8. 按住左手 **Grip** 小幅移动手柄，松开即停止；食指扳机控制夹爪。先分别做 2–3 cm 的前、右、上移动，确认对应关系。

网络 FPS 在跳只能说明头显端在运行；电脑端应出现有效位置，遥操应显示 following。

### 启动入口（仿真包）

~~~powershell
.\start.bat
# 或直接选择模式：
.\start.bat -Mode teleop
.\start.bat -Mode jog
.\start.bat -Mode diagnostics
.\start.bat -Mode scene
~~~

遥操、摇杆和诊断入口均自动启动 PC Service。关闭仿真窗口或在启动终端按 Ctrl+C，结束该启动器管理的仿真和服务。场景预览不需要头显或服务。service 模式只启动服务，按 Enter 退出。

## 文档导航

| 想做什么 | 文档 |
|---|---|
| 从零安装、头显安装、离线迁移 | [安装说明](docs/INSTALL.md) |
| 仿真模型驱动真机、启动、配置与现场验收 | [真机桥接说明](docs/SIM_REAL_BRIDGE.md) |
| 按键、朝向设置、录制和回放 | [操作手册](docs/OPERATIONS.md) |
| 换目录、换电脑、速度/倍率/场景 | [配置说明](docs/CONFIGURATION.md) |
| WORKING 但不动、只有夹爪动、方向不对 | [故障排查](docs/TROUBLESHOOTING.md) |
| 代码结构、离线检查和参考对照 | [开发与验证](docs/DEVELOPMENT.md) |
| 本次整理的实际检查结果 | [验证记录](docs/VALIDATION.md) |
| 软件版本、官方来源与 SHA256 | [软件说明](software/README.md)、[下载清单](software/manifest.json) |
| 模型授权及参考项目来源 | [来源与授权](THIRD_PARTY_NOTICES.md)、[参考实现](docs/REFERENCES.md) |

## 当前验证状态

新版状态以 [适配说明](docs/VDO_MIGRATION.md) 为准。下文是旧版于 2026-10-18 的现场记录。

2026-10-18，在 Windows + PICO 4 Ultra 上确认了左手柄输入、夹爪，以及按下摇杆设置前方后的机械臂跟随。默认固定腕部姿态、速度上限 0.06 m/s。

头显姿态未进入电脑时，自动朝向会等待 Head Tracking；手动设置前方已在实际使用中成功。三轴方向精度、整个工作空间的直线轨迹和抓放完成率仍需实际分轴验证。仿真 IK、关节限位和速度限制可能使实际末端运动偏离手柄目标；离线合成检查不能替代实际验证。
