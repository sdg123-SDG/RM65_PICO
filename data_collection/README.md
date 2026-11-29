# 数据采集工具（快照）

工作副本在 `E:\SDG-VLA\数据\`，这里是版本管理用的快照。使用时把 `collect.py`、`replay_session.py` 放回 `数据\采集工具\`，其余文件放到 `数据\`（`collect.py` 按这个目录结构找数据文件夹）。

## 入口

| 文件 | 作用 |
|---|---|
| `开始采集.bat` | 数据存 `会话\<时间戳>\` |
| `开始采集_新任务.bat` | 数据存 `任务\<任务名>\<时间戳>\`，任务名读自 `task_name.txt` |
| `task_name.txt` | 新任务的文件夹名（UTF-8），改这个文件就换存放地址 |
| `start_collect.py` | 两个 .bat 共用的纯英文入口，转调 `采集工具\collect.py` |
| `collect.py` | 采集主程序（参数 `--task 名称`、`--task-file 文件`、`--record-now`、`--camera-only-seconds N`） |
| `replay_session.py` | MuJoCo 回放一次采集的 `aligned.csv`；`--check` 只打印统计；`--camera d405\|d435i` |

真机回放不在这里：`experiments/vr_teleop_rm65_pico_sim/replay_real.py`，建议加 `--no-gripper`。

## 采集规则

- 两路相机：D405 存会话根目录，D435i 存 `d435i/`；按型号锁定设备，不会选错。
- 只录彩色，640×480，相机 30 fps 取流，**每 3 帧存 1 帧（10 fps）**，不再录深度。每路 4 个写盘线程。
- **机械臂开始跟随才录，停止跟随就停**。每段跟随是一个 `episode`。跟随状态由遥操作写入 `follow_state.flag`（`COLLECT_TRIGGER_FILE`）。
- 输出：`camera.csv`、`robot.csv`、`aligned.csv`（`robot_valid=0` 表示 150 ms 内没有关节反馈）、`transport.jsonl`、`session.json`（含 `episodes` 起止时间、帧数、丢帧与帧号缺口）。
- 一次会话要等遥操窗口正常退出、出现 `[data] saved` 才完整；直接关窗口会留下只有图片、没有 `session.json` 的残缺文件夹，不能用。
- 没有跟随过的会话 `session.json` 里记 `recording_never_started`，没有数据。

`aligned.csv` 的关节角是控制器原始角（与仿真一致）；`transport.jsonl` 里的 `sent` / `feedback` 记录是 MDH 角，两者关节 2、3、5 符号相反（符号表 `[1,-1,-1,1,-1,1]`）。
