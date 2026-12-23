[English](README.md) | 简体中文

litearm-tool-trajectory 录制 LiteArm 关节轨迹，并通过固件的 joint-follow 伺服环回放。

# litearm-tool-trajectory

## 状态

录制、存储与回放、可选的夹爪事件以及回放末尾的稳定窗口均已实现。CLI（`record`、`play`、`info`）与 Python API 共用同一种 JSON Lines 轨迹格式。

## 依赖

- Python 3.10 或更高版本
- 访问硬件需要 [litearm-python](https://github.com/nexform-tech/litearm-python) **v2.5.0 或更新版本**。PyPI 上的版本较旧，没有 `Arm.joint_follow`，请从 GitHub 安装：
  ```bash
  pip install "litearm-python @ git+https://github.com/nexform-tech/litearm-python"
  ```
- 回放需要固件实现 `CMD_JOINT_FOLLOW`（`0x08`）。旧固件会回 `ERR{0x08,0x00}`，不会静默失败。

本工具本身没有运行时依赖；测试套件使用假臂，不需要硬件。

## 安装

```bash
cd litearm-tool-trajectory
python -m pip install -e ".[test]"

# 可选：同一步安装 GitHub 上的 SDK
python -m pip install -e ".[test,robot]"
```

## 用法

### 录制（零重力拖动示教）

```bash
litearm-tool-trajectory record --out teach.jsonl --port /dev/ttyACM0
```

需要时工具会自动使能机械臂并进入零重力拖动模式；拖动机械臂，按 Ctrl+C 结束。关节状态以 100 Hz（被动状态流频率）采样。`--no-zero-g` 用于纯状态记录；`--duration S` 按固定时长录制。如果录制中途出错但已经采到样本，CLI 仍会把部分轨迹保存到 `--out`。

### 回放

```bash
litearm-tool-trajectory play teach.jsonl --port /dev/ttyACM0 --speed 0.5
```

回放器先用 `movej_sync` 移到第一个样本，再以 100 Hz 把轨迹流式下发给 `Arm.joint_follow`（低于 10 Hz 命令看门狗的频率会被拒绝）。完整跑完一遍后，会继续以零速度流式下发最后一个参考 `--settle` 秒（默认 0.2，`0` 关闭），让固件参考与关节速度在切换增益前收敛，然后用 `movej_sync`（无则 `movej`）保持在最后一个目标。可用 `--no-approach`、`--no-hold`、`--kp`、`--kd`（标量或逐关节值）、`--loops`、`--settle`、`--disable-after` 调整行为。发生故障或夹爪动作失败后不会再发最终保持。

#### 夹爪事件（Python API）

轨迹可以在样本索引上附带离散的力控夹爪动作。`record()` 仍然只返回机械臂样本；宿主用 `Trajectory.with_events()`（或构造函数）把同步采集的事件挂上去：

```python
from litearm_tool_trajectory import GripperEvent, Trajectory, play

trajectory = Trajectory.load("teach.jsonl").with_events([
    GripperEvent(120, "grasp", force_n=15.0),
    GripperEvent(480, "release"),
])
play(arm, trajectory, gripper=my_gripper)
```

回放时机械臂以零速度保持在当前插值位姿，等待动作完成；事件在每一遍回放中都会触发。适配器是鸭子类型的，本包仍不导入任何夹爪 SDK：

- `grasp(force_n)` / `release()` 必须阻塞到命令被确认**且**收到新的遥测/状态确认，失败时抛异常。`force_n` 为 0..40 N；`0` 表示普通闭合。
- `stop()` 中止进行中的动作；回放引擎在停止或超时时调用。
- `check_ready()`（可选）就绪时返回 `None`/`True`；未连接、未使能、急停、故障或未标定时返回 `False` 或 `(False, 原因)`，也可以直接抛异常。

`gripper_timeout_s`（默认 60 s）限制每个动作。未提供或未就绪的适配器会在机械臂运动前拒绝回放。动作失败会中止回放并抛出带结构化字段的 `PlaybackError`：`stage`、`event_index`/`event_total`、`action`、`force_n`、`sample_index`/`sample_total`、`cause`。CLI 没有夹爪适配器，因此会拒绝带事件的轨迹。

### 安装方式

固件根据基座坐标系中的重力向量做重力补偿。安装方式只需配置一次，`record` 和 `play` 会在任何运动前下发：

```bash
litearm-tool-trajectory mount set upright          # (0, 0, -9.81)
litearm-tool-trajectory mount set inverted         # 吊装：(0, 0, 9.81)
litearm-tool-trajectory mount set 0,-9.81,0        # 任意基座系重力向量
litearm-tool-trajectory mount show
litearm-tool-trajectory mount clear
```

不做任何配置时，工具默认按**正装** `(0, 0, -9.81)` 下发。配置保存在 `~/.config/litearm-tool-trajectory/config.json`（可用 `LITEARM_TOOL_TRAJECTORY_CONFIG` 改路径），通过 `Arm.set_gravity_vector()` 写入机械臂 —— **只写 RAM，绝不写 Flash**。单次运行可用 `--mount upright|inverted|ceiling` 或 `--gravity gx,gy,gz` 覆盖；`--no-mount` 完全不改动固件当前值。

任意安装角度按 `g_base = R_base_to_world.T @ [0, 0, -9.81]` 计算。SDK 未写明固件的单位，覆盖前先用 `get_ff_scalar(6, 0..2)` 读回当前值确认。

### 查看信息

```bash
litearm-tool-trajectory info teach.jsonl
```

`python -m litearm_tool_trajectory ...` 与命令行脚本等价。

### Python API

```python
import litearm
from litearm_tool_trajectory import Trajectory, record, play

# 录制
arm = litearm.Arm().connect("/dev/ttyACM0")
try:
    trajectory = record(arm, rate_hz=100)  # Ctrl+C 结束
    trajectory.save("teach.jsonl")
finally:
    arm.close()

# 回放
trajectory = Trajectory.load("teach.jsonl")
arm = litearm.Arm().connect("/dev/ttyACM0")
try:
    play(arm, trajectory, rate_hz=100, speed=1.0)
finally:
    arm.close()
```

## 安全提示

- `record` 进入零重力模式前会按需使能机械臂。`--disable-after` 仅当是本工具使能时才会在结束后失能。
- 回放必须持续重发 `joint_follow`；若不保持，固件在 0.1 s 后进入 fail-soft。默认情况下回放器会尝试最后的保持动作，按 Ctrl+C 时也一样（`--no-hold` 可关闭；首帧命令前就失败时无法保持）。发生故障或夹爪动作失败后不会再发保持。
- 稳定窗口只在完整跑完且 `hold=True` 时发送；中途被打断则跳过。夹爪事件期间机械臂仍按流式频率接收零速度保持帧，固件不会掉出 joint-follow。
- 固件会把 `joint_follow` 的目标钳到软限位，并按自己的 joint-follow 速度表平滑；`dq` 是速度参考，不是限速。
- 重力向量必须与真实安装方式一致；错误的向量会让 `joint_follow` 的重力补偿把臂推向错误方向。该值保存在 RAM，直到断电或被其它工具改写。
- 回放前确认工作空间：移到第一个样本和最后保持都是真实运动。

## 轨迹格式

JSON Lines：一行元数据、每个样本一行，随后是可选的夹爪事件行。

```json
{"type": "meta", "format": "litearm-tool-trajectory", "version": 2, "n_joints": 7, "rate_hz": 100.0, "source": "zero_g", "created": "...", "firmware": "Litearm..."}
{"type": "sample", "t": 0.0, "q": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "dq": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
{"type": "event", "sampleIndex": 120, "action": "grasp", "forceN": 15.0}
{"type": "event", "sampleIndex": 480, "action": "release"}
```

时间单位为秒，相对第一个样本；`q` 单位为弧度，`dq` 为弧度每秒。`sampleIndex` 是样本的 0 基索引。`grasp` 必须带 0..40 N 的 `forceN`（0 表示普通闭合）；`release` 不得带。事件按样本索引稳定排序，最多 1000 条。

版本 1 文件只含样本；带事件的轨迹写为版本 2，不带事件的轨迹仍写版本 1，因此已有文件保持不变，旧版读取器会明确拒绝事件文件。如果裁剪、编辑或重采样了样本，必须重建事件并用 `validate_events()` 重新校验——格式存的是索引而不是时间。

## 文档

- [文档索引](docs/index.zh-CN.md)
- [架构](docs/architecture.zh-CN.md)
- [安装](docs/setup.zh-CN.md)

## 许可证

Apache-2.0，见 [LICENSE](LICENSE)。
