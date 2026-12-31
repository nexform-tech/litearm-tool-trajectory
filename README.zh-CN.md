[English](README.md) | 简体中文

litearm-tool-trajectory 录制 LiteArm 关节轨迹，并通过固件的 joint-follow 伺服环回放。

# litearm-tool-trajectory

## 状态

录制、存储与回放、可选的夹爪事件、可选的连续夹爪通道、可配置的回放末尾稳定窗口/follow 保持，以及带可跟踪性预检的倍速回放均已实现。CLI（`record`、`play`、`info`）与 Python API 共用同一种 JSON Lines 轨迹格式。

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

回放器先用 `movej_sync` 移到第一个样本，再以 100 Hz 把轨迹流式下发给 `Arm.joint_follow`（低于 10 Hz 命令看门狗的频率会被拒绝）。完整跑完一遍后，默认继续以零速度 `joint_follow` 在最后一个目标上保持 `--hold-duration` 秒（默认 1.0），**不**发最终 movej —— 固件的 movej 端点即便在长时间稳定后仍会被重力激励出振铃（issue #7）。流式阶段被打断时仍会发安全保持动作；follow 保持阶段被打断则不发。

follow 保持只在帧持续到达期间有效。`--hold-duration` 用尽、回放器返回后，固件 0.1 s 命令看门狗会把它切到 fail-soft 持位，臂会在重力下下坠（固件 Litearm1.14.5 实测 0.5–1.8°）。回放结束后仍要保持位姿的宿主必须自己驱动伺服环：传 `hold_s=None` 并通过 `stop_event`/Ctrl+C 结束保活，或继续重发最后的零速度 `joint_follow`。之后改用固件 `movej` 虽可避免下坠，但会产生一次 MIT_ALL→MOVE_J 模式切换的持位偏移（实测约 0.8°）。

使用 `--hold-mode move` 回到旧行为：先以零速度流式保持 `--settle` 秒（默认 0.2），再用 `movej_sync`（无则 `movej`）保持在最后一个目标。

可用 `--no-approach`、`--no-hold`、`--kp`、`--kd`（标量或逐关节值）、`--loops`、`--settle`、`--hold-mode`、`--hold-duration`、`--max-joint-speed`、`--clamp-speed`、`--disable-after` 调整行为。发生故障或夹爪动作失败后不会再发最终保持。

#### 倍速回放（`--speed > 1`）

`--speed` / `play(speed=...)` 会压缩时间轴、把 `dq` 速度前馈乘以 `speed`、把连续夹爪通道的开度速率乘以 `speed`，并把离散夹爪事件移到缩放后的时刻；轨迹数据本身不变。1× 及以下保持原有的不预检行为。大于 1× 时引擎会先按固件 joint-follow 速度上限（`jp->jf_vel_max`，0x26 item31）做可跟踪性预检：每个关节的峰值速度 —— 取记录的 `dq` 与相邻样本割线速度中的较大者 —— 乘以 `speed` 不得超过其上限，因为比固件 slew 还快的参考会抄近路、切过从未示教过的位置。默认上限是 7 关节 LiteArm 固件 1.14.3+ 的出厂默认值 `DEFAULT_MAX_JOINT_SPEED = (6.283, 6.283, 5.864, 5.864, 20.944, 20.944, 20.944)` rad/s；若该机 `jf_vel_max` 速度表被调过或固件更旧，用 `--max-joint-speed` / `play(max_joint_speed=...)`（标量或逐关节值）覆盖。关节数不是 7 且未显式给出上限的轨迹不做倍速预检。

不可跟踪的倍速会在任何运动前以结构化的 `PlaybackError` 拒绝（`stage="precondition"`、`joint_index`（0 基）、`joint_speed`、`speed_limit`、`requested_speed`、`max_speed`）。传 `--clamp-speed` / `play(clamp_speed=True)` 时，若可跟踪的最大倍速仍不低于实时，则改为以该倍速回放；若录音本身的峰值速度在 1× 就已超限，则两种方式都会拒绝（夹取不会让回放慢于 1×，因为 1× 及以下不做预检）。日志、CLI 输出和 `PlaybackStats.effective_speed` 会报告实际使用的倍速。`max_playback_speed(trajectory, max_joint_speed=...)` 可在不回放的情况下查询该最大倍速（无运动或未知上限时为 `math.inf`）。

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

#### 连续夹爪通道（Python API）

轨迹还可以携带与关节同一时钟的连续夹爪开度（以及可选的力）通道。`record()` 仍然只返回关节样本，但 `on_sample` 回调让宿主能在每个采样时间戳上锁存夹爪遥测：

```python
from litearm_tool_trajectory import GripperSample, record

captured = []

def on_sample(sample):
    captured.append(GripperSample(
        sample.t, gripper_opening_mm(), gripper_force_n()))

trajectory = record(arm, on_sample=on_sample)
trajectory = trajectory.with_gripper_samples(captured)
```

回放时引擎按流式频率下发插值后的开度，并随 `speed` 缩放，覆盖所有阶段：阻塞式进近运动期间持续下发首个目标、每个 joint-follow tick、离散事件执行期间的每个保持帧，以及稳定窗口/follow 保持。适配器是鸭子类型的，本包仍不导入任何夹爪 SDK：

- `follow(opening_mm, rate_mm_s=...)` 下发插值开度。`rate_mm_s` 是通道局部斜率（回放时间下的绝对 mm/s），作为平滑/限速提示。它按流式频率调用，不能长时间阻塞。
- `stop()` 在停止、故障或中止时终止流。事件与通道共用一个适配器；两者同时存在时 `stop()` 可能被调用多次，请实现为幂等。
- `check_ready()`（可选）与事件适配器的契约相同。

未提供适配器或适配器缺少 `follow()`/`stop()` 时，会在机械臂运动前拒绝带通道的轨迹。它可以与离散事件组合使用，此时适配器还需要 `grasp`/`release`/`stop`。`PlaybackStats.gripper_frames` 报告实际下发的 `follow()` 次数。CLI 没有适配器，因此同样会拒绝这类轨迹。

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
- 回放必须持续重发 `joint_follow`；若不保持，固件在 0.1 s 后进入 fail-soft。默认情况下回放器会在结束时继续零速度 follow 保持；`--hold-mode move` 则尝试最后的保持动作，按 Ctrl+C 时也一样（`--no-hold` 可关闭；首帧命令前就失败时无法保持）。发生故障或夹爪动作失败后不会再发保持。
- follow 保持（以及 move 模式的稳定窗口）只在完整跑完且 `hold=True` 时发送。流式阶段被打断则跳过并仍发安全保持动作；follow 保持被打断则只是结束保持。夹爪事件期间机械臂仍按流式频率接收零速度保持帧，固件不会掉出 joint-follow。
- 有限时长的 follow 保持不是持续持位：回放器返回后固件回落到 fail-soft 持位，臂会在重力下下坠。需要伺服保持无限延续的 API 调用方传 `hold_s=None` 并通过 `stop_event` 结束，或自己继续重发 `joint_follow`；回放后再发固件 `movej` 的宿主应预期一次 MIT_ALL→MOVE_J 模式切换偏移。
- 连续夹爪流在任何中止、故障与停止时都会被 `stop()`，但正常完成时不会——回放结束后夹爪如何动作由宿主决定。
- 固件会把 `joint_follow` 的目标钳到软限位，并按自己的 joint-follow 速度表平滑；`dq` 是速度参考，不是限速。倍速回放（`speed > 1`）会先按该速度表做可跟踪性预检，保证流式下发的参考固件跟得上（见“倍速回放”）。
- 重力向量必须与真实安装方式一致；错误的向量会让 `joint_follow` 的重力补偿把臂推向错误方向。该值保存在 RAM，直到断电或被其它工具改写。
- 回放前确认工作空间：移到第一个样本和最后保持都是真实运动。

## 轨迹格式

JSON Lines：一行元数据、每个关节样本一行，随后是可选的夹爪事件行与连续通道行。

```json
{"type": "meta", "format": "litearm-tool-trajectory", "version": 3, "n_joints": 7, "rate_hz": 100.0, "source": "zero_g", "created": "...", "firmware": "Litearm..."}
{"type": "sample", "t": 0.0, "q": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "dq": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
{"type": "event", "sampleIndex": 120, "action": "grasp", "forceN": 15.0}
{"type": "event", "sampleIndex": 480, "action": "release"}
{"type": "gripper", "t": 0.0, "openingMm": 5.0, "forceN": 0.2}
{"type": "gripper", "t": 0.01, "openingMm": 6.4, "forceN": 0.3}
```

时间单位为秒，相对第一个样本；`q` 单位为弧度，`dq` 为弧度每秒。`sampleIndex` 是样本的 0 基索引。`grasp` 必须带 0..40 N 的 `forceN`（0 表示普通闭合）；`release` 不得带。事件按样本索引稳定排序，最多 1000 条。

`type: "gripper"` 行构成连续通道：`t` 在同一轨迹时钟上，`openingMm` 是夹爪开度（毫米，>= 0），`forceN` 是可选测得的力（牛，>= 0）。时间必须有限、严格递增且落在关节样本时间范围内；力可以省略（`null`）。写入时这些行排在样本与事件之后，读取器接受任意顺序。

版本 1 文件只含样本；版本 2 增加事件；版本 3 增加连续通道。文件按内容写最低可表示的版本，因此不含夹爪数据的轨迹保持不变，旧版读取器会明确拒绝新版文件。如果裁剪、编辑或重采样了样本，必须重建事件并用 `validate_events()` 重新校验——事件格式存的是索引而不是时间。连续通道存的是时间，因此保持对齐，但超出新时长的样本必须裁剪并用 `validate_gripper_samples()` 重新校验。

## 文档

- [文档索引](docs/index.zh-CN.md)
- [架构](docs/architecture.zh-CN.md)
- [安装](docs/setup.zh-CN.md)

## 许可证

Apache-2.0，见 [LICENSE](LICENSE)。
