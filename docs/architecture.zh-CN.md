[English](architecture.md) | 简体中文

本文档面向扩展 litearm-tool-trajectory 的开发者，说明其架构。

# 架构

## 背景

本仓库录制 LiteArm 关节轨迹并回放。录制采样 SDK 的 100 Hz 被动状态流（可选在固件的零重力拖动示教模式中进行）；回放把存储的轨迹重采样后流式发给固件的 joint-follow 伺服环。

## 组件

| 组件 | 职责 | 依赖 |
|---|---|---|
| `trajectory.py` | `Sample`/`Trajectory`/`GripperEvent`/`GripperSample` 模型、事件与连续通道校验、JSON Lines v1/v2/v3 持久化、插值 | 仅标准库 |
| `mounting.py` | 重力向量预设、校验、XDG 配置持久化、`set_gravity_vector` 下发 | 仅标准库 |
| `recording.py` | 固定频率 `get_state(refresh=True)` 采样、零重力会话、使能状态记录、供宿主采集同步通道的逐样本回调 | 兼容 `Arm` 的对象 |
| `playback.py` | 按 tick 序号重采样、`joint_follow` 流式下发、夹爪事件时序、夹爪连续 `follow()` 流、稳定窗口或 follow-hold、进近与最终保持 | 兼容 `Arm` 的对象与可选的鸭子类型夹爪适配器 |
| `cli.py` | `record` / `play` / `info` / `mount` 命令、延迟导入 SDK | trajectory、mounting、recording、playback |

兼容 `Arm` 的对象通过鸭子类型使用（见 `tests/_fakes.py`），因此核心模块不导入硬件 SDK，测试不需要机器人。

## 数据流

0. **安装方式**：CLI/配置/API 的重力向量 → `Arm.set_gravity_vector()` → 固件重力前馈（只写 RAM，不写 Flash）。
1. **录制**：`Arm.get_state(refresh=True)` → `RobotState.q/dq` 与 `Msg` 时间戳 → 以首样本为基准的相对时间 `Trajectory` → JSON Lines 文件。可选的 `on_sample` 回调在每个样本上就地执行，宿主可在同一时间戳上采集夹爪开度/力遥测。宿主用 `Trajectory.with_events()` 挂离散事件，用 `Trajectory.with_gripper_samples()` 挂连续通道。
2. **回放**：JSON Lines → `Trajectory.sample_at(t)`（线性插值）→ 按 `rate_hz` 调用 `Arm.joint_follow(q, dq·speed, kp, kd)` → 固件伺服环。重力/限位前馈与参考平滑都在固件里完成。到达事件 tick 时，引擎以零速度流式保持当前插值位姿，注入的夹爪适配器执行动作后再继续。轨迹带连续夹爪通道时，引擎在同一轨迹时钟上流式调用 `gripper.follow(opening·(t), rate_mm_s=...)`：阻塞式进近动作放到工作线程里跑，主线程持续下发首个开度；之后每个流式 tick、事件保持帧、稳定窗口与保持阶段都会下发。完整跑完后，默认的 `hold_mode="follow"` 继续以零速度 `joint_follow` 保持 `hold_s` 秒，不再发 movej，从而避开固件 movej 端点受重力激励的振铃（issue #7）；`hold_mode="move"` 则回到旧的 `settle_s` 流式保持加最终保持。故障时中止且不发保持；任何中止/故障/停止都会停掉连续夹爪流。

回放的采样相位由 **tick 序号**驱动而非墙钟，因此调度抖动不会丢最后一个轨迹样本；墙钟只负责节拍。事件暂停与回放末尾的稳定/保持帧不会变成 tick 欠账。

倍速回放（`speed > 1`）只是回放期变换：时间轴、`dq` 速度前馈、连续夹爪通道速率与离散事件时刻都随有效倍速缩放，轨迹数据不会被改写。引擎在任何运动前按逐关节 joint-follow 速度上限（`DEFAULT_MAX_JOINT_SPEED`，7 关节固件 1.14.3+ `jf_vel_max` 出厂默认值；可用 `max_joint_speed` 覆盖）预检请求倍速：每个关节取记录 `dq` 与相邻样本割线速度的较大者，乘以倍速不得超过上限。不可跟踪的倍速会抛出带 `max_speed` 的结构化 precondition `PlaybackError`；`clamp_speed=True` 则改为以该最大可跟踪倍速回放并在 `PlaybackStats.effective_speed` 中报告，但不会把回放降到 1× 以下——录音本身在 1× 就超限时两种方式都会拒绝。1× 及以下保持原有的不预检行为。

## 边界

- 本仓库负责轨迹录制与回放逻辑。
- 机器人传输与硬件控制留在 `litearm-python`（`Arm.joint_follow` 需要 v2.5+）。
- 夹爪协议接线留在宿主；回放引擎对离散事件只调用适配器的 `grasp`/`release`/`stop`/`check_ready` 钩子，对连续通道只调用 `follow`/`stop`/`check_ready`。
- 话题与相机录制为 MCAP 或 LeRobot 数据集留在 `litearm-tool-record`。

## 决策

- 采用 `src/` 布局的 Python 包，避免可编辑安装误把工作目录中的无关模块当作包。
- JSON Lines 存储：对逐行流式写入友好、可读，且不引入第三方依赖。
- 回放使用固件 joint-follow 环而非 PC 侧控制，使重力补偿、软限位钳制与参考平滑都留在固件。
- 默认的 follow 保持把稳定窗口的思路延伸到交接本身：完整跑完的回放不离开 joint-follow，因此不会触发固件 movej 端点（即便长时间稳定后仍会在重力下振铃）。旧的稳定窗口加 movej 保持仍可通过 `hold_mode="move"` 使用。流式阶段被打断时仍会发安全保持动作；follow 保持阶段被打断则不发。
- 夹爪事件存于格式版本 2，连续通道存于版本 3；文件按内容写最低可表示的版本，已有 v1/v2 文件与旧读取器不受影响。连续样本带轨迹时钟上的绝对时间（不是索引），且必须严格递增，因此裁剪关节样本不会让通道静默错位。动作在带超时的工作线程中执行，中止时调用 `stop()`，慢夹爪不会阻塞停止请求。一个适配器同时服务两种功能；事件与连续通道同时中止时 `stop()` 可能被调用多次，应实现为幂等。
- CLI 延迟导入 SDK；`record` 只需要 `zero_g` / `get_state`，`play` 会检查 `joint_follow` 并提示版本要求。
- 倍速回放由引擎负责：`speed > 1` 先按固件 joint-follow 速度表（可用 `max_joint_speed` 覆盖）预检，宿主不必复制限速数学。预检逐关节取记录 `dq` 与相邻样本割线速度的较大者对照上限；不可跟踪时抛结构化 precondition 错误，或夹到最大可跟踪倍速。轨迹格式不变。
- 安装方式以基座系重力向量表示，只写 RAM（不写 Flash），并持久化为 XDG 小配置（`LITEARM_TOOL_TRAJECTORY_CONFIG` 可改路径）；内置默认是正装，CLI 参数可按次覆盖，`--no-mount` 可完全忽略。
