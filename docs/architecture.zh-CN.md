[English](architecture.md) | 简体中文

本文档面向扩展 litearm-tool-trajectory 的开发者，说明其架构。

# 架构

## 背景

本仓库录制 LiteArm 关节轨迹并回放。录制采样 SDK 的 100 Hz 被动状态流（可选在固件的零重力拖动示教模式中进行）；回放把存储的轨迹重采样后流式发给固件的 joint-follow 伺服环。

## 组件

| 组件 | 职责 | 依赖 |
|---|---|---|
| `trajectory.py` | `Sample`/`Trajectory` 模型、JSON Lines 持久化、插值 | 仅标准库 |
| `mounting.py` | 重力向量预设、校验、XDG 配置持久化、`set_gravity_vector` 下发 | 仅标准库 |
| `recording.py` | 固定频率 `get_state(refresh=True)` 采样、零重力会话、使能状态记录 | 兼容 `Arm` 的对象 |
| `playback.py` | 按 tick 序号重采样、`joint_follow` 流式下发、进近与最终保持 | 兼容 `Arm` 的对象 |
| `cli.py` | `record` / `play` / `info` / `mount` 命令、延迟导入 SDK | trajectory、mounting、recording、playback |

兼容 `Arm` 的对象通过鸭子类型使用（见 `tests/_fakes.py`），因此核心模块不导入硬件 SDK，测试不需要机器人。

## 数据流

0. **安装方式**：CLI/配置/API 的重力向量 → `Arm.set_gravity_vector()` → 固件重力前馈（只写 RAM，不写 Flash）。
1. **录制**：`Arm.get_state(refresh=True)` → `RobotState.q/dq` 与 `Msg` 时间戳 → 以首样本为基准的相对时间 `Trajectory` → JSON Lines 文件。
2. **回放**：JSON Lines → `Trajectory.sample_at(t)`（线性插值）→ 按 `rate_hz` 调用 `Arm.joint_follow(q, dq·speed, kp, kd)` → 固件伺服环。重力/限位前馈与参考平滑都在固件里完成。

回放的采样相位由 **tick 序号**驱动而非墙钟，因此调度抖动不会丢最后一个轨迹样本；墙钟只负责节拍。

## 边界

- 本仓库负责轨迹录制与回放逻辑。
- 机器人传输与硬件控制留在 `litearm-python`（`Arm.joint_follow` 需要 v2.5+）。
- 话题与相机录制为 MCAP 或 LeRobot 数据集留在 `litearm-tool-record`。

## 决策

- 采用 `src/` 布局的 Python 包，避免可编辑安装误把工作目录中的无关模块当作包。
- JSON Lines 存储：对逐行流式写入友好、可读，且不引入第三方依赖。
- 回放使用固件 joint-follow 环而非 PC 侧控制，使重力补偿、软限位钳制与参考平滑都留在固件。
- CLI 延迟导入 SDK；`record` 只需要 `zero_g` / `get_state`，`play` 会检查 `joint_follow` 并提示版本要求。
- 安装方式以基座系重力向量表示，只写 RAM（不写 Flash），并持久化为 XDG 小配置（`LITEARM_TOOL_TRAJECTORY_CONFIG` 可改路径）；内置默认是正装，CLI 参数可按次覆盖，`--no-mount` 可完全忽略。
