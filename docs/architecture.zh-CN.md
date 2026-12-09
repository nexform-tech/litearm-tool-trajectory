[English](architecture.md) | 简体中文

本文档面向扩展 litearm-tool-trajectory 的开发者，说明其架构。

# 架构

## 背景

本仓库录制 LiteArm 关节轨迹并回放。目前只有包骨架：对外仅导出包版本，录制、存储与回放均未实现。

## 组件

| 组件 | 职责 | 依赖 |
|---|---|---|
| `litearm_tool_trajectory` | Python 公共包 | Python 3.10+ |

## 数据流

尚无数据通路。轨迹将从机器人 SDK 写入存储格式，回放时再送回机器人；两端方案都未定。

## 边界

- 本仓库负责轨迹录制与回放逻辑。
- 机器人传输与硬件控制留在 `litearm-python`。
- 话题与相机录制为 MCAP 或 LeRobot 数据集留在 `litearm-tool-record`。

## 决策

- 采用 `src/` 布局的 Python 包，避免可编辑安装误把工作目录中的无关模块当作包。
