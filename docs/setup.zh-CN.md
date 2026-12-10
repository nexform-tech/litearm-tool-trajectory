[English](setup.md) | 简体中文

本指南说明如何为开发安装 litearm-tool-trajectory 并运行测试。

# 安装

## 前置条件

- Python 3.10 或更高版本

## 1. 安装依赖

在仓库根目录执行：

```bash
python -m pip install -e ".[test]"
```

## 2. 验证

在仓库根目录执行：

```bash
pytest
```

预期结果：全部测试通过。测试使用假臂，不需要硬件或 litearm SDK。

## 3. 可选：安装机器人 SDK

访问硬件需要 `litearm-python` v2.5.0 或更新版本。PyPI 上的版本较旧，没有 `Arm.joint_follow`，请从 GitHub 安装：

```bash
python -m pip install -e ".[robot]"
```

## 故障排查

**`ModuleNotFoundError: No module named 'litearm_tool_trajectory'`**

该包从 `src/` 以可编辑模式安装。请在仓库根目录重新执行安装命令。

**运行 `record` 或 `play` 时提示 `litearm SDK not found`**

按上面的说明从 GitHub 安装 SDK，然后重试。
