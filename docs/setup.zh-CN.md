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

预期结果：一个测试通过。

## 故障排查

**`ModuleNotFoundError: No module named 'litearm_tool_trajectory'`**

该包从 `src/` 以可编辑模式安装。请在仓库根目录重新执行安装命令。
