[English](README.md) | 简体中文

litearm-tool-trajectory 是面向 LiteArm 使用者的 Python 工具，用于录制关节轨迹并回放。当前仓库只有骨架：录制与回放尚未实现。

# litearm-tool-trajectory

## 状态

包骨架、CI 与仓库标准已就位。尚无公开的轨迹 API。

## 安装

```bash
cd litearm-tool-trajectory
python -m pip install -e ".[test]"
```

## 用法

```bash
python -c "import litearm_tool_trajectory; print(litearm_tool_trajectory.__version__)"
```

## 文档

- [文档索引](docs/index.zh-CN.md)

## 许可证

Apache-2.0，见 [LICENSE](LICENSE)。
