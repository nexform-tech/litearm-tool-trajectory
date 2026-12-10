English | [简体中文](setup.zh-CN.md)

This guide installs litearm-tool-trajectory for development and runs the test suite.

# Setup

## Prerequisites

- Python 3.10 or newer

## 1. Install dependencies

Run from the repository root:

```bash
python -m pip install -e ".[test]"
```

## 2. Verify

Run from the repository root:

```bash
pytest
```

Expected result: the full test suite passes. The tests use a fake arm and need
no hardware or litearm SDK.

## 3. Optional: install the robot SDK

Hardware access needs `litearm-python` v2.5.0 or newer. The PyPI release is
older and has no `Arm.joint_follow`, so install it from GitHub:

```bash
python -m pip install -e ".[robot]"
```

## Troubleshooting

**`ModuleNotFoundError: No module named 'litearm_tool_trajectory'`**

The package is installed in editable mode from `src/`. Re-run the install
command from the repository root.

**`litearm SDK not found` when running `record` or `play`**

Install the SDK from GitHub as shown above, then retry.

