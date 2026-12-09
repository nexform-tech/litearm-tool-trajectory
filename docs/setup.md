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

Expected result: one test passes.

## Troubleshooting

**`ModuleNotFoundError: No module named 'litearm_tool_trajectory'`**

The package is installed in editable mode from `src/`. Re-run the install
command from the repository root.
