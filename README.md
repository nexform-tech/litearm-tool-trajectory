English | [简体中文](README.zh-CN.md)

litearm-tool-trajectory is a Python tool for people working with LiteArm robots who need to record joint trajectories and play them back. The repository is scaffolded only: recording and playback are not implemented yet.

# litearm-tool-trajectory

## Status

The package skeleton, CI, and repository standards are in place. There is no public trajectory API yet.

## Install

```bash
cd litearm-tool-trajectory
python -m pip install -e ".[test]"
```

## Usage

```bash
python -c "import litearm_tool_trajectory; print(litearm_tool_trajectory.__version__)"
```

## Documentation

- [Documentation index](docs/index.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
