English | [简体中文](README.zh-CN.md)

litearm-tool-trajectory records LiteArm joint trajectories and plays them back through the firmware joint-follow loop.

# litearm-tool-trajectory

## Status

Recording, storage, and playback are implemented. The CLI (`record`, `play`, `info`) and the Python API share one JSON Lines trajectory format.

## Requirements

- Python 3.10 or newer
- [litearm-python](https://github.com/nexform-tech/litearm-python) **v2.5.0 or newer** for hardware access. The PyPI release is older and has no `Arm.joint_follow`, so install from GitHub:
  ```bash
  pip install "litearm-python @ git+https://github.com/nexform-tech/litearm-python"
  ```
- Firmware that implements `CMD_JOINT_FOLLOW` (`0x08`) for playback. Older firmware answers `ERR{0x08,0x00}` instead of failing silently.

The tool itself has no runtime dependencies; the test suite uses a fake arm and needs no hardware.

## Install

```bash
cd litearm-tool-trajectory
python -m pip install -e ".[test]"

# optional: pull the SDK from GitHub in the same step
python -m pip install -e ".[test,robot]"
```

## Usage

### Record (zero-gravity hand-guiding)

```bash
litearm-tool-trajectory record --out teach.jsonl --port /dev/ttyACM0
```

The arm is enabled if needed and enters zero-gravity hand-guiding; drag it and press Ctrl+C. Joint states are sampled at 100 Hz (the rate of the passive state stream). `--no-zero-g` records without hand-guiding; `--duration S` stops after a fixed length. If the session fails after samples were captured, the CLI still saves the partial trajectory to `--out`.

### Play

```bash
litearm-tool-trajectory play teach.jsonl --port /dev/ttyACM0 --speed 0.5
```

The player moves to the first sample with `movej_sync`, then streams the trajectory to `Arm.joint_follow` at 100 Hz (rates below the 10 Hz command watchdog are rejected), and finishes with a `movej` hold at the last target. `--no-approach`, `--no-hold`, `--kp`, `--kd` (scalar or one value per joint), `--loops` and `--disable-after` adjust the behavior.

### Inspect

```bash
litearm-tool-trajectory info teach.jsonl
```

`python -m litearm_tool_trajectory ...` is equivalent to the console script.

### Python API

```python
import litearm
from litearm_tool_trajectory import Trajectory, record, play

# Record
arm = litearm.Arm().connect("/dev/ttyACM0")
try:
    trajectory = record(arm, rate_hz=100)  # Ctrl+C to stop
    trajectory.save("teach.jsonl")
finally:
    arm.close()

# Play
trajectory = Trajectory.load("teach.jsonl")
arm = litearm.Arm().connect("/dev/ttyACM0")
try:
    play(arm, trajectory, rate_hz=100, speed=1.0)
finally:
    arm.close()
```

## Safety notes

- `record` enables the arm when needed to enter zero-gravity mode. `--disable-after` disables it again only if this tool enabled it.
- Playback must keep resending `joint_follow`; stopping without a hold drops the firmware into fail-soft after 0.1 s. By default the player attempts a final `movej` hold, including on Ctrl+C (`--no-hold` disables it, and no hold is possible if playback fails before the first command).
- The firmware clamps `joint_follow` targets to the soft limits and slews them with its own joint-follow speed table; `dq` is a velocity reference, not a rate limit.
- Check the workspace before playback: the approach to the first sample and the final hold are real motions.

## Trajectory format

JSON Lines: one metadata object followed by one object per sample.

```json
{"type": "meta", "format": "litearm-tool-trajectory", "version": 1, "n_joints": 7, "rate_hz": 100.0, "source": "zero_g", "created": "...", "firmware": "Litearm..."}
{"type": "sample", "t": 0.0, "q": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "dq": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
```

Times are seconds relative to the first sample; `q` is radians and `dq` radians per second.

## Documentation

- [Documentation index](docs/index.md)
- [Architecture](docs/architecture.md)
- [Setup](docs/setup.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
