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

### Mounting orientation

The firmware compensates gravity from a base-frame gravity vector. Configure the physical mounting once; `record` and `play` apply it before any motion:

```bash
litearm-tool-trajectory mount set upright          # (0, 0, -9.81)
litearm-tool-trajectory mount set inverted         # ceiling: (0, 0, 9.81)
litearm-tool-trajectory mount set 0,-9.81,0        # arbitrary base-frame vector
litearm-tool-trajectory mount show
litearm-tool-trajectory mount clear
```

Without any configuration the tool uses the **upright** preset `(0, 0, -9.81)`. A configured value is stored in `~/.config/litearm-tool-trajectory/config.json` (override the path with `LITEARM_TOOL_TRAJECTORY_CONFIG`) and written to the arm with `Arm.set_gravity_vector()` — **RAM only, never flash**. Override it per run with `--mount upright|inverted|ceiling` or `--gravity gx,gy,gz`; `--no-mount` leaves the firmware's current vector untouched.

For an arbitrary orientation, express world gravity in the base frame: `g_base = R_base_to_world.T @ [0, 0, -9.81]`. The SDK does not document the firmware unit, so read back the current vector (`get_ff_scalar(6, 0..2)`) before overriding it.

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

### Embedding API

`play()` and `record()` are also meant to be called from another application:

- `record(..., on_sample=cb, max_samples=N)` reports each captured `Sample` and stops cleanly once `max_samples` is reached.
- `play(..., get_state=cached_state, on_progress=cb, approach_tolerance_rad=..., hold_tolerance_rad=...)`:
  - `on_progress` receives `PlaybackProgress(phase, sample_index, sample_total, elapsed_ms, duration_ms)` for the approach, stream (first tick, every 10 frames, last tick) and hold phases; exceptions raised by the callback are logged and ignored.
  - `get_state` lets the caller supply cached state (no extra serial reads); when given, the hold targets the measured position and approach/hold timeouts tolerate a residual up to the tolerance while the arm is enabled and not faulted.
  - Approach and hold moves size `arm.move_timeout` from the travel distance (slowest joint 1.75 rad/s) and restore it afterwards.
  - Failures raise `PlaybackError` with `stage` (`precondition` / `approach` / `stream` / `hold`), `sample_index`, `sample_total`, `elapsed_ms` and `cause`; SDK `TransportError` is re-raised unwrapped. A failed stream or a fault never sends the hold move.

## Safety notes

- `record` enables the arm when needed to enter zero-gravity mode. `--disable-after` disables it again only if this tool enabled it.
- Playback must keep resending `joint_follow`; stopping without a hold drops the firmware into fail-soft after 0.1 s. By default the player attempts a final `movej` hold, including on Ctrl+C (`--no-hold` disables it, and no hold is possible if playback fails before the first command).
- The firmware clamps `joint_follow` targets to the soft limits and slews them with its own joint-follow speed table; `dq` is a velocity reference, not a rate limit.
- Set the mounting vector to match the physical installation. A wrong gravity vector makes `joint_follow` compensation push the arm the wrong way; the value stays in RAM until power-off or another tool changes it.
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
