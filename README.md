English | [简体中文](README.zh-CN.md)

litearm-tool-trajectory records LiteArm joint trajectories and plays them back through the firmware joint-follow loop.

# litearm-tool-trajectory

## Status

Recording, storage, playback, optional gripper events, and the end-of-playback settle window are implemented. The CLI (`record`, `play`, `info`) and the Python API share one JSON Lines trajectory format.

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

The player moves to the first sample with `movej_sync`, then streams the trajectory to `Arm.joint_follow` at 100 Hz (rates below the 10 Hz command watchdog are rejected). After a clean pass it keeps streaming the last reference with zero velocity for `--settle` seconds (default 0.2, `0` disables), so the firmware reference and joint velocity converge before switching gains, and then finishes with a `movej_sync` (`movej` fallback) hold at the last target. `--no-approach`, `--no-hold`, `--kp`, `--kd` (scalar or one value per joint), `--loops`, `--settle` and `--disable-after` adjust the behavior. No final hold is sent after a fault or a failed gripper event.

#### Gripper events (Python API)

A trajectory can carry discrete force-controlled gripper actions attached to sample indices. `record()` still returns arm samples only; attach the events captured by the host with `Trajectory.with_events()` (or the constructor):

```python
from litearm_tool_trajectory import GripperEvent, Trajectory, play

trajectory = Trajectory.load("teach.jsonl").with_events([
    GripperEvent(120, "grasp", force_n=15.0),
    GripperEvent(480, "release"),
])
play(arm, trajectory, gripper=my_gripper)
```

During playback the arm holds the current interpolated pose with zero velocity while each action runs; events fire once per playback pass. The adapter is duck-typed, so this package still imports no gripper SDK:

- `grasp(force_n)` / `release()` block until the command is acknowledged **and** a fresh telemetry/state confirmation is observed, and raise on failure. `force_n` is 0..40 N; `0` is a plain close.
- `stop()` aborts an in-flight action; the playback engine calls it on stop or timeout.
- `check_ready()` (optional) returns `None`/`True` when ready, `False` or `(False, reason)` when disconnected, disabled, e-stopped, faulted or not calibrated, or raises.

`gripper_timeout_s` (default 60 s) bounds each action. A missing or unready adapter refuses the trajectory before the arm moves. A failed action aborts playback and raises `PlaybackError` with structured `stage`, `event_index`/`event_total`, `action`, `force_n`, `sample_index`/`sample_total` and `cause` fields. The CLI has no gripper adapter, so it refuses event-carrying trajectories.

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

## Safety notes

- `record` enables the arm when needed to enter zero-gravity mode. `--disable-after` disables it again only if this tool enabled it.
- Playback must keep resending `joint_follow`; stopping without a hold drops the firmware into fail-soft after 0.1 s. By default the player attempts a final hold move, including on Ctrl+C (`--no-hold` disables it, and no hold is possible if playback fails before the first command). No hold is attempted after a fault or a failed gripper action.
- The settle window is only sent after a clean pass with `hold=True`; it is skipped when playback is interrupted. During a gripper event the arm keeps receiving zero-velocity hold frames at the streaming rate, so the firmware never times out of joint-follow.
- The firmware clamps `joint_follow` targets to the soft limits and slews them with its own joint-follow speed table; `dq` is a velocity reference, not a rate limit.
- Set the mounting vector to match the physical installation. A wrong gravity vector makes `joint_follow` compensation push the arm the wrong way; the value stays in RAM until power-off or another tool changes it.
- Check the workspace before playback: the approach to the first sample and the final hold are real motions.

## Trajectory format

JSON Lines: one metadata object, one object per sample, then optional gripper-event objects.

```json
{"type": "meta", "format": "litearm-tool-trajectory", "version": 2, "n_joints": 7, "rate_hz": 100.0, "source": "zero_g", "created": "...", "firmware": "Litearm..."}
{"type": "sample", "t": 0.0, "q": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "dq": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
{"type": "event", "sampleIndex": 120, "action": "grasp", "forceN": 15.0}
{"type": "event", "sampleIndex": 480, "action": "release"}
```

Times are seconds relative to the first sample; `q` is radians and `dq` radians per second. `sampleIndex` is a 0-based index into the samples. `grasp` requires `forceN` within 0..40 N (0 = plain close); `release` must omit it. Events are stable-sorted by sample index and capped at 1000.

Version 1 files contain samples only. Trajectories with events are written as version 2; trajectories without events keep writing version 1, so existing files are unchanged and old readers reject event files cleanly. If samples are trimmed, edited or resampled, rebuild the events and revalidate them with `validate_events()` — the format stores indices, not times.

## Documentation

- [Documentation index](docs/index.md)
- [Architecture](docs/architecture.md)
- [Setup](docs/setup.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
