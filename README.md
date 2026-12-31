English | [简体中文](README.zh-CN.md)

litearm-tool-trajectory records LiteArm joint trajectories and plays them back through the firmware joint-follow loop.

# litearm-tool-trajectory

## Status

Recording, storage, playback, optional gripper events, an optional continuous gripper channel, configurable end-of-playback settle/follow holds, and preflighted accelerated playback are implemented. The CLI (`record`, `play`, `info`) and the Python API share one JSON Lines trajectory format.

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

The player moves to the first sample with `movej_sync`, then streams the trajectory to `Arm.joint_follow` at 100 Hz (rates below the 10 Hz command watchdog are rejected). After a clean pass it keeps streaming zero-velocity `joint_follow` frames at the last target for `--hold-duration` seconds (default 1.0) and does **not** issue the final movej: the firmware movej endpoint rings under gravity even after a long settle (issue #7). Interrupting the stream still gets the safety hold move; interrupting the follow hold does not.

The follow hold only lasts while frames keep arriving. When `--hold-duration` runs out and the player returns, the firmware 0.1 s command watchdog drops it into the fail-soft position hold and the arm can sag under gravity (measured 0.5–1.8° on firmware Litearm1.14.5). A host that must keep the pose after playback has to drive the servo loop itself: pass `hold_s=None` and end the keepalive through `stop_event`/Ctrl+C, or keep resending the final zero-velocity `joint_follow`. Switching to a firmware `movej` afterwards avoids the sag but produces a one-off MIT_ALL→MOVE_J mode-switch hold offset (~0.8° measured).

Use `--hold-mode move` for the previous behavior: after `--settle` seconds (default 0.2) the player issues a `movej_sync` (`movej` fallback) hold at the last target.

`--no-approach`, `--no-hold`, `--kp`, `--kd` (scalar or one value per joint), `--loops`, `--settle`, `--hold-mode`, `--hold-duration`, `--max-joint-speed`, `--clamp-speed` and `--disable-after` adjust the behavior. No final hold is sent after a fault or a failed gripper event.

#### Accelerated playback (speed above 1×)

`--speed` / `play(speed=...)` compresses the timeline, scales the `dq` velocity feed-forward by `speed`, scales the continuous gripper-channel rate by `speed`, and fires discrete gripper events at the scaled times; the recorded trajectory is not modified. Speeds up to 1× keep the historical unchecked behavior. Above 1× the engine preflights trackability against the firmware joint-follow speed limit (`jp->jf_vel_max`, 0x26 item31): every joint's peak recorded speed — the larger of the recorded `dq` and the adjacent-sample secant speed — times `speed` must stay within its limit, because a reference faster than the firmware slew can follow cuts corners through points that were never taught. The default limits are the 7-joint LiteArm firmware 1.14.3+ factory defaults, `DEFAULT_MAX_JOINT_SPEED = (6.283, 6.283, 5.864, 5.864, 20.944, 20.944, 20.944)` rad/s; override them with `--max-joint-speed` / `play(max_joint_speed=...)` (a scalar or one value per joint) when the unit's `jf_vel_max` table was tuned or the firmware is older. With a trajectory whose joint count is not 7 and no explicit limit, accelerated playback is not preflighted.

An untrackable speed is refused before any motion with a structured `PlaybackError` (`stage="precondition"`, `joint_index` (0-based), `joint_speed`, `speed_limit`, `requested_speed`, `max_speed`). Pass `--clamp-speed` / `play(clamp_speed=True)` to play at the largest trackable speed instead when it is still at least real time; a recording whose own peak speed exceeds the limit at 1× is refused either way, because clamping never slows playback below 1× (speeds up to 1× are not preflighted). The log, the CLI output and `PlaybackStats.effective_speed` report the speed actually used. `max_playback_speed(trajectory, max_joint_speed=...)` returns that largest trackable factor without playing (`math.inf` for a motionless trajectory or when no limit is known).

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

#### Continuous gripper channel (Python API)

A trajectory can also carry a continuous gripper opening (and optional force) channel on the same clock as the joints. `record()` returns joint samples only, but the `on_sample` callback lets a host latch gripper telemetry on each captured timestamp:

```python
from litearm_tool_trajectory import GripperSample, record

captured = []

def on_sample(sample):
    captured.append(GripperSample(
        sample.t, gripper_opening_mm(), gripper_force_n()))

trajectory = record(arm, on_sample=on_sample)
trajectory = trajectory.with_gripper_samples(captured)
```

During playback the engine streams the interpolated opening at the streaming rate, scaled by `speed`, in every phase: continuously while the blocking approach move runs, every joint-follow tick, every hold frame while a discrete event runs, and the settle/follow hold. The adapter is duck-typed and the package still imports no gripper SDK:

- `follow(opening_mm, rate_mm_s=...)` commands the interpolated opening. `rate_mm_s` is the channel's local slope (absolute mm/s in playback time) as a smoothing/rate-limiting hint. It is called at the stream rate, so it must not block for long.
- `stop()` aborts the stream on stop, fault or abort. One adapter serves events and the channel, and `stop()` may be called more than once when both are combined, so make it idempotent.
- `check_ready()` (optional) has the same contract as for events.

A trajectory with a gripper channel is refused before any arm motion if no adapter is supplied or it lacks `follow()`/`stop()`. It may be combined with discrete events; the adapter then needs `grasp`/`release`/`stop` as well. `PlaybackStats.gripper_frames` reports how many `follow()` commands were sent. The CLI has no adapter, so it refuses these trajectories too.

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
- Playback must keep resending `joint_follow`; stopping without a hold drops the firmware into fail-soft after 0.1 s. By default the player keeps streaming a zero-velocity follow hold at the end; `--hold-mode move` instead attempts a final hold move, including on Ctrl+C (`--no-hold` disables it, and no hold is possible if playback fails before the first command). No hold is attempted after a fault or a failed gripper action.
- The follow hold (and the move-mode settle) is only sent after a clean pass with `hold=True`. Interrupting the stream skips it and still issues the safety hold move; interrupting a follow hold just ends it. During a gripper event the arm keeps receiving zero-velocity hold frames at the streaming rate, so the firmware never times out of joint-follow.
- A finite follow hold is not a sustained hold: when playback returns, the firmware falls back to its fail-soft position hold and the arm can sag under gravity. API callers who need the servo hold to continue indefinitely pass `hold_s=None` and stop it through `stop_event`, or keep resending `joint_follow` themselves; hosts that command a firmware `movej` after playback should expect a one-off mode-switch offset (MIT_ALL→MOVE_J).
- A continuous gripper stream is stopped on every abort, fault and stop, but not on a clean completion — the host decides what the gripper should do after playback.
- The firmware clamps `joint_follow` targets to the soft limits and slews them with its own joint-follow speed table; `dq` is a velocity reference, not a rate limit. Accelerated playback (`speed > 1`) is preflighted against that table so the streamed reference stays trackable (see Accelerated playback).
- Set the mounting vector to match the physical installation. A wrong gravity vector makes `joint_follow` compensation push the arm the wrong way; the value stays in RAM until power-off or another tool changes it.
- Check the workspace before playback: the approach to the first sample and the final hold are real motions.

## Trajectory format

JSON Lines: one metadata object, one object per joint sample, then optional gripper-event and gripper-channel objects.

```json
{"type": "meta", "format": "litearm-tool-trajectory", "version": 3, "n_joints": 7, "rate_hz": 100.0, "source": "zero_g", "created": "...", "firmware": "Litearm..."}
{"type": "sample", "t": 0.0, "q": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "dq": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
{"type": "event", "sampleIndex": 120, "action": "grasp", "forceN": 15.0}
{"type": "event", "sampleIndex": 480, "action": "release"}
{"type": "gripper", "t": 0.0, "openingMm": 5.0, "forceN": 0.2}
{"type": "gripper", "t": 0.01, "openingMm": 6.4, "forceN": 0.3}
```

Times are seconds relative to the first sample; `q` is radians and `dq` radians per second. `sampleIndex` is a 0-based index into the samples. `grasp` requires `forceN` within 0..40 N (0 = plain close); `release` must omit it. Events are stable-sorted by sample index and capped at 1000.

`type: "gripper"` rows form the continuous channel: `t` is on the same trajectory clock, `openingMm` is the gripper opening in millimetres (>= 0), and `forceN` is an optional measured force in newtons (>= 0). Times must be finite, strictly increasing and inside the joint-sample time range; force may be omitted (`null`). Rows are written after the samples and events, but the reader accepts them in any order.

Version 1 files contain samples only; version 2 adds events; version 3 adds the continuous channel. Files are written with the lowest version that represents their contents, so trajectories without gripper data are byte-for-byte unchanged and older readers reject newer files cleanly. If samples are trimmed, edited or resampled, rebuild the events and revalidate them with `validate_events()` — the format stores event indices, not times. The gripper channel stores times, so it stays aligned, but samples outside the new duration must be trimmed and revalidated with `validate_gripper_samples()`.

## Documentation

- [Documentation index](docs/index.md)
- [Architecture](docs/architecture.md)
- [Setup](docs/setup.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
