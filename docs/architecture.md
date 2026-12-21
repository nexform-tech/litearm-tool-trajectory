English | [简体中文](architecture.zh-CN.md)

This document describes the architecture of litearm-tool-trajectory for developers extending it.

# Architecture

## Context

The repository records LiteArm joint trajectories and plays them back. Recording
samples the SDK's 100 Hz passive state stream (optionally inside the firmware
zero-gravity hand-guiding mode). Playback resamples the stored trajectory and
streams it to the firmware joint-follow servo loop.

## Components

| Component | Responsibility | Depends on |
|---|---|---|
| `trajectory.py` | `Sample`/`Trajectory` model, JSON Lines persistence, interpolation | stdlib only |
| `mounting.py` | Gravity-vector presets, validation, XDG config persistence, `set_gravity_vector` application | stdlib only |
| `recording.py` | Fixed-rate `get_state(refresh=True)` sampling, zero-g session, enable bookkeeping, `on_sample`/`max_samples` | an `Arm`-compatible object |
| `playback.py` | Tick-indexed resampling, `joint_follow` streaming, approach and final hold, progress/structured errors, move timeouts and residual tolerance | an `Arm`-compatible object |
| `cli.py` | `record` / `play` / `info` / `mount` commands, lazy SDK import | trajectory, mounting, recording, playback |

The `Arm`-compatible object is duck-typed (see `tests/_fakes.py`), so the core
modules import no hardware SDK and the tests run without a robot.

## Data flow

0. **Mounting**: CLI/config/API gravity vector → `Arm.set_gravity_vector()` →
   firmware gravity feed-forward (RAM only, never flash).
1. **Record**: `Arm.get_state(refresh=True)` → `RobotState.q/dq` plus the `Msg`
   timestamp → `Trajectory` samples with times relative to the first sample →
   JSON Lines file.
2. **Play**: JSON Lines → `Trajectory.sample_at(t)` (linear interpolation) →
   `Arm.joint_follow(q, dq·speed, kp, kd)` at `rate_hz` → firmware servo loop.
   The firmware computes gravity/limit feed-forward and slews the reference.
   Embedders can inject cached state (`get_state`), receive `PlaybackProgress`
   callbacks, and rely on `PlaybackError` carrying `stage`/sample position.

The playback sample phase is driven by the tick index, not by wall-clock time,
so scheduling jitter cannot drop the final trajectory sample; the wall clock
only paces the ticks.

## Boundaries

- This repository holds trajectory recording and playback logic.
- Robot transport and hardware control stay in `litearm-python` (v2.5+ for
  `Arm.joint_follow`).
- Topic and camera capture into MCAP or LeRobot datasets stays in
  `litearm-tool-record`.

## Decisions

- Python package with a `src/` layout, so editable installs do not pick up
  unrelated working-directory modules.
- JSON Lines storage: streaming-friendly, human-readable, and writable without
  third-party dependencies.
- Playback uses the firmware joint-follow loop instead of PC-side control, so
  gravity compensation, soft-limit clamping and reference slewing stay in the
  firmware.
- The SDK is imported lazily by the CLI; `record` only needs `zero_g` /
  `get_state`, while `play` checks for `joint_follow` and reports the version
  requirement.
- Approach and hold moves set `arm.move_timeout` from the travel distance under
  the SDK motion lock and tolerate a small steady-state residual after a
  timeout; a failed stream or fault never sends the hold move.
- The library is embedded by applications such as litearm-studio: playback and
  recording progress, structured errors and recording callbacks are part of the
  public API, not the CLI.
- Mounting is a base-frame gravity vector stored in RAM (never flash) and
  persisted as a small XDG config (`LITEARM_TOOL_TRAJECTORY_CONFIG` overrides
  the path); the built-in default is upright, CLI flags override it per run,
  and `--no-mount` opts out entirely.
