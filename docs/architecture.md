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
| `trajectory.py` | `Sample`/`Trajectory`/`GripperEvent` model, event validation, JSON Lines v1/v2 persistence, interpolation | stdlib only |
| `mounting.py` | Gravity-vector presets, validation, XDG config persistence, `set_gravity_vector` application | stdlib only |
| `recording.py` | Fixed-rate `get_state(refresh=True)` sampling, zero-g session, enable bookkeeping | an `Arm`-compatible object |
| `playback.py` | Tick-indexed resampling, `joint_follow` streaming, gripper event sequencing, settle window, approach and final hold | an `Arm`-compatible object and an optional duck-typed gripper adapter |
| `cli.py` | `record` / `play` / `info` / `mount` commands, lazy SDK import | trajectory, mounting, recording, playback |

The `Arm`-compatible object is duck-typed (see `tests/_fakes.py`), so the core
modules import no hardware SDK and the tests run without a robot.

## Data flow

0. **Mounting**: CLI/config/API gravity vector → `Arm.set_gravity_vector()` →
   firmware gravity feed-forward (RAM only, never flash).
1. **Record**: `Arm.get_state(refresh=True)` → `RobotState.q/dq` plus the `Msg`
   timestamp → `Trajectory` samples with times relative to the first sample →
   JSON Lines file. Hosts attach gripper events captured alongside the
   recording with `Trajectory.with_events()`.
2. **Play**: JSON Lines → `Trajectory.sample_at(t)` (linear interpolation) →
   `Arm.joint_follow(q, dq·speed, kp, kd)` at `rate_hz` → firmware servo loop.
   The firmware computes gravity/limit feed-forward and slews the reference.
   At an event tick the engine streams the current interpolated pose with zero
   velocity while the injected gripper adapter runs the action, then resumes.
   After a clean pass it streams the last reference for `settle_s` before the
   final hold move, avoiding a reference/velocity/gain step at hand-off. A
   fault aborts without the hold.

The playback sample phase is driven by the tick index, not by wall-clock time,
so scheduling jitter cannot drop the final trajectory sample; the wall clock
only paces the ticks. Event and settle frames pause the arm path without
becoming tick debt.

## Boundaries

- This repository holds trajectory recording and playback logic.
- Robot transport and hardware control stay in `litearm-python` (v2.5+ for
  `Arm.joint_follow`).
- Gripper protocol wiring stays in the host. The playback engine only calls the
  injected adapter's `grasp`/`release`/`stop`/`check_ready` hooks.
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
- The settle window keeps the last reference and zero velocity streaming before
  the hold move, so the firmware does not see a reference/velocity/gain step
  when it leaves joint-follow.
- Gripper events are part of the trajectory model and stored in format version
  2; event-free trajectories keep writing version 1 so existing files and
  older readers are unaffected. Actions are executed in a worker thread with a
  timeout, and `stop()` is called on abort so a slow gripper cannot block a
  stop request.
- The SDK is imported lazily by the CLI; `record` only needs `zero_g` /
  `get_state`, while `play` checks for `joint_follow` and reports the version
  requirement.
- Mounting is a base-frame gravity vector stored in RAM (never flash) and
  persisted as a small XDG config (`LITEARM_TOOL_TRAJECTORY_CONFIG` overrides
  the path); the built-in default is upright, CLI flags override it per run,
  and `--no-mount` opts out entirely.
