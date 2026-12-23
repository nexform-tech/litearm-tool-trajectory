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
| `trajectory.py` | `Sample`/`Trajectory`/`GripperEvent`/`GripperSample` model, event and continuous-channel validation, JSON Lines v1/v2/v3 persistence, interpolation | stdlib only |
| `mounting.py` | Gravity-vector presets, validation, XDG config persistence, `set_gravity_vector` application | stdlib only |
| `recording.py` | Fixed-rate `get_state(refresh=True)` sampling, zero-g session, enable bookkeeping, per-sample callback for host channels | an `Arm`-compatible object |
| `playback.py` | Tick-indexed resampling, `joint_follow` streaming, gripper event sequencing, continuous gripper `follow()` streaming, settle or follow-hold, approach and final hold | an `Arm`-compatible object and an optional duck-typed gripper adapter |
| `cli.py` | `record` / `play` / `info` / `mount` commands, lazy SDK import | trajectory, mounting, recording, playback |

The `Arm`-compatible object is duck-typed (see `tests/_fakes.py`), so the core
modules import no hardware SDK and the tests run without a robot.

## Data flow

0. **Mounting**: CLI/config/API gravity vector → `Arm.set_gravity_vector()` →
   firmware gravity feed-forward (RAM only, never flash).
1. **Record**: `Arm.get_state(refresh=True)` → `RobotState.q/dq` plus the `Msg`
   timestamp → `Trajectory` samples with times relative to the first sample →
   JSON Lines file. The optional `on_sample` callback runs inline for every
   captured sample, so hosts can latch gripper opening/force telemetry onto the
   same timestamps. Hosts attach gripper events with `Trajectory.with_events()`
   and the continuous channel with `Trajectory.with_gripper_samples()`.
2. **Play**: JSON Lines → `Trajectory.sample_at(t)` (linear interpolation) →
   `Arm.joint_follow(q, dq·speed, kp, kd)` at `rate_hz` → firmware servo loop.
   The firmware computes gravity/limit feed-forward and slews the reference.
   At an event tick the engine streams the current interpolated pose with zero
   velocity while the injected gripper adapter runs the action, then resumes.
   When the trajectory carries a gripper channel, the engine streams
   `gripper.follow(opening·(t), rate_mm_s=...)` on the same trajectory clock in
   every phase: the blocking approach move runs in a worker thread while the
   channel keeps sending the first opening, and the stream continues on every
   tick, event hold frame, settle and hold.
   After a clean pass, `hold_mode="move"` streams the last reference for
   `settle_s` and then issues the final hold move, avoiding a
   reference/velocity/gain step at hand-off. `hold_mode="follow"` instead
   keeps streaming zero-velocity `joint_follow` frames for `hold_s` seconds
   and skips the movej hand-off, which avoids the firmware movej endpoint
   ringing under gravity (issue #7). A fault aborts without the hold; a
   continuous gripper stream is stopped on every abort/fault/stop.

The playback sample phase is driven by the tick index, not by wall-clock time,
so scheduling jitter cannot drop the final trajectory sample; the wall clock
only paces the ticks. Event pauses and end-of-playback settle/hold frames do
not become tick debt.

## Boundaries

- This repository holds trajectory recording and playback logic.
- Robot transport and hardware control stay in `litearm-python` (v2.5+ for
  `Arm.joint_follow`).
- Gripper protocol wiring stays in the host. The playback engine only calls the
  injected adapter's `grasp`/`release`/`stop`/`check_ready` hooks for events and
  `follow`/`stop`/`check_ready` for the continuous channel.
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
  when it leaves joint-follow. `hold_mode="follow"` extends that idea into the
  hand-off itself: the arm never leaves joint-follow during a completed pass,
  so the firmware movej endpoint (which rings under gravity even after a long
  settle) is not exercised. Interrupting a stream still gets the safety hold
  move; interrupting a follow hold does not.
- Gripper events are stored in format version 2 and the continuous channel in
  version 3; files keep the lowest version that represents their contents, so
  existing v1/v2 files and older readers are unaffected. Continuous samples
  carry absolute times on the trajectory clock (not indices) and must be
  strictly increasing, so trimming joint samples cannot silently misalign the
  channel. Actions are executed in a worker thread with a timeout, and
  `stop()` is called on abort so a slow gripper cannot block a stop request.
  One adapter serves both features; `stop()` should be idempotent because a
  combined event + channel abort may call it more than once.
- The SDK is imported lazily by the CLI; `record` only needs `zero_g` /
  `get_state`, while `play` checks for `joint_follow` and reports the version
  requirement.
- Mounting is a base-frame gravity vector stored in RAM (never flash) and
  persisted as a small XDG config (`LITEARM_TOOL_TRAJECTORY_CONFIG` overrides
  the path); the built-in default is upright, CLI flags override it per run,
  and `--no-mount` opts out entirely.
