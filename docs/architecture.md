English | [简体中文](architecture.zh-CN.md)

This document describes the architecture of litearm-tool-trajectory for developers extending it.

# Architecture

## Context

The repository records LiteArm joint trajectories and plays them back. Only the
package skeleton exists today: it exports the package version and nothing else.
Recording, storage, and playback are not implemented.

## Components

| Component | Responsibility | Depends on |
|---|---|---|
| `litearm_tool_trajectory` | Public Python package | Python 3.10+ |

## Data flow

No data path exists yet. A recorded trajectory will flow from the robot SDK into
a storage format and back to the robot on playback; both ends are undecided.

## Boundaries

- This repository holds trajectory recording and playback logic.
- Robot transport and hardware control stay in `litearm-python`.
- Topic and camera capture into MCAP or LeRobot datasets stays in
  `litearm-tool-record`.

## Decisions

- Python package with a `src/` layout, so editable installs do not pick up
  unrelated working-directory modules.
