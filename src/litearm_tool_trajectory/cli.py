"""Command-line interface: ``litearm-tool-trajectory record | play | info``."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Sequence

from .mounting import (
    MOUNT_PRESETS,
    MountingError,
    clear_config,
    config_path,
    format_gravity,
    gravity_for_mount,
    load_config_gravity,
    parse_gravity,
    save_config_gravity,
)
from .playback import (
    DEFAULT_HOLD_MODE,
    DEFAULT_HOLD_S,
    DEFAULT_SETTLE_S,
    HOLD_MODES,
    MIN_STREAM_RATE_HZ,
    PlaybackError,
    play,
)
from .recording import RecordingError, record
from .trajectory import Trajectory, TrajectoryFormatError

_INSTALL_HINT = (
    '  pip install "litearm-python @ git+'
    'https://github.com/nexform-tech/litearm-python"'
)


def _import_sdk(*, require_joint_follow: bool):
    try:
        import litearm
    except ImportError:
        raise SystemExit(
            "litearm SDK not found. Install litearm-python v2.5 or newer:\n"
            + _INSTALL_HINT) from None
    if require_joint_follow and not hasattr(litearm.Arm, "joint_follow"):
        raise SystemExit(
            f"installed litearm {getattr(litearm, '__version__', '?')} has no "
            "Arm.joint_follow; install v2.5 or newer:\n" + _INSTALL_HINT)
    return litearm


def _open_arm(port: str | None, *, require_joint_follow: bool):
    litearm = _import_sdk(require_joint_follow=require_joint_follow)
    arm = litearm.Arm()
    arm.connect(port)
    return arm


def _positive_float(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a number: {text!r}") from None
    if not value > 0.0:
        raise argparse.ArgumentTypeError("must be positive")
    return value


def _non_negative_float(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a number: {text!r}") from None
    if not (math.isfinite(value) and value >= 0.0):
        raise argparse.ArgumentTypeError("must be zero or positive")
    return value


def _stream_rate(text: str) -> float:
    value = _positive_float(text)
    if value < MIN_STREAM_RATE_HZ:
        raise argparse.ArgumentTypeError(
            f"must be at least {MIN_STREAM_RATE_HZ:g} Hz "
            f"(joint_follow 0.1 s watchdog)")
    return value


def _float_list(text: str) -> list[float]:
    parts = text.replace(",", " ").split()
    try:
        return [float(p) for p in parts]
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"not a number list: {text!r}") from None


def _positive_float_list(text: str) -> list[float]:
    values = _float_list(text)
    if not values or not all(math.isfinite(v) and v > 0.0 for v in values):
        raise argparse.ArgumentTypeError(
            f"must be positive numbers: {text!r}")
    return values


def _mount_preset(text: str) -> tuple[float, float, float]:
    try:
        return gravity_for_mount(text)
    except MountingError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None


def _gravity_vector(text: str) -> tuple[float, float, float]:
    try:
        return parse_gravity(text)
    except MountingError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None


def _resolve_gravity(args: argparse.Namespace) -> tuple[float, float, float] | None:
    """CLI override, else the configured mount, else upright; ``--no-mount`` skips."""
    if args.no_mount:
        return None
    if args.mount is not None:
        return args.mount
    if args.gravity is not None:
        return args.gravity
    configured = load_config_gravity()
    return MOUNT_PRESETS["upright"] if configured is None else configured


def _add_mount_args(parser: argparse.ArgumentParser) -> None:
    group = parser.add_mutually_exclusive_group()
    presets = ",".join(sorted(MOUNT_PRESETS))
    group.add_argument(
        "--mount", type=_mount_preset, metavar="{" + presets + "}",
        help=f"mounting preset ({presets}); written to the firmware, RAM only")
    group.add_argument(
        "--gravity", type=_gravity_vector, metavar="GX,GY,GZ",
        help="base-frame gravity vector for an arbitrary mounting")
    group.add_argument(
        "--no-mount", action="store_true",
        help="ignore the configured default mounting")


def _print_trajectory(trajectory: Trajectory) -> None:
    measured = trajectory.measured_rate_hz
    rate = f", recorded at {trajectory.rate_hz:g} Hz" if trajectory.rate_hz else ""
    print(f"trajectory: {len(trajectory.samples)} samples, "
          f"{trajectory.duration:.3f} s, {trajectory.n_joints} joints")
    print(f"  source: {trajectory.source}{rate}")
    if measured is not None:
        print(f"  measured rate: {measured:.1f} Hz")
    if trajectory.created:
        print(f"  created: {trajectory.created}")
    if trajectory.firmware:
        print(f"  firmware: {trajectory.firmware}")
    if trajectory.events:
        print(f"  events: {len(trajectory.events)}")
    if trajectory.gripper_samples:
        openings = [s.opening_mm for s in trajectory.gripper_samples]
        print(f"  gripper samples: {len(trajectory.gripper_samples)} "
              f"(opening {min(openings):.1f}-{max(openings):.1f} mm)")


def _cmd_record(args: argparse.Namespace) -> int:
    gravity = _resolve_gravity(args)
    arm = _open_arm(args.port, require_joint_follow=False)
    try:
        firmware = getattr(arm, "firmware", None)
        print(f"connected: {firmware or 'unknown firmware'}", file=sys.stderr)
        if gravity is not None:
            print(f"mount gravity: {format_gravity(gravity)} (RAM only)",
                  file=sys.stderr)
        if args.no_zero_g:
            print("recording joint states; press Ctrl+C to stop", file=sys.stderr)
        elif args.duration is None:
            print("zero-gravity hand-guiding: drag the arm; "
                  "press Ctrl+C to stop", file=sys.stderr)
        else:
            print("zero-gravity hand-guiding: drag the arm", file=sys.stderr)
        try:
            trajectory = record(
                arm,
                rate_hz=args.rate,
                zero_g=not args.no_zero_g,
                duration=args.duration,
                frame_timeout=args.frame_timeout,
                disable_after=args.disable_after,
                gravity=gravity,
            )
        except RecordingError as exc:
            if exc.trajectory is not None:
                try:
                    exc.trajectory.save(args.out)
                except Exception as save_exc:  # noqa: BLE001 - keep the cause
                    print(f"warning: could not save the partial recording: "
                          f"{save_exc}", file=sys.stderr)
                else:
                    print(f"partial recording saved: {args.out} "
                          f"({len(exc.trajectory.samples)} samples)",
                          file=sys.stderr)
            raise
    finally:
        arm.close()
    trajectory.save(args.out)
    _print_trajectory(trajectory)
    print(f"saved: {args.out}")
    return 0


def _cmd_play(args: argparse.Namespace) -> int:
    trajectory = Trajectory.load(args.trajectory)
    _print_trajectory(trajectory)
    gravity = _resolve_gravity(args)
    arm = _open_arm(args.port, require_joint_follow=True)
    try:
        if gravity is not None:
            print(f"mount gravity: {format_gravity(gravity)} (RAM only)",
                  file=sys.stderr)
        stats = play(
            arm,
            trajectory,
            rate_hz=args.rate,
            speed=args.speed,
            kp=args.kp,
            kd=args.kd,
            approach=not args.no_approach,
            approach_speed=args.approach_speed,
            loops=args.loops,
            hold=not args.no_hold,
            hold_speed=args.hold_speed,
            settle_s=args.settle,
            hold_mode=args.hold_mode,
            hold_s=args.hold_s,
            disable_after=args.disable_after,
            gravity=gravity,
            max_joint_speed=args.max_joint_speed,
            clamp_speed=args.clamp_speed,
        )
    finally:
        arm.close()
    status = "interrupted" if stats.interrupted else "done"
    print(f"{status}: {stats.frames} frames in {stats.elapsed_s:.2f} s "
          f"(late ticks: {stats.late_ticks})")
    if stats.effective_speed != args.speed:
        print(f"speed clamped: {args.speed:.10g}x -> "
              f"{stats.effective_speed:.10g}x")
    return 0


def _cmd_info(args: argparse.Namespace) -> int:
    _print_trajectory(Trajectory.load(args.trajectory))
    return 0


def _cmd_mount(args: argparse.Namespace) -> int:
    if args.mount_command == "show":
        gravity = load_config_gravity()
        if gravity is None:
            print(f"mount gravity: "
                  f"{format_gravity(MOUNT_PRESETS['upright'])}  "
                  f"[built-in default: upright]")
        else:
            print(f"mount gravity: {format_gravity(gravity)}  "
                  f"[{config_path()}]")
        return 0
    if args.mount_command == "set":
        try:
            gravity = gravity_for_mount(args.value)
        except MountingError as preset_exc:
            try:
                gravity = parse_gravity(args.value)
            except MountingError:
                raise preset_exc from None
        path = save_config_gravity(gravity)
        print(f"default mount saved: gravity={format_gravity(gravity)} -> {path}")
        return 0
    removed = clear_config()
    print("default mount cleared; falling back to upright"
          if removed else "no configured mount; already using upright")
    return 0


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="litearm-tool-trajectory",
        description="Record and replay LiteArm joint trajectories "
                    "through the firmware joint-follow loop.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    rec = sub.add_parser(
        "record", help="record joint states (zero-gravity hand-guiding by default)")
    rec.add_argument("--out", required=True, type=Path,
                     help="output trajectory file (JSON Lines)")
    rec.add_argument("--port", default=None,
                     help="serial port; default: auto-detect VID:PID 1d50:606f")
    rec.add_argument("--rate", type=_positive_float, default=100.0,
                     help="sampling rate in Hz (default: 100; the state stream is 100 Hz)")
    rec.add_argument("--duration", type=_positive_float, default=None,
                     help="stop after this many seconds (default: Ctrl+C)")
    rec.add_argument("--frame-timeout", type=_positive_float, default=0.5,
                     help="timeout for each new state frame (default: 0.5 s)")
    rec.add_argument("--no-zero-g", action="store_true",
                     help="do not enter zero-gravity hand-guiding")
    rec.add_argument("--disable-after", action="store_true",
                     help="disable the arm afterwards if this tool enabled it")
    _add_mount_args(rec)
    rec.set_defaults(func=_cmd_record)

    ply = sub.add_parser("play", help="replay a trajectory with joint_follow")
    ply.add_argument("trajectory", type=Path, help="trajectory file to play")
    ply.add_argument("--port", default=None,
                     help="serial port; default: auto-detect VID:PID 1d50:606f")
    ply.add_argument("--rate", type=_stream_rate, default=100.0,
                     help="streaming rate in Hz (default: 100, minimum: 10)")
    ply.add_argument("--speed", type=_positive_float, default=1.0,
                     help="playback speed factor (default: 1.0); speeds "
                          "above 1 are preflighted against the joint-follow "
                          "speed limit")
    ply.add_argument("--max-joint-speed", type=_positive_float_list,
                     default=None, metavar="V[,V...]",
                     help="per-joint joint-follow speed limit in rad/s used "
                          "to preflight --speed > 1 (scalar or comma list; "
                          "default: the 7-joint LiteArm firmware table; "
                          "other joint counts need this to be preflighted)")
    ply.add_argument("--clamp-speed", action="store_true",
                     help="when --speed exceeds the joint-follow limit, play "
                          "at the fastest trackable speed instead of failing "
                          "(never below 1x)")
    ply.add_argument("--kp", type=_float_list, default=[30.0],
                     help="joint-follow position gain, scalar or comma list "
                          "(default: 30)")
    ply.add_argument("--kd", type=_float_list, default=[1.0],
                     help="joint-follow damping gain, scalar or comma list "
                          "(default: 1.0)")
    ply.add_argument("--loops", type=int, default=1,
                     help="number of playback passes (default: 1)")
    ply.add_argument("--no-approach", action="store_true",
                     help="skip the movej_sync to the first sample")
    ply.add_argument("--approach-speed", type=float, default=0.5,
                     help="speed argument (0..1) for the approach move "
                          "(default: 0.5)")
    ply.add_argument("--no-hold", action="store_true",
                     help="do not command a final hold move")
    ply.add_argument("--hold-speed", type=float, default=0.3,
                     help="speed argument (0..1) for the final hold move "
                          "(default: 0.3)")
    ply.add_argument("--settle", type=_non_negative_float,
                     default=DEFAULT_SETTLE_S,
                     help="seconds to keep streaming the last reference before "
                          f"the hold move (default: {DEFAULT_SETTLE_S:g}; "
                          "0 disables; move mode only)")
    ply.add_argument("--hold-mode", choices=HOLD_MODES,
                     default=DEFAULT_HOLD_MODE,
                     help="end-of-playback strategy: 'follow' keeps streaming "
                          "zero-velocity joint_follow and skips the movej "
                          "hand-off (avoids endpoint ringing); 'move' settles "
                          "and issues a final movej hold "
                          f"(default: {DEFAULT_HOLD_MODE})")
    ply.add_argument("--hold-duration", dest="hold_s",
                     type=_non_negative_float, default=DEFAULT_HOLD_S,
                     help="seconds to hold in the default --hold-mode follow "
                          f"(default: {DEFAULT_HOLD_S:g}; 0 skips the hold; "
                          "afterwards the firmware falls back to fail-soft "
                          "and the arm may sag)")
    ply.add_argument("--disable-after", action="store_true",
                     help="disable the arm afterwards if this tool enabled it")
    _add_mount_args(ply)
    ply.set_defaults(func=_cmd_play)

    inf = sub.add_parser("info", help="show trajectory metadata")
    inf.add_argument("trajectory", type=Path, help="trajectory file")
    inf.set_defaults(func=_cmd_info)

    mnt = sub.add_parser(
        "mount", help="show or set the default mounting orientation")
    mnt_sub = mnt.add_subparsers(dest="mount_command", required=True)
    mnt_show = mnt_sub.add_parser("show", help="show the configured default")
    mnt_show.set_defaults(func=_cmd_mount)
    mnt_set = mnt_sub.add_parser(
        "set", help="save a preset or gravity vector as the default")
    mnt_set.add_argument(
        "value", help="preset (upright|inverted|ceiling) or gx,gy,gz")
    mnt_set.set_defaults(func=_cmd_mount)
    mnt_clear = mnt_sub.add_parser("clear", help="remove the default")
    mnt_clear.set_defaults(func=_cmd_mount)

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130
    except (TrajectoryFormatError, RecordingError, PlaybackError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    except Exception as exc:  # noqa: BLE001 - CLI boundary
        print(f"error: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
