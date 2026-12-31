import argparse

import pytest

import litearm_tool_trajectory.cli as cli_mod
from litearm_tool_trajectory.cli import (
    _build_parser,
    _non_negative_float,
    _stream_rate,
    main,
)
from litearm_tool_trajectory.mounting import (
    load_config_gravity,
    save_config_gravity,
)
from litearm_tool_trajectory.playback import PlaybackStats, _expand_gains
from litearm_tool_trajectory.recording import RecordingError
from litearm_tool_trajectory.trajectory import (
    GripperEvent,
    GripperSample,
    Sample,
    Trajectory,
)


def write_trajectory(tmp_path) -> str:
    trajectory = Trajectory(
        samples=[
            Sample(0.0, (0.0, 0.0), (0.0, 0.0)),
            Sample(0.5, (1.0, 1.0), (2.0, 2.0)),
            Sample(1.0, (2.0, 2.0), (4.0, 4.0)),
        ],
        n_joints=2,
        source="zero_g",
        rate_hz=100.0,
        firmware="LitearmTest1.0",
    )
    path = tmp_path / "trajectory.jsonl"
    trajectory.save(path)
    return str(path)


def test_info_prints_metadata(tmp_path, capsys) -> None:
    path = write_trajectory(tmp_path)

    assert main(["info", path]) == 0

    out = capsys.readouterr().out
    assert "3 samples" in out
    assert "2 joints" in out
    assert "source: zero_g" in out
    assert "recorded at 100 Hz" in out
    assert "LitearmTest1.0" in out


def test_info_reports_missing_file(tmp_path, capsys) -> None:
    missing = str(tmp_path / "nope.jsonl")

    assert main(["info", missing]) == 1

    err = capsys.readouterr().err
    assert "error:" in err


def test_info_reports_malformed_file(tmp_path, capsys) -> None:
    path = tmp_path / "bad.jsonl"
    path.write_text("[]\n", encoding="utf-8")

    assert main(["info", str(path)]) == 1

    assert "error:" in capsys.readouterr().err


def test_play_gain_defaults_are_broadcastable() -> None:
    args = _build_parser().parse_args(["play", "trajectory.jsonl"])

    assert args.kp == [30.0]
    assert args.kd == [1.0]
    assert _expand_gains(args.kp, 7, "kp") == [30.0] * 7
    assert _expand_gains(args.kd, 7, "kd") == [1.0] * 7


def test_play_stream_rate_enforces_watchdog() -> None:
    with pytest.raises(argparse.ArgumentTypeError):
        _stream_rate("5")
    assert _stream_rate("10") == 10.0
    assert _stream_rate("100") == 100.0


def test_play_settle_argument_accepts_zero_and_rejects_negative() -> None:
    parser = _build_parser()

    assert parser.parse_args(["play", "t.jsonl"]).settle == 0.2
    assert parser.parse_args(["play", "t.jsonl", "--settle", "0"]).settle == 0.0
    assert parser.parse_args(["play", "t.jsonl", "--settle", "0.5"]).settle == 0.5
    for bad in ("-0.1", "nan", "inf"):
        with pytest.raises(argparse.ArgumentTypeError):
            _non_negative_float(bad)


def test_play_passes_settle_to_the_engine(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv(
        "LITEARM_TOOL_TRAJECTORY_CONFIG", str(tmp_path / "missing.json"))
    path = write_trajectory(tmp_path)
    captured: dict = {}

    class DummyArm:
        def __init__(self) -> None:
            self.closed = False

        def close(self) -> None:
            self.closed = True

    arm = DummyArm()
    monkeypatch.setattr(cli_mod, "_open_arm", lambda *a, **k: arm)

    def fake_play(*args, **kwargs):
        captured.update(kwargs)
        return PlaybackStats(frames=3, late_ticks=0, elapsed_s=0.0)

    monkeypatch.setattr(cli_mod, "play", fake_play)

    assert main(["play", path, "--settle", "0.7"]) == 0

    assert captured["settle_s"] == 0.7
    assert arm.closed is True


def test_info_reports_event_count(tmp_path, capsys) -> None:
    trajectory = Trajectory(
        samples=[
            Sample(0.0, (0.0, 0.0), (0.0, 0.0)),
            Sample(0.1, (1.0, 1.0), (0.0, 0.0)),
        ],
        n_joints=2,
        events=[GripperEvent(0, "grasp", 5.0),
                GripperEvent(1, "release")],
    )
    path = tmp_path / "events.jsonl"
    trajectory.save(path)

    assert main(["info", str(path)]) == 0

    assert "events: 2" in capsys.readouterr().out


def test_info_reports_the_gripper_channel(tmp_path, capsys) -> None:
    trajectory = Trajectory(
        samples=[
            Sample(0.0, (0.0, 0.0), (0.0, 0.0)),
            Sample(0.1, (1.0, 1.0), (0.0, 0.0)),
        ],
        n_joints=2,
        gripper_samples=[
            GripperSample(0.0, 10.0),
            GripperSample(0.05, 20.0),
            GripperSample(0.1, 30.0),
        ],
    )
    path = tmp_path / "channel.jsonl"
    trajectory.save(path)

    assert main(["info", str(path)]) == 0

    out = capsys.readouterr().out
    assert "gripper samples: 3" in out
    assert "opening 10.0-30.0 mm" in out


def test_play_hold_defaults_and_choices() -> None:
    parser = _build_parser()

    args = parser.parse_args(["play", "t.jsonl"])
    assert args.hold_mode == "follow"
    assert args.hold_s == 1.0

    args = parser.parse_args(
        ["play", "t.jsonl", "--hold-mode", "move", "--hold-duration", "0.5"])
    assert args.hold_mode == "move"
    assert args.hold_s == 0.5

    with pytest.raises(SystemExit):
        parser.parse_args(["play", "t.jsonl", "--hold-mode", "bogus"])
    with pytest.raises(SystemExit):
        parser.parse_args(
            ["play", "t.jsonl", "--hold-mode", "follow",
             "--hold-duration", "-1"])


def test_play_passes_hold_mode_and_duration_to_the_engine(
        tmp_path, monkeypatch) -> None:
    monkeypatch.setenv(
        "LITEARM_TOOL_TRAJECTORY_CONFIG", str(tmp_path / "missing.json"))
    path = write_trajectory(tmp_path)
    captured: dict = {}

    class DummyArm:
        def close(self) -> None:
            pass

    monkeypatch.setattr(cli_mod, "_open_arm", lambda *a, **k: DummyArm())

    def fake_play(*args, **kwargs):
        captured.update(kwargs)
        return PlaybackStats(frames=3, late_ticks=0, elapsed_s=0.0)

    monkeypatch.setattr(cli_mod, "play", fake_play)

    assert main([
        "play", path, "--hold-mode", "follow", "--hold-duration", "0.7",
    ]) == 0

    assert captured["hold_mode"] == "follow"
    assert captured["hold_s"] == 0.7


def test_play_speed_limit_arguments_parse() -> None:
    parser = _build_parser()

    args = parser.parse_args(["play", "t.jsonl"])
    assert args.max_joint_speed is None
    assert args.clamp_speed is False

    args = parser.parse_args([
        "play", "t.jsonl", "--speed", "2", "--max-joint-speed", "4,5.5",
        "--clamp-speed",
    ])
    assert args.speed == 2.0
    assert args.max_joint_speed == [4.0, 5.5]
    assert args.clamp_speed is True

    for bad in ("0", "-1", "nan", "inf", "1,x", "", ","):
        with pytest.raises(SystemExit):
            parser.parse_args(["play", "t.jsonl", "--max-joint-speed", bad])


def test_play_passes_speed_limits_to_the_engine(
        tmp_path, monkeypatch, capsys) -> None:
    monkeypatch.setenv(
        "LITEARM_TOOL_TRAJECTORY_CONFIG", str(tmp_path / "missing.json"))
    path = write_trajectory(tmp_path)
    captured: dict = {}

    class DummyArm:
        def close(self) -> None:
            pass

    monkeypatch.setattr(cli_mod, "_open_arm", lambda *a, **k: DummyArm())

    def fake_play(*args, **kwargs):
        captured.update(kwargs)
        return PlaybackStats(frames=3, late_ticks=0, elapsed_s=0.0,
                             effective_speed=1.5)

    monkeypatch.setattr(cli_mod, "play", fake_play)

    assert main([
        "play", path, "--speed", "2", "--max-joint-speed", "8,8",
        "--clamp-speed",
    ]) == 0

    assert captured["speed"] == 2.0
    assert captured["max_joint_speed"] == [8.0, 8.0]
    assert captured["clamp_speed"] is True
    assert "speed clamped: 2x -> 1.5x" in capsys.readouterr().out


def test_mount_arguments_parse_and_are_mutually_exclusive() -> None:
    parser = _build_parser()

    rec = parser.parse_args(["record", "--out", "t.jsonl", "--mount", "upright"])
    assert rec.mount == (0.0, 0.0, -9.81)
    assert rec.gravity is None

    ply = parser.parse_args(["play", "t.jsonl", "--gravity", "0,-9.81,0"])
    assert ply.gravity == (0.0, -9.81, 0.0)

    with pytest.raises(SystemExit):
        parser.parse_args(
            ["record", "--out", "t.jsonl", "--mount", "upright", "--no-mount"])


def test_mount_config_roundtrip(tmp_path, capsys, monkeypatch) -> None:
    cfg = tmp_path / "config.json"
    monkeypatch.setenv("LITEARM_TOOL_TRAJECTORY_CONFIG", str(cfg))

    assert main(["mount", "set", "0,-9.81,0"]) == 0
    assert cfg.exists()
    assert "default mount saved" in capsys.readouterr().out

    assert main(["mount", "show"]) == 0
    assert "-9.81" in capsys.readouterr().out

    assert main(["mount", "clear"]) == 0
    assert not cfg.exists()
    assert main(["mount", "show"]) == 0
    assert "(0, 0, -9.81)" in capsys.readouterr().out


def test_mount_show_defaults_to_upright(tmp_path, capsys, monkeypatch) -> None:
    monkeypatch.setenv(
        "LITEARM_TOOL_TRAJECTORY_CONFIG", str(tmp_path / "missing.json"))

    assert main(["mount", "show"]) == 0

    out = capsys.readouterr().out
    assert "(0, 0, -9.81)" in out
    assert "upright" in out


def test_mount_set_accepts_preset(tmp_path, monkeypatch) -> None:
    cfg = tmp_path / "config.json"
    monkeypatch.setenv("LITEARM_TOOL_TRAJECTORY_CONFIG", str(cfg))

    assert main(["mount", "set", "upright"]) == 0

    assert load_config_gravity(cfg) == (0.0, 0.0, -9.81)


def test_mount_set_rejects_unknown_name(tmp_path, capsys, monkeypatch) -> None:
    cfg = tmp_path / "config.json"
    monkeypatch.setenv("LITEARM_TOOL_TRAJECTORY_CONFIG", str(cfg))

    assert main(["mount", "set", "sideways"]) == 1

    assert "unknown mount" in capsys.readouterr().err
    assert not cfg.exists()


def test_record_uses_configured_mount(tmp_path, monkeypatch) -> None:
    cfg = tmp_path / "config.json"
    save_config_gravity((0.0, -9.81, 0.0), cfg)
    monkeypatch.setenv("LITEARM_TOOL_TRAJECTORY_CONFIG", str(cfg))
    captured: dict = {}

    class DummyArm:
        firmware = "LitearmTest"

        def close(self) -> None:
            pass

    monkeypatch.setattr(cli_mod, "_open_arm", lambda *a, **k: DummyArm())

    def fake_record(*args, **kwargs):
        captured.update(kwargs)
        raise RecordingError("stop")

    monkeypatch.setattr(cli_mod, "record", fake_record)
    out = str(tmp_path / "t.jsonl")

    assert main(["record", "--out", out]) == 1
    assert captured["gravity"] == (0.0, -9.81, 0.0)

    assert main(["record", "--out", out, "--no-mount"]) == 1
    assert captured["gravity"] is None

    assert main(["record", "--out", out, "--mount", "inverted"]) == 1
    assert captured["gravity"] == (0.0, 0.0, 9.81)


def test_record_defaults_to_upright_mount(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv(
        "LITEARM_TOOL_TRAJECTORY_CONFIG", str(tmp_path / "missing.json"))
    captured: dict = {}

    class DummyArm:
        firmware = "LitearmTest"

        def close(self) -> None:
            pass

    monkeypatch.setattr(cli_mod, "_open_arm", lambda *a, **k: DummyArm())

    def fake_record(*args, **kwargs):
        captured.update(kwargs)
        raise RecordingError("stop")

    monkeypatch.setattr(cli_mod, "record", fake_record)

    assert main(["record", "--out", str(tmp_path / "t.jsonl")]) == 1
    assert captured["gravity"] == (0.0, 0.0, -9.81)


def test_record_saves_partial_trajectory_on_error(tmp_path, capsys, monkeypatch) -> None:
    trajectory = Trajectory(
        samples=[Sample(0.0, (0.0, 0.0), (0.0, 0.0))], n_joints=2)

    class DummyArm:
        firmware = "LitearmTest"

        def close(self) -> None:
            pass

    monkeypatch.setattr(cli_mod, "_open_arm", lambda *a, **k: DummyArm())

    def fail_record(*args, **kwargs):
        raise RecordingError("boom", trajectory=trajectory)

    monkeypatch.setattr(cli_mod, "record", fail_record)
    out = tmp_path / "partial.jsonl"

    assert main(["record", "--out", str(out)]) == 1

    assert out.exists()
    assert "partial recording saved" in capsys.readouterr().err
