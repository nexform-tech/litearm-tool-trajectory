import argparse

import pytest

import litearm_tool_trajectory.cli as cli_mod
from litearm_tool_trajectory.cli import _build_parser, _stream_rate, main
from litearm_tool_trajectory.playback import _expand_gains
from litearm_tool_trajectory.recording import RecordingError
from litearm_tool_trajectory.trajectory import Sample, Trajectory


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
