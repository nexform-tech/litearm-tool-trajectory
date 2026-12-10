import json

import pytest

from litearm_tool_trajectory.trajectory import (
    FORMAT_NAME,
    FORMAT_VERSION,
    Sample,
    Trajectory,
    TrajectoryFormatError,
)


def make_trajectory() -> Trajectory:
    return Trajectory(
        samples=[
            Sample(0.0, (0.0, 1.0), (0.0, 0.0)),
            Sample(0.5, (1.0, 2.0), (2.0, 4.0)),
            Sample(1.0, (2.0, 3.0), (4.0, 8.0)),
        ],
        n_joints=2,
        source="zero_g",
        rate_hz=100.0,
        created="2026-12-09T00:00:00+00:00",
        firmware="LitearmTest1.0",
    )


def test_save_load_roundtrip(tmp_path) -> None:
    trajectory = make_trajectory()
    path = tmp_path / "trajectory.jsonl"
    trajectory.save(path)

    loaded = Trajectory.load(path)

    assert loaded.n_joints == 2
    assert loaded.source == "zero_g"
    assert loaded.rate_hz == 100.0
    assert loaded.created == "2026-12-09T00:00:00+00:00"
    assert loaded.firmware == "LitearmTest1.0"
    assert loaded.samples == trajectory.samples
    assert loaded.duration == pytest.approx(1.0)


def test_sample_at_interpolates_and_clamps() -> None:
    trajectory = make_trajectory()

    mid = trajectory.sample_at(0.25)
    assert mid.t == pytest.approx(0.25)
    assert mid.q == pytest.approx((0.5, 1.5))
    assert mid.dq == pytest.approx((1.0, 2.0))

    assert trajectory.sample_at(-1.0) == trajectory.samples[0]
    assert trajectory.sample_at(5.0) == trajectory.samples[-1]


def test_measured_rate_hz() -> None:
    trajectory = make_trajectory()
    assert trajectory.measured_rate_hz == pytest.approx(2.0)


def test_constructor_rejects_non_increasing_times() -> None:
    with pytest.raises(TrajectoryFormatError):
        Trajectory(
            samples=[Sample(0.1, (0.0,), (0.0,)), Sample(0.1, (1.0,), (0.0,))],
            n_joints=1,
        )


def test_constructor_rejects_joint_count_mismatch() -> None:
    with pytest.raises(TrajectoryFormatError):
        Trajectory(samples=[Sample(0.0, (0.0, 1.0), (0.0,))], n_joints=2)


def test_constructor_rejects_non_finite_values() -> None:
    with pytest.raises(TrajectoryFormatError):
        Trajectory(samples=[Sample(0.0, (float("nan"),), (0.0,))], n_joints=1)


def test_load_defaults_missing_dq_to_zero(tmp_path) -> None:
    path = tmp_path / "handwritten.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": 1, "n_joints": 2}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "sample", "t": 0.0, "q": [0.1, 0.2]}) + "\n")

    loaded = Trajectory.load(path)

    assert loaded.samples[0].dq == (0.0, 0.0)


def test_load_rejects_bad_json(tmp_path) -> None:
    path = tmp_path / "bad.jsonl"
    path.write_text("{not json}\n", encoding="utf-8")
    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(path)


def test_load_rejects_missing_metadata(tmp_path) -> None:
    path = tmp_path / "no_meta.jsonl"
    path.write_text(
        json.dumps({"type": "sample", "t": 0.0, "q": [0.0], "dq": [0.0]}) + "\n",
        encoding="utf-8",
    )
    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(path)


def test_load_rejects_unknown_record_type(tmp_path) -> None:
    path = tmp_path / "unknown.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": 1, "n_joints": 1}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "bogus"}) + "\n")
    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(path)


def test_load_rejects_newer_format_version(tmp_path) -> None:
    path = tmp_path / "future.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": 99, "n_joints": 1}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "sample", "t": 0.0, "q": [0.0]}) + "\n")
    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(path)


@pytest.mark.parametrize("bad_q", ["123", {"0": 0.0, "1": 1.0}, [True]])
def test_load_rejects_non_array_or_non_numeric_q(tmp_path, bad_q) -> None:
    path = tmp_path / "bad_q.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": 1, "n_joints": 2}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "sample", "t": 0.0, "q": bad_q}) + "\n")

    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(path)


@pytest.mark.parametrize(
    "version", [None, 1.9, True, "1"], ids=["null", "fractional", "bool", "str"])
def test_load_rejects_non_integer_version(tmp_path, version) -> None:
    path = tmp_path / "bad_version.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "n_joints": 1,
            "version": version}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "sample", "t": 0.0, "q": [0.0]}) + "\n")

    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(path)


def test_load_rejects_non_numeric_rate(tmp_path) -> None:
    path = tmp_path / "bad_rate.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": 1,
            "n_joints": 1, "rate_hz": "fast"}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "sample", "t": 0.0, "q": [0.0]}) + "\n")

    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(path)


def test_constructor_validates_metadata() -> None:
    samples = [Sample(0.0, (0.0,), (0.0,))]

    with pytest.raises(TrajectoryFormatError):
        Trajectory(samples, 1, rate_hz=0.0)
    with pytest.raises(TrajectoryFormatError):
        Trajectory(samples, 1, rate_hz=float("nan"))
    with pytest.raises(TrajectoryFormatError):
        Trajectory(samples, 1, version=FORMAT_VERSION + 1)
    with pytest.raises(TrajectoryFormatError):
        Trajectory(samples, True)
