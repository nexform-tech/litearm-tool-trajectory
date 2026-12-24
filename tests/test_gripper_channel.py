import json

import pytest

from litearm_tool_trajectory.trajectory import (
    FORMAT_NAME,
    FORMAT_VERSION,
    GripperEvent,
    GripperSample,
    Sample,
    Trajectory,
    TrajectoryFormatError,
    validate_gripper_samples,
)


def make_trajectory(gripper_samples=(), events=(), version=None) -> Trajectory:
    return Trajectory(
        samples=[
            Sample(0.0, (0.0,), (0.0,)),
            Sample(0.5, (1.0,), (2.0,)),
            Sample(1.0, (2.0,), (4.0,)),
        ],
        n_joints=1,
        version=version,
        events=events,
        gripper_samples=gripper_samples,
    )


def write_rows(tmp_path, rows, version=3):
    path = tmp_path / "handwritten.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": version,
            "n_joints": 1}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "sample", "t": 0.0, "q": [0.0]}) + "\n")
        f.write(json.dumps({"type": "sample", "t": 1.0, "q": [1.0]}) + "\n")
        for row in rows:
            f.write(json.dumps(row) + "\n")
    return path


def test_channel_selects_format_version_3() -> None:
    trajectory = make_trajectory([
        GripperSample(0.0, 5.0),
        GripperSample(1.0, 40.0),
    ])

    assert trajectory.version == 3
    assert FORMAT_VERSION == 3
    assert trajectory.gripper_samples == (
        GripperSample(0.0, 5.0), GripperSample(1.0, 40.0))


def test_events_alone_keep_format_version_2() -> None:
    trajectory = make_trajectory(events=[GripperEvent(1, "release")])

    assert trajectory.version == 2


def test_events_with_channel_select_format_version_3() -> None:
    trajectory = make_trajectory(
        gripper_samples=[GripperSample(0.0, 5.0)],
        events=[GripperEvent(1, "grasp", 4.0)],
    )

    assert trajectory.version == 3
    assert trajectory.events == (GripperEvent(1, "grasp", 4.0),)


def test_constructor_rejects_channel_on_version_2() -> None:
    with pytest.raises(TrajectoryFormatError, match="version 3"):
        make_trajectory([GripperSample(0.0, 5.0)], version=2)


def test_with_gripper_samples_returns_a_validated_copy() -> None:
    original = make_trajectory(events=[GripperEvent(2, "release")])

    channel = original.with_gripper_samples([GripperSample(0.5, 12.0, 3.0)])

    assert original.gripper_samples == ()
    assert channel.gripper_samples == (GripperSample(0.5, 12.0, 3.0),)
    assert channel.events == original.events
    assert channel.version == 3
    assert channel.samples == original.samples


def test_with_events_preserves_the_channel() -> None:
    original = make_trajectory([GripperSample(0.5, 12.0)])

    with_events = original.with_events([GripperEvent(1, "release")])

    assert with_events.gripper_samples == original.gripper_samples
    assert with_events.version == 3


def test_gripper_sample_at_interpolates_and_clamps() -> None:
    trajectory = make_trajectory([
        GripperSample(0.2, 10.0, 1.0),
        GripperSample(0.8, 30.0, None),
        GripperSample(1.0, 40.0, 5.0),
    ])

    assert trajectory.gripper_sample_at(0.0) == GripperSample(0.2, 10.0, 1.0)
    middle = trajectory.gripper_sample_at(0.5)
    assert middle.t == pytest.approx(0.5)
    assert middle.opening_mm == pytest.approx(20.0)
    assert middle.force_n is None
    assert trajectory.gripper_sample_at(2.0) == GripperSample(1.0, 40.0, 5.0)


def test_gripper_sample_at_interpolates_force_when_both_ends_have_one() -> None:
    trajectory = make_trajectory([
        GripperSample(0.0, 0.0, 0.0),
        GripperSample(1.0, 10.0, 4.0),
    ])

    middle = trajectory.gripper_sample_at(0.5)

    assert middle.opening_mm == pytest.approx(5.0)
    assert middle.force_n == pytest.approx(2.0)


def test_gripper_sample_at_returns_none_without_a_channel() -> None:
    assert make_trajectory().gripper_sample_at(0.0) is None


def test_validate_accepts_json_and_snake_case_mappings() -> None:
    channel = validate_gripper_samples([
        {"t": 0.0, "openingMm": 5, "forceN": 2},
        {"t": 1.0, "opening_mm": 7.0},
    ], 0.0, 1.0)

    assert channel == (
        GripperSample(0.0, 5.0, 2.0),
        GripperSample(1.0, 7.0, None),
    )


@pytest.mark.parametrize(
    "sample",
    [
        {"openingMm": 5.0},
        {"t": 0.0},
        {"t": "0", "openingMm": 5.0},
        {"t": True, "openingMm": 5.0},
        {"t": 0.0, "openingMm": -1.0},
        {"t": 0.0, "openingMm": float("nan")},
        {"t": 0.0, "openingMm": True},
        {"t": 0.0, "openingMm": 5.0, "forceN": -1.0},
        {"t": 0.0, "openingMm": 5.0, "forceN": float("inf")},
        {"t": 0.0, "openingMm": 5.0, "forceN": True},
        {"t": -0.1, "openingMm": 5.0},
        {"t": 1.1, "openingMm": 5.0},
        {"t": 0.0, "openingMm": 5.0, "opening_mm": 6.0},
        {"t": 0.0, "openingMm": 5.0, "forceN": 1.0, "force_n": 2.0},
        "bogus",
        42,
    ],
    ids=[
        "missing-t", "missing-opening", "string-t", "bool-t",
        "negative-opening", "nan-opening", "bool-opening",
        "negative-force", "inf-force", "bool-force",
        "before-duration", "after-duration", "both-opening-keys",
        "both-force-keys", "string", "number",
    ],
)
def test_validate_rejects_malformed_samples(sample) -> None:
    with pytest.raises(TrajectoryFormatError):
        validate_gripper_samples([sample], 0.0, 1.0)


def test_validate_rejects_non_increasing_times() -> None:
    with pytest.raises(TrajectoryFormatError, match="strictly increasing"):
        validate_gripper_samples([
            GripperSample(0.5, 1.0),
            GripperSample(0.5, 2.0),
        ], 0.0, 1.0)

    with pytest.raises(TrajectoryFormatError, match="strictly increasing"):
        validate_gripper_samples([
            GripperSample(0.5, 1.0),
            GripperSample(0.2, 2.0),
        ], 0.0, 1.0)


def test_save_load_roundtrip_preserves_the_channel(tmp_path) -> None:
    trajectory = make_trajectory(
        gripper_samples=[
            GripperSample(0.0, 5.0, 0.5),
            GripperSample(0.5, 20.0),
            GripperSample(1.0, 40.0, 2.0),
        ],
        events=[GripperEvent(2, "release")],
    )
    path = tmp_path / "channel.jsonl"

    trajectory.save(path)
    rows = [json.loads(line) for line in path.read_text().splitlines()]

    assert rows[0]["version"] == 3
    assert [row["type"] for row in rows] == [
        "meta", "sample", "sample", "sample", "event",
        "gripper", "gripper", "gripper"]
    assert rows[5] == {"type": "gripper", "t": 0.0, "openingMm": 5.0,
                       "forceN": 0.5}
    assert rows[6] == {"type": "gripper", "t": 0.5, "openingMm": 20.0}
    assert rows[7] == {"type": "gripper", "t": 1.0, "openingMm": 40.0,
                       "forceN": 2.0}

    loaded = Trajectory.load(path)
    assert loaded.gripper_samples == trajectory.gripper_samples
    assert loaded.events == trajectory.events
    assert loaded.version == 3


def test_save_without_a_channel_writes_no_gripper_rows(tmp_path) -> None:
    path = tmp_path / "plain.jsonl"
    make_trajectory().save(path)

    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert rows[0]["version"] == 1
    assert all(row["type"] != "gripper" for row in rows)


def test_load_accepts_version_3_without_a_channel(tmp_path) -> None:
    path = write_rows(tmp_path, [])
    loaded = Trajectory.load(path)
    assert loaded.version == 3
    assert loaded.gripper_samples == ()


@pytest.mark.parametrize("version", [1, 2])
def test_load_rejects_gripper_rows_in_older_versions(tmp_path, version) -> None:
    path = write_rows(
        tmp_path,
        [{"type": "gripper", "t": 0.0, "openingMm": 5.0}],
        version=version,
    )

    with pytest.raises(TrajectoryFormatError, match="version 3"):
        Trajectory.load(path)


@pytest.mark.parametrize(
    "row",
    [
        {"type": "gripper", "openingMm": 5.0},
        {"type": "gripper", "t": "0", "openingMm": 5.0},
        {"type": "gripper", "t": 0.0},
        {"type": "gripper", "t": 0.0, "openingMm": "5"},
        {"type": "gripper", "t": 0.0, "openingMm": -1.0},
        {"type": "gripper", "t": 0.0, "openingMm": 5.0, "forceN": -1.0},
        {"type": "gripper", "t": 0.0, "openingMm": 5.0, "forceN": "1"},
        {"type": "gripper", "t": 0.0, "openingMm": 5.0, "opening_mm": 6.0},
        {"type": "gripper", "t": 0.0, "openingMm": 5.0, "forceN": 1.0,
         "force_n": 2.0},
        {"type": "gripper", "t": 1.5, "openingMm": 5.0},
    ],
    ids=[
        "missing-t", "string-t", "missing-opening", "string-opening",
        "negative-opening", "negative-force", "string-force",
        "both-opening-keys", "both-force-keys", "outside-duration",
    ],
)
def test_load_rejects_malformed_gripper_rows(tmp_path, row) -> None:
    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(write_rows(tmp_path, [row]))


def test_load_rejects_duplicate_gripper_times(tmp_path) -> None:
    path = write_rows(tmp_path, [
        {"type": "gripper", "t": 0.5, "openingMm": 5.0},
        {"type": "gripper", "t": 0.5, "openingMm": 6.0},
    ])

    with pytest.raises(TrajectoryFormatError, match="strictly increasing"):
        Trajectory.load(path)


def test_load_rejects_gripper_rows_without_joint_samples(tmp_path) -> None:
    path = tmp_path / "no_samples.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": 3,
            "n_joints": 1}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps(
            {"type": "gripper", "t": 0.0, "openingMm": 5.0}) + "\n")

    with pytest.raises(TrajectoryFormatError, match="joint samples"):
        Trajectory.load(path)
