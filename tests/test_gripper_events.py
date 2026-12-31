import json

import pytest

from litearm_tool_trajectory.trajectory import (
    FORMAT_NAME,
    FORMAT_VERSION,
    MAX_GRASP_FORCE_N,
    MAX_GRIPPER_EVENTS,
    GripperEvent,
    Sample,
    Trajectory,
    TrajectoryFormatError,
    validate_events,
)


def make_trajectory(events=(), version=None) -> Trajectory:
    return Trajectory(
        samples=[
            Sample(0.0, (0.0,), (0.0,)),
            Sample(0.1, (1.0,), (0.0,)),
            Sample(0.2, (2.0,), (0.0,)),
        ],
        n_joints=1,
        version=version,
        events=events,
    )


def test_trajectories_without_events_stay_format_version_1() -> None:
    trajectory = make_trajectory()

    assert trajectory.events == ()
    assert trajectory.version == 1


def test_events_select_format_version_2_and_sort_by_sample_index() -> None:
    trajectory = make_trajectory([
        GripperEvent(2, "release"),
        GripperEvent(0, "grasp", 12.0),
    ])

    assert trajectory.version == 2
    assert FORMAT_VERSION == 3
    assert trajectory.events == (
        GripperEvent(0, "grasp", 12.0),
        GripperEvent(2, "release"),
    )


def test_validate_events_accepts_force_boundaries() -> None:
    events = validate_events([
        GripperEvent(0, "grasp", 0),
        GripperEvent(1, "grasp", MAX_GRASP_FORCE_N),
    ], 2)

    assert events == (
        GripperEvent(0, "grasp", 0.0),
        GripperEvent(1, "grasp", 40.0),
    )
    assert isinstance(events[0].force_n, float)


def test_validate_events_accepts_mappings_with_json_keys() -> None:
    events = validate_events([
        {"sampleIndex": 1, "action": "grasp", "forceN": 5},
    ], 2)

    assert events == (GripperEvent(1, "grasp", 5.0),)


def test_validate_events_is_stable_at_the_same_sample_index() -> None:
    events = validate_events([
        GripperEvent(1, "release"),
        GripperEvent(0, "grasp", 3.0),
        GripperEvent(1, "grasp", 4.0),
    ], 2)

    assert [e.action for e in events] == ["grasp", "release", "grasp"]
    assert [e.sample_index for e in events] == [0, 1, 1]


@pytest.mark.parametrize(
    "event",
    [
        GripperEvent(3, "release"),
        GripperEvent(-1, "release"),
        GripperEvent(True, "release"),
        GripperEvent(0.5, "release"),
        GripperEvent(0, "close"),
        GripperEvent(0, "grasp"),
        GripperEvent(0, "grasp", -0.1),
        GripperEvent(0, "grasp", 40.1),
        GripperEvent(0, "grasp", float("nan")),
        GripperEvent(0, "grasp", float("inf")),
        GripperEvent(0, "grasp", True),
        GripperEvent(0, "release", 1.0),
        "grasp at 0",
        42,
    ],
    ids=[
        "out-of-range", "negative", "bool-index", "fractional-index",
        "bad-action", "missing-force", "force-negative", "force-too-high",
        "force-nan", "force-inf", "force-bool", "release-with-force",
        "string", "number",
    ],
)
def test_validate_events_rejects_malformed_events(event) -> None:
    with pytest.raises(TrajectoryFormatError):
        validate_events([event], 3)


def test_validate_events_rejects_duplicate_actions_at_one_sample() -> None:
    with pytest.raises(TrajectoryFormatError, match="duplicate"):
        validate_events([
            GripperEvent(1, "grasp", 3.0),
            GripperEvent(1, "grasp", 4.0),
        ], 2)


def test_validate_events_rejects_ambiguous_mapping_keys() -> None:
    with pytest.raises(TrajectoryFormatError, match="both"):
        validate_events([{
            "sample_index": 0,
            "sampleIndex": 0,
            "action": "release",
        }], 1)


def test_validate_events_caps_the_event_count() -> None:
    events = [
        GripperEvent(i % 2, "grasp" if i % 2 == 0 else "release",
                     None if i % 2 else 1.0)
        for i in range(MAX_GRIPPER_EVENTS + 1)
    ]
    with pytest.raises(TrajectoryFormatError, match="too many"):
        validate_events(events, 2)


def test_constructor_rejects_events_on_version_1() -> None:
    with pytest.raises(TrajectoryFormatError, match="version 2"):
        make_trajectory([GripperEvent(0, "release")], version=1)


def test_with_events_returns_a_validated_copy() -> None:
    original = make_trajectory()

    with_events = original.with_events([GripperEvent(2, "grasp", 7.0)])

    assert original.events == ()
    assert with_events.events == (GripperEvent(2, "grasp", 7.0),)
    assert with_events.version == 2
    assert with_events.samples == original.samples
    assert original.with_events([]).version == 1


def test_save_load_roundtrip_preserves_events(tmp_path) -> None:
    trajectory = make_trajectory([
        GripperEvent(2, "release"),
        GripperEvent(0, "grasp", 12.5),
        GripperEvent(1, "grasp", 0.0),
    ])
    path = tmp_path / "events.jsonl"

    trajectory.save(path)
    rows = [json.loads(line) for line in path.read_text().splitlines()]

    assert rows[0]["version"] == 2
    assert [row["type"] for row in rows] == [
        "meta", "sample", "sample", "sample", "event", "event", "event"]
    assert rows[4] == {"type": "event", "sampleIndex": 0,
                       "action": "grasp", "forceN": 12.5}
    assert rows[5] == {"type": "event", "sampleIndex": 1,
                       "action": "grasp", "forceN": 0.0}
    assert rows[6] == {"type": "event", "sampleIndex": 2, "action": "release"}

    loaded = Trajectory.load(path)
    assert loaded.events == trajectory.events
    assert loaded.version == 2


def test_save_without_events_writes_version_1_and_no_event_rows(tmp_path) -> None:
    path = tmp_path / "plain.jsonl"

    make_trajectory().save(path)
    rows = [json.loads(line) for line in path.read_text().splitlines()]

    assert rows[0]["version"] == 1
    assert all(row["type"] != "event" for row in rows)
    assert Trajectory.load(path).events == ()


def write_rows(tmp_path, rows, version=2):
    path = tmp_path / "handwritten.jsonl"
    meta = {"type": "meta", "format": FORMAT_NAME, "version": version,
            "n_joints": 1}
    with open(path, "w", encoding="utf-8") as f:
        f.write(json.dumps(meta) + "\n")
        f.write(json.dumps({"type": "sample", "t": 0.0, "q": [0.0]}) + "\n")
        for row in rows:
            f.write(json.dumps(row) + "\n")
    return path


def test_load_rejects_event_rows_in_version_1_file(tmp_path) -> None:
    path = write_rows(
        tmp_path, [{"type": "event", "sampleIndex": 0, "action": "release"}],
        version=1)

    with pytest.raises(TrajectoryFormatError, match="version 2"):
        Trajectory.load(path)


@pytest.mark.parametrize(
    "row",
    [
        {"type": "event", "action": "release"},
        {"type": "event", "sampleIndex": "0", "action": "release"},
        {"type": "event", "sampleIndex": 0.5, "action": "release"},
        {"type": "event", "sampleIndex": 0, "action": "close"},
        {"type": "event", "sampleIndex": 0, "action": "grasp"},
        {"type": "event", "sampleIndex": 0, "action": "grasp", "forceN": "1"},
        {"type": "event", "sampleIndex": 0, "action": "grasp", "forceN": 41},
        {"type": "event", "sampleIndex": 0, "action": "release", "forceN": 1},
        {"type": "event", "sampleIndex": 5, "action": "release"},
    ],
    ids=[
        "missing-index", "string-index", "fractional-index", "bad-action",
        "missing-force", "string-force", "force-too-high",
        "release-with-force", "out-of-range",
    ],
)
def test_load_rejects_malformed_events(tmp_path, row) -> None:
    with pytest.raises(TrajectoryFormatError):
        Trajectory.load(write_rows(tmp_path, [row]))


def test_load_rejects_duplicate_events(tmp_path) -> None:
    path = write_rows(tmp_path, [
        {"type": "event", "sampleIndex": 0, "action": "grasp", "forceN": 1},
        {"type": "event", "sampleIndex": 0, "action": "grasp", "forceN": 2},
    ])

    with pytest.raises(TrajectoryFormatError, match="duplicate"):
        Trajectory.load(path)
