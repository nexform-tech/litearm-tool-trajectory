import pytest

from litearm_tool_trajectory.mounting import (
    MOUNT_PRESETS,
    MountingError,
    apply_gravity,
    clear_config,
    config_path,
    format_gravity,
    gravity_for_mount,
    load_config_gravity,
    parse_gravity,
    save_config_gravity,
    validate_gravity,
)


def test_presets() -> None:
    assert set(MOUNT_PRESETS) == {"upright", "inverted", "ceiling"}
    assert gravity_for_mount("upright") == (0.0, 0.0, -9.81)
    assert gravity_for_mount("INVERTED") == (0.0, 0.0, 9.81)
    assert gravity_for_mount("ceiling") == (0.0, 0.0, 9.81)


def test_parse_gravity() -> None:
    assert parse_gravity("0,-9.81,0") == (0.0, -9.81, 0.0)
    assert parse_gravity("0 -9.81 0") == (0.0, -9.81, 0.0)


def test_format_gravity() -> None:
    assert format_gravity((0.0, -9.81, 0.0)) == "(0, -9.81, 0)"


@pytest.mark.parametrize(
    "bad", ["1,2", "a,b,c", "0,0,0", "nan,0,0", "inf,0,0"])
def test_parse_gravity_rejects_invalid(bad: str) -> None:
    with pytest.raises(MountingError):
        parse_gravity(bad)


def test_unknown_mount_rejected() -> None:
    with pytest.raises(MountingError, match="unknown mount"):
        gravity_for_mount("sideways")


def test_validate_gravity_requires_three_finite_nonzero() -> None:
    assert validate_gravity([1, 2, 3]) == (1.0, 2.0, 3.0)
    with pytest.raises(MountingError):
        validate_gravity([1, 2])
    with pytest.raises(MountingError):
        validate_gravity([float("nan"), 0.0, 0.0])
    with pytest.raises(MountingError):
        validate_gravity([0.0, 0.0, 0.0])


def test_apply_gravity_writes_to_arm() -> None:
    class StubArm:
        def __init__(self) -> None:
            self.calls: list[list[float]] = []

        def set_gravity_vector(self, g) -> None:
            self.calls.append(list(g))

    arm = StubArm()
    apply_gravity(arm, (0.0, -9.81, 0.0))
    assert arm.calls == [[0.0, -9.81, 0.0]]


def test_apply_gravity_requires_sdk_support() -> None:
    with pytest.raises(MountingError, match="set_gravity_vector"):
        apply_gravity(object(), (0.0, 0.0, -9.81))


def test_config_roundtrip(tmp_path) -> None:
    path = tmp_path / "config.json"
    assert load_config_gravity(path) is None

    saved = save_config_gravity((0.0, -9.81, 0.0), path)

    assert saved == path
    assert load_config_gravity(path) == (0.0, -9.81, 0.0)
    assert clear_config(path) is True
    assert clear_config(path) is False


def test_config_path_env_override(monkeypatch, tmp_path) -> None:
    target = tmp_path / "custom.json"
    monkeypatch.setenv("LITEARM_TOOL_TRAJECTORY_CONFIG", str(target))
    assert config_path() == target


def test_config_rejects_malformed(tmp_path) -> None:
    path = tmp_path / "config.json"
    path.write_text("{not json", encoding="utf-8")
    with pytest.raises(MountingError):
        load_config_gravity(path)

    path.write_text('{"gravity": [1, 2, 3, 4]}', encoding="utf-8")
    with pytest.raises(MountingError):
        load_config_gravity(path)
