from pathlib import Path

import pytest

from l20_sim.paths import data_root
from l20_sim.sources import CsvSource, PresetSource, write_csv


def test_all_official_l20_presets_are_valid():
    source = PresetSource()
    assert len(source.names) == 18
    assert {"张开", "握拳", "OK", "点赞", "拇指对食指", "玖"} <= set(source.names)
    for name in source.names:
        command = source.get(name)
        assert len(command.values) == 20
        assert command.values[11:15] == (255.0,) * 4


def test_unknown_preset_lists_available_names():
    with pytest.raises(KeyError, match="available"):
        PresetSource().get("不存在")


def test_csv_source_round_trips_motion_samples(tmp_path: Path):
    presets = PresetSource()
    samples = [
        presets.motion_sample("张开", 0.0),
        presets.motion_sample("握拳", 0.01),
    ]
    path = tmp_path / "motion.csv"
    write_csv(path, samples)
    source = CsvSource(path)
    assert len(source.samples) == 2
    assert source.samples[0].gesture_name == "张开"
    assert source.samples[1].command == presets.get("握拳")


def test_csv_rejects_non_monotonic_timestamps(tmp_path: Path):
    path = tmp_path / "bad.csv"
    path.write_text(
        "timestamp," + ",".join(f"slot_{i:02d}" for i in range(20)) + ",gesture_name,source\n"
        + "1," + ",".join(["0"] * 20) + ",a,test\n"
        + "0," + ",".join(["0"] * 20) + ",b,test\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="strictly increasing"):
        CsvSource(path)


@pytest.mark.parametrize("bad_timestamp", ["nan", "inf", "-inf"])
def test_csv_rejects_non_finite_timestamps(tmp_path: Path, bad_timestamp: str):
    path = tmp_path / "nonfinite.csv"
    path.write_text(
        "timestamp," + ",".join(f"slot_{i:02d}" for i in range(20)) + ",gesture_name,source\n"
        + bad_timestamp + "," + ",".join(["0"] * 20) + ",bad,test\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="finite.*line 2"):
        CsvSource(path)


def test_csv_loop_wraps_to_correct_sample_after_reaching_end(tmp_path: Path):
    presets = PresetSource()
    samples = [
        presets.motion_sample("张开", 0.0),
        presets.motion_sample("握拳", 0.01),
        presets.motion_sample("张开", 0.02),
    ]
    path = tmp_path / "loop.csv"
    write_csv(path, samples)
    source = CsvSource(path)
    assert source.sample(0.02).timestamp == 0.02
    assert source.sample(0.031, loop=True).timestamp == 0.01


def test_default_data_root_contains_online_source_metadata():
    source = PresetSource(data_root() / "official_presets.json")
    assert source.metadata["commit"] == "5f4f36c660843f7fc26990348d49b402ed9fac48"
