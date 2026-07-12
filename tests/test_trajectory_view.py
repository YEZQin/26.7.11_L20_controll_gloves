from queue import Queue

from l20_sim.sources import CsvSource
from l20_sim.trajectory_view import (
    PLOT_GROUPS,
    PlotUpdate,
    build_trajectory_series,
    publish_latest,
)


def test_raw_series_are_grouped_by_sdk_semantics():
    source = CsvSource("data/sample_open_fist.csv")
    series = build_trajectory_series(source.samples)
    assert series.groups == PLOT_GROUPS
    assert series.groups == (
        (0, 1, 2, 3, 4),
        (5, 6, 7, 8, 9),
        (10, 11, 12, 13, 14),
        (15, 16, 17, 18, 19),
    )
    assert series.values[0][0] == source.samples[0].command.values[0]
    assert series.values[19][-1] == source.samples[-1].command.values[19]
    assert series.times == tuple(sample.timestamp for sample in source.samples)


def test_publish_replaces_stale_update_without_blocking():
    queue = Queue(maxsize=1)
    old = PlotUpdate(0.0, (0.0,) * 20, None)
    new = PlotUpdate(1.0, (1.0,) * 20, (2.0,) * 20)
    publish_latest(queue, old)
    publish_latest(queue, new)
    assert queue.get_nowait() == new


def test_raw_series_rejects_empty_input():
    try:
        build_trajectory_series(())
    except ValueError as exc:
        assert "at least one" in str(exc)
    else:
        raise AssertionError("empty trajectory must be rejected")
