from __future__ import annotations

import pytest


def test_bounded_elapsed_uses_minimum_and_twenty_ms_cap() -> None:
    from l20_official.timing import bounded_elapsed

    assert bounded_elapsed(1.0, 1.0, minimum=0.002) == pytest.approx(0.002)
    assert bounded_elapsed(1.0, 1.006, minimum=0.002) == pytest.approx(0.006)
    assert bounded_elapsed(1.0, 1.2, minimum=0.002) == pytest.approx(0.020)


def test_deadline_pacer_only_sleeps_remaining_budget() -> None:
    from l20_official.timing import DeadlinePacer

    samples = iter((1.000, 1.001, 1.002))
    sleeps: list[float] = []
    pacer = DeadlinePacer(0.002, clock=lambda: next(samples), sleep=sleeps.append)

    pacer.reset()
    pacer.wait()

    assert sleeps == pytest.approx([0.001])


def test_deadline_pacer_does_not_sleep_when_late_and_resets_large_lag() -> None:
    from l20_official.timing import DeadlinePacer

    samples = iter((1.000, 1.020, 1.020))
    sleeps: list[float] = []
    pacer = DeadlinePacer(0.002, clock=lambda: next(samples), sleep=sleeps.append)

    pacer.reset()
    pacer.wait()

    assert sleeps == []
    assert pacer.deadline == pytest.approx(1.022)


@pytest.mark.parametrize(
    ("kwargs", "message"),
    (
        ({"minimum": 0.0}, "minimum"),
        ({"minimum": 0.002, "maximum": 0.0}, "maximum"),
        ({"minimum": 0.003, "maximum": 0.002}, "maximum"),
    ),
)
def test_bounded_elapsed_rejects_invalid_bounds(kwargs, message: str) -> None:
    from l20_official.timing import bounded_elapsed

    with pytest.raises(ValueError, match=message):
        bounded_elapsed(1.0, 1.1, **kwargs)

