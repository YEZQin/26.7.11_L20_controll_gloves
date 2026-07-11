import pytest

from l20_sim.protocol import L20Command20
from l20_sim.sources import PresetSource
from l20_sim.trajectory import CommandRateLimiter, generate_trajectory, minimum_jerk


def test_minimum_jerk_has_exact_endpoints_and_midpoint():
    assert minimum_jerk(10.0, 20.0, 0.0) == 10.0
    assert minimum_jerk(10.0, 20.0, 1.0) == 20.0
    assert minimum_jerk(10.0, 20.0, 0.5) == pytest.approx(15.0)


def test_minimum_jerk_clamps_time_fraction():
    assert minimum_jerk(10.0, 20.0, -1.0) == 10.0
    assert minimum_jerk(10.0, 20.0, 2.0) == 20.0


def test_generated_trajectory_is_monotonic_and_hits_each_pose():
    presets = PresetSource()
    samples = generate_trajectory(
        [("张开", presets.get("张开")), ("握拳", presets.get("握拳")), ("张开", presets.get("张开"))],
        transition_seconds=0.1,
        hz=100,
        source="official-sdk-sample",
    )
    assert len(samples) == 21
    assert samples[0].timestamp == 0.0
    assert samples[10].command == presets.get("握拳")
    assert samples[-1].timestamp == pytest.approx(0.2)
    assert samples[-1].command == presets.get("张开")
    assert all(b.timestamp > a.timestamp for a, b in zip(samples, samples[1:]))


def test_rate_limiter_bounds_per_second_change_and_preserves_reserved_slots():
    limiter = CommandRateLimiter(max_delta_per_second=100.0)
    start = L20Command20.from_values([0.0] * 20)
    target = L20Command20.from_values([255.0] * 20)
    limiter.reset(start)
    limited = limiter.apply(target, 0.1)
    assert limited.values[0] == pytest.approx(10.0)
    assert limited.values[11:15] == (255.0,) * 4


def test_rate_limiter_rejects_invalid_dt():
    limiter = CommandRateLimiter(100.0)
    with pytest.raises(ValueError, match="dt"):
        limiter.apply(L20Command20.from_values([0.0] * 20), 0.0)


def test_rate_limiter_requires_explicit_safe_initial_command():
    limiter = CommandRateLimiter(100.0)
    with pytest.raises(RuntimeError, match="safe initial"):
        limiter.apply(L20Command20.from_values([0.0] * 20), 0.1)
