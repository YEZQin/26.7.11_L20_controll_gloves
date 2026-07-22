from dataclasses import FrozenInstanceError

import pytest

from l20_official.pico_health import PicoHealthMonitor

from .pico_packets import make_pico_frame


def test_sequences_are_strictly_increasing_per_hand_and_count_gaps() -> None:
    monitor = PicoHealthMonitor()

    assert monitor.accept(make_pico_frame(sequence=10, hand="right", received_at=1.00))
    assert monitor.accept(make_pico_frame(sequence=3, hand="left", received_at=1.01))
    assert monitor.accept(make_pico_frame(sequence=12, hand="right", received_at=1.02))
    assert not monitor.accept(make_pico_frame(sequence=12, hand="right", received_at=1.03))
    assert not monitor.accept(make_pico_frame(sequence=11, hand="right", received_at=1.04))

    health = monitor.snapshot(1.04)
    assert (health.total, health.valid, health.rejected) == (5, 3, 2)
    assert health.dropped == 1
    assert health.out_of_order == 2
    assert health.last_sequence == 12
    assert "sequence" in health.last_error


def test_uint32_sequence_wrap_is_strictly_forward() -> None:
    monitor = PicoHealthMonitor()

    for offset, sequence in enumerate((0xFFFFFFFE, 0xFFFFFFFF, 0, 1)):
        assert monitor.accept(
            make_pico_frame(sequence=sequence, received_at=1.0 + offset * 0.01)
        )

    health = monitor.snapshot(1.03)
    assert (health.total, health.valid, health.rejected) == (4, 4, 0)
    assert health.dropped == 0
    assert health.out_of_order == 0
    assert health.last_sequence == 1


def test_sequence_wrap_counts_gaps_and_rejects_duplicate_or_old_frames() -> None:
    monitor = PicoHealthMonitor()

    assert monitor.accept(make_pico_frame(sequence=0xFFFFFFFE, received_at=1.00))
    assert monitor.accept(make_pico_frame(sequence=1, received_at=1.01))
    assert not monitor.accept(make_pico_frame(sequence=1, received_at=1.02))
    assert not monitor.accept(make_pico_frame(sequence=0, received_at=1.03))

    health = monitor.snapshot(1.03)
    assert (health.total, health.valid, health.rejected) == (4, 2, 2)
    assert health.dropped == 2
    assert health.out_of_order == 2
    assert health.last_sequence == 1


def test_fps_uses_a_rolling_one_second_window_without_mutating_counters() -> None:
    monitor = PicoHealthMonitor()
    monitor.accept(make_pico_frame(sequence=1, received_at=1.00))
    monitor.accept(make_pico_frame(sequence=2, received_at=1.40))
    monitor.accept(make_pico_frame(sequence=3, received_at=2.05))

    first = monitor.snapshot(2.05)
    second = monitor.snapshot(2.50)

    assert first.fps == 2.0
    assert second.fps == 1.0
    assert (first.total, first.valid, first.rejected) == (3, 3, 0)
    assert (second.total, second.valid, second.rejected) == (3, 3, 0)


def test_age_uses_local_receive_time_and_stales_at_150_ms() -> None:
    monitor = PicoHealthMonitor(stale_seconds=0.150)
    monitor.accept(
        make_pico_frame(
            sequence=1,
            source_time_us=999_999_999,
            received_at=4.0,
        )
    )

    fresh = monitor.snapshot(4.149)
    boundary = monitor.snapshot(4.150)

    assert fresh.frame_age_ms == pytest.approx(149.0)
    assert not fresh.stale
    assert boundary.frame_age_ms == pytest.approx(150.0)
    assert boundary.stale


def test_tracking_lost_is_valid_but_does_not_create_a_tracked_pose() -> None:
    monitor = PicoHealthMonitor()
    lost = make_pico_frame(
        sequence=1,
        tracked=False,
        joint_mask=0,
        received_at=1.0,
    )

    assert monitor.tracking_lost(lost)
    initial = monitor.snapshot(1.0)
    assert (initial.total, initial.valid, initial.rejected) == (1, 1, 0)
    assert not initial.tracked
    assert initial.stale
    assert initial.frame_age_ms is None

    assert monitor.accept(make_pico_frame(sequence=2, received_at=1.02))
    assert monitor.tracking_lost(
        make_pico_frame(
            sequence=3,
            tracked=False,
            joint_mask=0,
            received_at=1.04,
        )
    )
    recent_loss = monitor.snapshot(1.04)
    assert not recent_loss.tracked
    assert not recent_loss.stale
    assert recent_loss.frame_age_ms == pytest.approx(20.0)
    assert monitor.snapshot(1.17).stale


def test_explicit_rejection_records_reason_and_snapshot_is_immutable() -> None:
    monitor = PicoHealthMonitor()
    monitor.reject("malformed PICO datagram")

    health = monitor.snapshot(1.0)

    assert (health.total, health.valid, health.rejected) == (1, 0, 1)
    assert health.last_error == "malformed PICO datagram"
    assert health.source is None
    with pytest.raises(FrozenInstanceError):
        health.total = 9  # type: ignore[misc]
