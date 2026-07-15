import math

from l20_official.springvr_health import SpringVrIntegrityMonitor
from l20_official.springvr_protocol import decode_springvr_datagram

from .springvr_packets import make_springvr_packet


def frame(counter: int, at: float, rotations=None):
    return decode_springvr_datagram(
        make_springvr_packet(counter=counter, rotations=rotations), received_at=at
    )


def selected_rotation(angle: float):
    values = list(((0.0, 0.0, 0.0, 1.0),) * 48)
    rotation = (math.sin(angle / 2.0), 0.0, 0.0, math.cos(angle / 2.0))
    for index in (13,) + tuple(range(18, 33)):
        values[index] = rotation
    return tuple(values)


def test_health_counts_drops_and_uint32_wrap() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    assert monitor.accept(frame(0xFFFFFFFE, 1.0))
    assert monitor.accept(frame(1, 1.02))
    state = monitor.snapshot(1.02)
    assert state.dropped == 2 and state.out_of_order == 0


def test_health_rejects_out_of_order_and_marks_stale_at_150_ms() -> None:
    monitor = SpringVrIntegrityMonitor("right", stale_after=0.15)
    assert monitor.accept(frame(10, 1.0))
    assert not monitor.accept(frame(9, 1.01))
    assert monitor.snapshot(1.151).stale
    assert monitor.snapshot(1.151).out_of_order == 1


def test_health_marks_stale_at_exact_float_150_ms_boundary() -> None:
    monitor = SpringVrIntegrityMonitor("right", stale_after=0.15)
    assert monitor.accept(frame(10, 1.0))
    assert monitor.snapshot(1.15).stale


def test_every_selected_bone_must_move_for_integrity() -> None:
    monitor = SpringVrIntegrityMonitor("right", motion_threshold=0.02)
    monitor.accept(frame(1, 1.0))
    moving = list(((0.0, 0.0, 0.0, 1.0),) * 48)
    for index in (13,) + tuple(range(18, 33)):
        moving[index] = (0.05, 0.0, 0.0, 0.9987492178)
    monitor.accept(frame(2, 1.02, tuple(moving)))
    monitor.accept(frame(3, 1.03, tuple(moving)))
    monitor.accept(frame(4, 1.04, tuple(moving)))
    assert monitor.snapshot(1.02).complete


def test_slow_progressive_motion_passes_without_a_large_adjacent_jump() -> None:
    monitor = SpringVrIntegrityMonitor("right", motion_threshold=0.02)
    monitor.accept(frame(1, 1.0))
    selected = (13,) + tuple(range(18, 33))
    for counter, angle in enumerate((0.005, 0.010, 0.015, 0.021, 0.023, 0.025), 2):
        rotations = list(((0.0, 0.0, 0.0, 1.0),) * 48)
        for index in selected:
            rotations[index] = (angle / 2.0, 0.0, 0.0, (1.0 - (angle / 2.0) ** 2) ** 0.5)
        monitor.accept(frame(counter, 1.0 + counter / 100.0, tuple(rotations)))
    assert monitor.snapshot(1.1).complete


def test_single_frame_spike_does_not_permanently_pass_motion_integrity() -> None:
    monitor = SpringVrIntegrityMonitor("right", motion_threshold=0.02)
    monitor.accept(frame(1, 1.0))
    moving = list(((0.0, 0.0, 0.0, 1.0),) * 48)
    for index in (13,) + tuple(range(18, 33)):
        moving[index] = (0.05, 0.0, 0.0, 0.9987492178)
    monitor.accept(frame(2, 1.01, tuple(moving)))
    monitor.accept(frame(3, 1.02))
    monitor.accept(frame(4, 1.03))
    assert not monitor.snapshot(1.03).complete


def test_reset_clears_motion_confirmation_but_preserves_accumulated_range() -> None:
    monitor = SpringVrIntegrityMonitor("right", motion_threshold=0.02)
    monitor.accept(frame(1, 1.0))
    moving = list(((0.0, 0.0, 0.0, 1.0),) * 48)
    for index in (13,) + tuple(range(18, 33)):
        moving[index] = (0.05, 0.0, 0.0, 0.9987492178)
    for counter in (2, 3, 4):
        monitor.accept(frame(counter, 1.0 + counter / 100.0, tuple(moving)))
    before = monitor.snapshot(1.04)
    assert before.complete
    monitor.reset_session()
    after = monitor.snapshot(1.05)
    assert not after.complete
    assert after.motion_ranges == before.motion_ranges


def test_explicit_rejection_records_the_reason() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    monitor.reject("invalid datagram")
    state = monitor.snapshot(1.0)
    assert (state.total, state.valid, state.rejected) == (1, 0, 1)
    assert state.last_error == "invalid datagram"


def test_reset_session_accepts_restarted_counter_and_preserves_totals() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    assert monitor.accept(frame(1000, 1.0))
    assert monitor.snapshot(1.151).stale

    monitor.reset_session()

    assert monitor.accept(frame(0, 1.16))
    assert monitor.accept(frame(1, 1.17))
    state = monitor.snapshot(1.17)
    assert (state.total, state.valid, state.rejected) == (3, 3, 0)
    assert state.last_counter == 1
    assert state.fps == 2.0
    assert state.dropped == 0
    assert not state.complete


def test_health_rejects_nonmonotonic_time_without_advancing_stream_state() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    assert monitor.accept(frame(10, 1.0))
    assert not monitor.accept(frame(11, 1.0))
    state = monitor.snapshot(1.0)
    assert (state.valid, state.rejected, state.last_counter) == (1, 1, 10)
    assert "received_at" in state.last_error


def test_unsafe_angular_velocity_rejects_whole_frame_then_normal_data_recovers() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    assert monitor.accept(frame(1, 1.0))
    assert monitor.accept(frame(2, 1.01, selected_rotation(0.1)))
    before = monitor.snapshot(1.01)

    assert not monitor.accept(frame(3, 1.02, selected_rotation(3.0)))
    rejected = monitor.snapshot(1.02)
    assert rejected.valid == before.valid
    assert rejected.rejected == before.rejected + 1
    assert rejected.last_counter == 2
    assert "angular velocity" in rejected.last_error

    assert monitor.accept(frame(4, 1.03, selected_rotation(0.2)))
    assert monitor.snapshot(1.03).last_counter == 4


def test_sign_flipped_quaternion_does_not_create_false_angular_velocity() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    assert monitor.accept(frame(1, 1.0, selected_rotation(0.1)))
    flipped = tuple(tuple(-value for value in rotation) for rotation in selected_rotation(0.1))
    assert monitor.accept(frame(2, 1.01, flipped))


def test_first_frame_after_session_reset_has_no_velocity_predecessor() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    assert monitor.accept(frame(10, 1.0))
    monitor.reset_session()
    assert monitor.accept(frame(0, 0.1, selected_rotation(3.0)))


def test_health_exposes_quaternion_error_count_and_per_bone_confirmation() -> None:
    monitor = SpringVrIntegrityMonitor("right")
    monitor.reject("bone quaternion norm is invalid", category="quaternion")
    monitor.accept(frame(1, 1.0))
    for counter in (2, 3, 4):
        monitor.accept(frame(counter, 1.0 + counter / 100.0, selected_rotation(0.05)))
    state = monitor.snapshot(1.04)
    assert state.quaternion_errors == 1
    assert len(state.motion_confirmed) == 48
    assert all(state.motion_confirmed[index] for index in (13,) + tuple(range(18, 33)))
