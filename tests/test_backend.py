import math

import pytest

pytest.importorskip("pybullet")

from l20_sim.backend import DisabledHardwareBackend, PyBulletBackend
from l20_sim.mapping import L20Mapper
from l20_sim.model import validate_l20_model
from l20_sim.paths import urdf_path
from l20_sim.sources import PresetSource


@pytest.mark.parametrize("hand", ["left", "right"])
def test_direct_backend_loads_and_reads_all_named_revolute_joints(hand):
    model = validate_l20_model(urdf_path(hand))
    mapper = L20Mapper.for_hand(hand, model)
    presets = PresetSource()
    with PyBulletBackend(hand, gui=False) as backend:
        assert set(model.joints) == set(backend.joint_name_to_index)
        q21 = mapper.expand_mimics(mapper.to_q16(presets.get("张开")))
        backend.command(dict(reversed(tuple(q21.items()))))
        for _ in range(30):
            backend.step()
        state = backend.get_state()
        assert set(state.positions) == set(model.revolute)
        assert all(math.isfinite(value) for value in state.positions.values())
        assert state.simulation_time == pytest.approx(30 / 240)


def test_backend_moves_toward_a_distinct_target():
    model = validate_l20_model(urdf_path("right"))
    mapper = L20Mapper.for_hand("right", model)
    presets = PresetSource()
    with PyBulletBackend("right", gui=False) as backend:
        backend.command(mapper.expand_mimics(mapper.to_q16(presets.get("张开"))))
        for _ in range(120):
            backend.step()
        before = backend.get_state().positions["index_joint1"]
        backend.command(mapper.expand_mimics(mapper.to_q16(presets.get("握拳"))))
        for _ in range(120):
            backend.step()
        after = backend.get_state().positions["index_joint1"]
        assert abs(after - before) > 0.1


def test_shutdown_is_idempotent():
    backend = PyBulletBackend("left", gui=False)
    backend.load()
    backend.shutdown()
    backend.shutdown()
    assert backend.client_id is None


def test_hold_captures_measured_pose_and_zeros_velocity():
    model = validate_l20_model(urdf_path("right"))
    mapper = L20Mapper.for_hand("right", model)
    presets = PresetSource()
    with PyBulletBackend("right", gui=False) as backend:
        backend.command(mapper.expand_mimics(mapper.to_q16(presets.get("握拳"))))
        for _ in range(20):
            backend.step()
        backend.hold()
        state = backend.get_state()
        assert abs(state.velocities["index_joint1"]) < 1e-9


def test_pybullet_open_pose_has_no_internal_collision_explosion():
    model = validate_l20_model(urdf_path("right"))
    mapper = L20Mapper.for_hand("right", model)
    q21 = mapper.expand_mimics(
        mapper.to_q16(PresetSource().get("\u5f20\u5f00"))
    )
    with PyBulletBackend("right", gui=False) as backend:
        for _ in range(600):
            backend.command(q21)
            backend.step()
        state = backend.get_state()
        assert state.collision_count == 0
        assert max(abs(value) for value in state.velocities.values()) < 0.1
        assert max(abs(q21[name] - state.positions[name]) for name in q21) < 0.02


def test_hardware_backend_is_deliberately_disabled():
    backend = DisabledHardwareBackend()
    with pytest.raises(NotImplementedError, match="disabled"):
        backend.load()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"time_step": float("nan")},
        {"force": float("inf")},
        {"position_gain": float("nan")},
        {"velocity_gain": -0.1},
    ],
)
def test_backend_rejects_non_finite_or_negative_controller_configuration(kwargs):
    with pytest.raises(ValueError, match="finite"):
        PyBulletBackend("right", **kwargs)
