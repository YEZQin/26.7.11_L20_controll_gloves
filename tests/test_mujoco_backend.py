import math

import pytest

from l20_sim.mapping import L20Mapper
from l20_sim.model import validate_l20_model
from l20_sim.mujoco_backend import MujocoBackend
from l20_sim.paths import urdf_path
from l20_sim.sources import CsvSource, PresetSource
from l20_sim.trajectory import CommandRateLimiter


def backend_and_pose(hand: str, preset: str = "张开"):
    model = validate_l20_model(urdf_path(hand))
    mapper = L20Mapper.for_hand(hand, model)
    q21 = mapper.expand_mimics(mapper.to_q16(PresetSource().get(preset)))
    return MujocoBackend(hand), q21, model


@pytest.mark.parametrize("hand", ["left", "right"])
def test_mujoco_backend_loads_all_named_actuators(hand):
    backend, _, model = backend_and_pose(hand)
    backend.load()
    try:
        assert backend.backend_name == "mujoco"
        assert set(backend.actuator_by_joint) == set(model.revolute)
        assert len(backend.actuator_by_joint) == 21
        assert backend.time_step == pytest.approx(0.002)
    finally:
        backend.shutdown()


def test_mujoco_backend_rejects_missing_and_non_finite_targets():
    backend, q21, _ = backend_and_pose("right")
    backend.load()
    try:
        missing = dict(q21)
        missing.pop("thumb_joint0")
        with pytest.raises(ValueError, match="thumb_joint0"):
            backend.command(missing)
        invalid = dict(q21)
        invalid["thumb_joint0"] = math.nan
        with pytest.raises(ValueError, match="finite"):
            backend.command(invalid)
    finally:
        backend.shutdown()


def test_custom_dynamics_reach_mujoco_model_arrays():
    backend = MujocoBackend("right", position_kp=20.0, joint_damping=0.5)
    backend.load()
    try:
        assert backend.position_kp == pytest.approx(20.0)
        assert backend.joint_damping == pytest.approx(0.5)
        assert backend.model.dof_damping == pytest.approx(0.5)
        assert backend.model.actuator_gainprm[:, 0] == pytest.approx(20.0)
        assert backend.model.actuator_biasprm[:, 1] == pytest.approx(-20.0)
    finally:
        backend.shutdown()


def test_springvr_dynamics_reach_ninety_percent_with_low_overshoot():
    hand = "right"
    model = validate_l20_model(urdf_path(hand))
    base_q21 = {
        name: min(joint.upper, max(joint.lower, 0.0))
        for name, joint in model.revolute.items()
    }
    target_q21 = dict(base_q21)
    target_q21.update(
        {"thumb_joint0": -0.2, "index_joint1": 0.4, "middle_joint1": 0.4}
    )
    backend = MujocoBackend(hand, position_kp=20.0, joint_damping=0.7)
    backend.load()
    try:
        for _ in range(500):
            backend.command(base_q21)
            backend.step()
        initial = backend.get_state().positions
        representative = ("thumb_joint0", "index_joint1", "middle_joint1")
        t90: dict[str, float] = {}
        maximum_overshoot = 0.0
        for step in range(100):
            backend.command(target_q21)
            backend.step()
            positions = backend.get_state().positions
            for name in representative:
                travel = target_q21[name] - initial[name]
                progress = (positions[name] - initial[name]) / travel
                if name not in t90 and progress >= 0.9:
                    t90[name] = (step + 1) * backend.time_step
                maximum_overshoot = max(maximum_overshoot, progress - 1.0)
        assert set(t90) == set(representative)
        assert max(t90.values()) <= 0.080
        assert maximum_overshoot <= 0.05
    finally:
        backend.shutdown()


@pytest.mark.parametrize(
    ("kwargs", "message"),
    (
        ({"position_kp": 0.0}, "position_kp"),
        ({"position_kp": math.inf}, "position_kp"),
        ({"joint_damping": 0.0}, "joint_damping"),
        ({"joint_damping": math.nan}, "joint_damping"),
    ),
)
def test_mujoco_backend_rejects_invalid_dynamics(kwargs, message):
    with pytest.raises(ValueError, match=message):
        MujocoBackend("right", **kwargs)


def test_base_mesh_collision_is_disabled_to_prevent_mount_interpenetration():
    backend, _, _ = backend_and_pose("right")
    backend.load()
    try:
        assert len(backend.base_collision_geom_ids) == 1
        geom_id = backend.base_collision_geom_ids[0]
        assert backend.model.geom_contype[geom_id] == 0
        assert backend.model.geom_conaffinity[geom_id] == 0
    finally:
        backend.shutdown()


@pytest.mark.parametrize("hand", ["left", "right"])
def test_open_pose_settles_without_oscillation(hand):
    backend, q21, model = backend_and_pose(hand)
    backend.load()
    try:
        for _ in range(2000):
            backend.command(q21)
            backend.step()
        state = backend.get_state()
        assert all(math.isfinite(value) for value in state.positions.values())
        assert all(math.isfinite(value) for value in state.velocities.values())
        assert max(abs(value) for value in state.velocities.values()) < 0.1
        independent = model.independent_revolute
        rms = math.sqrt(
            sum((q21[name] - state.positions[name]) ** 2 for name in independent)
            / len(independent)
        )
        assert rms < 0.02
        for name, joint in model.revolute.items():
            assert joint.lower - 1e-4 <= state.positions[name] <= joint.upper + 1e-4
    finally:
        backend.shutdown()


def test_hold_captures_measured_pose_and_zeros_velocity():
    backend, q21, _ = backend_and_pose("right", "握拳")
    backend.load()
    try:
        backend.command(q21)
        for _ in range(100):
            backend.step()
        before = backend.get_state()
        backend.hold()
        after = backend.get_state()
        assert after.positions == pytest.approx(before.positions)
        assert max(abs(value) for value in after.velocities.values()) == pytest.approx(0.0)
    finally:
        backend.shutdown()


def test_key_callback_preserves_existing_application_controls():
    backend = MujocoBackend("right")
    for key in (ord(" "), ord("."), ord("L"), ord("+"), ord("-"), ord("E"), ord("Q")):
        backend.key_callback(key)
    assert backend.poll_keys() == {"space", ".", "l", "+", "-", "e", "q"}


def test_dynamic_trajectory_stays_within_mujoco_solver_limit_tolerance():
    hand = "left"
    backend, _, model = backend_and_pose(hand)
    mapper = L20Mapper.for_hand(hand, model)
    source = CsvSource("data/sample_open_fist.csv")
    limiter = CommandRateLimiter(600.0)
    limiter.reset(PresetSource().get("\u5f20\u5f00"))
    maximum_violation = 0.0
    backend.load()
    try:
        for frame in range(2500):
            command = limiter.apply(
                source.sample(frame * backend.time_step).command, backend.time_step
            )
            backend.command(mapper.expand_mimics(mapper.to_q16(command)))
            backend.step()
            state = backend.get_state()
            maximum_violation = max(
                maximum_violation,
                max(
                    max(
                        model.revolute[name].lower - value,
                        value - model.revolute[name].upper,
                        0.0,
                    )
                    for name, value in state.positions.items()
                ),
            )
        assert maximum_violation < 0.001
    finally:
        backend.shutdown()
