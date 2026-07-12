import json

from l20_sim.app import SimulationApp
from l20_sim.backend import BackendState
from l20_sim.mapping import L20Mapper
from l20_sim.model import validate_l20_model
from l20_sim.paths import urdf_path
from l20_sim.sources import PresetSource, StaticSource
from l20_sim.recorder import FrameRecorder


class CountingBackend:
    backend_name = "counting"
    time_step = 1.0 / 240.0

    def __init__(self, keys_by_poll=None):
        self.loaded = False
        self.commands = 0
        self.steps = 0
        self.closed = False
        self.holds = 0
        self.status_texts = []
        self.keys_by_poll = list(keys_by_poll or [])

    def load(self):
        self.loaded = True

    def command(self, q21):
        self.commands += 1

    def step(self):
        self.steps += 1

    def get_state(self):
        return BackendState({}, {}, [], self.steps * self.time_step)

    def poll_keys(self):
        return self.keys_by_poll.pop(0) if self.keys_by_poll else set()

    def hold(self):
        self.holds += 1

    def set_status_text(self, text):
        self.status_texts.append(text)

    def shutdown(self):
        self.closed = True


def make_app(backend, *, recorder=None, frame_sink=None):
    model = validate_l20_model(urdf_path("right"))
    mapper = L20Mapper.for_hand("right", model)
    source = StaticSource(PresetSource().motion_sample("张开"))
    safe = PresetSource().get("张开")
    return SimulationApp(
        mapper, source, backend, safe_command=safe, recorder=recorder,
        frame_sink=frame_sink, real_time=False
    )


def test_finite_application_run_closes_backend():
    backend = CountingBackend()
    app = make_app(backend)
    result = app.run(max_frames=3)
    assert result.frames == 3
    assert backend.commands == 3
    assert backend.steps == 3
    assert backend.closed


def test_pause_and_single_step_commands_once():
    backend = CountingBackend()
    app = make_app(backend)
    app.handle_key("space")
    app.handle_key(".")
    app.run(max_frames=3)
    assert backend.commands == 1
    assert backend.steps == 3


def test_emergency_stop_prevents_hardware_commands():
    backend = CountingBackend()
    app = make_app(backend)
    app.handle_key("e")
    result = app.run(max_frames=3)
    assert result.emergency_stopped
    assert backend.commands == 0
    assert backend.steps == 0
    assert backend.holds == 1


def test_mid_motion_emergency_stop_holds_and_sends_no_more_targets():
    backend = CountingBackend([set(), {"e"}, set()])
    app = make_app(backend)
    app.run(max_frames=3)
    assert backend.commands == 1
    assert backend.holds == 1
    assert backend.steps == 1


def test_speed_controls_are_bounded():
    app = make_app(CountingBackend())
    for _ in range(20):
        app.handle_key("-")
    assert app.speed == 0.1
    for _ in range(50):
        app.handle_key("+")
    assert app.speed == 4.0


def test_paused_frames_are_logged_and_status_is_visible(tmp_path):
    backend = CountingBackend()
    app = make_app(backend)
    app.recorder = FrameRecorder(tmp_path / "paused.jsonl")
    app.handle_key("space")
    app.run(max_frames=3)
    lines = (tmp_path / "paused.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(lines) == 3
    assert all(json.loads(line)["paused"] for line in lines)
    assert any("PAUSED" in status for status in backend.status_texts)


def test_frame_record_contains_backend_targets_and_stability(tmp_path):
    backend = CountingBackend()
    path = tmp_path / "frames.jsonl"
    app = make_app(backend, recorder=FrameRecorder(path))
    app.run(max_frames=2)
    row = json.loads(path.read_text(encoding="utf-8").splitlines()[-1])
    assert row["backend"] == "counting"
    assert set(row["q21_target"]) == set(app.mapper.model.revolute)
    assert row["q21_velocity"] == {}
    assert isinstance(row["max_abs_velocity"], float)
    assert isinstance(row["tracking_rms_error"], float)
    assert isinstance(row["settled"], bool)


def test_frame_sink_receives_backend_independent_snapshots():
    snapshots = []
    app = make_app(CountingBackend(), frame_sink=snapshots.append)
    app.run(max_frames=2)
    assert len(snapshots) == 2
    assert snapshots[-1].playback_time > snapshots[0].playback_time
    assert len(snapshots[-1].command20) == 20
    assert set(snapshots[-1].q21_target) == set(app.mapper.model.revolute)
    assert snapshots[-1].actual_command20 is None
