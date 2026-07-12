"""Non-blocking point-line visualization for raw L20 command trajectories."""

from __future__ import annotations

from dataclasses import dataclass
import multiprocessing
from queue import Empty, Full
from typing import TYPE_CHECKING, Any, Iterable

from .sources import MotionSample

if TYPE_CHECKING:
    from .app import FrameSnapshot


PLOT_GROUPS = (
    (0, 1, 2, 3, 4),
    (5, 6, 7, 8, 9),
    (10, 11, 12, 13, 14),
    (15, 16, 17, 18, 19),
)
PLOT_TITLES = ("五指基部弯曲", "五指侧摆", "拇指旋转与保留槽", "五指指尖弯曲")


@dataclass(frozen=True, slots=True)
class TrajectorySeries:
    times: tuple[float, ...]
    values: tuple[tuple[float, ...], ...]
    groups: tuple[tuple[int, ...], ...] = PLOT_GROUPS


@dataclass(frozen=True, slots=True)
class PlotUpdate:
    playback_time: float
    command20: tuple[float, ...]
    actual_command20: tuple[float, ...] | None


def build_trajectory_series(samples: Iterable[MotionSample]) -> TrajectorySeries:
    sequence = tuple(samples)
    if not sequence:
        raise ValueError("trajectory window requires at least one motion sample")
    times = tuple(float(sample.timestamp) for sample in sequence)
    values = tuple(
        tuple(float(sample.command.values[slot]) for sample in sequence)
        for slot in range(20)
    )
    return TrajectorySeries(times, values)


def publish_latest(queue: Any, update: PlotUpdate | None) -> None:
    try:
        queue.put_nowait(update)
        return
    except Full:
        pass
    try:
        queue.get_nowait()
    except Empty:
        pass
    try:
        queue.put_nowait(update)
    except Full:
        return


def _trajectory_process_main(series: TrajectorySeries, updates: Any) -> None:
    from PyQt5 import QtCore, QtWidgets
    import pyqtgraph as pg

    pg.setConfigOptions(antialias=True)
    app = QtWidgets.QApplication([])
    window = pg.GraphicsLayoutWidget(show=True, title="LinkerHand L20 原始数据轨迹")
    window.resize(1100, 850)
    cursors = []
    target_markers: dict[int, Any] = {}
    actual_markers: dict[int, Any] = {}

    for row, (title, group) in enumerate(zip(PLOT_TITLES, series.groups, strict=True)):
        plot = window.addPlot(row=row, col=0, title=title)
        plot.setLabel("bottom", "时间", units="s")
        plot.setLabel("left", "SDK 原始值", units="0..255")
        plot.setYRange(0, 255, padding=0.03)
        plot.showGrid(x=True, y=True, alpha=0.25)
        plot.addLegend(offset=(8, 8))
        cursor = pg.InfiniteLine(pos=0.0, angle=90, movable=False, pen=pg.mkPen("w", width=1))
        plot.addItem(cursor)
        cursors.append(cursor)
        for color_index, slot in enumerate(group):
            reserved = 11 <= slot <= 14
            color = (130, 130, 130) if reserved else pg.intColor(color_index, hues=5)
            plot.plot(
                series.times,
                series.values[slot],
                pen=pg.mkPen(color, width=1.5),
                symbol="o",
                symbolSize=4,
                symbolBrush=color,
                symbolPen=None,
                name=f"槽 {slot:02d}" + ("（保留）" if reserved else ""),
            )
            target_markers[slot] = plot.plot(
                [], [], pen=None, symbol="o", symbolSize=8, symbolBrush=color
            )
            actual_markers[slot] = plot.plot(
                [], [], pen=None, symbol="x", symbolSize=9,
                symbolPen=pg.mkPen(color, width=2)
            )

    def consume_updates() -> None:
        latest: PlotUpdate | None = None
        should_close = False
        while True:
            try:
                item = updates.get_nowait()
            except Empty:
                break
            if item is None:
                should_close = True
            else:
                latest = item
        if should_close:
            window.close()
            app.quit()
            return
        if latest is None:
            return
        for cursor in cursors:
            cursor.setPos(latest.playback_time)
        for slot in range(20):
            target_markers[slot].setData(
                [latest.playback_time], [latest.command20[slot]]
            )
            if latest.actual_command20 is None:
                actual_markers[slot].setData([], [])
            else:
                actual_markers[slot].setData(
                    [latest.playback_time], [latest.actual_command20[slot]]
                )

    timer = QtCore.QTimer()
    timer.timeout.connect(consume_updates)
    timer.start(33)
    app.exec_()


class TrajectoryMonitor:
    def __init__(self, samples: Iterable[MotionSample]) -> None:
        self.series = build_trajectory_series(samples)
        self._context = multiprocessing.get_context("spawn")
        self._queue: Any | None = None
        self._process: Any | None = None

    @property
    def is_running(self) -> bool:
        return bool(self._process is not None and self._process.is_alive())

    def start(self) -> None:
        if self._process is not None:
            return
        self._queue = self._context.Queue(maxsize=1)
        self._process = self._context.Process(
            target=_trajectory_process_main,
            args=(self.series, self._queue),
            name="l20-trajectory-window",
        )
        self._process.start()

    def publish(self, snapshot: "FrameSnapshot") -> None:
        if self._queue is None:
            return
        publish_latest(
            self._queue,
            PlotUpdate(
                snapshot.playback_time,
                tuple(snapshot.command20),
                None if snapshot.actual_command20 is None else tuple(snapshot.actual_command20),
            ),
        )

    def close(self, timeout: float = 3.0) -> None:
        process = self._process
        queue = self._queue
        if process is None:
            return
        if queue is not None:
            publish_latest(queue, None)
        process.join(timeout=max(0.0, float(timeout)))
        if process.is_alive():
            process.terminate()
            process.join(timeout=1.0)
        if queue is not None:
            queue.close()
            queue.cancel_join_thread()
        self._process = None
        self._queue = None

    def __enter__(self) -> "TrajectoryMonitor":
        self.start()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()
