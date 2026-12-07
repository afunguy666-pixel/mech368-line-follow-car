"""Time-linked plots, vehicle readout and diagnostic navigation."""
from bisect import bisect_left, bisect_right
from datetime import datetime
from math import nan

import pyqtgraph as pg
from PySide6 import QtCore as C, QtGui as G, QtWidgets as W

from protocol import EVENTS, STATES
from .controls import button, row

TEAL = "#43d6bf"
BLUE = "#75b6ff"
GOLD = "#ffcb66"
RED = "#ff817e"
MUTED = "#a6bbca"
MARKERS = {
    "LINE_LOST": RED, "ADVANCE_DONE": MUTED, "SEARCH_START": GOLD, "LINE_FOUND": TEAL,
    "SEARCH_TIMEOUT": RED, "STALL": RED, "OBSTACLE": GOLD, "START_REFUSED": RED,
    "SEARCH_REJECTED": "#d09af4", "ESTOP_TRIGGERED": RED, "FAULT": RED,
}
SOLID = C.Qt.SolidLine
DASH = C.Qt.DashLine
DOT = C.Qt.DotLine
THRESHOLDS = ("LEFT_BLACK_ON", "LEFT_WHITE_ON", "RIGHT_BLACK_ON", "RIGHT_WHITE_ON")
SERIES = [
    [
        ("left_raw", "左", TEAL, SOLID), ("right_raw", "右", BLUE, SOLID),
        ("LEFT_BLACK_ON", "左黑", "#82e5d5", DASH), ("LEFT_WHITE_ON", "左白", TEAL, DOT),
        ("RIGHT_BLACK_ON", "右黑", "#a5d2ff", DASH), ("RIGHT_WHITE_ON", "右白", BLUE, DOT),
        ("left_gate", "左认线", GOLD, DASH), ("right_gate", "右认线", "#e1a3ef", DASH),
    ],
    [
        ("left_rpm", "左实测", TEAL, SOLID), ("right_rpm", "右实测", BLUE, SOLID),
        ("left_target", "左目标", TEAL, DASH), ("right_target", "右目标", BLUE, DASH),
        ("left_pwm", "左 PWM", GOLD, SOLID), ("right_pwm", "右 PWM", "#e1a3ef", SOLID),
    ],
    [("yaw", "航向", TEAL, SOLID), ("search_angle", "找线转角", BLUE, SOLID)],
]


def clock_text(ts):
    return datetime.fromtimestamp(ts).strftime("%H:%M:%S.%f")[:-3]


class Monitor(W.QWidget):
    jump = C.Signal(float, str)

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.state = W.QLabel()
        self.state.setStyleSheet(f"font-size:23px; font-weight:600; color:{TEAL}")
        self.timestamp = W.QLabel()
        layout.addLayout(row(self.state, self.timestamp))
        self.readout = W.QLabel()
        self.readout.setTextFormat(C.Qt.RichText)
        self.readout.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        layout.addWidget(self.readout)

        self.pause = W.QPushButton("暂停")
        self.pause.setCheckable(True)
        self.pause.toggled.connect(self._pause)
        self.follow = W.QPushButton("跟随")
        self.follow.setCheckable(True)
        self.follow.clicked.connect(self._follow)
        self.period = W.QComboBox()
        self.period.addItems(["5 秒", "15 秒", "30 秒", "60 秒", "120 秒"])
        self.period.setCurrentIndex(1)
        self.period.activated.connect(self.resume)
        layout.addLayout(row(self.pause, self.follow, self.period, button("全览", self._fit),
                             button("清除波形", self._clear_plots)))
        splitter = W.QSplitter(C.Qt.Vertical)
        layout.addWidget(splitter, 1)
        self.tabs = W.QTabWidget()
        splitter.addWidget(self.tabs)
        self.plots = []
        self.curves = {}
        self.markers = {}
        self.cursors = []
        self.pwm_view = None
        self.targets_visible = False
        self.hover_label = W.QLabel("移动鼠标查看读数")
        self.hover_label.setWordWrap(True)
        for index, title in enumerate(["探头", "轮速与 PWM", "角度"]):
            self._make_plot(index, title)
        self.tabs.currentChanged.connect(self._tab_changed)
        self.plots[0].sigXRangeChanged.connect(self._invalidate)
        diagnostics = W.QWidget()
        diag_layout = W.QVBoxLayout(diagnostics)
        diag_layout.setContentsMargins(0, 0, 0, 0)
        diag_layout.addWidget(self.hover_label)
        diag_layout.addWidget(W.QLabel("自动诊断"))
        self.issues = W.QListWidget()
        self.issues.setMinimumHeight(42)
        self.issues.itemClicked.connect(self._open)
        self.issues.itemActivated.connect(self._open)
        self.explanation = W.QLabel()
        self.explanation.setWordWrap(True)
        self.explanation.setTextFormat(C.Qt.PlainText)
        self.explanation.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        self.explanation.setVisible(False)
        diag_layout.addWidget(self.issues)
        diag_layout.addWidget(self.explanation)
        splitter.addWidget(diagnostics)
        splitter.setSizes([340, 150])
        splitter.setChildrenCollapsible(False)
        self.reset()

    def _make_plot(self, index, title):
        graph = pg.PlotWidget(background="#101720", axisItems={"bottom": pg.DateAxisItem()})
        graph.setMinimumHeight(140)
        plot = graph.getPlotItem()
        self.plots.append(plot)
        self.tabs.addTab(graph, title)
        plot.setLabel("left", ("ADC", "RPM", "°")[index])
        plot.showGrid(x=True, y=True, alpha=0.15)
        plot.setMenuEnabled(False)
        plot.hideButtons()
        if index:
            plot.setXLink(self.plots[0])
        plot.getViewBox().sigRangeChangedManually.connect(self._manual_range)
        plot.getViewBox().setLimits(minXRange=0.02)
        legend = plot.addLegend(offset=(8, 4), colCount=4, labelTextColor="#d5e7f0", labelTextSize="9pt")
        if index == 1:
            self.motor_legend = legend
            self.pwm_view = pg.ViewBox(enableMenu=False)
            plot.showAxis("right")
            plot.setLabel("right", "PWM")
            plot.scene().addItem(self.pwm_view)
            plot.getAxis("right").linkToView(self.pwm_view)
            self.pwm_view.setXLink(plot)
            self.pwm_view.setMouseEnabled(x=False, y=False)
            self.pwm_view.setAcceptedMouseButtons(C.Qt.NoButton)
            self.pwm_view.setYRange(-255, 255, padding=0)
            plot.getViewBox().sigResized.connect(self._sync_pwm)
            self._sync_pwm()
        for key, label, color, style in SERIES[index]:
            curve = pg.PlotDataItem(pen=pg.mkPen(color, width=1.6 if style == SOLID else 1, style=style),
                                    connect="finite")
            if key.endswith("_pwm"):
                self.pwm_view.addItem(curve)
            else:
                plot.addItem(curve)
            if not key.endswith("_target"):
                legend.addItem(curve, label)
            self.curves[key] = curve
        cursor = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen("#cad3de", style=DOT))
        plot.addItem(cursor, ignoreBounds=True)
        cursor.hide()
        self.cursors.append(cursor)
        graph.scene().sigMouseMoved.connect(lambda point, i=index: self._hover(i, point))

    def _sync_pwm(self):
        view = self.plots[1].getViewBox()
        self.pwm_view.setGeometry(view.sceneBoundingRect())
        self.pwm_view.linkedViewChanged(view, self.pwm_view.XAxis)

    def _tab_changed(self):
        self._sync_pwm()
        self._invalidate()

    def _invalidate(self):
        self.dirty = True

    def _manual_range(self):
        self.follow.setChecked(False)
        self._invalidate()

    def _pause(self, paused):
        self.pause.setText("继续" if paused else "暂停")
        if not paused:
            self._invalidate()

    def _follow(self):
        if self.follow.isChecked():
            self.resume()

    def resume(self):
        self.follow.setChecked(True)
        self.pause.setChecked(False)
        self.anchor = None
        for cursor in self.cursors:
            cursor.hide()
        for plot in self.plots:
            plot.enableAutoRange(axis="y")
        self._invalidate()

    def _show_targets(self, visible):
        if visible == self.targets_visible:
            return
        for side, label in (("left", "左目标"), ("right", "右目标")):
            curve = self.curves[side + "_target"]
            if visible:
                self.motor_legend.addItem(curve, label)
            else:
                self.motor_legend.removeItem(curve)
        self.targets_visible = visible

    def _fit(self):
        if self.times:
            self.follow.setChecked(False)
            self.pause.setChecked(False)
            end = max(self.times[0] + 0.1, self.times[-1])
            self.plots[0].setXRange(self.times[0], end, padding=0.02)
            for plot in self.plots:
                plot.enableAutoRange(axis="y")
            self._invalidate()

    def _clear_plots(self):
        self.times = []
        self.samples = []
        self.event_times = []
        self.events = []
        self.anchor = None
        for curve in self.curves.values():
            curve.clear()
        self._show_targets(False)
        for cursor in self.cursors:
            cursor.hide()
        self._remove_markers()
        self.hover_label.setText("移动鼠标查看读数")
        self.resume()

    def reset(self):
        self._clear_plots()
        self.issues.clear()
        self.explanation.clear()
        self.explanation.hide()
        self.state.setText("等待遥测")
        self.timestamp.clear()
        self.readout.setText("左探头  —　　 右探头  —")

    def sample(self, ts, data, params):
        point = dict(data)
        for key in THRESHOLDS:
            point[key] = params.get(key, nan)
        if not data.get("flags", 0) & 0x100:
            point["left_target"] = point["right_target"] = nan
        if self.times and ts < self.times[-1]:
            index = bisect_right(self.times, ts)
            self.times.insert(index, ts)
            self.samples.insert(index, point)
        else:
            self.times.append(ts)
            self.samples.append(point)
        # Bound the live plot cache independently of session recording.
        if len(self.times) > 100000:
            del self.times[:10000]
            del self.samples[:10000]
            first = bisect_left(self.event_times, self.times[0])
            del self.event_times[:first]
            del self.events[:first]
        self._invalidate()

    def report_event(self, ts, data):
        if data.get("name") in MARKERS:
            index = bisect_right(self.event_times, ts)
            self.event_times.insert(index, ts)
            self.events.insert(index, data["name"])
            self._invalidate()

    def diagnosis(self, item):
        entry = W.QListWidgetItem(f"{clock_text(item.ts)}   {item.title}")
        entry.setData(C.Qt.UserRole, item)
        entry.setToolTip(item.detail)
        entry.setForeground(G.QColor(RED if item.severity in ("error", "critical", "严重") else GOLD))
        self.issues.insertItem(0, entry)
        if self.issues.count() > 5000:
            self.issues.takeItem(5000)

    def _open(self, entry):
        item = entry.data(C.Qt.UserRole)
        # Seeking backwards can rebuild the replay and clear this list.
        self.jump.emit(item.ts, item.parameter or "")
        self.explanation.setText(item.detail)
        self.explanation.show()

    def _nearest(self, ts):
        right = bisect_left(self.times, ts)
        if right and (right == len(self.times) or ts - self.times[right - 1] < self.times[right] - ts):
            return right - 1
        return right

    def seek(self, ts):
        self.follow.setChecked(False)
        self.pause.setChecked(False)
        self.anchor = ts
        self.plots[0].setXRange(ts - 2.5, ts + 2.5, padding=0)
        for cursor in self.cursors:
            cursor.setPos(ts)
            cursor.show()
        self._invalidate()
        self.refresh()

    def _hover(self, index, point):
        if not self.times or not self.plots[index].sceneBoundingRect().contains(point):
            return
        ts = self.plots[index].getViewBox().mapSceneToView(point).x()
        i = self._nearest(ts)
        data = self.samples[i]
        for cursor in self.cursors:
            cursor.setPos(self.times[i])
            cursor.show()
        values = [clock_text(self.times[i])]
        for key, label, _, _ in SERIES[index]:
            value = data.get(key)
            if value is not None and value == value:
                values.append(f"{label} {value:g}")
        if index == 0:
            values.append(f"峰值 {data.get('left_peak', '—')} / {data.get('right_peak', '—')}")
            values.append(f"连续命中 {data.get('left_hits', '—')} / {data.get('right_hits', '—')}")
        self.hover_label.setText("   ".join(values))

    def _remove_markers(self):
        for (_, index, _), line in self.markers.items():
            self.plots[index].removeItem(line)
        self.markers.clear()

    def _draw_markers(self, lo, hi, index):
        begin = bisect_left(self.event_times, lo)
        end = bisect_right(self.event_times, hi)
        visible = {(self.event_times[i], index, self.events[i]) for i in range(begin, end)}
        for key in self.markers.keys() - visible:
            self.plots[key[1]].removeItem(self.markers.pop(key))
        for key in visible - self.markers.keys():
            ts, _, name = key
            color = MARKERS[name]
            label = EVENTS.get(name, name)
            line = pg.InfiniteLine(ts, angle=90, pen=pg.mkPen(color, style=DASH),
                                   label=label,
                                   labelOpts={"position": 0.16, "color": color})
            line.setToolTip(f"{clock_text(ts)}  {label}")
            self.plots[index].addItem(line, ignoreBounds=True)
            self.markers[key] = line
        # Keep every event line. Reserve enough horizontal space for each label.
        width = max(1, self.plots[index].getViewBox().width())
        next_label = lo
        for key in sorted(visible):
            label = self.markers[key].label
            show = key[0] >= next_label
            label.setVisible(show)
            if show:
                next_label = key[0] + 120 * (hi - lo) / width

    def _dashboard(self, ts, data):
        self.state.setText(STATES.get(data.get("state"), "未知状态"))
        self.timestamp.setText(clock_text(ts))
        rows = []
        for side, label, color in (("left", "左", TEAL), ("right", "右", BLUE)):
            decision = "● 黑" if data.get(side + "_black") else "○ 白"
            rpm = data.get(side + "_rpm", 0)
            pwm = data.get(side + "_pwm", 0)
            target = f" / {data[side + '_target']:.1f}" if data.get("flags", 0) & 0x100 else ""
            rows.append(f"<tr><td style='color:{color}'><b>{label} {data.get(side + '_raw', 0)}</b> "
                        f"{decision}</td><td>{rpm:.1f}{target} RPM</td><td>PWM {pwm:+d}</td></tr>")
        mv = data.get("battery_mv", 0)
        battery = f"{mv / 1000:.2f} V" if mv else "未接"
        rows.append(f"<tr><td>航向 {data.get('yaw', 0):.1f}°</td>"
                    f"<td>找线 {data.get('search_angle', 0):.1f}°</td>"
                    f"<td>{data.get('distance_mm', 0):g} mm</td></tr>")
        rows.append(f"<tr><td>循环 {data.get('loop_us', 0) / 1000:.2f} ms</td>"
                    f"<td>峰值 {data.get('loop_max_us', 0) / 1000:.2f} ms</td>"
                    f"<td>电池 {battery}</td></tr>")
        self.readout.setText("<table width='100%' cellspacing='3'>" + "".join(rows) + "</table>")

    def refresh(self):
        if not self.dirty:
            return
        if self.times:
            i = self._nearest(self.anchor) if self.anchor is not None else -1
            self._dashboard(self.times[i], self.samples[i])
        if self.pause.isChecked():
            self.dirty = False
            return
        if self.times and self.follow.isChecked():
            span = (5, 15, 30, 60, 120)[self.period.currentIndex()]
            end = self.times[-1] + span * 0.02
            self.plots[0].setXRange(end - span, end, padding=0)
        lo, hi = self.plots[0].viewRange()[0]
        index = self.tabs.currentIndex()
        first = max(0, bisect_left(self.times, lo) - 1)
        last = bisect_right(self.times, hi) + 1
        times = self.times[first:last]
        points = self.samples[first:last]
        if index == 1:
            self._show_targets(any(p.get("flags", 0) & 0x100 for p in points))
        for key, _, _, _ in SERIES[index]:
            curve = self.curves[key]
            if key.endswith("_target") and not self.targets_visible:
                curve.clear()
                continue
            values = [p.get(key, nan) for p in points]
            if key in THRESHOLDS and times:
                # A parameter change takes effect at its first sample.
                curve.setData(times, values, stepMode="right")
            else:
                curve.setData(times, values)
        self._draw_markers(lo, hi, index)
        self.dirty = False
