"""Vehicle commands, manual deadman and staged parameter edits."""
import json
import math
from pathlib import Path

from PySide6 import QtCore as C, QtGui as G, QtWidgets as W


def button(text, slot):
    widget = W.QPushButton(text)
    widget.clicked.connect(lambda checked=False: slot())
    return widget


def row(*widgets):
    layout = W.QHBoxLayout()
    for widget in widgets:
        layout.addWidget(widget)
    return layout


def spin(low, high, value, suffix=""):
    field = W.QSpinBox()
    field.setRange(low, high)
    field.setValue(value)
    field.setSuffix(suffix)
    return field


def editable(param):
    return param.get("editable", True) not in (False, "never", "readonly", "read_only")


def integral(param):
    return str(param["type"]).lower() not in ("f32", "float", "float32", "double") and all(
        float(param.get(key, 0)).is_integer() for key in ("value", "min", "max", "step")
    )


class Controls(W.QWidget):
    send = C.Signal(int, dict)
    directions = {
        C.Qt.Key_Up: (1, 1), C.Qt.Key_Down: (-1, -1),
        C.Qt.Key_Left: (-1, 1), C.Qt.Key_Right: (1, -1),
    }

    def __init__(self, parent=None):
        super().__init__(parent)
        self.online = False
        self.mode = 0
        self.held = None
        self.params = {}
        self.edits = {}
        self.timer = C.QTimer(self, interval=100)
        self.timer.timeout.connect(self._drive)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.start = button("启动巡线", lambda: self._command(0x10))
        self.stop = button("停车", lambda: self._command(0x11))
        self.start.setStyleSheet("QPushButton:enabled {background:#147967;color:white}")
        layout.addLayout(row(self.start, self.stop))
        self.tabs = W.QTabWidget()
        layout.addWidget(self.tabs)
        self.commands = W.QWidget()
        scroll = W.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.commands)
        self.tabs.addTab(scroll, "车辆控制")
        self._make_commands()
        self._make_parameters()
        self.tabs.currentChanged.connect(self.stop_manual)
        W.QApplication.instance().installEventFilter(self)
        self.reset()
        self.set_online(False)

    def _make_commands(self):
        layout = W.QVBoxLayout(self.commands)
        self.mode_select = W.QComboBox()
        self.mode_select.addItems(["自动巡线", "手动遥控"])
        layout.addLayout(row(self.mode_select, button("切换模式", self._switch_mode)))
        layout.addLayout(row(button("校准陀螺仪", lambda: self._command(0x14)),
                             button("解除急停", lambda: self._command(0x13))))
        calibration = W.QGroupBox("探头校准")
        form = W.QVBoxLayout(calibration)
        self.count = spin(1, 1000, 100, " 次")
        form.addLayout(row(self.count, button("采黑线", lambda: self._sample(0x15)),
                            button("采木板", lambda: self._sample(0x16))))
        self.calibration = W.QLabel()
        self.calibration.setWordWrap(True)
        self.suggest = button("将建议值填入参数表", self._suggest)
        form.addWidget(self.calibration)
        form.addWidget(self.suggest)
        layout.addWidget(calibration)

        self.pad = W.QGroupBox("手动遥控 · 按住方向键或按钮，松开停车")
        pad = W.QGridLayout(self.pad)
        self.speed = spin(1, 190, 60, " PWM")
        pad.addWidget(self.speed, 0, 0, 1, 3)
        for key, label, y, x in [
            (C.Qt.Key_Up, "↑", 1, 1), (C.Qt.Key_Down, "↓", 3, 1),
            (C.Qt.Key_Left, "←", 2, 0), (C.Qt.Key_Right, "→", 2, 2),
        ]:
            arrow = W.QPushButton(label)
            arrow.setFocusPolicy(C.Qt.NoFocus)
            arrow.pressed.connect(lambda k=key: self._begin(k))
            arrow.released.connect(self.stop_manual)
            pad.addWidget(arrow, y, x)
        pad.addWidget(button("停", lambda: self._command(0x11)), 2, 1)
        layout.addWidget(self.pad)
        wheel = W.QGroupBox("轮子测试")
        form = W.QVBoxLayout(wheel)
        self.wheel = W.QComboBox()
        self.wheel.addItems(["左轮", "右轮", "双轮"])
        self.test_pwm = spin(-190, 190, 60, " PWM")
        self.duration = spin(1, 5000, 1000, " ms")
        form.addLayout(row(self.wheel, self.test_pwm))
        form.addLayout(row(self.duration, button("运行测试", self._test)))
        layout.addWidget(wheel)
        telemetry = W.QGroupBox("遥测上报")
        form = W.QVBoxLayout(telemetry)
        self.stream = W.QCheckBox("启用")
        self.stream.setChecked(True)
        self.period = spin(10, 2000, 20, " ms")
        form.addLayout(row(self.stream, self.period, button("应用", self._stream)))
        layout.addWidget(telemetry)
        layout.addStretch()

    def _command(self, cmd, data=None):
        if self.online:
            self.stop_manual()
            self.send.emit(cmd, data or {})

    def _switch_mode(self):
        self._command(0x17, {"mode": self.mode_select.currentIndex()})
        self.setFocus()

    def _sample(self, cmd):
        self._command(cmd, {"count": self.count.value()})

    def _test(self):
        self._command(0x19, {"wheel": self.wheel.currentIndex(), "pwm": self.test_pwm.value(),
                             "duration_ms": self.duration.value()})

    def _stream(self):
        self._command(0x1A, {"enabled": self.stream.isChecked(), "period_ms": self.period.value()})

    def set_online(self, online):
        if not online:
            self.stop_manual()
        self.online = online
        self.commands.setEnabled(online)
        self.start.setEnabled(online and self.mode == 0)
        self.stop.setEnabled(online)
        self.pad.setEnabled(online and self.mode == 1)
        self._enable_edits()

    def set_mode(self, mode):
        if mode == self.mode:
            return
        self.stop_manual()
        self.mode = mode
        self.mode_select.setCurrentIndex(mode)
        self.set_online(self.online)

    def _begin(self, key):
        if self.online and self.mode == 1 and self.tabs.currentIndex() == 0:
            self.held = key
            self._drive()
            self.timer.start()

    def _drive(self):
        if self.held is None:
            return
        left, right = self.directions[self.held]
        pwm = self.speed.value()
        self.send.emit(0x18, {"left": pwm * left, "right": pwm * right})

    def stop_manual(self):
        self.timer.stop()
        if self.held is not None:
            self.held = None
            self.send.emit(0x18, {"left": 0, "right": 0})

    def eventFilter(self, obj, event):
        kind = event.type()
        if kind in (C.QEvent.ApplicationDeactivate, C.QEvent.WindowDeactivate):
            self.stop_manual()
        if kind not in (C.QEvent.KeyPress, C.QEvent.KeyRelease):
            return False
        key = event.key()
        if key not in self.directions:
            return False
        if kind == C.QEvent.KeyRelease and self.held == key:
            if not event.isAutoRepeat():
                self.stop_manual()
            return True
        if (kind != C.QEvent.KeyPress or not self.pad.isVisible() or not self.pad.isEnabled()
                or not self.window().isActiveWindow() or event.modifiers() != C.Qt.NoModifier):
            return False
        focus = W.QApplication.focusWidget()
        if isinstance(focus, (W.QLineEdit, W.QAbstractSpinBox, W.QComboBox, W.QAbstractItemView,
                              W.QPlainTextEdit, W.QTextEdit, W.QAbstractSlider)):
            return False
        if not event.isAutoRepeat():
            self._begin(key)
        return True

    def _make_parameters(self):
        panel = W.QWidget()
        self.tabs.addTab(panel, "在线参数")
        layout = W.QVBoxLayout(panel)
        self.search = W.QLineEdit(placeholderText="按名称或分组查找")
        self.search.textChanged.connect(self._filter)
        layout.addWidget(self.search)
        self.table = W.QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["参数", "车上值", "拟写值"])
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(27)
        self.table.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(W.QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.setHorizontalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, W.QHeaderView.Stretch)
        header.setSectionResizeMode(1, W.QHeaderView.ResizeToContents)
        header.setSectionResizeMode(2, W.QHeaderView.ResizeToContents)
        self.table.currentCellChanged.connect(self._select)
        layout.addWidget(self.table)
        self.description = W.QLabel()
        self.description.setWordWrap(True)
        layout.addWidget(self.description)
        self.editor = W.QDoubleSpinBox()
        self.editor.setKeyboardTracking(False)
        self.editor.valueChanged.connect(self._edit)
        self.slider = W.QSlider(C.Qt.Horizontal)
        self.slider.setRange(0, 1000)
        self.slider.valueChanged.connect(self._slide)
        self.single = button("下发此项", self._send_one)
        layout.addLayout(row(self.editor, self.single))
        layout.addWidget(self.slider)
        self.read_one = button("读回此项", lambda: self._command(0x21, {"id": self.params[self._name()]["id"]}))
        self.read = button("读回参数", lambda: self._command(0x20))
        self.batch = button("下发全部", self._send_all)
        self.save = button("保存到 Flash", lambda: self._command(0x24))
        self.defaults = button("恢复默认", self._defaults)
        layout.addLayout(row(self.read_one, self.read, self.batch))
        layout.addLayout(row(self.save, self.defaults))
        self.load_json = button("导入 JSON", self._load)
        self.save_json = button("导出 JSON", self._save)
        layout.addLayout(row(self.load_json, self.save_json))

    def reset(self):
        self.stop_manual()
        self.set_mode(0)
        self.mode_select.setCurrentIndex(0)
        self.params.clear()
        self.edits.clear()
        self.table.setRowCount(0)
        self.set_calibration({}, {})
        self._select()

    def set_params(self, params):
        current = self._name()
        for param in params:
            name = param["name"]
            self.params[name] = dict(param)
            if name in self.edits and math.isclose(self.edits[name], param["value"], rel_tol=1e-6, abs_tol=1e-8):
                self.edits.pop(name)
        with C.QSignalBlocker(self.table):
            self.table.setRowCount(len(self.params))
            for i, (name, param) in enumerate(self.params.items()):
                for j, value in enumerate((name, f"{param['value']:g}", "")):
                    item = W.QTableWidgetItem(value)
                    item.setToolTip(f"{name}  ·  {param.get('group', '')}  ·  {param.get('unit', '')}")
                    self.table.setItem(i, j, item)
                self._paint_edit(i, name)
                if name == current:
                    self.table.setCurrentCell(i, 0)
        self._filter()
        self._select()
        limit = int(self.params.get("MAX_PWM", {}).get("value", 190))
        self.speed.setMaximum(limit)
        self.test_pwm.setRange(-limit, limit)
        period = self.params.get("TELEMETRY_PERIOD_MS")
        if period:
            self.period.setRange(int(period["min"]), int(period["max"]))
            self.period.setValue(int(period["value"]))

    def _filter(self):
        query = self.search.text().strip().casefold()
        first = None
        for i, (name, param) in enumerate(self.params.items()):
            visible = query in f"{name} {param.get('group', '')}".casefold()
            self.table.setRowHidden(i, not visible)
            if visible and first is None:
                first = i
        i = self.table.currentRow()
        if i < 0 or self.table.isRowHidden(i):
            self.table.setCurrentCell(first if first is not None else -1, 0)

    def _name(self):
        item = self.table.item(self.table.currentRow(), 0)
        return item.text() if item else None

    def focus_param(self, name):
        if name in self.params:
            self.tabs.setCurrentIndex(1)
            self.search.clear()
            self.table.setCurrentCell(list(self.params).index(name), 0)
            self.table.scrollToItem(self.table.currentItem())

    def _enable_edits(self):
        param = self.params.get(self._name())
        writable = bool(param and editable(param))
        self.editor.setEnabled(writable)
        self.slider.setEnabled(writable)
        self.single.setEnabled(self.online and writable)
        self.read_one.setEnabled(self.online and bool(param))
        self.batch.setEnabled(self.online and any(map(editable, self.params.values())))
        for widget in (self.read, self.save, self.defaults):
            widget.setEnabled(self.online)
        self.load_json.setEnabled(bool(self.params))
        self.save_json.setEnabled(bool(self.params))

    def _select(self):
        self._enable_edits()
        name = self._name()
        if name not in self.params:
            self.description.setText("连接后自动读取参数表" if not self.params else "")
            return
        p = self.params[name]
        unit = p.get("unit", "")
        access = "" if editable(p) else "  ·  只读"
        self.description.setText(f"{name}  ·  {p.get('group', '')}{access}\n"
                                 f"{p['min']:g} – {p['max']:g} {unit}   默认 {p['default']:g}")
        value = self.edits.get(name, p["value"])
        with C.QSignalBlocker(self.editor):
            self.editor.setDecimals(0 if integral(p) else 6)
            self.editor.setRange(p["min"], p["max"])
            self.editor.setSuffix(f" {unit}" if unit else "")
            self.editor.setSingleStep(p.get("step") or 1)
            self.editor.setValue(value)
        self._sync_slider(p, value)

    def _sync_slider(self, p, value):
        span = p["max"] - p["min"]
        with C.QSignalBlocker(self.slider):
            self.slider.setValue(round(1000 * (value - p["min"]) / span) if span else 0)

    def _slide(self, position):
        p = self.params[self._name()]
        step = p.get("step") or 1
        delta = (p["max"] - p["min"]) * position / 1000
        value = p["min"] + round(delta / step) * step
        self.editor.setValue(p["max"] if position == 1000 else value)

    def _edit(self, value):
        name = self._name()
        p = self.params[name]
        self._stage(name, value)
        self._sync_slider(p, value)

    def _stage(self, name, value):
        p = self.params[name]
        if value == p["value"]:
            self.edits.pop(name, None)
        else:
            self.edits[name] = int(value) if integral(p) else value
        self._paint_edit(list(self.params).index(name), name)

    def _paint_edit(self, i, name):
        cell = self.table.item(i, 2)
        cell.setText(f"{self.edits[name]:g}" if name in self.edits else "—")
        cell.setForeground(G.QColor("#ffb65a" if name in self.edits else "#8295a5"))

    def _wire(self, name):
        p = self.params[name]
        return {"id": p["id"], "type": p["type"], "value": self.edits.get(name, p["value"])}

    def _send_one(self):
        value = self._wire(self._name())
        if self._valid([value]):
            self._command(0x22, value)

    def _send_all(self):
        values = [self._wire(name) for name, p in self.params.items() if editable(p)]
        if self._valid(values):
            self._command(0x23, {"params": values})

    def _valid(self, changes):
        by_id = {p["id"]: p for p in self.params.values()}
        values = {name: p["value"] for name, p in self.params.items()}
        for change in changes:
            p = by_id[change["id"]]
            value = change["value"]
            if not p["min"] <= value <= p["max"] or (p["name"].endswith("_SIGN") and value == 0):
                W.QMessageBox.warning(self, "参数越界", p["name"])
                return False
            values[p["name"]] = value
        for side in ("LEFT", "RIGHT"):
            white, black = side + "_WHITE_ON", side + "_BLACK_ON"
            if white in values and black in values and values[white] >= values[black]:
                W.QMessageBox.warning(self, "阈值冲突", f"{white} 必须小于 {black}。可成组下发两项。")
                return False
        return True

    def _defaults(self):
        if W.QMessageBox.question(self, "恢复默认", "将车上运行参数恢复为出厂值？") == W.QMessageBox.Yes:
            self.edits.clear()
            self._command(0x25)

    def _save(self):
        path, _ = W.QFileDialog.getSaveFileName(self, "导出参数（含拟写值）", "preset.json", "JSON (*.json)")
        if path:
            values = {name: self.edits.get(name, p["value"]) for name, p in self.params.items()}
            try:
                Path(path).write_text(json.dumps({"version": 1, "params": values}, ensure_ascii=False,
                                                indent=2, allow_nan=False), encoding="utf-8")
            except (OSError, ValueError) as exc:
                W.QMessageBox.warning(self, "导出失败", str(exc))

    def _load(self):
        path, _ = W.QFileDialog.getOpenFileName(self, "载入参数预设", "", "JSON (*.json)")
        if not path:
            return
        try:
            doc = json.loads(Path(path).read_text(encoding="utf-8-sig"))
            if not isinstance(doc, dict):
                raise ValueError("预设必须是 JSON 对象")
            values = doc.get("params", doc)
            if isinstance(values, list):
                values = {p["name"]: p["value"] for p in values}
            if not isinstance(values, dict) or not values:
                raise ValueError("缺少参数表")
            for name, value in values.items():
                if name not in self.params:
                    raise ValueError(f"设备没有参数 {name}")
                p = self.params[name]
                if not isinstance(value, (int, float)) or not p["min"] <= value <= p["max"]:
                    raise ValueError(f"{name} 超出范围或类型错误")
                if integral(p) and not float(value).is_integer():
                    raise ValueError(f"{name} 要求整数")
            for name, value in values.items():
                if editable(self.params[name]):
                    self._stage(name, value)
            self.search.clear()
            self._select()
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            W.QMessageBox.warning(self, "导入失败", str(exc))

    def set_calibration(self, black, white):
        lines = []
        self.suggestions = {}
        for label, data in (("黑线", black), ("木板", white)):
            if data and "left_mean" in data and "right_mean" in data:
                lines.append(f"{label}均值   左 {data['left_mean']:.0f}    右 {data['right_mean']:.0f}")
        for side, label in (("left", "左"), ("right", "右")):
            if not black or not white:
                continue
            lo = white.get(side + "_max", white.get(side + "_mean"))
            hi = black.get(side + "_min", black.get(side + "_mean"))
            if lo is None or hi is None:
                continue
            if hi - lo < 3:
                lines.append(f"{label}侧采样区间重叠或间距太小，请重新采样")
                continue
            on = round(lo + (hi - lo) * 0.65)
            off = round(lo + (hi - lo) * 0.35)
            self.suggestions[side.upper() + "_BLACK_ON"] = on
            self.suggestions[side.upper() + "_WHITE_ON"] = off
            lines.append(f"{label}侧建议   判黑 {on}    判白 {off}")
        self.calibration.setText("\n".join(lines) or "分别在黑线和木板上采样，计算迟滞阈值。")
        self.suggest.setEnabled(bool(self.suggestions))

    def _suggest(self):
        for name, value in self.suggestions.items():
            p = self.params.get(name)
            if p and editable(p) and p["min"] <= value <= p["max"]:
                self._stage(name, value)
        if self.edits:
            self.focus_param(next(iter(self.edits)))
            self._select()
