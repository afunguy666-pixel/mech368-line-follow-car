"""Wire serial and playback events into the same transaction, plot and diagnostic views."""
from pathlib import Path
import time

from PySide6 import QtCore as C, QtWidgets as W

from core import Transactions
from diagnostics import Diagnostics
from protocol import Event, Parser, encode
from recording import Recorder, Replay
from transport.serial_worker import Link, PortScanner
from .controls import button, row
from .panels import Controls, Monitor, Log


class SessionLoader(C.QThread):
    loaded = C.Signal(object)
    failed = C.Signal(str)

    def __init__(self, path, parent):
        super().__init__(parent)
        self.path = path

    def run(self):
        try:
            session = Replay(self.path)
            if not session.events:
                raise ValueError("记录中没有可回放的事件")
            self.loaded.emit(session)
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
            self.failed.emit(str(exc))


class MainWindow(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("MECH368  ·  双探头巡线调试")
        self.resize(1460, 900)
        documents = C.QStandardPaths.writableLocation(C.QStandardPaths.DocumentsLocation)
        self.root = Path(documents) / "MECH368" / "sessions"
        self.link = self.recorder = self.replay = self.loader = None
        self.ready = self.closing = self.playing = False
        self.scanner = PortScanner(self)
        self.scanner.ports.connect(self.update_ports)
        self._build_ui()
        self.reset_views()
        self.update_buttons()
        self.scan()
        self.scan_timer = C.QTimer(self, interval=3000)
        self.scan_timer.timeout.connect(self.scan)
        self.scan_timer.start()
        self.timer = C.QTimer(self, interval=40)
        self.timer.timeout.connect(self.refresh)
        self.timer.start()

    def _build_ui(self):
        central = W.QWidget()
        self.setCentralWidget(central)
        layout = W.QVBoxLayout(central)
        brand = W.QLabel("MECH 368")
        brand.setObjectName("brand")
        self.port = W.QComboBox()
        self.port.setEditable(True)
        self.port.addItems(["COM9", "SIM"])
        self.port.setToolTip("选择串口，或选择 SIM 使用模拟小车")
        self.baud = W.QComboBox()
        self.baud.setEditable(True)
        self.baud.addItems(["115200", "57600", "38400", "19200", "9600", "230400", "460800"])
        self.connect_btn = button("连接", self.connect_device)
        self.connection = W.QLabel("未连接")
        self.record = W.QCheckBox("日志记录")
        self.record.toggled.connect(self.toggle_recording)
        self.record.setToolTip("勾选开始记录，取消勾选结束并保存会话")
        self.folder = button("记录目录", self.choose_folder)
        self.folder.setToolTip(str(self.root))
        self.open_btn = button("打开回放", self.open_replay)
        self.emergency = button("■  急停", self.estop)
        self.emergency.setObjectName("emergency")
        self.emergency.setShortcut("Esc")
        self.emergency.setToolTip("急停并锁存  Esc")
        bar = row(brand, self.port, self.baud, button("刷新", self.scan), self.connect_btn,
                  self.connection, self.record, self.folder, self.open_btn, self.emergency)
        bar.setStretch(5, 1)
        layout.addLayout(bar)
        self.player = W.QWidget()
        self.play = button("播放", self.toggle_play)
        self.speed = W.QComboBox()
        self.speed.addItems(["0.25×", "0.5×", "1×", "2×", "4×", "8×"])
        self.speed.setCurrentIndex(2)
        self.position = W.QSlider(C.Qt.Horizontal)
        self.position.setRange(0, 100000)
        self.position.valueChanged.connect(self.scrub)
        self.elapsed = W.QLabel()
        self.player.setLayout(row(self.play, self.speed, self.position, self.elapsed,
                                  button("退出回放", self.exit_replay)))
        layout.addWidget(self.player)
        self.controls = Controls()
        self.monitor = Monitor()
        self.log = Log()
        self.controls.send.connect(self.send)
        self.monitor.jump.connect(self.jump)
        self.log.jump.connect(self.jump)
        right = W.QWidget()
        right_layout = W.QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.addWidget(self.log)
        self.format = W.QComboBox()
        self.format.addItems(["文本", "HEX"])
        self.custom = W.QLineEdit(placeholderText="文本自动加换行，HEX 按原字节发送")
        self.custom.returnPressed.connect(self.send_custom)
        self.custom_btn = button("发送", self.send_custom)
        right_layout.addLayout(row(self.format, self.custom, self.custom_btn))
        split = W.QSplitter()
        for panel in (self.controls, self.monitor, right):
            split.addWidget(panel)
        split.setChildrenCollapsible(False)
        split.setSizes([320, 620, 470])
        layout.addWidget(split, 1)
        self.status = W.QLabel()
        self.statusBar().addWidget(self.status, 1)

    def reset_views(self):
        self.controls.reset()
        self.monitor.reset()
        self.log.reset()
        self.transactions = Transactions()
        self.diagnostics = Diagnostics()
        self.params, self.values, self.baseline = {}, {}, {}
        self.black, self.white = {}, {}
        self.seq = 1
        self.pending_reads = {}
        self.verify = {}
        self.start_stream = False
        self.pending_jump = None
        self.dirty_params = False
        self.last_sample = None
        self.period = None

    def scan(self):
        if not self.scanner.isRunning() and not self.link and not self.port.view().isVisible():
            self.scanner.start()

    def update_ports(self, ports):
        current = self.port.currentText()
        if self.link or self.port.hasFocus():
            return
        self.port.clear()
        self.port.addItems(list(dict.fromkeys([*ports, "SIM", current or "COM9"])))
        self.port.setCurrentText(current or "COM9")

    def update_buttons(self):
        live = self.link is not None
        replay = self.replay is not None
        self.connect_btn.setText("断开" if live else "连接")
        self.connect_btn.setEnabled(not replay and not self.loader and not (live and self.link.closing))
        self.port.setEnabled(not live and not replay)
        self.baud.setEnabled(not live and not replay)
        self.open_btn.setEnabled(not live and not self.loader)
        self.folder.setEnabled(not self.recorder)
        self.record.setEnabled(not replay)
        self.player.setVisible(replay)
        self.controls.set_online(self.ready and live and not self.link.closing)
        for widget in (self.custom, self.custom_btn, self.emergency):
            widget.setEnabled(live and not self.link.closing)

    def notice(self, message, error=False, disconnect=False):
        self.consume(Event(direction="SYSTEM", kind="error" if error else "system",
                           data=dict(message=message, disconnect=disconnect)))
        if error:
            self.connection.setText(message[:70])
            self.connection.setToolTip(message)

    def connect_device(self):
        if self.link:
            self.disconnect_device()
            return
        if self.replay or self.loader:
            return
        port = self.port.currentText().strip()
        try:
            baud = int(self.baud.currentText())
            if baud <= 0 or not port:
                raise ValueError
        except ValueError:
            self.notice("请填写串口和正整数波特率", True)
            return
        self.reset_views()
        self.ready = False
        self.link = Link(port, baud)
        self.link.opened.connect(self.handshake)
        self.link.batch.connect(self.process_batch)
        self.link.stopped.connect(self.disconnected)
        self.link.finished.connect(self.link.deleteLater)
        self.connection.setText("正在连接…")
        self.connection.setToolTip("")
        self.toggle_recording(self.record.isChecked())
        self.notice(f"连接 {port} · {baud}")
        self.update_buttons()
        self.link.start()

    def handshake(self):
        if self.link and not self.link.closing:
            self.connection.setText("等待协议握手")
            # V1 HELLO seq=2 contains no legacy motor command bytes.
            self.send(1, {"version": 1})

    def disconnect_device(self):
        self.controls.stop_manual()
        stop = self.command(0x11, {}) if self.ready else None
        self.link.shutdown(stop)
        self.update_buttons()

    def disconnected(self, reason):
        unexpected = not self.link.closing or "异常" in reason
        self.ready = False
        self.link.wait()
        self.link = None
        self.connection.setText(reason[:70])
        self.notice(reason, unexpected, True)
        self.stop_recording()
        self.update_buttons()
        if self.closing:
            self.close()

    def choose_folder(self):
        path = W.QFileDialog.getExistingDirectory(self, "选择会话保存目录", str(self.root))
        if path:
            self.root = Path(path)
            self.folder.setToolTip(path)

    def toggle_recording(self, enabled):
        if not enabled:
            self.stop_recording()
        elif self.link and not self.recorder:
            try:
                self.recorder = Recorder(self.root, self.link.port, self.link.baud,
                                         list(self.params.values()), self.baseline)
                self.notice(f"开始记录 · {self.recorder.path}")
                if self.ready:
                    self.send(0x20, {})
            except OSError as exc:
                self.record.setChecked(False)
                self.notice(str(exc), True)
        self.update_buttons()

    def stop_recording(self):
        if self.recorder:
            saved = self.recorder
            self.notice("结束记录")
            self.recorder = None
            try:
                saved.close()
                self.notice(f"记录已保存 · {saved.path}")
            except OSError as exc:
                self.notice(str(exc), True)
            self.update_buttons()

    def command(self, cmd, data):
        self.seq = self.seq % 0xffffffff + 1
        if cmd == 0x22 and data.get("id") in self.params:
            data = dict(data, _name=self.params[data["id"]]["name"])
        return Event(direction="TX", kind="command", cmd=cmd, seq=self.seq,
                     data=dict(data, _ack_ms=self.log.ack_ms.value()), raw=encode(cmd, self.seq, data))

    def send(self, cmd, data):
        if not self.link or self.link.closing:
            return
        try:
            self.link.submit(self.command(cmd, data))
        except ValueError as exc:
            self.notice(str(exc), True)

    def estop(self):
        if not self.link:
            return
        self.controls.stop_manual()
        if self.ready:
            self.send(0x12, {})
        else:
            self.link.submit(Event(direction="TX", kind="text", cmd=0x11,
                                   raw=b"s\n", data={"message": "握手未完成，发送文本停车"}))

    def send_custom(self):
        if not self.link or not self.custom.text().strip():
            return
        try:
            text = self.custom.text()
            binary = self.format.currentIndex() == 1
            raw = bytes.fromhex(text) if binary else (text + "\n").encode()
            parsed = Parser().feed(raw)
            if len(parsed) == 1 and parsed[0].kind == "command" and parsed[0].raw == raw:
                event = parsed[0]
                if not event.seq or event.seq <= self.seq:
                    raise ValueError(f"自定义命令请使用大于 {self.seq} 的新 seq")
                self.seq = event.seq
                event.direction = "TX"
                event.data["_ack_ms"] = self.log.ack_ms.value()
            else:
                event = Event(direction="TX", kind="raw" if binary else "text",
                              raw=raw, data={"message": text})
            self.link.submit(event)
        except ValueError as exc:
            self.notice(str(exc), True)

    def process_batch(self, batch):
        for item in batch:
            if isinstance(item, tuple):
                if self.recorder:
                    self.recorder.raw(*item)
            else:
                self.consume(item)

    def rows(self, rows):
        for item in rows:
            self.log.upsert(item)
            if self.recorder:
                self.recorder.row(item)
            if self.link and item.seq == 2 and item.status == "timeout" and not self.ready:
                self.connection.setText("握手超时，请检查固件后重连")

    def merge_params(self, entries):
        for p in entries:
            self.params[p["id"]] = p
            self.values[p["name"]] = p["value"]
        self.dirty_params = True

    def consume(self, event):
        if self.recorder:
            self.recorder.feed(event)
        self.rows(self.transactions.tick(event.ts))
        self.rows(self.transactions.feed(event))
        d = event.data
        if self.link and event.kind == "command" and event.cmd in (0x22, 0x23):
            changes = [d] if event.cmd == 0x22 else d["params"]
            self.pending_reads[event.seq] = {p["id"]: p["value"] for p in changes}
        elif event.kind in ("progress", "params", "result") and not d.get("code"):
            if d.get("params"):
                self.merge_params(d["params"])
                if event.seq in self.verify:
                    expected, received = self.verify[event.seq]
                    received.update({p["id"]: p["value"] for p in d["params"]})
        if event.kind == "result":
            self.result(event)
        elif event.kind == "telemetry":
            self.controls.set_mode(d["mode"])
            self.monitor.sample(event.ts, d, self.values)
            if self.last_sample and event.ts > self.last_sample:
                delta = event.ts - self.last_sample
                self.period = delta if self.period is None else self.period * 0.9 + delta * 0.1
            self.last_sample = event.ts
        elif event.kind == "event":
            self.monitor.report_event(event.ts, d)
        for issue in self.diagnostics.feed(event, self.values, self.baseline):
            self.monitor.diagnosis(issue)
            if self.recorder:
                self.recorder.diagnosis(issue)

    def result(self, event):
        d = event.data
        cmd = d.get("original_cmd")
        if d.get("code"):
            self.pending_reads.pop(event.seq, None)
            self.verify.pop(event.seq, None)
            return
        if cmd in (0x15, 0x16):
            if cmd == 0x15:
                self.black = d
            else:
                self.white = d
                self.baseline = {s: d[s+"_mean"] for s in ("left", "right") if s+"_mean" in d}
            self.controls.set_calibration(self.black, self.white)
        if "mode" in d:
            self.controls.set_mode(d["mode"])
        if not self.link or self.link.closing:
            return
        if cmd == 1 and not self.ready and event.seq == 2:
            if d.get("version") != 1:
                self.notice("协议版本不兼容", True)
                return
            self.ready = True
            self.connection.setText("模拟小车" if self.link.port == "SIM" else "已连接 · " + self.link.port)
            self.update_buttons()
            self.start_stream = True
            self.send(0x20, {})
            self.send(3, {})
        elif cmd == 0x20 and self.start_stream:
            self.start_stream = False
            self.send(0x1A, {"enabled": True, "period_ms": self.values.get("TELEMETRY_PERIOD_MS", 20)})
        elif cmd in (0x22, 0x23, 0x25, 0x26):
            expected = self.pending_reads.pop(event.seq, {})
            if len(expected) == 1:
                self.send(0x21, {"id": next(iter(expected))})
            else:
                self.send(0x20, {})
            self.verify[self.seq] = (expected, {})
        if event.seq in self.verify:
            expected, actual = self.verify.pop(event.seq)
            mismatch = [str(key) for key, value in expected.items() if actual.get(key) != value]
            if mismatch or not actual:
                self.notice("参数读回不一致 · ID " + ", ".join(mismatch), True)
            else:
                self.notice(f"参数读回确认 · {len(actual)} 项")

    def open_replay(self):
        path = W.QFileDialog.getExistingDirectory(self, "打开会话文件夹", str(self.root))
        if path:
            self.loader = SessionLoader(path, self)
            self.loader.loaded.connect(self.load_replay)
            self.loader.failed.connect(lambda msg: self.notice("回放失败 · " + msg, True))
            self.loader.finished.connect(self.load_finished)
            self.update_buttons()
            self.loader.start()

    def load_finished(self):
        self.loader.deleteLater()
        self.loader = None
        self.update_buttons()

    def load_replay(self, session):
        self.replay = session
        self.connection.setText("回放 · " + session.path.name)
        self.connection.setToolTip(session.warning or str(session.path))
        self.begin = session.events[0].ts
        self.end = session.events[-1].ts
        self.restart_replay()
        self.update_buttons()
        self.set_playing(True)

    def restart_replay(self):
        self.reset_views()
        self.merge_params(self.replay.params)
        self.baseline = dict(self.replay.baseline)
        self.index = 0
        self.cursor = self.target = self.begin

    def exit_replay(self):
        self.set_playing(False)
        self.replay = None
        self.reset_views()
        self.connection.setText("未连接")
        self.update_buttons()

    def set_playing(self, playing):
        self.playing = playing
        self.play.setText("暂停" if playing else "播放")
        self.previous_tick = time.monotonic()
        if playing:
            self.pending_jump = None
            self.monitor.resume()

    def toggle_play(self):
        if not self.playing and self.cursor >= self.end:
            self.restart_replay()
        self.set_playing(not self.playing)

    def scrub(self, value):
        if self.replay:
            self.set_playing(False)
            self.pending_jump = None
            self.monitor.resume()
            self.seek(self.begin + (self.end - self.begin) * value / 100000)

    def seek(self, ts):
        if ts < self.cursor:
            self.restart_replay()
        self.target = ts

    def jump(self, ts, parameter=""):
        if self.replay:
            self.set_playing(False)
            self.seek(ts)
            self.pending_jump = (ts, parameter)
            return
        self.locate(ts, parameter)

    def locate(self, ts, parameter):
        self.monitor.seek(ts)
        self.log.seek(ts)
        if parameter:
            self.controls.focus_param(parameter)

    def advance_replay(self):
        now = time.monotonic()
        if self.playing:
            speed = float(self.speed.currentText()[:-1])
            self.target = min(self.end, self.target + (now - self.previous_tick) * speed)
        self.previous_tick = now
        # Reconstruct in bounded batches so long seeks leave the UI responsive.
        deadline = now + 0.016
        events = self.replay.events
        while self.index < len(events) and events[self.index].ts <= self.target:
            event = events[self.index]
            self.consume(event)
            self.cursor = event.ts
            self.index += 1
            if time.monotonic() >= deadline:
                return
        self.cursor = self.target
        self.rows(self.transactions.tick(self.cursor))
        if self.cursor >= self.end and self.playing:
            self.set_playing(False)
        if not self.position.isSliderDown():
            with C.QSignalBlocker(self.position):
                self.position.setValue(round(100000 * (self.cursor-self.begin) / max(1e-6, self.end-self.begin)))
        self.elapsed.setText(f"{self.cursor-self.begin:.2f} / {self.end-self.begin:.2f} s")

    def refresh(self):
        if self.replay:
            self.advance_replay()
        else:
            self.rows(self.transactions.tick(time.time()))
        if self.recorder and self.recorder.error:
            self.record.setChecked(False)
        if self.dirty_params:
            self.controls.set_params(list(self.params.values()))
            self.dirty_params = False
        if self.pending_jump and self.cursor >= self.target:
            self.locate(*self.pending_jump)
            self.pending_jump = None
        self.monitor.refresh()
        stats = self.transactions.stats
        now = self.cursor if self.replay else time.time()
        hz = 1/self.period if self.period and now - self.last_sample < max(1, 2*self.period) else 0
        self.status.setText(
            "命令 {total}    成功率 {success_rate:.1f}%    失败 {failed}    超时 {timeout}"
            "    平均 ACK {avg_ack_ms:.1f} ms    遥测 ".format(**stats)
            + f"{hz:.1f} Hz    丢帧 {stats['loss_rate']:.2f}%"
            + ("    ● 正在记录" if self.recorder else ""))

    def closeEvent(self, event):
        if self.link:
            self.closing = True
            self.disconnect_device()
            event.ignore()
            return
        self.scanner.wait()
        if self.loader:
            self.loader.wait()
        self.stop_recording()
        event.accept()
