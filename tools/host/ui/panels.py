"""Public widgets used by the main window."""
from collections import OrderedDict

from PySide6 import QtCore as C, QtGui as G, QtWidgets as W

from .controls import Controls, button, row
from .monitor import Monitor

__all__ = ["Controls", "Monitor", "Log"]

COLORS = {
    "success": "#55d798", "failed": "#ff7979", "timeout": "#ffb354",
    "event": "#ffda6e", "pending": "#75b6ff", "ack": "#a5b7c6",
    "running": "#a5b7c6", "system": "#a5b7c6",
}


class Log(W.QWidget):
    jump = C.Signal(float)
    limit = 5000

    def __init__(self, parent=None):
        super().__init__(parent)
        self.rows = OrderedDict()
        self.following = True
        self.internal_scroll = False
        self.scroll_timer = C.QTimer(self, singleShot=True)
        self.scroll_timer.timeout.connect(self._scroll_if_following)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.mode = W.QComboBox()
        self.mode.addItems(["简约", "完整"])
        self.mode.currentIndexChanged.connect(self._mode)
        self.ack_ms = W.QSpinBox()
        self.ack_ms.setRange(10, 60000)
        self.ack_ms.setValue(1000)
        self.ack_ms.setSuffix(" ms")
        layout.addLayout(row(W.QLabel("命令日志"), self.mode, W.QLabel("ACK 超时"), self.ack_ms))
        self.seq = W.QLineEdit(placeholderText="seq")
        self.seq.setValidator(G.QRegularExpressionValidator(C.QRegularExpression("[0-9]{0,10}")))
        self.seq.setMaximumWidth(95)
        self.command = W.QLineEdit(placeholderText="命令名")
        self.query = W.QLineEdit(placeholderText="搜索内容或 HEX")
        self.status = W.QComboBox()
        for title, value in [
            ("全部状态", ""), ("失败或超时", "issues"), ("失败", "failed"), ("超时", "timeout"),
            ("成功", "success"), ("待应答", "pending"), ("已应答", "ack"), ("执行中", "running"),
            ("上报", "event"), ("系统", "system"),
        ]:
            self.status.addItem(title, value)
        self.direction = W.QComboBox()
        self.direction.addItem("全部方向", "")
        for value in ("TX", "RX", "SYSTEM"):
            self.direction.addItem(value, value)
        layout.addLayout(row(self.seq, self.command, self.direction))
        layout.addLayout(row(self.status, self.query))
        for field in (self.seq, self.command, self.query):
            field.textChanged.connect(self._filter)
        self.direction.currentIndexChanged.connect(self._filter)
        self.status.currentIndexChanged.connect(self._filter)
        self.tree = W.QTreeWidget()
        self.tree.setHeaderHidden(True)
        self.tree.setIndentation(14)
        self.tree.setUniformRowHeights(True)
        self.tree.setTextElideMode(C.Qt.ElideNone)
        self.tree.setHorizontalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        self.tree.header().setStretchLastSection(False)
        self.tree.header().setSectionResizeMode(W.QHeaderView.ResizeToContents)
        self.tree.setExpandsOnDoubleClick(False)
        self.tree.itemClicked.connect(self._toggle)
        self.tree.itemDoubleClicked.connect(self._jump)
        self.tree.setContextMenuPolicy(C.Qt.CustomContextMenu)
        self.tree.customContextMenuRequested.connect(self._menu)
        self.tree.verticalScrollBar().valueChanged.connect(self._scroll)
        self.tree.verticalScrollBar().rangeChanged.connect(self._queue_scroll)
        layout.addWidget(self.tree)
        self.bottom = button("回到底部", self._bottom)
        layout.addLayout(row(button("清除日志", self.reset), self.bottom))

    def reset(self):
        self.rows.clear()
        self.tree.clear()
        self.following = True

    def _scroll(self, value):
        if not self.internal_scroll:
            self.following = value >= self.tree.verticalScrollBar().maximum()

    def _queue_scroll(self):
        # Batch replay can add thousands of records in one event loop turn.
        if self.following and not self.scroll_timer.isActive():
            self.scroll_timer.start(0)

    def _scroll_if_following(self):
        if self.following:
            self.tree.scrollToBottom()

    def _bottom(self):
        self.following = True
        self.tree.scrollToBottom()

    def _mode(self):
        follow = self.following
        self.internal_scroll = True
        self.tree.setUpdatesEnabled(False)
        for entry, _ in self.rows.values():
            entry.setExpanded(bool(self.mode.currentIndex()))
        self.tree.setUpdatesEnabled(True)
        self.internal_scroll = False
        if follow:
            self._queue_scroll()

    def _matches(self, item):
        status = self.status.currentData()
        timed_out = item.status == "timeout" or bool(getattr(item, "timeout_reason", ""))
        if status == "issues":
            if item.status != "failed" and not timed_out:
                return False
        elif status == "timeout":
            if not timed_out:
                return False
        elif status and item.status != status:
            return False
        return (
            (not self.seq.text() or str(item.seq) == self.seq.text())
            and self.command.text().casefold() in item.name.casefold()
            and self.direction.currentData() in item.direction
            and self.query.text().casefold() in item.detail.casefold()
        )

    def _filter(self):
        self.tree.setUpdatesEnabled(False)
        for entry, item in self.rows.values():
            entry.setHidden(not self._matches(item))
        self.tree.setUpdatesEnabled(True)
        if self.following:
            self._bottom()

    def upsert(self, item):
        previous = self.rows.get(item.id)
        follow = self.following
        self.internal_scroll = True
        if previous:
            entry = previous[0]
            expanded = entry.isExpanded()
            entry.takeChildren()
        else:
            entry = W.QTreeWidgetItem(self.tree)
            entry.setData(0, C.Qt.UserRole, item.id)
            expanded = bool(self.mode.currentIndex())
        self.rows[item.id] = entry, item
        entry.setText(0, item.summary)
        entry.setToolTip(0, item.summary)
        color = COLORS.get(item.status, COLORS["system"])
        entry.setForeground(0, G.QColor(color))
        font = entry.font(0)
        font.setBold(item.status in ("failed", "timeout"))
        entry.setFont(0, font)
        stage = color
        lines = item.detail.splitlines()
        if lines and lines[0] == item.summary:
            lines.pop(0)
        for line in lines:
            prefix = line.strip().split(maxsplit=1)
            if prefix and prefix[0] == "TX":
                stage = COLORS["pending"]
            elif prefix and prefix[0] in ("ACK", "PROGRESS"):
                stage = COLORS["ack"]
            elif prefix and prefix[0] == "RESULT":
                stage = color
            child = W.QTreeWidgetItem(entry, [line])
            child.setForeground(0, G.QColor(stage))
            child.setToolTip(0, line)
        entry.setExpanded(expanded)
        entry.setHidden(not self._matches(item))
        if len(self.rows) > self.limit:
            self.rows.popitem(last=False)
            self.tree.takeTopLevelItem(0)
        self.internal_scroll = False
        if follow:
            self._queue_scroll()

    def _toggle(self, entry):
        if entry.parent() is None:
            entry.setExpanded(not entry.isExpanded())

    def _row(self, entry):
        parent = entry.parent() or entry
        return self.rows[parent.data(0, C.Qt.UserRole)][1]

    def _jump(self, entry):
        self.jump.emit(self._row(entry).ts)

    def _menu(self, point):
        entry = self.tree.itemAt(point)
        if entry is None:
            return
        item = self._row(entry)
        menu = W.QMenu(self)
        menu.addAction("复制完整记录", lambda: W.QApplication.clipboard().setText(item.detail))
        menu.addAction("定位到波形", lambda: self.jump.emit(item.ts))
        menu.exec(self.tree.viewport().mapToGlobal(point))

    def seek(self, ts):
        visible = [(entry, item) for entry, item in self.rows.values() if not entry.isHidden()]
        if visible:
            entry, _ = min(visible, key=lambda pair: abs(pair[1].ts - ts))
            self.tree.setCurrentItem(entry)
            self.tree.scrollToItem(entry, W.QAbstractItemView.PositionAtCenter)
            self.following = False
