"""Correlate commands independently of widgets, serial access and file output."""
from collections import Counter, OrderedDict
from dataclasses import dataclass, field
from datetime import datetime
from itertools import count
import json

from protocol import COMMANDS, ERRORS, EVENTS, STATES, Event


def _clock(ts):
    return datetime.fromtimestamp(ts).isoformat(sep=" ", timespec="milliseconds")[11:]


def _format(data):
    return " ".join(
        f"{key}={json.dumps(value, ensure_ascii=False, default=str)}"
        for key, value in data.items() if not key.startswith("_")
    )


def _hex(raw):
    return raw.hex(" ").upper()


def _event_summary(data):
    name = data.get("name")
    if name == "STATE_CHANGE":
        before, after = data.get("from"), data.get("to")
        return f"{STATES.get(before, '上电')} → {STATES.get(after, after)}"
    if name == "STALL":
        wheel = {0: "左", 1: "右", "left": "左", "right": "右"}.get(data.get("wheel"), "")
        return f"{wheel}轮  PWM={data.get('pwm', '—')}  {data.get('rpm', '—')} RPM"
    parts = []
    if "direction" in data:
        direction = data["direction"]
        parts.append({"left": "左转", "right": "右转"}.get(direction, str(direction)))
    if "angle" in data:
        angle = data["angle"]
        parts.append(f"{angle:.1f}°" if isinstance(angle, (int, float)) else str(angle))
    for side, label in (("left", "左"), ("right", "右")):
        if side + "_raw" in data:
            parts.append(f"{label} {data[side + '_raw']}")
    flags = data.get("reject_flags", 0)
    if name in ("SEARCH_REJECTED", "SEARCH_TIMEOUT"):
        parts.extend(label for mask, label in ((4, "角度窗口外"), (8, "确认次数不足"),
                                               (16, "达到角度上限"), (32, "等待停稳")) if flags & mask)
    if data.get("reason") and not parts:
        parts.append(str(data["reason"]))
    return "  ".join(parts)


@dataclass(frozen=True)
class Row:
    id: int
    ts: float
    seq: int | None
    name: str
    status: str
    direction: str
    summary: str
    detail: str
    # Immutable snapshots for the asynchronous recorder.
    updated: float = 0
    params: str = ""
    reason: str = ""
    ack_ms: float | None = None
    progress_ms: float | None = None
    result_ms: float | None = None
    elapsed_ms: float | None = None
    tx_hex: str = ""
    rx_hex: str = ""
    timeout_reason: str = ""
    is_command: bool = False


@dataclass
class _Transaction:
    id: int
    tx: Event
    deadline: float
    status: str = "pending"
    reason: str = ""
    timeout_reason: str = ""
    ack_ms: float | None = None
    progress_ms: float | None = None
    result_ms: float | None = None
    rx: list[str] = field(default_factory=list)
    history: list[str] = field(default_factory=list)

    def elapsed(self, ts):
        return round(max(0, ts - self.tx.ts) * 1000, 3)

    def row(self, ts):
        name = COMMANDS.get(self.tx.cmd, f"0x{self.tx.cmd:02X}")
        params = _format(self.tx.data)
        display_params = params if len(params) < 120 else params[:117] + "…"
        if self.tx.cmd == 0x22:
            display_params = f"{self.tx.data.get('_name', 'ID ' + str(self.tx.data.get('id')))}={self.tx.data.get('value')}"
        elif self.tx.cmd == 0x23:
            display_params = f"{len(self.tx.data.get('params', []))} 项"
        state = {
            "pending": "待应答", "ack": "已应答", "running": "执行中",
            "success": "成功 ✓", "failed": f"失败 ✗ {self.reason}",
            "timeout": f"超时 ⚠ {self.reason}",
        }[self.status]
        late_ack = self.ack_ms is not None and self.timeout_reason.startswith("ACK")
        if self.timeout_reason and (self.status != "timeout" or late_ack):
            state += "，迟到"
        elapsed = self.result_ms if self.result_ms is not None else self.elapsed(ts)
        title = f"{name} {display_params}".rstrip()
        summary = (f"[{_clock(self.tx.ts)}] {title} seq={self.tx.seq} "
                   f"[{state}] {elapsed:.1f} ms")
        tx_hex = _hex(self.tx.raw)
        detail = "\n".join([summary, f"TX +0 ms  {params}", tx_hex, *self.history])
        return Row(self.id, self.tx.ts, self.tx.seq, name, self.status,
                   "TX RX" if self.rx else "TX", summary, detail, ts, params,
                   self.reason, self.ack_ms, self.progress_ms, self.result_ms,
                   elapsed, tx_hex, "\n".join(self.rx), self.timeout_reason, True)


def _execution_seconds(tx):
    if tx.cmd == 0x19:
        return max(5, tx.data.get("duration_ms", 0) / 1000 + 3)
    return {0x14: 30, 0x15: 15, 0x16: 15, 0x20: 15, 0x24: 10}.get(tx.cmd, 5)


def _result_reason(data):
    code = data.get("code")
    if code is None:
        return "协议解析失败，PDU 不完整"
    reason = ERRORS.get(code, f"未知错误 0x{code:02X}")
    detail = data.get("reason") or data.get("message")
    if detail:
        reason += f" ({detail})"
    if code == 6:
        for side, label in (("left", "左"), ("right", "右")):
            if not data.get(side + "_black", True):
                reason += f" {label}未判黑 ADC={data.get(side + '_raw', '?')}"
    return reason


class Transactions:
    def __init__(self, ack_ms=1000):
        self.ack_ms = ack_ms
        self._ids = count(1)
        self._active = {}
        self._late = {}
        self._completed = OrderedDict()
        self._counts = Counter()
        self._ack_sum = 0.0
        self._last_sample = None
        self._last_ms = None

    @property
    def stats(self):
        counts = self._counts
        total = counts["total"]
        received, lost = counts["received"], counts["lost"]
        return dict(total=total, success=counts["success"], failed=counts["failed"],
                    timeout=counts["timeout"], received=received, lost=lost,
                    success_rate=100 * counts["success"] / max(1, total),
                    avg_ack_ms=self._ack_sum / max(1, counts["acks"]),
                    loss_rate=100 * lost / max(1, received + lost))

    def _sample(self, data):
        sample = data.get("sample_id")
        if sample is None:
            return
        ms = data.get("t_ms")
        if self._last_sample is not None:
            reboot = (ms is not None and self._last_ms is not None
                      and (ms - self._last_ms) % 2**32 >= 2**31)
            delta = (sample - self._last_sample) % 2**32
            if not reboot:
                if delta == 0:
                    return
                if delta < 2**31:
                    self._counts["lost"] += delta - 1
        self._last_sample, self._last_ms = sample, ms
        self._counts["received"] += 1

    def _notice(self, event, message="", status=None):
        name = event.data.get("name", "")
        name = EVENTS.get(name, name) or {
            "params": "参数变更", "info": "设备信息", "error": "通信异常",
            "system": "系统", "text": "文本", "raw": "原始数据",
        }.get(event.kind, event.kind.upper())
        if event.kind == "event":
            message = message or _event_summary(event.data)
        elif event.kind == "params":
            message = ", ".join(f"{p['name']}={p['value']}" for p in event.data.get("params", []))
        body = message or event.data.get("message") or _format(
            {k: v for k, v in event.data.items() if k != "name"}
        )
        if event.kind == "error" and event.data.get("code") in ERRORS:
            body = f"{ERRORS[event.data['code']]}  {body}"
        status = status or ("failed" if event.kind == "error" else
                            "event" if event.kind in ("event", "info", "params") else "system")
        seq = "" if event.seq is None else f" seq={event.seq}"
        category = "上报 · " if event.kind in ("event", "params", "info") else ""
        summary = f"[{_clock(event.ts)}] {category}{name}{seq} {body}".replace("\n", " ")
        detail = f"{summary}\n{event.direction} {_format(event.data)}\n{_hex(event.raw)}"
        return Row(next(self._ids), event.ts, event.seq, name, status, event.direction,
                   summary, detail, event.ts)

    def _finish(self, key, tx, state, reason):
        self._active.pop(key, None)
        tx.status, tx.reason = state, reason
        self._counts[state] += 1
        if state == "timeout":
            tx.timeout_reason = reason
            self._late[key] = tx
        else:
            self._late.pop(key, None)
            # Keep recent completions for duplicate replies and out-of-order ACKs.
            self._completed[key] = tx
            if len(self._completed) > 5000:
                self._completed.popitem(last=False)

    def _timeout(self, key, tx):
        reason = "ACK 未在期限内到达" if tx.status == "pending" else "执行返回超时"
        tx.history.append(f"+{tx.elapsed(tx.deadline):.1f} ms  超时 ⚠ {reason}")
        self._finish(key, tx, "timeout", reason)
        return tx.row(tx.deadline)

    def tick(self, now):
        return [self._timeout(key, tx) for key, tx in list(self._active.items())
                if now >= tx.deadline]

    def disconnect(self, ts, reason="连接断开"):
        rows = []
        for key, tx in list(self._active.items()):
            tx.history.append(f"+{tx.elapsed(ts):.1f} ms  {reason}")
            self._finish(key, tx, "failed", reason)
            rows.append(tx.row(ts))
        self._late.clear()
        self._completed.clear()
        self._last_sample = None
        return rows

    def feed(self, event):
        if event.kind == "tick":
            return self.tick(event.ts)
        if event.kind == "telemetry":
            self._sample(event.data)
            return []
        if event.kind == "info" or event.data.get("disconnect"):
            rows = self.disconnect(event.ts, event.data.get("message") or "设备重新启动")
            return rows + [self._notice(event)]
        if event.kind == "command" and event.direction == "TX" and event.seq is not None:
            key = event.seq, event.cmd
            if key in self._active or key in self._late or key in self._completed:
                return [self._notice(event, "重复发送，保留原事务", "failed")]
            timeout = event.data.get("_ack_ms", self.ack_ms)
            tx = _Transaction(next(self._ids), event, event.ts + timeout / 1000)
            self._active[key] = tx
            self._counts["total"] += 1
            if event.cmd == 0x1A:
                self._last_sample = None
            return [tx.row(event.ts)]
        malformed_reply = (event.kind == "error" and event.cmd in (0x80, 0x81, 0x82)
                           and event.data.get("code") == 4 and "original_cmd" in event.data)
        if event.kind not in ("ack", "progress", "result") and not malformed_reply:
            return [self._notice(event)]

        key = event.seq, event.data.get("original_cmd")
        tx = self._active.get(key) or self._late.get(key) or self._completed.get(key)
        if tx is None:
            return [self._notice(event, "找不到对应命令，详见原始帧")]
        rows = []
        if key in self._active and event.ts >= tx.deadline:
            rows.append(self._timeout(key, tx))
        elapsed = tx.elapsed(event.ts)
        flags = []
        if tx.timeout_reason or (tx.result_ms is not None and event.kind == "ack"):
            flags.append("迟到")
        if malformed_reply:
            if key not in self._completed:
                reason = event.data.get("reason", "协议解析失败，PDU 不完整")
                self._finish(key, tx, "failed", reason)
        elif event.kind == "ack":
            if tx.ack_ms is not None:
                flags.append("重复")
            else:
                tx.ack_ms = elapsed
                self._ack_sum += elapsed
                self._counts["acks"] += 1
                if tx.status == "pending":
                    tx.status = "ack"
                    tx.deadline = event.ts + _execution_seconds(tx.tx)
        elif event.kind == "progress":
            if tx.progress_ms is None:
                tx.progress_ms = elapsed
            if key in self._active:
                tx.status = "running"
                tx.deadline = event.ts + _execution_seconds(tx.tx)
        elif key in self._completed:
            flags.append("重复或事务已结束")
        else:
            if tx.ack_ms is None:
                flags.append("缺少 ACK")
            tx.result_ms = elapsed
            if event.data.get("code") == 0:
                self._finish(key, tx, "success", "")
            else:
                self._finish(key, tx, "failed", _result_reason(event.data))
        rx_hex = _hex(event.raw)
        tx.rx.append(rx_hex)
        tx.history.append(f"{event.kind.upper()} +{elapsed:.1f} ms {' '.join(flags)} "
                          f"{_format(event.data)}\n{rx_hex}")
        rows.append(tx.row(event.ts))
        return rows
