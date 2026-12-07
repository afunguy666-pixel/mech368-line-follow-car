"""Append-only session files. The timeline is the lossless replay source."""
from contextlib import ExitStack
from copy import deepcopy
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
from queue import Empty, Queue
import re
import struct
from threading import Event as Signal, Thread
import time

from protocol import Event
from protocol.codec import TELEMETRY


def _stamp(ts):
    return datetime.fromtimestamp(ts, timezone.utc).astimezone().isoformat(timespec="milliseconds")


def _json(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"))


def _new_directory(root, port, baud):
    port_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(port))
    stem = f"{datetime.now():%Y%m%d_%H%M%S}_{port_name}_{baud}"
    suffix = 0
    while True:
        path = Path(root) / (stem if not suffix else f"{stem}_{suffix}")
        try:
            path.mkdir(parents=True)
            return path
        except FileExistsError:
            suffix += 1


class Recorder:
    def __init__(self, root, port, baud, params, baseline):
        self.path = _new_directory(root, port, baud)
        self.error = ""
        self._initial = deepcopy(dict(version=1, port=port, baud=baud, params=params, baseline=baseline))
        self._queue = Queue()
        self._closed = False
        self._ready = Signal()
        self._thread = Thread(target=self._run, name="session-writer", daemon=True)
        self._thread.start()
        self._ready.wait()
        if self.error:
            raise OSError(self.error)

    def _put(self, kind, value):
        if not self._closed and not self.error:
            self._queue.put((kind, value))

    def feed(self, event):
        self._put("event", deepcopy(event))

    def raw(self, direction, data, ts):
        self._put("raw", (direction, bytes(data), ts))

    def row(self, row):
        self._put("row", row)

    def diagnosis(self, item):
        self._put("diagnosis", item)

    def close(self):
        if not self._closed:
            self._closed = True
            self._queue.put(("close", None))
            self._thread.join()
        if self.error:
            raise OSError(self.error)

    def _run(self):
        try:
            with ExitStack() as stack:
                self._open(stack)
                self._ready.set()
                last_flush = time.monotonic()
                while True:
                    try:
                        kind, value = self._queue.get(timeout=0.25)
                    except Empty:
                        kind = "idle"
                    if kind == "close":
                        self._log.write(f"[{_stamp(time.time())}] 会话结束\n")
                        break
                    if kind == "event":
                        self._event(value)
                    elif kind == "row":
                        self._row(value)
                    elif kind == "raw":
                        direction, data, ts = value
                        self._raw.write(struct.pack("<dBI", ts, direction == "TX", len(data)))
                        self._raw.write(data)
                    elif kind == "diagnosis":
                        self._issues.writerow([_stamp(value.ts), value.severity, value.title,
                                               value.detail, value.parameter])
                    if time.monotonic() - last_flush >= 0.5:
                        for stream in self._streams:
                            stream.flush()
                        last_flush = time.monotonic()
        except Exception as exc:
            self.error = f"记录写入失败 {self.path} ({exc})"
        finally:
            self._ready.set()

    def _snapshot(self):
        temp = self.path / "params.json.tmp"
        temp.write_text(json.dumps(self._initial, ensure_ascii=False, indent=2), encoding="utf-8")
        temp.replace(self.path / "params.json")

    def _open(self, stack):
        self._snapshot()
        self._streams = []
        self._initial_scan = not self._initial["params"]
        self._initial_rows = {}

        def stream(name, **kwargs):
            file = stack.enter_context((self.path / name).open(**kwargs))
            self._streams.append(file)
            return file

        def table(name, columns):
            writer = csv.writer(stream(name + ".csv", mode="w", encoding="utf-8-sig", newline=""))
            writer.writerow(columns)
            return writer

        self._log = stream("session.log", mode="w", encoding="utf-8")
        self._log.write(f"[{_stamp(time.time())}] 会话开始 {self._initial['port']} "
                        f"{self._initial['baud']}\n")
        self._timeline = stream("timeline.jsonl", mode="w", encoding="utf-8")
        self._raw = stream("raw.bin", mode="wb")
        self._fields = [field[0] for field in TELEMETRY] + ["left_black", "right_black"]
        self._telemetry = table("telemetry", ["time", "host_ts", *self._fields])
        self._events = table("events", ["time", "t_ms", "kind", "name", "data", "hex"])
        self._commands = table("commands", [
            "time", "updated", "txn_id", "seq", "name", "params", "status", "reason",
            "ack_ms", "progress_ms", "result_ms", "elapsed_ms", "timeout_reason", "tx_hex", "rx_hex"])
        self._changes = table("param_changes", [
            "time", "t_ms", "param_revision", "source", "id", "name", "value"])
        self._issues = table("diagnostics", ["time", "severity", "title", "detail", "parameter"])

    def _row(self, row):
        self._log.write(row.detail + "\n\n")
        if row.is_command:
            # A silent port may have no next frame. Preserve the deadline on
            # the replay timeline so its slider can still reach the timeout.
            if row.status == "timeout":
                self._timeline.write(_json(dict(ts=row.updated, direction="SYSTEM",
                                                kind="tick", raw="")) + "\n")
            self._commands.writerow([
                _stamp(row.ts), _stamp(row.updated), row.id, row.seq, row.name, row.params,
                row.status, row.reason, row.ack_ms, row.progress_ms, row.result_ms, row.elapsed_ms,
                row.timeout_reason, row.tx_hex, row.rx_hex])

    def _event(self, event):
        data = event.data
        stamp = _stamp(event.ts)
        raw = event.raw.hex(" ").upper()
        payload = dict(ts=event.ts, direction=event.direction, kind=event.kind, cmd=event.cmd,
                       seq=event.seq, data=data, raw=raw)
        self._timeline.write(_json(payload) + "\n")
        if event.kind == "telemetry":
            self._telemetry.writerow([stamp, event.ts, *(data.get(key) for key in self._fields)])
            return
        if event.kind not in ("command", "ack", "progress", "result"):
            self._events.writerow([stamp, data.get("t_ms"), event.kind,
                                   data.get("name", ""), _json(data), raw])
        if event.kind not in ("progress", "result", "params") or data.get("code", 0):
            return
        rows = data.get("params", [])
        source = data.get("original_cmd")
        if self._initial_scan:
            # Recording may start before the initial table has arrived. Capture only
            # that first read, never later edits, as the historical starting point.
            if event.kind == "params" or source in (0x22, 0x23, 0x25, 0x26):
                self._initial_scan = False
            elif source == 0x20:
                for row in rows:
                    self._initial_rows[row["id"]] = row
                if event.kind == "result":
                    self._initial["params"] = list(self._initial_rows.values())
                    self._snapshot()
                    self._initial_scan = False
        for row in rows:
            self._changes.writerow([stamp, data.get("t_ms"), data.get("param_revision"),
                                    event.kind, row.get("id"), row.get("name"), row.get("value")])


class Replay:
    def __init__(self, path):
        self.path = Path(path)
        snapshot = json.loads((self.path / "params.json").read_text(encoding="utf-8-sig"))
        self.params = snapshot.get("params", [])
        self.baseline = snapshot.get("baseline", {})
        self.events = []
        self.warning = ""
        with (self.path / "timeline.jsonl").open("rb") as stream:
            for line_number, line in enumerate(stream, start=1):
                try:
                    fields = json.loads(line)
                    fields["raw"] = bytes.fromhex(fields["raw"])
                    self.events.append(Event(**fields))
                except (ValueError, KeyError, TypeError) as exc:
                    if not line.endswith(b"\n"):
                        self.warning = f"已忽略未写完的末行 {line_number}"
                        break
                    raise ValueError(f"回放索引第 {line_number} 行损坏 ({exc})") from exc
        self.events.sort(key=lambda event: event.ts)
