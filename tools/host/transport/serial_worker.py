"""Only this worker touches the port. Deliver bytes and parsed events in wire order."""
from collections import deque
from threading import Lock
import time

import serial
from PySide6.QtCore import QThread, Signal
from serial.tools import list_ports

from protocol import Event, Parser
from simulator import MockDevice


class PortScanner(QThread):
    ports = Signal(list)

    def run(self):
        try:
            self.ports.emit([port.device for port in sorted(list_ports.comports())])
        except OSError:
            self.ports.emit([])


class Link(QThread):
    opened = Signal()
    batch = Signal(list)
    stopped = Signal(str)

    def __init__(self, port, baud):
        super().__init__()
        self.port, self.baud = port, baud
        self.queue = deque()
        self.lock = Lock()
        self.closing = False

    def submit(self, event):
        with self.lock:
            if self.closing:
                return
            if event.cmd in (0x11, 0x12):
                # Cancel unsent motion, including opaque custom transmissions.
                self.queue = deque(e for e in self.queue if e.cmd in (0x11, 0x12))
                self.queue.appendleft(event)
            elif event.cmd == 0x18:
                self.queue = deque(e for e in self.queue if e.cmd != 0x18)
                self.queue.append(event)
            else:
                self.queue.append(event)

    def shutdown(self, stop=None):
        with self.lock:
            self.closing = True
            emergency = next((e for e in self.queue if e.cmd == 0x12), None)
            self.queue.clear()
            if emergency or stop:
                self.queue.append(emergency or stop)

    def run(self):
        parser = Parser()
        device = None
        reason = "串口已断开"
        pending = []
        final_seq = None
        deadline = 0
        try:
            simulated = self.port == "SIM"
            device = MockDevice() if simulated else serial.Serial(
                self.port, self.baud, timeout=0.006, write_timeout=0.25)
            self.opened.emit()
            while True:
                with self.lock:
                    tx = self.queue.popleft() if self.queue else None
                    closing = self.closing
                if tx:
                    if closing:
                        final_seq = tx.seq
                        deadline = time.monotonic() + 0.4
                    tx.ts = time.time()
                    pending.append(tx)
                    size = device.write(tx.raw)
                    sent = tx.raw if simulated else tx.raw[:size]
                    pending.append(("TX", sent, tx.ts))
                    if len(sent) != len(tx.raw):
                        raise OSError("串口仅写入了部分帧")
                if closing and not tx and (final_seq is None or time.monotonic() >= deadline):
                    break
                data = device.read() if simulated else device.read(min(8192, device.in_waiting or 1))
                now = time.time()
                if data:
                    pending.append(("RX", data, now))
                for event in (parser.feed(data) if data else parser.expire()):
                    event.ts = now
                    pending.append(event)
                    if event.kind == "result" and event.seq == final_seq:
                        final_seq = None
                if pending:
                    self.batch.emit(pending)
                    pending = []
                if simulated and not data:
                    self.msleep(4)
        except Exception as exc:
            reason = f"{self.port} 连接异常 · {exc}"
        finally:
            if device is not None and hasattr(device, "close"):
                try:
                    device.close()
                except OSError as exc:
                    reason += f" · {exc}"
            if pending:
                self.batch.emit(pending)
            self.stopped.emit(reason)
