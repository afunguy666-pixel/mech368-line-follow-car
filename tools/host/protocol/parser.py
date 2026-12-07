"""Incremental V1 parser for fragmented binary frames and legacy text."""
import struct
import time

from .codec import Event, MAX_BODY, SYNC, crc8, decode_verified
from .definitions import ERRORS


class Parser:
    def __init__(self, timeout=0.25, clock=time.monotonic):
        self.timeout = timeout
        self.clock = clock
        self.buffer = bytearray()
        self.last_input = clock()

    def feed(self, chunk: bytes) -> list[Event]:
        if not chunk:
            return self.expire()
        result = self.expire()
        self.buffer.extend(chunk)
        self.last_input = self.clock()
        return result + self._drain(stale=False)

    def expire(self) -> list[Event]:
        if self.buffer and self.clock() - self.last_input >= self.timeout:
            return self._drain(stale=True)
        return []

    def _take(self, count):
        raw = bytes(self.buffer[:count])
        del self.buffer[:count]
        return raw

    def _resync(self, code, stale=False):
        # Never reinterpret discarded binary payload bytes as legacy commands.
        pos = self.buffer.find(SYNC, 1)
        if pos < 0:
            keep_prefix = not stale and self.buffer.endswith(SYNC[:1])
            pos = len(self.buffer) - int(keep_prefix)
        return Event(kind="error", raw=self._take(pos), data={"code": code, "reason": ERRORS[code]})

    def _drain(self, stale):
        result = []
        buf = self.buffer
        while buf:
            if not buf.startswith(SYNC) and buf != SYNC[:1]:
                sync_at = buf.find(SYNC)
                newline = buf.find(b"\n")
                if newline >= 0 and (sync_at < 0 or newline < sync_at):
                    size = newline + 1
                elif sync_at >= 0:
                    size = sync_at
                elif stale:
                    size = len(buf)
                elif len(buf) >= 1024:
                    size = 1023
                else:
                    break
                raw = self._take(size)
                message = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                result.append(Event(kind="text", data={"text": message}, raw=raw))
                continue
            if len(buf) >= 4:
                length = struct.unpack_from("<H", buf, 2)[0]
                if not 1 <= length <= MAX_BODY:
                    result.append(self._resync(3, stale))
                    continue
                total = length + 5
                if len(buf) >= total:
                    if crc8(buf[2:total-1]) != buf[total-1]:
                        result.append(self._resync(2, stale))
                    elif buf[4] < 0x90 and length < 5:
                        result.append(Event(kind="error", data={"code": 4, "reason": ERRORS[4]},
                                            raw=self._take(total)))
                    else:
                        result.append(decode_verified(self._take(total)))
                    continue
            if not stale:
                break
            result.append(self._resync(4, stale=True))
        return result
