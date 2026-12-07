"""Wire vectors and simulated sessions. Run from tools/host with unittest discover -s tests."""
import struct
import unittest

from protocol import Parser, crc8, encode
from simulator import MockDevice


class Frames(unittest.TestCase):
    def test_reference_vectors(self):
        self.assertEqual(crc8(b"123456789"), 0xF4)
        hello = encode(1, 2, {"version": 1})
        self.assertEqual(hello, bytes.fromhex("AA 55 06 00 01 02 00 00 00 01 80"))
        self.assertFalse(set(hello) & set(b"01aAsSgGhH?vVwW"))
        self.assertEqual(encode(16, 42, {}), bytes.fromhex("AA 55 05 00 10 2A 00 00 00 CA"))
        self.assertEqual(encode(128, 42, {"original_cmd": 16}),
                         bytes.fromhex("AA 55 06 00 80 2A 00 00 00 10 4F"))
        self.assertEqual(encode(130, 42, dict(original_cmd=16, code=0, t_ms=10000)),
                         bytes.fromhex("AA 55 0B 00 82 2A 00 00 00 10 00 10 27 00 00 82"))

    def test_fragmentation_and_concatenation(self):
        packet = encode(2, 0xFFFFFFFF, {"hex": "aa 55 31 30 61 73 0a"})
        stream = b"# ready\r\n" + packet * 2
        for boundary in range(len(stream) + 1):
            parser = Parser()
            events = parser.feed(stream[:boundary]) + parser.feed(stream[boundary:])
            self.assertEqual([e.kind for e in events], ["text", "command", "command"])
            self.assertEqual(events[1].seq, 0xFFFFFFFF)
            self.assertEqual(b"".join(e.raw for e in events), stream)

    def test_corruption_and_incomplete_timeout(self):
        now = [1.0]
        parser = Parser(clock=lambda: now[0])
        valid = encode(17, 99, {})
        corrupt = valid[:-1] + bytes([valid[-1] ^ 1])
        events = parser.feed(b"\xaa\x55\xff\xff" + corrupt + valid)
        self.assertEqual([e.kind for e in events], ["error", "error", "command"])
        self.assertEqual(events[1].data["code"], 2)
        self.assertIsNone(events[1].seq)
        self.assertFalse(parser.feed(b"\xaa\x55\x00\x02\x01" + valid))
        now[0] += 0.3
        errors, recovered = parser.expire()
        self.assertEqual(errors.data["code"], 4)
        self.assertEqual(recovered.raw, valid)

    def test_valid_crc_malformed_pdu(self):
        # CRC authenticates the sequence and original command even when RESULT is truncated.
        body = bytes.fromhex("06 00 82 2a 00 00 00 10")
        packet = b"\xaa\x55" + body + bytes([crc8(body)])
        event, = Parser().feed(packet)
        self.assertEqual(event.kind, "error")
        self.assertEqual(event.seq, 42)
        self.assertEqual(event.data["original_cmd"], 16)
        self.assertEqual(event.data["code"], 4)

    def test_payload_limits(self):
        with self.assertRaises(ValueError):
            encode(0x90, 1, {})
        with self.assertRaises(ValueError):
            encode(0x10, None, {})
        with self.assertRaises(ValueError):
            encode(2, 3, {"hex": "00" * 508})
        with self.assertRaises(ValueError):
            encode(0x22, 4, {"id": 1, "type": "int", "value": 1.25})

    def test_invalid_metadata_is_a_protocol_error(self):
        bad = encode(0x81, 42, dict(original_cmd=0x20, progress_type=1, params=[{"id": 1}]))
        good = encode(0x80, 43, dict(original_cmd=0x11))
        error, ack = Parser().feed(bad + good)
        self.assertEqual((error.kind, error.seq, error.data["original_cmd"]), ("error", 42, 0x20))
        self.assertEqual(ack.kind, "ack")

    def test_telemetry_layout(self):
        packet = encode(0x90, None, dict(t_ms=123, left_black=True, flags=24, left_pwm=-90,
                                          right_rpm=-21.4, yaw=-278.23, loop_max_us=82000))
        self.assertEqual(len(packet), 78)
        self.assertEqual(struct.unpack_from("<h", packet, 5 + 28)[0], -90)
        self.assertEqual(struct.unpack_from("<i", packet, 5 + 32)[0], -27823)
        event, = Parser().feed(packet)
        self.assertIsNone(event.seq)
        self.assertEqual(event.data["flags"], 25)
        self.assertEqual(event.data["right_rpm"], -21.4)
        self.assertEqual(event.data["loop_max_us"], 82000)


class VirtualCar(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.device = MockDevice(clock=lambda: self.now)
        self.parser = Parser()
        self.seq = 1

    def receive(self, seconds=0):
        self.now += seconds
        events = []
        while chunk := self.device.read():
            events.extend(self.parser.feed(chunk))
        self.assertFalse([e for e in events if e.kind == "error"])
        return events

    def send(self, cmd, **data):
        self.seq += 1
        self.device.write(encode(cmd, self.seq, data))
        events = self.receive()
        self.assertTrue(any(e.kind == "ack" and e.seq == self.seq for e in events))
        return events

    def result(self, cmd, **data):
        events = self.send(cmd, **data)
        result, = [e for e in events if e.kind == "result" and e.seq == self.seq]
        return result.data

    def test_table_atomicity_save_and_restore(self):
        self.assertEqual(self.result(1)["version"], 1)
        rows = [e.data["params"][0] for e in self.send(0x20) if e.kind == "progress"]
        self.assertEqual(len(rows), 25)
        self.assertEqual(rows[0]["value"], 3400)
        changes = [dict(id=1, type="int", value=3000), dict(id=2, type="int", value=3100)]
        self.assertEqual(self.result(0x23, params=changes)["code"], 9)
        read = self.send(0x21, id=1)
        self.assertEqual(next(e for e in read if e.kind == "progress").data["params"][0]["value"], 3400)
        changes[1]["value"] = 2900
        self.assertEqual(self.result(0x23, params=changes)["code"], 0)
        self.result(0x24)
        self.result(0x25)
        restored = self.send(0x26)
        self.assertEqual(next(e for e in restored if e.kind == "params").data["params"][0]["value"], 3000)

    def test_manual_watchdog_and_estop(self):
        self.assertEqual(self.result(0x18, left=-60, right=60)["code"], 5)
        self.result(0x17, mode=1)
        self.assertEqual(self.result(0x18, left=-60, right=60)["code"], 0)
        self.assertIn("MANUAL_TIMEOUT", [e.data.get("name") for e in self.receive(0.31)])
        self.send(0x19, wheel=1, pwm=60, duration_ms=500)
        cancelled = self.send(0x12)
        self.assertIn(19, [e.data.get("code") for e in cancelled if e.kind == "result"])
        self.assertEqual(self.result(0x10)["code"], 15)
        self.assertEqual(self.result(0x13)["code"], 0)

    def test_timed_capture_and_search(self):
        self.assertEqual(self.result(0x1A, enabled=True, period_ms=20)["code"], 0)
        self.send(0x16, count=100)
        captured = self.receive(0.55)
        result = next(e for e in captured if e.kind == "result")
        self.assertEqual(result.data["left_mean"], 3130)
        self.assertEqual(self.result(0x10)["code"], 0)
        events = self.receive(14)
        names = {e.data["name"] for e in events if e.kind == "event"}
        self.assertTrue({"LINE_LOST", "SEARCH_START", "LINE_FOUND", "SEARCH_REJECTED",
                         "STALL", "SEARCH_TIMEOUT", "STATE_CHANGE"} <= names)
        samples = [e for e in events if e.kind == "telemetry"]
        self.assertGreater(len(samples), 650)
        self.assertTrue(all(e.seq is None and len(e.raw) == 78 for e in samples))
        self.assertTrue(any(e.data["right_pwm"] < 0 for e in samples))
        self.result(0x1A, enabled=False, period_ms=20)
        self.assertFalse(self.receive(1))


if __name__ == "__main__":
    unittest.main()
