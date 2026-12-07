import csv
import struct
from tempfile import TemporaryDirectory
import unittest

from core import Transactions
from diagnostics import Diagnostics
from protocol import Event
from recording import Recorder, Replay


def tx(ts=100, seq=5):
    return Event(direction="TX", kind="command", cmd=16, seq=seq, ts=ts, raw=b"\xaa\x55")


def reply(kind, ts, **data):
    return Event(kind=kind, seq=5, ts=ts, data={"original_cmd": 16, **data}, raw=b"\x01")


def report(ts, name=None, **data):
    if name:
        data["name"] = name
    return Event(kind="event" if name else "telemetry", ts=ts, data=data)


class TransactionsTest(unittest.TestCase):
    def test_pair_late_ack_then_result(self):
        table = Transactions()
        first, = table.feed(tx())
        timed, = table.tick(101)
        self.assertEqual(timed.id, first.id)
        self.assertEqual(timed.status, "timeout")
        late, = table.feed(reply("ack", 101.2))
        self.assertIn("迟到", late.detail)
        final, = table.feed(reply("result", 101.5, code=0))
        self.assertEqual(final.status, "success")
        self.assertIn("超时", final.detail)
        self.assertIn("AA 55", final.detail)
        self.assertEqual(table.stats["timeout"], 1)
        self.assertEqual(table.stats["success"], 1)
        table.feed(reply("result", 102, code=7))
        self.assertEqual(table.stats["failed"], 0)
        self.assertEqual(table.stats["avg_ack_ms"], 1200)

    def test_wrong_command_and_missing_ack(self):
        table = Transactions()
        table.feed(tx())
        table.feed(reply("ack", 100.01, original_cmd=17))
        self.assertEqual(table.stats["avg_ack_ms"], 0)
        row, = table.feed(reply("result", 100.02, code=6, right_black=False, right_raw=2300))
        self.assertEqual(row.status, "failed")
        self.assertIn("2300", row.reason)
        self.assertIn("缺少 ACK", row.detail)
        self.assertEqual(table.feed(reply("ack", 100.03))[0].status, "failed")

    def test_progress_execution_timeout_and_disconnect(self):
        table = Transactions()
        table.feed(tx())
        table.feed(reply("ack", 100.1))
        row, = table.feed(reply("progress", 102))
        self.assertEqual(row.status, "running")
        self.assertEqual(table.tick(106), [])
        self.assertIn("执行", table.tick(108)[0].reason)
        table.feed(tx(110, 6))
        self.assertEqual(table.disconnect(111)[0].status, "failed")
        self.assertEqual(table.feed(tx(112, 6))[0].status, "pending")

    def test_malformed_verified_reply_and_untrusted_crc(self):
        table = Transactions()
        original, = table.feed(tx())
        crc = Event(kind="error", cmd=0x82, seq=5, ts=100.1,
                    data={"original_cmd": 16, "code": 2})
        self.assertNotEqual(table.feed(crc)[0].id, original.id)
        malformed = Event(kind="error", cmd=0x82, seq=5, ts=100.2,
                          data={"original_cmd": 16, "code": 4})
        row, = table.feed(malformed)
        self.assertEqual(row.id, original.id)
        self.assertIn("PDU", row.reason)
        self.assertEqual(table.stats["failed"], 1)

    def test_loss_duplicate_wrap_reboot(self):
        table = Transactions()
        for sample, ms in ((0xFFFFFFFE, 9000), (1, 9060), (1, 9060), (0, 10)):
            self.assertEqual(table.feed(report(100, sample_id=sample, t_ms=ms)), [])
        self.assertEqual(table.stats["lost"], 2)
        self.assertEqual(table.stats["received"], 3)
        self.assertEqual(table.stats["loss_rate"], 40)


class DiagnosticsTest(unittest.TestCase):
    def test_all_rules_and_real_pwm_parameters(self):
        params = dict(LEFT_BLACK_ON=3400, LEFT_WHITE_ON=3300, RIGHT_BLACK_ON=3350,
                      RIGHT_WHITE_ON=3250, SEARCH_MAX_DEG=310, CORRECTION_PWM=80,
                      FORWARD_PWM=80, SINGLE_SENSOR_TOLERANCE=10)
        baseline = dict(left=3150, right=2800)
        diagnostics = Diagnostics()
        items = []
        for i in range(6):
            e = report(100+i*0.1, state=3+i%2, left_raw=3200, right_raw=3000,
                       flags=8, right_pwm=80, right_rpm=1, loop_max_us=20100)
            items.extend(diagnostics.feed(e, params, baseline))
        for e in (
            report(100.6, "LINE_FOUND", angle=88),
            report(100.8, "LINE_LOST"),
            report(101, state=8, right_peak=3200, right_gate=3350),
            report(102, "SEARCH_TIMEOUT", angle=311),
            report(103, "START_REFUSED", left_raw=3200, left_black=False),
        ):
            items.extend(diagnostics.feed(e, params, baseline))
        rules = {item.title[:3]: item for item in items}
        self.assertEqual(set(rules), {f"D{i:02}" for i in range(1, 10)})
        self.assertEqual(rules["D04"].parameter, "RIGHT_SEARCH_DROP")
        self.assertEqual(rules["D07"].parameter, "CORRECTION_PWM")
        self.assertIn("3200", rules["D09"].detail)

    def test_no_invented_baseline_or_invalid_rpm(self):
        diagnostics = Diagnostics()
        for i in range(10):
            e = report(100+i*.05, state=8, flags=0, right_peak=3100, right_gate=3400,
                       right_pwm=180, right_rpm=0)
            self.assertEqual(diagnostics.feed(e, {}, {}), [])

    def test_device_time_beats_usb_arrival_and_wrap(self):
        diagnostics = Diagnostics()
        diagnostics.feed(report(100, "LINE_FOUND", t_ms=0xFFFFFFFE), {}, {})
        result = diagnostics.feed(report(104, "LINE_LOST", t_ms=98), {}, {})
        self.assertIn("100 ms", result[0].detail)


class RecordingTest(unittest.TestCase):
    def test_round_trip_all_stages_and_raw(self):
        with TemporaryDirectory() as root:
            rec = Recorder(root, "COM9", 115200, [], {"left": 123})
            table = Transactions()
            rec.raw("RX", b"\xaa", 100)
            events = [tx(), reply("ack", 100.01), reply("result", 100.02, code=0),
                      report(101, sample_id=1, left_raw=3000), report(102, "LINE_LOST")]
            for event in events:
                rec.feed(event)
                for row in table.feed(event):
                    rec.row(row)
            rec.close()
            replay = Replay(rec.path)
            self.assertEqual(replay.events, events)
            self.assertEqual(replay.baseline["left"], 123)
            self.assertEqual((rec.path/"raw.bin").read_bytes(), struct.pack("<dBI", 100, 0, 1)+b"\xaa")
            with (rec.path/"commands.csv").open(encoding="utf-8-sig", newline="") as file:
                self.assertEqual([r["status"] for r in csv.DictReader(file)], ["pending", "ack", "success"])
            log = (rec.path/"session.log").read_text(encoding="utf-8")
            self.assertIn("RESULT", log)
            self.assertIn("会话结束", log)

    def test_initial_scan_survives_edits_and_truncated_last_record(self):
        with TemporaryDirectory() as root:
            rec = Recorder(root, "SIM", 115200, [], {})
            param = dict(id=1, name="A", value=10)
            rec.feed(reply("progress", 101, original_cmd=32, params=[param]))
            rec.feed(reply("result", 102, original_cmd=32, code=0))
            rec.feed(Event(kind="params", ts=103, data={"params": [dict(param, value=20)]}))
            rec.close()
            with (rec.path/"timeline.jsonl").open("ab") as file:
                file.write(b'{"kind":"')
            replay = Replay(rec.path)
            self.assertEqual(replay.params, [param])
            self.assertEqual(len(replay.events), 3)
            self.assertTrue(replay.warning)


if __name__ == "__main__":
    unittest.main()
