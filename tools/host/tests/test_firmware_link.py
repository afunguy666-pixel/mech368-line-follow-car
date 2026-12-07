"""Cross-check the real C++ transport against Python. Set CXX or add g++ to PATH."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from protocol import Parser, encode
from simulator.parameters import defaults


ROOT = Path(__file__).resolve().parents[3]
FIRMWARE = ROOT / "firmware" / "MECH368_TwoProbe"
COMPILER = shutil.which(os.environ.get("CXX", "g++"))


def tx(cmd, seq, **fields):
    return "rx " + encode(cmd, seq, fields).hex(" ")


@unittest.skipUnless(COMPILER, "Set CXX to a C++17 compiler to test the Arduino transport")
class FirmwareLink(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build = tempfile.TemporaryDirectory()
        cls.addClassCleanup(build.cleanup)
        cls.exe = Path(build.name) / ("link.exe" if os.name == "nt" else "link")
        subprocess.run([
            COMPILER, "-std=c++17", "-Wall", "-Wextra",
            "-I", str(ROOT / "tests" / "twoprobe_stubs"), "-I", str(FIRMWARE),
            str(ROOT / "tests" / "twoprobe_link.cpp"), str(FIRMWARE / "HostLink.cpp"),
            str(FIRMWARE / "Params.cpp"), "-o", str(cls.exe),
        ], check=True, timeout=90)

    def exchange(self, *actions):
        script = [tx(1, 2, version=1), "poll 10", *actions, "poll 4096"]
        completed = subprocess.run([self.exe], input="\n".join(script) + "\n", text=True,
                                   capture_output=True, check=True, timeout=10)
        wire = bytes.fromhex(completed.stdout)
        parser = Parser()
        events = parser.feed(wire)
        self.assertEqual(b"".join(e.raw for e in events), wire)
        self.assertEqual(events[1].data["version"], 1)
        return events[2:]

    def test_snapshot_during_live_batch_and_immediate_readback(self):
        changes = [dict(id=1, type="int", value=3100), dict(id=2, type="int", value=3000)]
        events = self.exchange("limit 9", tx(0x20, 3), tx(0x23, 4, params=changes),
                               tx(0x21, 5, id=1), tx(2, 6, hex="aa 55 31 00 ff"))
        results = {e.seq: e.data for e in events if e.kind == "result"}
        self.assertEqual(set(results), {3, 4, 5, 6})
        self.assertTrue(all(d["code"] == 0 for d in results.values()))
        self.assertEqual(results[6]["hex"], "aa553100ff")
        rows = [e.data["params"][0] for e in events if e.seq == 3 and e.kind == "progress"]
        self.assertEqual(len(rows), 25)
        expected = defaults()
        for row in rows:
            for key in ("id", "name", "type", "min", "max", "default", "value", "step"):
                self.assertEqual(row[key], expected[row["id"]][key], (row["name"], key))
        read = next(e for e in events if e.seq == 5 and e.kind == "progress")
        self.assertEqual(read.data["params"][0]["value"], 3100)
        self.assertEqual(read.data["param_revision"], results[4]["param_revision"])
        self.assertEqual([e.data["params"][0]["value"] for e in events if e.kind == "params"],
                         [3100, 3000])

    def test_bad_crc_and_truncated_packet_never_start_legacy_motion(self):
        damaged = bytearray(encode(2, 3, {"hex": "0a 31 0a 61 0a"}))
        damaged[-1] ^= 1
        events = self.exchange("rx " + damaged.hex(" "), "poll 1", "rx aa 55 ff ff 0a 31 0a",
                               "poll 1", "rx aa 55 00 02 10 00", tx(0x11, 4),
                               "poll 1", "time 251", "poll 30", tx(3, 5))
        self.assertEqual([e.data["code"] for e in events if e.kind == "error"], [2, 3, 4])
        status = next(e.data for e in events if e.seq == 5 and e.kind == "result")
        self.assertEqual(status["legacy_starts"], 0)
        self.assertEqual(status["stops"], 1)

    def test_nonblocking_stop_and_sample_coalescing(self):
        events = self.exchange(tx(0x1A, 3, enabled=True, period_ms=20), "poll 20",
                               "limit 0", "sample 1", "sample 2", "event", tx(0x12, 4),
                               "poll 2", "check_stop", "limit 4")
        self.assertIn("SEARCH_START", [e.data.get("name") for e in events])
        self.assertEqual([e.data["sample_id"] for e in events if e.kind == "telemetry"], [2])
        self.assertTrue(any(e.kind == "result" and e.seq == 4 for e in events))

    def test_rejected_batch_preserves_old_values(self):
        changes = [dict(id=1, type="int", value=2900), dict(id=2, type="int", value=3000)]
        events = self.exchange(tx(0x23, 3, params=changes), tx(0x21, 4, id=1))
        result = next(e.data for e in events if e.seq == 3 and e.kind == "result")
        self.assertEqual(result["code"], 9)
        self.assertFalse([e for e in events if e.kind == "params"])
        read = next(e for e in events if e.seq == 4 and e.kind == "progress")
        self.assertEqual(read.data["params"][0]["value"], 3400)


if __name__ == "__main__":
    unittest.main()
