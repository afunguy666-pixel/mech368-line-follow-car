"""In-memory V1 endpoint. It exercises the same byte stream as a physical car."""
from copy import deepcopy
import math
import time

from protocol import Event, Parser, encode
from .parameters import defaults, update
from .scenarios import track


class MockDevice:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.start = clock()
        self.rx = Parser(clock=clock)
        self.out = bytearray()
        self.rows = defaults()
        self.flash = None
        self.revision = 1
        self.enabled = False
        self.mode = self.state = 0
        self.sample_id = 0
        self.next_sample = self.now = 0
        self.next_tick = 10
        self.run_start = self.manual_deadline = None
        self.job = None
        self.pwm = (0, 0)
        self.distance = 0.0
        self.last_angle = 0
        self.black = [False, False]
        self.stalled = self.rejected = False
        self.snapshot = {}
        self._refresh()
        self._tick()

    def _refresh(self):
        self.p = {row["name"]: row["value"] for row in self.rows.values()}

    def _emit(self, cmd, seq=None, **fields):
        self.out.extend(encode(cmd, seq, fields))

    def _result(self, request, code=0, **fields):
        if request.seq is None:
            self.out.extend(f"# {request.cmd:02X} code={code}\n".encode())
        else:
            self._emit(0x82, request.seq, original_cmd=request.cmd, code=code,
                       t_ms=self.now, **fields)

    def _event(self, name, **fields):
        self._emit(0x91, name=name, t_ms=self.now, param_revision=self.revision, **fields)

    def _state(self, state):
        if state != self.state:
            self._event("STATE_CHANGE", **{"from": self.state, "to": state})
            self.state = state

    def _stop(self):
        if self.job:
            self._result(self.job[0], 19)
            self.job = None
        self.run_start = self.manual_deadline = None
        self.pwm = (0, 0)
        if self.state not in (12, 13):
            self._state(10 if self.mode else 0)

    def _stopped(self):
        return self.run_start is None and self.manual_deadline is None and self.state != 11

    def _params(self, request):
        cmd, data = request.cmd, request.data
        if cmd in (0x20, 0x21):
            keys = list(self.rows) if cmd == 0x20 else [data["id"]]
            for key in keys:
                if key not in self.rows:
                    return self._result(request, 7)
                self._emit(0x81, request.seq, original_cmd=cmd, progress_type=1,
                           t_ms=self.now, param_revision=self.revision, params=[self.rows[key]])
            return self._result(request, count=len(keys), param_revision=self.revision)
        if cmd in (0x24, 0x25, 0x26) and not self._stopped():
            return self._result(request, 5)
        keys = []
        if cmd == 0x24:
            self.flash = deepcopy(self.rows)
        elif cmd in (0x25, 0x26):
            if cmd == 0x26 and self.flash is None:
                return self._result(request, 11)
            self.rows = defaults() if cmd == 0x25 else deepcopy(self.flash)
            keys = list(self.rows)
        else:
            if cmd == 0x1A:
                changes = [dict(id=25, type="int", value=data["period_ms"])]
            else:
                changes = data["params"] if cmd == 0x23 else [data]
            code, reason = update(self.rows, changes)
            if code:
                return self._result(request, code, reason=reason)
            keys = [row["id"] for row in changes]
            if cmd == 0x1A:
                self.enabled = data["enabled"]
                if self.p["TELEMETRY_PERIOD_MS"] == data["period_ms"]:
                    keys = []
                self.next_sample = self.now
        self._refresh()
        if keys:
            self.revision += 1
        self._result(request, param_revision=self.revision, enabled=self.enabled,
                     period_ms=self.p["TELEMETRY_PERIOD_MS"])
        for key in keys:
            self._emit(0x93, t_ms=self.now, param_revision=self.revision, params=[self.rows[key]])

    def _command(self, request):
        cmd, d = request.cmd, request.data
        if request.seq is not None:
            self._emit(0x80, request.seq, original_cmd=cmd)
        if cmd == 1:
            return self._result(request, 0 if d["version"] == 1 else 20, version=1,
                                firmware="SIM-PWM", boot_id=1, count=len(self.rows),
                                param_revision=self.revision)
        if cmd == 2:
            if len(bytes.fromhex(d["hex"])) > 128:
                return self._result(request, 8)
            return self._result(request, hex=d["hex"].replace(" ", ""))
        if cmd == 3:
            return self._result(request, state=self.state, mode=self.mode,
                                calibrated=int(not self.job or self.job[0].cmd != 0x14),
                                estop=int(self.state == 12))
        if cmd == 0x1A or 0x20 <= cmd <= 0x26:
            return self._params(request)
        if cmd in (0x11, 0x12):
            self._stop()
            if cmd == 0x12:
                self.mode = 0
                self._state(12)
                self._event("ESTOP_TRIGGERED", source="USB")
        elif cmd == 0x13:
            self._stop()
            if self.state == 12:
                self._state(0)
        elif cmd == 0x10:
            if self.state == 12:
                code, reason = 15, "ESTOP"
            elif self.job:
                code, reason = 16, "STATE_OR_BUSY"
            elif self.mode or self.state != 0:
                code, reason = 5, "STATE_OR_BUSY"
            else:
                code, reason = (0, "") if all(self.black) else (6, "BOTH_BLACK_REQUIRED")
            if code:
                readings = {k: self.snapshot[k] for k in
                            ("left_raw", "right_raw", "left_black", "right_black")}
                self._event("START_REFUSED", reason=reason, **readings)
                return self._result(request, code, reason=reason, **readings)
            self.run_start = self.now
            self.stalled = self.rejected = False
            self._state(2)
        elif self.state == 12:
            return self._result(request, 15)
        elif cmd == 0x17:
            if d["mode"] not in (0, 1):
                return self._result(request, 8)
            self._stop()
            self.mode = d["mode"]
            if self.state != 13:
                self._state(10 if self.mode else 0)
        elif self.job:
            return self._result(request, 16)
        elif cmd == 0x18:
            if self.mode != 1 or self.state == 13:
                return self._result(request, 5)
            if max(abs(d["left"]), abs(d["right"])) > self.p["MAX_PWM"]:
                return self._result(request, 8)
            self.pwm = (d["left"], d["right"])
            self.manual_deadline = self.now + 300 if any(self.pwm) else None
            self._state(10)
        elif cmd in (0x14, 0x15, 0x16, 0x19):
            if cmd == 0x14:
                self._stop()
            elif not self._stopped() or (cmd == 0x19 and self.state == 13):
                return self._result(request, 5)
            if cmd == 0x19:
                wheel, pwm, duration = d["wheel"], d["pwm"], d["duration_ms"]
                if wheel not in (0, 1, 2) or abs(pwm) > self.p["MAX_PWM"] or not 1 <= duration <= 5000:
                    return self._result(request, 8)
                self.pwm = (pwm if wheel != 1 else 0, pwm if wheel != 0 else 0)
                self._state(11)
            else:
                if cmd != 0x14 and not 1 <= d["count"] <= 1000:
                    return self._result(request, 8)
                duration = 2000 if cmd == 0x14 else d["count"] * 5
                self._state(1)
            self.job = (request, self.now + duration)
            if request.seq is not None:
                self._emit(0x81, request.seq, original_cmd=cmd, progress_type=0, t_ms=self.now)
            return
        else:
            return self._result(request, 1)
        self._result(request, state=self.state, mode=self.mode)

    def _finish_job(self):
        request, _ = self.job
        self.job = None
        self.pwm = (0, 0)
        self._state(10 if self.mode else 0)
        result = {}
        if request.cmd == 0x14:
            self._event("GYRO_READY", bias=0.07, duration_ms=2000)
        elif request.cmd in (0x15, 0x16):
            result["count"] = request.data["count"]
            levels = (3850, 3740) if request.cmd == 0x15 else (3130, 2870)
            for side, center in zip(("left", "right"), levels):
                result.update({side + "_mean": center, side + "_min": center - 15,
                               side + "_max": center + 15, side + "_std": 8.2})
        self._result(request, **result)

    def _tick(self):
        if self.job and self.now >= self.job[1]:
            self._finish_job()
        if self.manual_deadline is not None and self.now >= self.manual_deadline:
            self._stop()
            self._event("MANUAL_TIMEOUT")
        p = self.p
        left, right = 3850, 3740
        angle = yaw = 0
        friction = False
        previous = self.state
        if self.run_start is not None:
            state, (left, right), angle, yaw, friction = track(self.now - self.run_start, p)
            if state != previous:
                if state == 8:
                    self._event("LINE_LOST", left_raw=left, right_raw=right)
                    self._event("SEARCH_START", direction="right", max_angle=p["SEARCH_MAX_DEG"])
                elif state == 2 and previous in (8, 9):
                    self._event("LINE_FOUND", angle=self.last_angle, left_raw=left, right_raw=right)
                elif state == 13:
                    reason = "max_angle" if angle >= p["SEARCH_MAX_DEG"] else "time"
                    self._event("SEARCH_TIMEOUT", direction="right", angle=angle, reason=reason)
                    self.run_start = None
                self._state(state)
            turn = p["SLOW_TURN_PWM"] if 50 <= angle <= 110 else p["TURN_PWM"]
            self.pwm = {
                2: (p["FORWARD_PWM"], p["FORWARD_PWM"]),
                3: (0, p["CORRECTION_PWM"]), 4: (p["CORRECTION_PWM"], 0),
                5: (p["FORWARD_PWM"], p["FORWARD_PWM"]), 8: (turn, -turn),
            }.get(state, (0, 0))
        self.last_angle = angle
        gates = []
        for i, (side, value) in enumerate((("LEFT", left), ("RIGHT", right))):
            black_on = p[side + "_BLACK_ON"]
            gate = p[side + "_WHITE_ON"] if self.black[i] else black_on
            self.black[i] = value >= gate
            if self.state in (8, 9):
                gate = min(gate, black_on - p[side + "_SEARCH_DROP"])
            gates.append(gate)
        reject = 0
        if self.state == 8:
            reject = int(not self.black[0]) | (int(not self.black[1]) << 1)
            if not self.rejected and 3200 <= right < gates[1]:
                self._event("SEARCH_REJECTED", angle=angle, right_peak=right,
                            right_gate=gates[1], reject_flags=reject)
                self.rejected = True
        limit = p["MAX_PWM"]
        lp, rp = (max(-limit, min(limit, v)) for v in self.pwm)
        lr = lp * 0.44 * p["LEFT_ENCODER_SIGN"]
        rr = (rp * 0.025 if friction else rp * 0.42) * p["RIGHT_ENCODER_SIGN"]
        if friction and not self.stalled:
            self._event("STALL", wheel="right", pwm=rp, rpm=rr)
            self.stalled = True
        self.distance += abs(lr + rr) * math.pi * p["WHEEL_DIAMETER_MM"] * 0.01 / 120
        voltage = round(p["BATTERY_FULL_SCALE_MV"] * 0.66)
        self.snapshot = dict(
            state=self.state, mode=self.mode, flags=24 | (32 if voltage else 0),
            left_raw=left, right_raw=right, left_black=self.black[0], right_black=self.black[1],
            left_pwm=lp, right_pwm=rp, left_rpm=lr, right_rpm=rr, distance_mm=round(self.distance),
            yaw=yaw, search_angle=angle, left_peak=left, right_peak=right, left_gate=gates[0],
            right_gate=gates[1], left_hits=int(self.state in (8, 9) and left >= gates[0]),
            right_hits=int(self.state in (8, 9) and right >= gates[1]),
            loop_us=1700, loop_max_us=26000 if friction else 2200, battery_mv=voltage,
            obstacle_l=800, obstacle_r=850, reject_flags=reject)
        if self.enabled and self.now >= self.next_sample:
            self.sample_id = (self.sample_id + 1) & 0xFFFFFFFF
            self.next_sample = self.now + p["TELEMETRY_PERIOD_MS"]
            self._emit(0x90, t_ms=self.now, sample_id=self.sample_id, param_revision=self.revision,
                       **self.snapshot)

    def _advance(self):
        target = int((self.clock() - self.start) * 1000)
        # A suspended desktop should not enqueue hours of synthetic data.
        self.next_tick = max(self.next_tick, target - 30000)
        while self.next_tick <= target:
            self.now = self.next_tick
            self._tick()
            self.next_tick += 10
        self.now = target

    def write(self, data):
        self._advance()
        for request in self.rx.feed(data):
            if request.kind == "command":
                self._command(request)
            elif request.kind == "error":
                self._emit(0x94, t_ms=self.now, **request.data)
            elif request.kind == "text":
                key = request.data["text"].strip().lower()
                if key in ("h", "?"):
                    self.enabled = False
                cmd = {"1": 16, "a": 16, "0": 17, "s": 17, "g": 20, "w": 25}.get(key)
                if cmd:
                    pwm = min(55, self.p["MAX_PWM"])
                    self._command(Event(cmd=cmd, data=dict(wheel=2, pwm=pwm, duration_ms=500)))
                else:
                    self.out.extend(b"# SIM 1/a 0/s g v w h\n")
        return len(data)

    def read(self):
        self._advance()
        chunk = bytes(self.out[:2048])
        del self.out[:2048]
        return chunk
