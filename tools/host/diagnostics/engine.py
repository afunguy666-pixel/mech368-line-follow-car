"""Evidence-based rules shared by live data and replay. Thresholds are in ADC counts."""
from collections import deque
from dataclasses import dataclass

SIDES = (("left", "左"), ("right", "右"))


@dataclass(frozen=True)
class Diagnosis:
    ts: float
    title: str
    detail: str
    severity: str
    parameter: str


class Diagnostics:
    def __init__(self):
        self._recent = deque()
        self._corrections = deque()
        self._strain_since = {}
        self._last_issue = {}
        self._found = None
        self._last_ms = None
        self._device_seconds = 0
        self._last_sample = None
        self._revision = None

    def _clock(self, event):
        # A device clock avoids USB batching artefacts. Accept millis() rollover.
        ms = event.data.get("t_ms")
        if ms is None:
            return event.ts
        if self._last_ms is None:
            self._device_seconds = event.ts
        else:
            delta = (ms - self._last_ms) % 2**32
            if delta < 2**31:
                self._device_seconds += delta / 1000
            elif self._last_ms - ms > 2000:
                self.__init__()
                self._device_seconds = event.ts
            else:
                # Prioritized event traffic can precede a slightly older sample.
                return self._device_seconds - (self._last_ms - ms) / 1000
        self._last_ms = ms
        return self._device_seconds

    def feed(self, event, params, baseline):
        if event.kind == "info" or event.data.get("disconnect"):
            self.__init__()
        data = event.data
        refused = (event.kind == "result" and data.get("original_cmd") == 0x10
                   and data.get("code") == 6)
        if event.kind not in ("event", "telemetry") and not refused:
            return []
        now = self._clock(event)
        pwm_control = "CORRECTION_PWM" in params
        name = "START_REFUSED" if refused else data.get("name")
        revision = data.get("param_revision")
        if revision is not None and revision != self._revision:
            self._recent.clear()
            self._revision = revision
        while self._recent and now - self._recent[0][0] > 0.5:
            self._recent.popleft()
        items = []

        def warn(rule, title, detail, parameter="", severity="warning", cooldown=2.0):
            # Suppress repeated samples, while keeping distinct wheels and causes.
            key = rule, title
            if now - self._last_issue.get(key, float("-inf")) >= cooldown:
                self._last_issue[key] = now
                items.append(Diagnosis(event.ts, f"{rule} {title}", detail, severity, parameter))

        if event.kind == "telemetry":
            self._sample(now, data, params, baseline, warn)
        if name == "STATE_CHANGE":
            self._steering(now, data.get("to", data.get("new_state")), warn, pwm_control)
        elif name == "LINE_FOUND":
            self._found = (now, data.get("angle"))
        elif name == "LINE_LOST":
            for side, label in SIDES:
                key = side.upper() + "_BLACK_ON"
                peaks = [_peak(row, side) for _, row in self._recent if side + "_raw" in row]
                if peaks and key in params and max(peaks) < params[key]:
                    warn("D01", f"丢线前{label}探头峰值偏低",
                         f"近 0.5 秒内记录到 {len(peaks)} 帧，峰值 {max(peaks)} 低于 "
                         f"{key}={params[key]}。检查探头高度和压线位置，复测黑线后可适当降低门槛。",
                         key, cooldown=0)
            if self._found and 0 <= now - self._found[0] <= 1.000001:
                delay = round((now - self._found[0]) * 1000)
                angle = self._found[1]
                angle_text = "" if angle is None else f"认线角度 {angle:g}°。"
                key = "SINGLE_SENSOR_TOLERANCE" if pwm_control else "ADVANCE_MM"
                advice = ("检查单探头认线角度容差、SLOW_TURN_PWM 和 SETTLE_MS。"
                          if pwm_control else "检查 ADVANCE_MM 和对应方向的最小找线角。")
                if pwm_control and angle is not None and abs(angle) >= 215:
                    key = "SLOW_TURN_PWM"
                    advice = "检查 270° 附近的回扫轨迹，尝试降低 SLOW_TURN_PWM。"
                warn("D05", "认线后 1 秒内再次丢线",
                     f"{angle_text}间隔 {delay} ms，回线时车身可能仍偏斜。" + advice,
                     key, cooldown=0)
            self._found = None
            self._recent.clear()
        elif name == "SEARCH_TIMEOUT":
            angle = abs(data.get("angle", data.get("search_angle", 0)))
            limit = params.get("SEARCH_MAX_DEG")
            reason = str(data.get("reason", ""))
            at_limit = ((limit is not None and angle >= limit) or
                        data.get("reject_flags", 0) & 16 or
                        "angle" in reason.lower() or "角" in reason)
            if at_limit:
                warn("D03", "达到最大角仍未找到线",
                     f"方向 {data.get('direction', '?')}，已转 {angle:g}°，上限 {limit or '?'}°。"
                     "检查找线方向和探头轨迹，确认方向正确后可增加 SEARCH_MAX_DEG。",
                     "SEARCH_MAX_DEG", "error", 0)
            else:
                key = "TURN_TIMEOUT_MS" if pwm_control else "SEARCH_TIMEOUT_MS"
                warn("D03", "找线超时",
                     f"已转 {angle:g}°，终止原因 {reason or '未报告'}。检查轮速、方向、"
                     f"陀螺仪和 {key}。", key, "error", 0)
        elif name == "STALL":
            wheel = data.get("wheel", "?")
            label = {0: "左", 1: "右", "left": "左", "right": "右"}.get(wheel, str(wheel))
            warn("D06", f"{label}轮堵转上报",
                 f"PWM={data.get('pwm', '?')}，实测 {data.get('rpm', '?')} RPM。"
                 "检查轮子摩擦、驱动与编码器反馈，核对 MAX_PWM。", "MAX_PWM", "error")
        elif name == "START_REFUSED":
            evidence, key = [], ""
            for side, label in SIDES:
                black = data.get(side + "_black")
                if black is None and "flags" in data:
                    black = bool(data["flags"] & (1 if side == "left" else 2))
                if black is not None and not black:
                    threshold = side.upper() + "_BLACK_ON"
                    key = key or threshold
                    evidence.append(f"{label}未判黑，ADC={data.get(side + '_raw', '?')}，"
                                    f"{threshold}={params.get(threshold, '?')}")
            reason = data.get("reason", "")
            other = {"GYRO_NOT_READY": "陀螺仪未就绪，请保持静止并完成校准",
                     "ESTOP": "急停已锁存，请检查车况并解除锁存",
                     "STATE_OR_BUSY": "当前模式或运行状态不允许起步，请检查模式和正在执行的命令"}
            if reason in other:
                warn("D09", "起步被拒", "。".join([other[reason], *evidence]), "", "error", 0.2)
            else:
                detail = "。".join(evidence) or str(reason or "请查看启动返回原因")
                warn("D09", "起步被拒", detail + "。检查压线位置、判黑阈值及启动条件。",
                     key, "error", 0.2)
        if name in ("SEARCH_REJECTED", "SEARCH_TIMEOUT"):
            self._missed(data, params, baseline, warn)
        return items

    def _sample(self, now, data, params, baseline, warn):
        state = data.get("state")
        interval = params.get("TELEMETRY_PERIOD_MS", 20) / 1000
        if self._last_sample is not None and now - self._last_sample > max(0.15, interval * 3):
            self._strain_since.clear()
        self._last_sample = now
        if state in (2, 3, 4, 5, None):
            self._recent.append((now, data))
        else:
            self._recent.clear()
        self._steering(now, state, warn, "CORRECTION_PWM" in params)
        loop = max(data.get("loop_max_us", 0), data.get("loop_us", 0))
        if loop > 20000:
            warn("D08", "主循环超过 20 ms",
                 f"最长耗时 {loop / 1000:.2f} ms。检查阻塞操作和串口输出，"
                 "可调大 TELEMETRY_PERIOD_MS 后复测。", "TELEMETRY_PERIOD_MS")
        if state in (7, 8):
            self._missed(data, params, baseline, warn)
        for side, label in SIDES:
            key = side.upper() + "_WHITE_ON"
            wood = baseline.get(side)
            if wood is not None and key in params and params[key] - wood < 200:
                warn("D02", f"{label}探头木板余量不足",
                     f"木板基准 {wood:g}，{key}={params[key]}，余量 {params[key]-wood:g} ADC。"
                     "检查探头高度及环境光，复测木板后调整白阈值。", key, cooldown=30)
            pwm, rpm = data.get(side + "_pwm", 0), data.get(side + "_rpm", 0)
            target = data.get(side + "_target", 0)
            valid = "flags" not in data or data["flags"] & 8
            has_target = abs(target) >= 5 and ("flags" not in data or data["flags"] & 256)
            low_speed = 0.35 * abs(target) if has_target else 5
            high_pwm = 0.8 * min(params.get("MAX_PWM", 190), params.get("FORWARD_PWM", 190))
            if valid and abs(pwm) >= max(1, high_pwm) and abs(rpm) < low_speed:
                start = self._strain_since.setdefault(side, now)
                if now - start >= 0.30 - 1e-6:
                    target_text = f"目标 {target:g} RPM，" if has_target else ""
                    warn("D06", f"{label}轮高 PWM、低转速",
                         f"持续 {(now-start)*1000:.0f} ms，PWM={pwm}，{target_text}"
                         f"实测 {rpm:g} RPM。检查着地摩擦、轮轴、编码器，再核对 "
                         "MAX_PWM。", "MAX_PWM", "error")
            else:
                self._strain_since.pop(side, None)

    def _steering(self, now, state, warn, pwm_control):
        while self._corrections and now - self._corrections[0][0] > 1:
            self._corrections.popleft()
        if state not in (2, 3, 4):
            self._corrections.clear()
        elif state in (3, 4):
            if not self._corrections or self._corrections[-1][1] != state:
                self._corrections.append((now, state))
                if len(self._corrections) >= 5:
                    key = "CORRECTION_PWM" if pwm_control else "INNER_RPM"
                    advice = ("适当降低 CORRECTION_PWM，检查两侧探头迟滞。" if pwm_control
                              else "检查 INNER_RPM、RIGHT_INNER_RPM 和迟滞，缩小内外轮速差。")
                    warn("D07", "左右修正频繁交替",
                         "1 秒内至少 4 次换向，可能修正过猛或探头判定抖动。" + advice, key)

    @staticmethod
    def _missed(data, params, baseline, warn):
        reject = data.get("reject_flags", 0)
        angle = abs(data.get("angle", data.get("search_angle", 0)))
        for side, label in SIDES:
            wood = baseline.get(side)
            # Search events carry whole-turn peaks. For an angle/count rejection,
            # only the current hit can establish which probe was rejected.
            hit = data.get(side + "_hits", 0) or data.get(side + "_black")
            peak = data.get(side + "_raw", 0) if hit else _peak(data, side)
            explicit = hit and reject & 12
            if not explicit and (wood is None or peak - wood < 300 or hit):
                continue
            prefix = side.upper()
            key = prefix + "_SEARCH_DROP"
            gate = data.get(side + "_gate") or (
                params.get(prefix + "_BLACK_ON", 0) - params.get(key, 0))
            evidence = f"转角 {angle:g}°，读数 {peak:g} ADC。"
            if wood is not None:
                evidence += f"木板 {wood:g}，差值 {peak-wood:+g} ADC。"
            if reject & 4:
                if angle >= 215:
                    key = "SLOW_TURN_PWM"
                    advice = "角度处于 270° 认线窗口以外。检查回扫轨迹和慢转速度。"
                else:
                    key = "SINGLE_SENSOR_TOLERANCE"
                    advice = "角度处于认线窗口以外。检查单、双探头角度容差和转弯速度。"
            elif gate and peak < gate:
                advice = f"峰值低于门槛 {gate:g}。复核木板波动后可增大 {key}，降低找线门槛。"
            elif reject & 8:
                key = "FOUND_CONFIRM_COUNT"
                advice = "命中次数不足。检查连续确认次数和找线速度。"
            elif reject & (32 | 64 | 128):
                key = "SLOW_TURN_PWM" if "CORRECTION_PWM" in params else "SEARCH_RPM"
                advice = "检查稳定等待、认线方向和 IMU 状态，再核对搜索速度。"
            else:
                continue
            warn("D04", f"{label}探头扫到较高读数但未认线", evidence + advice, key)


def _peak(data, side):
    return max(data.get(side + "_peak", 0), data.get(side + "_raw", 0))
