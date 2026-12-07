"""Two-probe V1 wire codec. All multi-byte fields use little endian."""
from dataclasses import dataclass, field
import json
import math
import struct
import time

from .definitions import COMMANDS, EVENT_IDS, EVENT_TABLE, KINDS

SYNC = b"\xaa\x55"
MAX_BODY = 512


@dataclass
class Event:
    direction: str = "RX"
    kind: str = "raw"
    cmd: int = 0
    seq: int | None = None
    data: dict = field(default_factory=dict)
    raw: bytes = b""
    ts: float = field(default_factory=time.time)


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 255
    return crc


# (field name, struct format, wire units per displayed unit)
TELEMETRY = (
    ("t_ms", "I", 1), ("sample_id", "I", 1), ("param_revision", "I", 1),
    ("state", "B", 1), ("mode", "B", 1), ("flags", "H", 1),
    ("left_raw", "H", 1), ("right_raw", "H", 1),
    ("left_target", "h", 10), ("right_target", "h", 10),
    ("left_rpm", "h", 10), ("right_rpm", "h", 10),
    ("left_pwm", "h", 1), ("right_pwm", "h", 1),
    ("yaw", "i", 100), ("search_angle", "i", 100), ("distance_mm", "I", 1),
    ("loop_us", "I", 1), ("battery_mv", "H", 1), ("obstacle_l", "H", 1),
    ("obstacle_r", "H", 1), ("left_peak", "H", 1), ("right_peak", "H", 1),
    ("left_gate", "H", 1), ("right_gate", "H", 1),
    ("left_hits", "B", 1), ("right_hits", "B", 1), ("reject_flags", "H", 1),
    ("advance_mm", "H", 1), ("loop_max_us", "I", 1),
)
SAMPLE = struct.Struct("<" + "".join(fmt for _, fmt, _ in TELEMETRY))
assert SAMPLE.size == 72


def pack_sample(data):
    flags = data.get("flags", 0)
    for key, mask in (("left_black", 1), ("right_black", 2)):
        if key in data:
            flags = (flags & ~mask) | (mask if data[key] else 0)
    fields = dict(data, flags=flags)
    return SAMPLE.pack(*(round(fields.get(name, 0) * scale) for name, _, scale in TELEMETRY))


def unpack_sample(payload):
    values = SAMPLE.unpack(payload)
    data = {name: value / scale if scale != 1 else value
            for (name, _, scale), value in zip(TELEMETRY, values)}
    data["left_black"] = bool(data["flags"] & 1)
    data["right_black"] = bool(data["flags"] & 2)
    return data


def json_fields(data, *excluded):
    values = {k: v for k, v in data.items() if k not in excluded}
    if not values:
        return b""
    return json.dumps(values, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode()


def parse_fields(payload, **fixed):
    def invalid(value):
        raise ValueError(f"无效数字 {value}")

    data = json.loads(payload.decode("utf-8"), parse_constant=invalid) if payload else {}
    if not isinstance(data, dict) or data.keys() & fixed.keys():
        raise ValueError("附加数据必须为对象且不能覆盖固定字段")
    if "params" in data:
        if not isinstance(data["params"], list):
            raise ValueError("参数表格式错误")
        for row in data["params"]:
            if (not isinstance(row, dict) or not isinstance(row.get("id"), int)
                    or not isinstance(row.get("name"), str) or row.get("type") not in TYPE_IDS):
                raise ValueError("参数描述不完整")
            if not all(math.isfinite(row[key]) for key in ("value", "min", "max", "default", "step")):
                raise ValueError("参数数值无效")
            if row["step"] <= 0 or not row["min"] <= row["value"] <= row["max"]:
                raise ValueError("参数范围或步长无效")
    if data.get("mode", 0) not in (0, 1):
        raise ValueError("模式无效")
    if fixed.get("original_cmd") in (0x15, 0x16) and fixed.get("code") == 0:
        for side in ("left", "right"):
            if not all(math.isfinite(data[f"{side}_{field}"]) for field in ("mean", "min", "max", "std")):
                raise ValueError("采样结果无效")
    return {**fixed, **data}


TYPES = {1: "int", 2: "float", 3: "bool"}
TYPE_IDS = {name: key for key, name in TYPES.items()}


def pack_value(row):
    tag = TYPE_IDS[row["type"]]
    value = row["value"]
    if tag == 2:
        if not math.isfinite(value):
            raise ValueError("参数必须是有限数")
        return struct.pack("<HBf", row["id"], tag, value)
    if value != int(value) or (tag == 3 and value not in (0, 1)):
        raise ValueError("参数类型错误")
    return struct.pack("<HBi", row["id"], tag, int(value))


def unpack_value(payload):
    key, tag, number = struct.unpack("<HBi", payload)
    if tag == 2:
        number = struct.unpack_from("<f", payload, 3)[0]
        if not math.isfinite(number):
            raise ValueError("浮点数无效")
    if tag == 3:
        if number not in (0, 1):
            raise ValueError("布尔值无效")
        number = bool(number)
    return {"id": key, "type": TYPES[tag], "value": number}


def pack_payload(cmd, data):
    if cmd == 0x01:
        return struct.pack("<B", data.get("version", 1))
    if cmd == 0x02:
        return bytes.fromhex(data.get("hex", ""))
    if cmd in (0x15, 0x16):
        return struct.pack("<H", data.get("count", 100))
    if cmd == 0x17:
        return struct.pack("<B", data["mode"])
    if cmd == 0x18:
        return struct.pack("<hh", data["left"], data["right"])
    if cmd == 0x19:
        return struct.pack("<BhH", data["wheel"], data["pwm"], data["duration_ms"])
    if cmd == 0x1A:
        return struct.pack("<BH", int(data["enabled"]), data["period_ms"])
    if cmd == 0x21:
        return struct.pack("<H", data["id"])
    if cmd == 0x22:
        return pack_value(data)
    if cmd == 0x23:
        rows = data["params"]
        return struct.pack("<B", len(rows)) + b"".join(pack_value(p) for p in rows)
    if cmd == 0x80:
        return struct.pack("<B", data["original_cmd"])
    if cmd == 0x81:
        prefix = struct.pack("<BB", data["original_cmd"], data.get("progress_type", 0))
        return prefix + json_fields(data, "original_cmd", "progress_type")
    if cmd == 0x82:
        prefix = struct.pack("<BBI", data["original_cmd"], data["code"], data["t_ms"])
        return prefix + json_fields(data, "original_cmd", "code", "t_ms")
    if cmd == 0x90:
        return pack_sample(data)
    if cmd == 0x91:
        prefix = struct.pack("<IBI", data["t_ms"], EVENT_IDS[data["name"]], data["param_revision"])
        return prefix + json_fields(data, "t_ms", "name", "param_revision", "event_id")
    if cmd in (0x92, 0x93, 0x94):
        return json_fields(data)
    if cmd not in COMMANDS:
        return bytes.fromhex(data.get("hex", ""))
    return b""


def unpack_payload(cmd, payload):
    if cmd == 0x01:
        return {"version": struct.unpack("<B", payload)[0]}
    if cmd == 0x02 or cmd not in COMMANDS:
        return {"hex": payload.hex(" ")}
    if cmd in (0x15, 0x16):
        return {"count": struct.unpack("<H", payload)[0]}
    if cmd == 0x17:
        return {"mode": struct.unpack("<B", payload)[0]}
    if cmd == 0x18:
        left, right = struct.unpack("<hh", payload)
        return {"left": left, "right": right}
    if cmd == 0x19:
        wheel, pwm, duration = struct.unpack("<BhH", payload)
        return {"wheel": wheel, "pwm": pwm, "duration_ms": duration}
    if cmd == 0x1A:
        enabled, period = struct.unpack("<BH", payload)
        if enabled > 1:
            raise ValueError("遥测开关无效")
        return {"enabled": bool(enabled), "period_ms": period}
    if cmd == 0x21:
        return {"id": struct.unpack("<H", payload)[0]}
    if cmd == 0x22:
        return unpack_value(payload)
    if cmd == 0x23:
        if not payload or len(payload) != 1 + 7 * payload[0]:
            raise ValueError("批量参数长度错误")
        return {"params": [unpack_value(payload[i:i+7]) for i in range(1, len(payload), 7)]}
    if cmd == 0x80:
        return {"original_cmd": struct.unpack("<B", payload)[0]}
    if cmd == 0x81:
        original, kind = struct.unpack_from("<BB", payload)
        return parse_fields(payload[2:], original_cmd=original, progress_type=kind)
    if cmd == 0x82:
        original, code, t_ms = struct.unpack_from("<BBI", payload)
        return parse_fields(payload[6:], original_cmd=original, code=code, t_ms=t_ms)
    if cmd == 0x90:
        return unpack_sample(payload)
    if cmd == 0x91:
        t_ms, key, revision = struct.unpack_from("<IBI", payload)
        name = EVENT_TABLE.get(key, (f"EVENT_{key:02X}", ""))[0]
        return parse_fields(payload[9:], t_ms=t_ms, event_id=key, name=name, param_revision=revision)
    if cmd in (0x92, 0x93, 0x94):
        return parse_fields(payload)
    if payload:
        raise ValueError("此命令应为空载荷")
    return {}


def encode(cmd: int, seq: int | None, data: dict) -> bytes:
    if (cmd >= 0x90) != (seq is None):
        raise ValueError("命令必须携带 seq，上报必须省略 seq")
    try:
        body = struct.pack("<B", cmd)
        if seq is not None:
            body += struct.pack("<I", seq)
        body += pack_payload(cmd, data)
    except (struct.error, KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f"无法编码命令 0x{cmd:02X}：{exc}") from exc
    if len(body) > MAX_BODY:
        raise ValueError(f"帧长度超过 {MAX_BODY} 字节，请分批发送")
    packet = struct.pack("<H", len(body)) + body
    return SYNC + packet + bytes([crc8(packet)])


def decode_verified(raw):
    """Decode one frame after the stream parser has checked length and CRC."""
    cmd = raw[4]
    seq = None
    start = 5
    if cmd < 0x90:
        seq = struct.unpack_from("<I", raw[5:-1])[0]
        start += 4
    kind = KINDS.get(cmd, "command" if cmd < 0x80 else "raw")
    try:
        data = unpack_payload(cmd, raw[start:-1])
    except (ValueError, KeyError, TypeError, OverflowError, struct.error, RecursionError) as exc:
        reason = f"协议解析失败：PDU 不完整或格式错误 ({exc})"
        data = {"code": 4, "reason": reason}
        if cmd in (0x80, 0x81, 0x82) and len(raw) > start + 1:
            data["original_cmd"] = raw[start]
        return Event(kind="error", cmd=cmd, seq=seq, raw=raw, data=data)
    return Event(kind=kind, cmd=cmd, seq=seq, data=data, raw=raw)
