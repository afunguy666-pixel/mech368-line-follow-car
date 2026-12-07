"""Virtual device's V1 parameter descriptors, in wire ID order."""

# name, default, lower, upper, unit
GROUPS = {
    "探头": [
        ("LEFT_BLACK_ON", 3400, 0, 4095, "ADC"),
        ("LEFT_WHITE_ON", 3300, 0, 4095, "ADC"),
        ("RIGHT_BLACK_ON", 3350, 0, 4095, "ADC"),
        ("RIGHT_WHITE_ON", 3250, 0, 4095, "ADC"),
    ],
    "驱动": [
        ("FORWARD_PWM", 80, 0, 255, "PWM"),
        ("CORRECTION_PWM", 80, 0, 255, "PWM"),
        ("TURN_PWM", 80, 0, 255, "PWM"),
        ("SLOW_TURN_PWM", 55, 0, 255, "PWM"),
        ("MAX_PWM", 190, 1, 255, "PWM"),
    ],
    "找线": [
        ("ANGLE_TOLERANCE", 20, 0, 90, "°"),
        ("SINGLE_SENSOR_TOLERANCE", 50, 0, 90, "°"),
        ("LOST_LINE_MS", 50, 0, 1000, "ms"),
        ("SETTLE_MS", 100, 0, 1000, "ms"),
        ("TURN_TIMEOUT_MS", 10000, 500, 30000, "ms"),
        ("SEARCH_MAX_DEG", 310, 90, 360, "°"),
        ("LEFT_SEARCH_DROP", 0, 0, 4095, "ADC"),
        ("RIGHT_SEARCH_DROP", 0, 0, 4095, "ADC"),
        ("FOUND_CONFIRM_COUNT", 1, 1, 50, "次"),
    ],
    "测量": [
        ("COUNTS_PER_REV", 2790, 1, 60000, "count/rev"),
        ("WHEEL_DIAMETER_MM", 44, 10, 200, "mm"),
        ("LEFT_ENCODER_SIGN", 1, -1, 1, ""),
        ("RIGHT_ENCODER_SIGN", 1, -1, 1, ""),
        ("BATTERY_FULL_SCALE_MV", 0, 0, 60000, "mV"),
        ("OBSTACLE_THRESHOLD", 0, 0, 4095, "ADC"),
    ],
    "通信": [("TELEMETRY_PERIOD_MS", 20, 10, 2000, "ms")],
}


def defaults():
    rows = {}
    for group, definitions in GROUPS.items():
        for name, value, lower, upper, unit in definitions:
            key = len(rows) + 1
            step = 2 if name.endswith("_SIGN") else 1
            rows[key] = dict(id=key, name=name, type="int", value=value, min=lower, max=upper,
                             unit=unit, step=step, default=value, group=group, editable=True)
    return rows


def update(rows, changes):
    """Validate the whole batch before publishing any changes."""
    if not changes:
        return 4, "空参数列表"
    pending = {}
    for change in changes:
        key = change["id"]
        if key not in rows:
            return 7, f"id={key}"
        row = rows[key]
        value = change["value"]
        if key in pending:
            return 9, "重复参数 ID"
        if row["type"] != change["type"]:
            return 10, row["name"]
        if not row["min"] <= value <= row["max"] or (row["step"] == 2 and not value):
            return 8, row["name"]
        pending[key] = value
    values = {row["name"]: pending.get(key, row["value"]) for key, row in rows.items()}
    for side in ("LEFT", "RIGHT"):
        if values[side + "_WHITE_ON"] >= values[side + "_BLACK_ON"]:
            return 9, side + " WHITE_ON 必须小于 BLACK_ON"
        if values[side + "_SEARCH_DROP"] >= values[side + "_BLACK_ON"]:
            return 9, side + " SEARCH_DROP 必须小于 BLACK_ON"
    for key, value in pending.items():
        rows[key]["value"] = value
    return 0, ""
