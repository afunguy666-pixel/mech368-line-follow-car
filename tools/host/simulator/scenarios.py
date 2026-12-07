"""Deterministic bench trace. Times are scripted to exercise the UI and diagnostics."""
import math


def track(ms, p):
    """Return state, L/R ADC, absolute turn, yaw, simulated friction."""
    noise = round(15 * math.sin(ms / 37))
    black = (3850 + noise, 3740 - noise)
    wood = (3130 + noise, 2870 - noise)
    if ms < 1000:
        return 2, black, 0, 0, False
    if ms < 2200:
        if (ms // 150) % 2:
            return 3, (black[0], wood[1]), 0, 4, False
        return 4, (wood[0], black[1]), 0, -4, False
    delay = p["LOST_LINE_MS"]
    settle = p["SETTLE_MS"]
    ms -= 2200
    if ms < delay:
        return 5, wood, 0, 0, False
    ms -= delay
    if ms < 1150:
        angle = 90 * ms / 1150
        probes = (wood[0], 3280 + noise) if 680 <= ms < 820 else wood
        return 8, probes, angle, -angle, False
    ms -= 1150
    if ms < settle:
        return 9, black, 90, -90, False
    ms -= settle
    if ms < 450:
        return 2, black, 0, -90, False
    if ms < 450 + delay:
        return 5, wood, 0, -90, False
    ms -= 450 + delay
    if ms < 1000:
        angle = ms * 0.09
        return 8, wood, angle, -90 - angle, False
    ms -= 1000
    if ms < settle:
        return 9, black, 90, -180, False
    ms -= settle
    if ms < 2900:
        return 2, black, 0, -180, 600 < ms < 1800
    if ms < 2900 + delay:
        return 5, wood, 0, -180, False
    ms -= 2900 + delay
    angle = min(p["SEARCH_MAX_DEG"], ms * 0.10)
    if angle >= p["SEARCH_MAX_DEG"] or ms >= p["TURN_TIMEOUT_MS"]:
        return 13, wood, angle, -180 - angle, False
    return 8, wood, angle, -180 - angle, False
