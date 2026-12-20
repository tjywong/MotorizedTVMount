"""TV angle from the two lifts' extensions, and the most compact pose for an angle.

Lifts a and b are SPACING apart (centre to centre) and push the TV out by e_a and e_b:

    angle = atan((e_b - e_a) / SPACING)        + = lift b's end further out

For a given angle the difference d = e_b - e_a = SPACING * tan(angle) is fixed. Each lift
may only use its window lo..hi (its calibrated extension at the soft limits, pulled in by
the margin). The most compact pose is the lowest pair with that difference:

    e_a = max(lo_a, lo_b - d),   e_b = e_a + d

which makes both lifts as short as they can be at once. The reachable angles run from
(a fully out, b fully in) to (a fully in, b fully out).

Fast mode instead keeps the sum of the two motor positions (in steps) at a fixed value,
the sum of the windows' midpoints. Along that line every turn moves both motors at full
speed in opposite directions (one extends, the other retracts), the quickest a turn can
be at the speed cap, so turning is roughly twice as fast as compact mode, where one lift
sits still at its lower end. Near the ends of the range, where that line leaves a lift's
window, the pose stays as close to the line as the window allows.
"""
from __future__ import annotations

import math


def angle_deg(ea: float, eb: float, spacing: float) -> float:
    return math.degrees(math.atan2(eb - ea, spacing))


def angle_range(win_a, win_b, spacing: float) -> tuple[float, float]:
    (lo_a, hi_a), (lo_b, hi_b) = win_a, win_b
    return angle_deg(hi_a, lo_b, spacing), angle_deg(lo_a, hi_b, spacing)


def compact_pose(angle: float, win_a, win_b, spacing: float) -> tuple[float, float]:
    (lo_a, hi_a), (lo_b, hi_b) = win_a, win_b
    d = spacing * math.tan(math.radians(angle))
    ea = max(lo_a, lo_b - d)
    eb = ea + d
    if ea > hi_a + 1e-6 or eb > hi_b + 1e-6:
        lo, hi = angle_range(win_a, win_b, spacing)
        raise ValueError(f"angle {angle:+.2f}° is outside the reachable {lo:+.2f}..{hi:+.2f}°")
    return ea, eb


def fast_pose(angle: float, win_a, win_b, spacing: float, steps_a, steps_b, target_sum: float):
    """Pose for this angle whose steps_a(e_a) + steps_b(e_b) is closest to target_sum.

    steps_a / steps_b map an extension (mm) to that motor's position (steps), rising together.
    """
    (lo_a, hi_a), (lo_b, hi_b) = win_a, win_b
    d = spacing * math.tan(math.radians(angle))
    ea_lo, ea_hi = max(lo_a, lo_b - d), min(hi_a, hi_b - d)
    if ea_lo > ea_hi + 1e-6:
        lo, hi = angle_range(win_a, win_b, spacing)
        raise ValueError(f"angle {angle:+.2f}° is outside the reachable {lo:+.2f}..{hi:+.2f}°")
    total = lambda ea: steps_a(ea) + steps_b(ea + d) - target_sum   # noqa: E731  (rises with ea)
    if total(ea_lo) >= 0:
        ea = ea_lo
    elif total(ea_hi) <= 0:
        ea = ea_hi
    else:
        a, b = ea_lo, ea_hi
        for _ in range(40):
            mid = (a + b) / 2
            if total(mid) < 0:
                a = mid
            else:
                b = mid
        ea = (a + b) / 2
    return ea, ea + d
