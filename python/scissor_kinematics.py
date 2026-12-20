"""Scissor-actuator kinematics: lead-screw / motor position <-> horizontal extension.

Side view (drawing: docs/scissor_layout.png, regenerate with docs/draw_scissor.py):

                         P              P = output pin (TV side)
                       /   \\            short bars, length S, pinned together at P
                     /       \\
                   T1         T2        T = top ends of the long bars
                     \\       /
                       \\   /           long bars, length L, crossed at their midpoints
                         X
                       /   \\
                     /       \\
        driven pivot o-- g --o fixed pivot      g = base pivot gap
        (lead-screw nut)       (motor end)

    long-bar X height:      h = sqrt(L^2 - g^2)        (top ends are also g apart)
    short-bar apex height:  a = sqrt(S^2 - (g/2)^2)
    extension:              E = offset + h + a

The motor sets the gap:  g = HOME_GAP - steps / STEPS_PER_MM
(position 0 = collapsed; "+" steps move the nut toward the fixed pivot and extend).

Run this file to print a lookup table, or compare against measured calibration points:
    python3 scissor_kinematics.py
    python3 scissor_kinematics.py --compare calibration/a.csv
"""
from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class ScissorLift:
    long_bar: float         # L, long bar pin-to-pin (mm), crossed at midpoints
    short_bar: float        # S, short bar pin-to-pin (mm)
    home_gap: float         # base pivot gap at step 0 / collapsed (mm)
    min_gap: float          # base pivot gap at max extension (mm)
    steps_per_mm: float     # motor microsteps per mm of nut travel
    extension_offset: float = 0.0

    def __post_init__(self):
        if not 0 < self.min_gap < self.home_gap <= self.max_gap:
            raise ValueError(f"Need 0 < min_gap < home_gap <= {self.max_gap:g} mm "
                             "(the bars can't span a larger gap)")
        if self.steps_per_mm <= 0:
            raise ValueError("steps_per_mm must be > 0")

    @property
    def max_gap(self) -> float:
        """Largest gap the bars can physically span (bars lying flat)."""
        return min(self.long_bar, 2 * self.short_bar)

    # --- screw <-> gap --------------------------------------------------------
    @property
    def max_steps(self) -> int:
        return math.floor((self.home_gap - self.min_gap) * self.steps_per_mm)

    def gap_from_steps(self, steps: float) -> float:
        return self.home_gap - steps / self.steps_per_mm

    def steps_from_gap(self, gap: float) -> int:
        return round((self.home_gap - gap) * self.steps_per_mm)

    # --- gap <-> extension ----------------------------------------------------
    def _heights(self, gap: float) -> tuple[float, float]:
        h = math.sqrt(max(self.long_bar**2 - gap**2, 0.0))
        a = math.sqrt(max(self.short_bar**2 - (gap / 2) ** 2, 0.0))
        return h, a

    def extension_from_gap(self, gap: float) -> float:
        return self.extension_offset + sum(self._heights(gap))

    def gap_from_extension(self, extension: float) -> float:
        """Inverse of extension_from_gap (which falls steadily as the gap widens): bisection."""
        lo, hi = 0.0, self.max_gap
        if not self.extension_from_gap(hi) <= extension <= self.extension_from_gap(lo):
            raise ValueError(f"Extension {extension:.2f} mm is geometrically impossible")
        for _ in range(60):
            mid = (lo + hi) / 2
            if self.extension_from_gap(mid) > extension:
                lo = mid
            else:
                hi = mid
        return (lo + hi) / 2

    # --- steps <-> extension (what the controller uses) -----------------------
    @property
    def min_extension(self) -> float:
        return self.extension_from_steps(0)

    @property
    def max_extension(self) -> float:
        return self.extension_from_steps(self.max_steps)

    def extension_from_steps(self, steps: float) -> float:
        return self.extension_from_gap(self.gap_from_steps(steps))

    def steps_from_extension(self, extension: float) -> int:
        if not self.min_extension - 1e-9 <= extension <= self.max_extension + 1e-9:
            raise ValueError(f"Extension {extension:.2f} mm is outside "
                             f"{self.min_extension:.2f}..{self.max_extension:.2f} mm")
        return min(max(self.steps_from_gap(self.gap_from_extension(extension)), 0), self.max_steps)

    # --- diagnostics ----------------------------------------------------------
    def angle_deg(self, steps: float) -> float:
        """Long-bar angle from the base (0 = flat/collapsed, 90 = fully open)."""
        return math.degrees(math.acos(min(self.gap_from_steps(steps) / self.long_bar, 1.0)))

    def gain(self, steps: float) -> float:
        """mm of extension per mm of nut travel at this position (|dE/dg|).

        Also the force ratio: screw force ~= gain * force resisting extension.
        High near collapsed (fast, but weak), low near full extension (slow, but strong).
        """
        g = self.gap_from_steps(steps)
        h, a = self._heights(g)
        if h == 0 or a == 0:
            return math.inf
        return g / h + (g / 4) / a


def from_config() -> ScissorLift:
    import config
    return ScissorLift(
        long_bar=config.LONG_BAR_MM,
        short_bar=config.SHORT_BAR_MM,
        home_gap=config.HOME_GAP_MM,
        min_gap=config.MIN_GAP_MM,
        steps_per_mm=config.STEPS_PER_MM,
        extension_offset=config.EXTENSION_OFFSET_MM,
    )


def print_table(lift: ScissorLift, rows: int = 11, out=print):
    out(f"long={lift.long_bar} mm, short={lift.short_bar} mm, gap {lift.home_gap}->{lift.min_gap} mm, "
          f"{lift.steps_per_mm:g} steps/mm, travel 0..{lift.max_steps} steps")
    out(f"{'steps':>8} {'nut mm':>8} {'gap mm':>8} {'angle':>7} {'ext mm':>8} {'gain':>7}")
    for i in range(rows):
        s = round(lift.max_steps * i / (rows - 1))
        out(f"{s:>8} {s / lift.steps_per_mm:>8.2f} {lift.gap_from_steps(s):>8.2f} "
              f"{lift.angle_deg(s):>6.1f}° {lift.extension_from_steps(s):>8.2f} {lift.gain(s):>7.2f}")


def compare(lift: ScissorLift, csv_path: str):
    """Compare measured (steps, measured_mm) points recorded by motor_test.py against the model."""
    with open(csv_path, newline="") as f:
        points = [(int(r["steps"]), float(r["measured_mm"])) for r in csv.DictReader(f)]
    print(f"{'steps':>8} {'measured':>9} {'model':>9} {'error':>8}")
    for steps, measured in sorted(points):
        model = lift.extension_from_steps(steps)
        print(f"{steps:>8} {measured:>9.2f} {model:>9.2f} {model - measured:>+8.2f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--rows", type=int, default=11)
    parser.add_argument("--compare", metavar="CSV", help="calibration CSV recorded by motor_test.py")
    args = parser.parse_args()
    lift = from_config()
    if args.compare:
        compare(lift, args.compare)
    else:
        print_table(lift, args.rows)
