"""Measured calibration for one motor: (steps, measured extension) points.

Points live in calibration/<motor>.csv (columns steps, measured_mm), the same file the
`record` command has always written. How a position becomes an extension depends on how
many points there are:

    0 points   the geometry model (scissor_kinematics.py)
    1 point    the model, shifted so it matches that point
    2+ points  straight lines between the measured points; past the first or last one,
               the model's shape, anchored to that end point

Measured points must rise with steps ("+" extends). If they don't (a typo, or a motor
still running backwards), the model is used and `problem` says why.
"""
from __future__ import annotations

import csv
import os


class Calibration:
    def __init__(self, path: str, model):
        self.path, self.model = path, model    # model: steps -> extension (mm)
        self.points: list[tuple[int, float]] = []
        self.load()

    # --- storage --------------------------------------------------------------
    def load(self):
        self.points = []
        try:
            with open(self.path, newline="") as f:
                for r in csv.DictReader(f):
                    self.points.append((int(float(r["steps"])), float(r["measured_mm"])))
        except (OSError, KeyError, ValueError):
            pass
        self._tidy()

    def save(self):
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        with open(self.path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["steps", "measured_mm"])
            w.writerows(self.points)

    def _tidy(self):
        """Sorted by steps; a later measurement at the same position replaces the earlier one."""
        self.points = sorted(dict(self.points).items())

    # --- editing --------------------------------------------------------------
    def add(self, steps: int, measured: float):
        self.points.append((int(steps), float(measured)))
        self._tidy()
        self.save()

    def remove(self, steps: int) -> bool:
        before = len(self.points)
        self.points = [p for p in self.points if p[0] != int(steps)]
        self.save()
        return len(self.points) < before

    def clear(self):
        self.points = []
        self.save()

    def shift(self, delta: int):
        """Positions were renumbered (zero / set lower limit): keep each point at its physical spot."""
        if self.points:
            self.points = [(s + delta, m) for s, m in self.points]
            self.save()

    # --- mapping --------------------------------------------------------------
    @property
    def problem(self) -> str | None:
        ext = [m for _, m in self.points]
        if any(b <= a for a, b in zip(ext, ext[1:])):
            return "measured extensions don't rise with position; using the geometry model"
        return None

    @property
    def mode(self) -> str:
        if not self.points or self.problem:
            return "model"
        return "offset" if len(self.points) == 1 else "measured"

    def extension(self, steps: float) -> float:
        mode, pts = self.mode, self.points
        if mode == "model":
            return self.model(steps)
        if mode == "offset":
            s0, m0 = pts[0]
            return self.model(steps) + (m0 - self.model(s0))
        if steps <= pts[0][0]:
            s0, m0 = pts[0]
            return m0 + self.model(steps) - self.model(s0)
        if steps >= pts[-1][0]:
            s1, m1 = pts[-1]
            return m1 + self.model(steps) - self.model(s1)
        for (s0, m0), (s1, m1) in zip(pts, pts[1:]):
            if s0 <= steps <= s1:
                return m0 + (m1 - m0) * (steps - s0) / (s1 - s0)
        return self.model(steps)

    def steps_for(self, extension: float, lo: int, hi: int) -> int:
        """Position in lo..hi that gives this extension (extension rises with steps)."""
        e_lo, e_hi = self.extension(lo), self.extension(hi)
        if not min(e_lo, e_hi) - 1e-6 <= extension <= max(e_lo, e_hi) + 1e-6:
            raise ValueError(f"extension {extension:.1f} mm is outside {e_lo:.1f}..{e_hi:.1f} mm "
                             "(the motor's soft limits)")
        a, b = float(lo), float(hi)
        for _ in range(60):
            mid = (a + b) / 2
            if self.extension(mid) < extension:
                a = mid
            else:
                b = mid
        return round((a + b) / 2)
