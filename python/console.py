"""Command console shared by the Raspberry Pi and Arduino UNO Q versions (copied from
scissor_motors; the only change is the `restored` flag, which the tracker checks).

The console only needs a "backend":
    motors   {name: motor} where each motor has .name, .position (settable), .enabled,
             .limits_enabled, .enable(), .disable(), .at_limit()
    move_to(targets: {motor: steps}, max_speed_sps, accel_sps2) -> {"stopped": [...], "max_late_ms": x}
    home(motors: [motor], speed_sps, backoff_steps)
stepper.py (Pi GPIO) and unoq/python/unoq_stepper.py (UNO Q Bridge) both provide this.
"""
from __future__ import annotations

import csv
import json
import math
import os
import shlex

import config
from calibration import Calibration
from scissor_kinematics import ScissorLift, print_table
from tilt import angle_deg, angle_range, compact_pose, fast_pose

HELP = """\
Motors are named a, b, or both. "+" = extend, "-" = retract.
  status                    positions, screw travel, and modelled extension
  enable | disable          energize / release the drivers (disable lets the motors spin freely)
  move  <m> <steps>         relative move in microsteps
  mm    <m> <mm>            relative move in mm of nut travel
  goto  <m> <steps>         absolute move in microsteps
  ext   <m> <mm>            move to a scissor extension using the kinematic model
  speed <mm/s>              max nut speed            accel <mm/s^2>   acceleration  (both saved)
  stop                      stop a running move (UNO Q: from a second connection)
  zero  <m>                 declare the current position as home (collapsed = 0)
  home  <m>                 seek the limit switch (needs limit switches wired)
  limits [<m>] on|off       soft travel limits (off: jog past them to find the real ends)
  setmin <m>                current position becomes the lower limit (and the new 0);
                            the upper limit keeps its physical place
  setmax <m>                current position becomes the upper limit
  resetlimits <m>           limits back to 0..travel from config.py
  reverse <m> on|off        flip a motor's direction if "+" retracts instead of extends
  record <m> <mm>           measured extension (mm) at the current position -> calibration/<m>.csv;
                            with 2+ points, extension and 'ext' use your measurements
  calpoint <m> <nut> <ext>  enter a measured point by hand: at <nut> mm of nut travel the
                            extension is <ext> mm (the motor doesn't move)
  setnut <m> <mm>           the nut is really at <mm> of travel: renumber the position to match;
                            limits and measured points keep their physical places
  calib <m>                 list measured points next to the geometry model
  uncal <m> <steps>         delete the point recorded at that position
  clearcal <m>              delete all of a motor's points
  angle                     TV angle (from both lifts' extensions) and the range it can reach
  setangle [<deg>]          the TV's current angle becomes <deg> (default 0: "this is straight"):
                            adjusts both lifts' calculated extensions (half each) to match
  resetangle                remove those adjustments
  tilt  <deg>               turn the TV to an angle (+ = lift b further out), keeping each lift
                            10 mm inside its calibrated ends
  tiltby <deg>              turn the TV by this much from where it is now
  tiltmode compact|fast     compact: lifts as retracted as possible for each angle (one lift
                            turns the TV); fast: both lifts share every turn, about twice as fast
  table                     print the steps -> extension table from config.py geometry
  quit"""


class Console:
    def __init__(self, motors, move_to, home, lift: ScissorLift, state_file: str,
                 calibration_dir: str, stop=None, out=print):
        self.motors, self._move_to, self._home, self._stop = motors, move_to, home, stop
        self.lift, self.state_file, self.calibration_dir, self.out = lift, state_file, calibration_dir, out
        self.speed_mm_s, self.accel_mm_s2 = config.MAX_SPEED_MM_S, config.ACCEL_MM_S2
        self.tilt_mode = config.TILT_MODE
        # Set as 0° adjusts each lift's calculated extension (mm, added to the calibration) so
        # the extensions agree with the TV's real angle: at 0° both lifts read the same.
        self.trim = {n: 0.0 for n in motors}
        self.restored = False   # True once positions and limits are known: loaded, or set with setmax
        self.spm = config.STEPS_PER_MM
        self.cal = {n: Calibration(os.path.join(calibration_dir, f"{n}.csv"), lift.extension_from_steps)
                    for n in motors}

    def ext(self, m, steps=None) -> float:
        """Extension (mm) of motor m at a position: measured calibration if any, else the model,
        plus the Set as 0° adjustment."""
        return self.cal[m.name].extension(m.position if steps is None else steps) + self.trim.get(m.name, 0.0)

    def steps_for(self, m, extension: float) -> int:
        """Position of motor m (inside its soft limits) for this extension (as ext() reports it)."""
        lo, hi = self.ext(m, m.min_steps), self.ext(m, m.max_steps)
        if not min(lo, hi) - 1e-6 <= extension <= max(lo, hi) + 1e-6:
            raise ValueError(f"motor {m.name}: extension {extension:.1f} mm is outside {lo:.1f}..{hi:.1f} mm "
                             "(the motor's soft limits)")
        return self.cal[m.name].steps_for(extension - self.trim.get(m.name, 0.0), m.min_steps, m.max_steps)

    # --- TV angle (lifts a and b together) -------------------------------------
    def angle_of(self, ea: float, eb: float) -> float:
        """TV angle for lift extensions ea, eb (mm): 0 when both are equally far out."""
        return angle_deg(ea, eb, config.TV_LIFT_SPACING_MM)

    def angle_limits(self, wins=None) -> tuple[float, float]:
        """Angles the lifts can reach inside their windows."""
        return angle_range(*(wins or self.tilt_windows()), config.TV_LIFT_SPACING_MM)

    def set_angle(self, want: float):
        """The TV is really at `want` degrees: adjust both lifts' extensions (half each, keeping
        their average) so the calculated angle and distances agree with it."""
        a, b = self.motors["a"], self.motors["b"]
        ea, eb = self.ext(a), self.ext(b)
        mean, d = (ea + eb) / 2, config.TV_LIFT_SPACING_MM * math.tan(math.radians(want))
        self.trim["a"] += (mean - d / 2) - ea
        self.trim["b"] += (mean + d / 2) - eb
        self.out(f"  the TV is now at {want:+.2f}°: a {ea:.1f} -> {self.ext(a):.1f} mm, "
                 f"b {eb:.1f} -> {self.ext(b):.1f} mm (adjustment a {self.trim['a']:+.1f}, b {self.trim['b']:+.1f} mm)")
        self.save_state()

    def tilt_windows(self):
        """Extension window of lifts a and b: calibrated ends at the soft limits, minus the margin."""
        margin, wins = config.TILT_MARGIN_MM, []
        for m in (self.motors["a"], self.motors["b"]):
            lo, hi = self.ext(m, m.min_steps), self.ext(m, m.max_steps)
            if hi - lo < 2 * margin:
                raise ValueError(f"motor {m.name}: calibrated range {lo:.1f}..{hi:.1f} mm is too short "
                                 f"to keep {margin:g} mm from both ends; set its limits first")
            wins.append((lo + margin, hi - margin))
        return wins

    def tilt_pose(self, angle: float, wins=None) -> tuple[float, float]:
        """Extensions (a, b) for this (calibrated) angle in the current tilt mode."""
        a, b = self.motors["a"], self.motors["b"]
        wa, wb = wins or self.tilt_windows()
        sp = config.TV_LIFT_SPACING_MM
        if self.tilt_mode != "fast":
            return compact_pose(angle, wa, wb, sp)
        sa = lambda e: self.steps_for(a, e)   # noqa: E731
        sb = lambda e: self.steps_for(b, e)   # noqa: E731
        target = (sa(wa[0]) + sa(wa[1]) + sb(wb[0]) + sb(wb[1])) / 2        # both windows' midpoints
        return fast_pose(angle, wa, wb, sp, sa, sb, target)

    def tilt_status(self, pos=None, check_pose=True) -> dict:
        a, b = self.motors["a"], self.motors["b"]
        pos = pos or {"a": a.position, "b": b.position}
        sp = config.TV_LIFT_SPACING_MM
        ea, eb = self.ext(a, pos["a"]), self.ext(b, pos["b"])
        info = {"angle": round(self.angle_of(ea, eb), 2), "ext": [round(ea, 1), round(eb, 1)],
                "spacing": sp, "margin": config.TILT_MARGIN_MM, "mode": self.tilt_mode,
                "trim": [round(self.trim["a"], 1), round(self.trim["b"], 1)]}
        try:
            wa, wb = self.tilt_windows()
        except ValueError as e:
            return {**info, "error": str(e)}
        lo, hi = self.angle_limits((wa, wb))
        info.update({"min": round(lo, 2), "max": round(hi, 2),
                     "win": [[round(v, 1) for v in wa], [round(v, 1) for v in wb]]})
        if check_pose:   # is the TV in this mode's pose for its angle? (skipped mid-move: it's slower in fast mode)
            ca, cb = self.tilt_pose(min(max(info["angle"], lo), hi), (wa, wb))
            inside = all(w[0] - 0.5 <= e <= w[1] + 0.5 for e, w in ((ea, wa), (eb, wb)))
            info["in_pose"] = inside and abs(ca - ea) < 1.0 and abs(cb - eb) < 1.0
        return info

    def tilt_to(self, angle: float, verbose=True):
        a, b = self.motors["a"], self.motors["b"]
        wa, wb = self.tilt_windows()
        lo, hi = self.angle_limits((wa, wb))
        if not lo <= angle <= hi:
            clamped = min(max(angle, lo), hi)
            self.out(f"  {angle:+.2f}° is past the reachable {lo:+.2f}..{hi:+.2f}°; going to {clamped:+.2f}°")
            angle = clamped
        ea, eb = self.tilt_pose(angle, (wa, wb))
        targets = {a: self.steps_for(a, ea), b: self.steps_for(b, eb)}
        if verbose:
            how = "both lifts share the turn" if self.tilt_mode == "fast" else "most retracted for this angle"
            self.out(f"  TV {angle:+.2f}°: a {ea:.1f} mm, b {eb:.1f} mm ({how})")
        self.run(targets)

    # --- persistence ----------------------------------------------------------
    def load_state(self):
        try:
            with open(self.state_file) as f:
                saved = json.load(f)
        except (OSError, ValueError):
            saved = None
        inverted = saved.get("inverted", {}) if isinstance(saved, dict) else {}
        for name, m in self.motors.items():
            if hasattr(m, "inverted"):
                cfg = config.MOTORS.get(name)
                m.inverted = bool(inverted.get(name, cfg.invert_dir if cfg else False))
        if isinstance(saved, dict):
            try:
                self.speed_mm_s = min(float(saved.get("speed", self.speed_mm_s)), config.SPEED_LIMIT_MM_S)
                self.accel_mm_s2 = min(float(saved.get("accel", self.accel_mm_s2)), config.ACCEL_LIMIT_MM_S2)
            except (TypeError, ValueError):
                pass
            if saved.get("tilt_mode") in ("compact", "fast"):
                self.tilt_mode = saved["tilt_mode"]
            trim = saved.get("trim")
            if isinstance(trim, dict):
                for n in self.trim:
                    try:
                        self.trim[n] = float(trim.get(n, 0.0))
                    except (TypeError, ValueError):
                        pass
            elif abs(float(saved.get("angle_zero", 0.0) or 0.0)) > 1e-6:
                self.out("[INFO] Set as 0° now adjusts the lifts' distances; the old 0° setting was "
                         "cleared, so set 0° again.")
        if saved is None:
            self.out("[INFO] No saved positions; assuming all motors at 0. Use 'zero' or 'home' first.")
            return
        # Older files hold only {motor: position}; newer ones add each motor's soft limits.
        positions = saved.get("positions", saved) if isinstance(saved, dict) else {}
        for name, pos in positions.items():
            if name in self.motors and isinstance(pos, (int, float)):
                self.motors[name].position = int(pos)
        for name, (lo, hi) in saved.get("limits", {}).items():
            if name in self.motors and int(lo) < int(hi):
                self.motors[name].min_steps, self.motors[name].max_steps = int(lo), int(hi)
        self.restored = bool(positions) and bool(saved.get("limits"))
        self.out(f"[INFO] Restored positions {positions} (wrong if the screws were turned by hand).")

    def save_state(self):
        os.makedirs(os.path.dirname(self.state_file) or ".", exist_ok=True)
        with open(self.state_file, "w") as f:
            json.dump({"positions": {n: m.position for n, m in self.motors.items()},
                       "limits": {n: [m.min_steps, m.max_steps] for n, m in self.motors.items()},
                       "inverted": {n: getattr(m, "inverted", False) for n, m in self.motors.items()},
                       "speed": self.speed_mm_s, "accel": self.accel_mm_s2, "tilt_mode": self.tilt_mode,
                       "trim": self.trim}, f)

    def banner(self):
        travel = ", ".join(f"{m.name} {m.min_steps}..{m.max_steps}" for m in self.motors.values())
        self.out(f"{self.spm:g} microsteps/mm, soft limits (steps): {travel}. Type 'help'.")

    # --- helpers --------------------------------------------------------------
    def pick(self, which):
        if which == "both":
            return list(self.motors.values())
        if which not in self.motors:
            raise ValueError(f"unknown motor '{which}' (use {', '.join(self.motors)} or both)")
        return [self.motors[which]]

    def clamp(self, m, target: int) -> int:
        """A jog stops at a soft limit instead of failing (limits off: no clamp)."""
        if not m.limits_enabled:
            return target
        clamped = max(m.min_steps, min(m.max_steps, target))
        if clamped != target:
            self.out(f"  motor {m.name}: stopping at the {'upper' if target > clamped else 'lower'} limit ({clamped})")
        return clamped

    def run(self, targets):
        try:
            result = self._move_to(targets, self.speed_mm_s * self.spm, self.accel_mm_s2 * self.spm)
        finally:
            self.save_state()
        for m in result["stopped"]:
            self.out(f"[WARN] motor {m.name} stopped by limit switch at {m.position}")
        if result["max_late_ms"] > 1.0:
            self.out(f"[WARN] steps ran up to {result['max_late_ms']:.1f} ms late; lower speed if motors stutter")

    def record(self, motor, measured_mm):
        cal = self.cal[motor.name]
        cal.add(motor.position, measured_mm - self.trim[motor.name])   # so ext() here = what was measured
        self.out(f"  motor {motor.name}: recorded {measured_mm:g} mm at {motor.position} steps "
                 f"({motor.position / self.spm:.2f} mm nut); {len(cal.points)} point(s), using {cal.mode}")
        if cal.problem:
            self.out(f"[WARN] motor {motor.name}: {cal.problem}")

    def add_point(self, motor, nut_mm, measured_mm):
        """A measured point typed in by hand: nut travel (mm) and extension (mm) there."""
        steps = round(nut_mm * self.spm)
        cal = self.cal[motor.name]
        cal.add(steps, measured_mm - self.trim[motor.name])
        self.out(f"  motor {motor.name}: point {measured_mm:g} mm at nut {nut_mm:g} mm ({steps} steps); "
                 f"{len(cal.points)} point(s), using {cal.mode}")
        if cal.problem:
            self.out(f"[WARN] motor {motor.name}: {cal.problem}")

    def set_nut(self, motor, nut_mm):
        """Renumber motor's position so the nut reads nut_mm; limits and points move with it."""
        delta = round(nut_mm * self.spm) - motor.position
        motor.position += delta
        motor.min_steps += delta
        motor.max_steps += delta
        self.cal[motor.name].shift(delta)
        self.out(f"  motor {motor.name}: nut now at {nut_mm:g} mm ({motor.position} steps; moved the count by "
                 f"{delta / self.spm:+.2f} mm). Limits {motor.min_steps / self.spm:.2f}..{motor.max_steps / self.spm:.2f} mm")
        self.save_state()

    def list_calibration(self, motor):
        cal = self.cal[motor.name]
        if not cal.points:
            self.out(f"  motor {motor.name}: no measured points (using the geometry model)")
            return
        self.out(f"  motor {motor.name}: {len(cal.points)} point(s), using {cal.mode}")
        self.out(f"  {'steps':>8} {'nut mm':>8} {'measured':>9} {'model':>8} {'model-meas':>10}")
        t = self.trim[motor.name]
        for s, meas in cal.points:
            meas, model = meas + t, self.lift.extension_from_steps(s) + t
            self.out(f"  {s:>8} {s / self.spm:>8.2f} {meas:>9.2f} {model:>8.2f} {model - meas:>+10.2f}")
        if cal.problem:
            self.out(f"[WARN] {cal.problem}")

    def shutdown(self):
        for m in self.motors.values():
            m.disable()
        self.save_state()

    # --- commands -------------------------------------------------------------
    def execute(self, line: str) -> bool:
        """Run one command line. Returns False when the user asked to quit."""
        parts = shlex.split(line)
        if not parts:
            return True
        cmd, rest = parts[0].lower(), parts[1:]
        lift, spm = self.lift, self.spm
        try:
            if cmd in ("quit", "exit", "q"):
                return False
            elif cmd == "help":
                self.out(HELP)
            elif cmd == "status":
                for m in self.motors.values():
                    self.out(f"  {m.name}: {'ON ' if m.enabled else 'off'} steps={m.position:>7}  "
                             f"nut={m.position / spm:7.2f} mm  ext={self.ext(m):7.2f} mm ({self.cal[m.name].mode})"
                             f"  limit={'HIT' if m.at_limit() else 'open'}")
                self.out(f"  speed={self.speed_mm_s} mm/s accel={self.accel_mm_s2} mm/s^2 soft limits="
                         f"{'on' if all(m.limits_enabled for m in self.motors.values()) else 'off'}")
            elif cmd == "enable":
                for m in self.motors.values():
                    m.enable()
            elif cmd == "disable":
                for m in self.motors.values():
                    m.disable()
            elif cmd in ("move", "mm", "goto"):
                sel, value = self.pick(rest[0]), float(rest[1])
                if cmd == "move":
                    self.run({m: self.clamp(m, m.position + int(value)) for m in sel})
                elif cmd == "mm":
                    self.run({m: self.clamp(m, m.position + round(value * spm)) for m in sel})
                else:
                    self.run({m: int(value) for m in sel})
            elif cmd == "ext":
                sel, want = self.pick(rest[0]), float(rest[1])
                targets = {m: self.steps_for(m, want) for m in sel}
                for m, t in targets.items():
                    self.out(f"  motor {m.name}: {want:g} mm -> {t} steps ({self.cal[m.name].mode})")
                self.run(targets)
            elif cmd == "speed":
                v = float(rest[0])
                if not 0 < v <= config.SPEED_LIMIT_MM_S:
                    raise ValueError(f"speed must be above 0 and at most {config.SPEED_LIMIT_MM_S:g} mm/s")
                self.speed_mm_s = v
                self.out(f"  max nut speed {v:g} mm/s ({v * spm:.0f} steps/s)"
                         + ("; watch for stalling or 'steps ran late' warnings" if v > 10 else ""))
                self.save_state()
            elif cmd == "accel":
                v = float(rest[0])
                if not 0 < v <= config.ACCEL_LIMIT_MM_S2:
                    raise ValueError(f"accel must be above 0 and at most {config.ACCEL_LIMIT_MM_S2:g} mm/s^2")
                self.accel_mm_s2 = v
                self.out(f"  acceleration {v:g} mm/s^2")
                self.save_state()
            elif cmd == "stop":
                if self._stop:
                    self._stop()
            elif cmd == "zero":
                for m in self.pick(rest[0]):
                    self.cal[m.name].shift(-m.position)
                    m.position = 0
                self.save_state()
            elif cmd == "home":
                try:
                    self._home(self.pick(rest[0]), config.HOMING_SPEED_MM_S * spm,
                               round(config.HOMING_BACKOFF_MM * spm))
                finally:
                    self.save_state()
            elif cmd == "limits":
                sel = self.pick(rest[0]) if len(rest) > 1 else list(self.motors.values())
                state = rest[-1].lower()
                if state not in ("on", "off"):
                    raise ValueError("use: limits [a|b|both] on|off")
                for m in sel:
                    m.limits_enabled = state == "on"
                self.out(f"  soft limits {state} for {', '.join(m.name for m in sel)}")
            elif cmd == "setmin":
                for m in self.pick(rest[0]):
                    p = m.position
                    if m.max_steps - p <= 0:
                        m.max_steps = lift.max_steps
                        self.out(f"[WARN] motor {m.name}: that was at or above the upper limit; upper limit reset to {m.max_steps}")
                    else:
                        m.max_steps -= p          # same physical place, measured from the new 0
                    self.cal[m.name].shift(-p)
                    m.position, m.min_steps = 0, 0
                    self.out(f"  motor {m.name}: lower limit set here (now 0); upper limit {m.max_steps} ({m.max_steps / spm:.2f} mm)")
                self.save_state()
            elif cmd == "setmax":
                for m in self.pick(rest[0]):
                    if m.position <= m.min_steps:
                        raise ValueError(f"motor {m.name}: the upper limit must be above the lower one ({m.min_steps})")
                    m.max_steps = m.position
                    self.restored = True
                    self.out(f"  motor {m.name}: upper limit set here ({m.max_steps} steps, {m.max_steps / spm:.2f} mm)")
                self.save_state()
            elif cmd == "reverse":
                state = rest[1].lower() if len(rest) > 1 else ""
                if state not in ("on", "off"):
                    raise ValueError("use: reverse a|b|both on|off")
                for m in self.pick(rest[0]):
                    m.inverted = state == "on"
                    self.out(f"  motor {m.name}: direction {'reversed' if m.inverted else 'normal'}. "
                             "Check that + extends, then set its limits again: old ones were found the other way round.")
                self.save_state()
            elif cmd == "resetlimits":
                for m in self.pick(rest[0]):
                    m.min_steps, m.max_steps = 0, lift.max_steps
                    self.out(f"  motor {m.name}: limits reset to 0..{m.max_steps}")
                self.save_state()
            elif cmd == "record":
                measured = float(rest[1])
                for m in self.pick(rest[0]):
                    self.record(m, measured)
            elif cmd == "calpoint":
                if len(rest) < 3:
                    raise ValueError("use: calpoint a|b <nut mm> <extension mm>")
                nut, measured = float(rest[1]), float(rest[2])
                for m in self.pick(rest[0]):
                    self.add_point(m, nut, measured)
            elif cmd == "setnut":
                if len(rest) < 2:
                    raise ValueError("use: setnut a|b <nut mm>")
                for m in self.pick(rest[0]):
                    self.set_nut(m, float(rest[1]))
            elif cmd == "calib":
                for m in self.pick(rest[0] if rest else "both"):
                    self.list_calibration(m)
            elif cmd == "uncal":
                (m,) = self.pick(rest[0])
                found = self.cal[m.name].remove(int(float(rest[1])))
                self.out(f"  motor {m.name}: " + ("point deleted" if found else f"no point at {rest[1]} steps"))
            elif cmd == "clearcal":
                for m in self.pick(rest[0]):
                    self.cal[m.name].clear()
                    self.out(f"  motor {m.name}: all measured points deleted (using the geometry model)")
            elif cmd == "angle":
                t = self.tilt_status()
                self.out(f"  TV angle {t['angle']:+.2f}° (a {t['ext'][0]:.1f} mm, b {t['ext'][1]:.1f} mm, "
                         f"lifts {t['spacing']:g} mm apart; + = b further out)")
                if "error" in t:
                    self.out(f"[WARN] {t['error']}")
                else:
                    self.out(f"  reachable {t['min']:+.2f}..{t['max']:+.2f}° keeping {t['margin']:g} mm from each "
                             f"lift's calibrated ends; mode {t['mode']}, "
                             f"{'in' if t['in_pose'] else 'not in'} its pose for this angle")
            elif cmd == "setangle":
                self.set_angle(float(rest[0]) if rest else 0.0)
            elif cmd == "resetangle":
                self.trim = {n: 0.0 for n in self.motors}
                self.out("  Set as 0° adjustments removed: the extensions come from the calibration alone")
                self.save_state()
            elif cmd == "tilt":
                self.tilt_to(float(rest[0]))
            elif cmd == "tiltmode":
                mode = rest[0].lower() if rest else ""
                if mode not in ("compact", "fast"):
                    raise ValueError("use: tiltmode compact|fast")
                self.tilt_mode = mode
                self.out("  tilt mode: " + ("fast (both lifts share every turn)" if mode == "fast"
                                            else "compact (lifts as retracted as possible)")
                         + "; the next turn moves the lifts into this mode's pose")
                self.save_state()
            elif cmd == "tiltby":
                self.tilt_to(self.tilt_status()["angle"] + float(rest[0]), verbose=False)
            elif cmd == "table":
                print_table(lift, out=self.out)
            else:
                self.out(f"Unknown command '{cmd}'. Type 'help'.")
        except (IndexError, ValueError, RuntimeError) as e:
            self.out(f"[ERROR] {e or 'missing argument'}")
        return True
