"""TV tracker, Arduino UNO Q (Linux side).

Turns the TV (two scissor lifts) to follow the person in front of it, with a web page
(web_ui brick, port 7000) that shows the camera with what the body detection sees and
has every control:

  Manual     the scissor_motors controls: jog, turn, limits, calibration, command console
  Tracking   the TV follows one person's centre of mass, or the middle of the group
  STOP       glides to a stop and returns to manual
  E-STOP     stops both motors at once and switches the drivers off, latched until cleared
             (the optional physical button on the sketch's ESTOP_PIN does the same)
  Stall      (StallGuard, config.py STALL_*) a lift pushing against something stops both lifts
             and backs off; latched until cleared on the page

Motors are stepped by sketch/sketch.ino; tracking is in tracker.py.

Off-board test with a fake sketch and a keyboard prompt (no camera):  python3 main.py --fake
"""
from __future__ import annotations

import os
import queue
import shutil
import signal
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import config                                     # noqa: E402
from console import Console                      # noqa: E402
from scissor_kinematics import from_config       # noqa: E402
from unoq_stepper import FakeSketch, connect, home, move_to, setup_stall_detection  # noqa: E402

DATA_DIR = os.path.join(HERE, "..", "data")      # persists on the board between runs
OLD_DATA_DIR = os.path.join(HERE, "..", "..", "scissor_motors", "data")

# Console commands that still work while tracking; anything that moves or reconfigures
# the motors needs manual mode
ALLOWED_WHILE_TRACKING = {"help", "status", "angle", "calib", "table", "speed", "accel", "tiltmode", "stall"}


def adopt_old_data():
    """First run: take over scissor_motors' saved positions, limits and calibration, if visible."""
    if os.path.exists(os.path.join(DATA_DIR, "motor_state.json")) or not os.path.isdir(OLD_DATA_DIR):
        return
    shutil.copytree(OLD_DATA_DIR, DATA_DIR, dirs_exist_ok=True)
    print("[INFO] Copied positions, limits and calibration from scissor_motors")


def build(call=None):
    lift = from_config()
    mcu, motors = connect(lift.max_steps, call=call)
    spm = config.STEPS_PER_MM
    mcu.stall_msg = setup_stall_detection(mcu, config.STALL_THRESHOLD, config.STALL_MIN_SPEED_MM_S * spm,
                                          config.STALL_BLANK_S, round(config.STALL_BACKOFF_MM * spm))
    console = Console(motors, move_to, home, lift,
                      state_file=os.path.join(DATA_DIR, "motor_state.json"),
                      calibration_dir=os.path.join(DATA_DIR, "calibration"),
                      stop=lambda: mcu.cmd("stop"))
    return mcu, motors, console, lift


class SwivelRate:
    """How fast the TV is turning (°/s, + = lift b moving further out), from status polls."""
    MIN_DT = 0.08    # shorter gaps between polls are added up, so step-count noise doesn't show
    SMOOTH = 0.5     # share of each new reading in the shown rate

    def __init__(self, console):
        self.console, self.rate, self.last = console, 0.0, None

    def update(self, st, motors) -> float:
        c, now = self.console, time.monotonic()
        pos = {m.name: st["pos"][m.index] for m in motors.values()}
        angle = c.angle_of(c.ext(motors["a"], pos["a"]), c.ext(motors["b"], pos["b"]))
        if not st["busy"] or self.last is None:
            self.rate, self.last = 0.0, (now, angle)
            return self.rate
        t0, a0 = self.last
        if now - t0 >= self.MIN_DT:
            self.rate += self.SMOOTH * ((angle - a0) / (now - t0) - self.rate)
            self.last = (now, angle)
        return self.rate


def status_message(st, motors, lift, console, tracker=None, swivel=0.0):
    spm = config.STEPS_PER_MM
    tilt = console.tilt_status({m.name: st["pos"][m.index] for m in motors.values()}, check_pose=not st["busy"])
    tilt["rate"] = round(swivel, 2)
    ranges = [(console.ext(m, m.min_steps), console.ext(m, m.max_steps)) for m in motors.values()]
    return {
        "busy": st["busy"],
        "estop": st.get("estop", False),
        "stall": st.get("stall", False),
        "stall_which": [m.name for m in motors.values() if st.get("stall_mask", 0) & (1 << m.index)],
        "motors": [{
            "name": m.name,
            "steps": st["pos"][m.index],
            "nut_mm": round(st["pos"][m.index] / spm, 2),
            "ext_mm": round(console.ext(m, st["pos"][m.index]), 1),
            "cal_mode": console.cal[m.name].mode,
            "cal_problem": console.cal[m.name].problem,
            "cal": [{"steps": s, "nut_mm": round(s / spm, 2), "measured": round(meas + console.trim[m.name], 2),
                     "model": round(lift.extension_from_steps(s) + console.trim[m.name], 1)}
                    for s, meas in console.cal[m.name].points],
            "enabled": bool(st["enabled"][m.index]),
            "min": m.min_steps, "max": m.max_steps,
            "min_mm": round(m.min_steps / spm, 2), "max_mm": round(m.max_steps / spm, 2),
            "soft": m.limits_enabled,
            "inverted": getattr(m, "inverted", False),
            "limit": {-1: "none", 0: "open", 1: "HIT"}[st["limit"][m.index]],
        } for m in motors.values()],
        "tilt": tilt,
        "speed": console.speed_mm_s, "accel": console.accel_mm_s2,
        "speed_limit": config.SPEED_LIMIT_MM_S,
        "range": [round(min(r[0] for r in ranges), 1), round(max(r[1] for r in ranges), 1)],
        "tracking": tracker.info() if tracker else None,
        "track_limit": config.TRACK_LIMIT_DEG,
    }


def run_web():
    from arduino.app_bricks.web_ui import WebUI
    from arduino.app_utils import App

    from tracker import Tracker

    ui = WebUI()
    send_lock = threading.Lock()

    def send(event, data):   # the page is updated from several threads
        with send_lock:
            ui.send_message(event, data)

    adopt_old_data()
    mcu, motors, console, lift = build()
    console.out = lambda text: send("output", {"text": text})
    tracker = Tracker(mcu, console, send)
    tracker.log = lambda text: console.out(text)
    commands: queue.Queue = queue.Queue()

    last_push = [0.0]
    swivel = SwivelRate(console)
    was_estop = [False]
    was_stall = [False]

    def on_status(st):   # every status poll (also during moves); page updates throttled
        tracker.on_status(st)
        rate = swivel.update(st, motors)
        if st["estop"] and not was_estop[0]:
            console.out("[E-STOP] Emergency stop: motors stopped, drivers off. Clear it on the page to continue.")
        was_estop[0] = st["estop"]
        if st.get("stall") and not was_stall[0]:
            which = [m.name for m in motors.values() if st.get("stall_mask", 0) & (1 << m.index)]
            console.out(f"[STALL] Lift {' and '.join(which) or '?'} pushed against something: both lifts stopped "
                        f"and it backed off {config.STALL_BACKOFF_MM:g} mm. Check nothing is in the way, then clear "
                        "the stall on the page.")
        was_stall[0] = st.get("stall", False)
        now = time.monotonic()
        if now - last_push[0] >= 0.15 or not st["busy"]:
            last_push[0] = now
            send("status", status_message(st, motors, lift, console, tracker, swivel=rate))

    mcu.on_status = on_status
    console.load_state()
    console.banner()
    console.out(mcu.stall_msg)
    if not console.restored:
        console.out("[WARN] Tracking stays off until both lifts have saved limits (Manual: set lower/upper limit).")

    def poll():
        """Keep positions, the E-stop button and the page current, also while tracking."""
        was_busy = False
        while True:
            try:
                st = mcu.status()
            except Exception as e:
                print(f"[WARN] status: {e}")
                time.sleep(1)
                continue
            if was_busy and not st["busy"]:
                console.save_state()
            was_busy = st["busy"]
            time.sleep(0.1 if st["busy"] or tracker.active else 0.3)

    threading.Thread(target=poll, daemon=True).start()

    # Handled right away (not queued) so they work even while a manual move is running
    def emergency_stop(sid=None, data=None):
        mcu.estop()
        tracker.stop("emergency stop")

    def clear_estop(sid=None, data=None):
        try:
            mcu.reset_estop()
            console.out("E-stop cleared. Drivers are still off: press Enable drivers (or switch to Tracking).")
        except RuntimeError as e:
            console.out(f"[ERROR] {e}")

    def clear_stall(sid=None, data=None):
        try:
            mcu.reset_estop()
            console.out("Stall cleared. The lifts can move again.")
        except RuntimeError as e:
            console.out(f"[ERROR] {e}")

    def on_command(sid, data):
        line = str((data or {}).get("line", "")).strip()
        if not line:
            return
        if line.lower() == "stop":
            tracker.stop("STOP pressed")
            mcu.cmd("stop")
            console.out("stopping")
        else:
            commands.put(("line", line))

    ui.on_connect(lambda sid: commands.put(("refresh", None)))
    ui.on_message("command", on_command)
    ui.on_message("estop", emergency_stop)
    ui.on_message("reset_estop", clear_estop)
    ui.on_message("reset_stall", clear_stall)
    ui.on_message("mode", lambda sid, data: commands.put(("mode", str((data or {}).get("mode", "")))))
    ui.on_message("people", lambda sid, data: commands.put(("people", str((data or {}).get("mode", "")))))
    ui.on_message("reverse", lambda sid, data: commands.put(("reverse", bool((data or {}).get("on")))))
    ui.on_message("pick", lambda sid, data: commands.put(("pick", data or {})))

    def set_mode(mode):
        if mode == "tracking":
            why = tracker.start()
            console.out(f"[ERROR] Can't start tracking: {why}" if why else
                        "Tracking on: the TV follows " + ("the middle of the group." if tracker.people_mode == "multi"
                                                         else "the closest person."))
        elif mode == "manual" and tracker.active:
            tracker.stop("switched to manual")
            console.out("Manual control. The lifts glide to a stop.")

    def set_people(mode):
        tracker.unpick()
        tracker.people_mode = mode
        tracker.aim = None
        console.out("Following " + ("the middle of the group." if mode == "multi" else "the closest person."))

    def loop():
        try:
            kind, arg = commands.get(timeout=0.5)
        except queue.Empty:
            return
        if kind == "line":
            console.out(f"> {arg}")
            word = arg.split()[0].lower()
            if word in ("quit", "exit", "q"):
                console.out("(the app keeps running; stop it from App Lab)")
            elif tracker.active and word not in ALLOWED_WHILE_TRACKING:
                console.out(f"[ERROR] Tracking is on: switch to Manual to use '{word}'")
            else:
                console.execute(arg)
        elif kind == "mode":
            set_mode(arg)
        elif kind == "pick":
            if arg.get("clear"):
                tracker.unpick("[TRACK] following the closest person again")
                tracker.aim = None
            else:
                try:
                    tracker.pick(arg["x"], arg["y"])
                except (KeyError, TypeError, ValueError):
                    pass
        elif kind == "people" and arg in ("single", "multi"):
            set_people(arg)
        elif kind == "reverse":
            tracker.reverse = arg
            tracker.aim = None
            console.out(f"Tracking direction {'reversed' if arg else 'normal'}.")
        mcu.status()   # push fresh status to the page

    try:
        App.run(user_loop=loop)
    finally:
        tracker.close()
        console.shutdown()


def run_fake():
    mcu, motors, console, lift = build(call=FakeSketch())
    console.load_state()
    console.banner()
    console.out(mcu.stall_msg)
    try:
        while True:
            try:
                line = input("> ")
            except EOFError:
                break
            if not console.execute(line):
                break
    finally:  
        console.shutdown()


if __name__ == "__main__":
    sys.stdout.reconfigure(line_buffering=True)               # show log lines immediately
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))     # app stop -> drivers disabled
    if "--fake" in sys.argv:
        run_fake()
    else:
        run_web()
