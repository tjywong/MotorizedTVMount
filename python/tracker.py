"""Person tracking: reads the webcam, finds people, and turns the TV to follow them.

Two background threads:
  camera    reads the webcam nonstop and keeps only the newest frame, tagged with the TV's
            angle when it arrived. VIEW_FPS times a second it also sends the picture, with
            the latest detections, to the web page.
  detector  runs body detection on the newest frame and works out the aim: the TV angle
            that faces the target (one person's centre of mass, or the group's average).
            In tracking mode it sends the lifts to the pose for that angle.

Smooth, jitter-free motion comes from four layers:
  - the aim is smoothed with a one-euro filter (AIM_*): heavily while the person stands still,
    so detection noise doesn't reach the motors, and lightly while they move, so it keeps up
  - the deadband: a still TV only starts turning once the person is DEADBAND_DEG off centre;
    the turn then centres them (to within CENTER_DEG) and stops, and no more targets are
    sent until they leave the deadband again
  - small target changes aren't sent at all (TRACK_MIN_CHANGE_STEPS)
  - the sketch's follow mode glides to each new target with limited acceleration, bending
    the motion toward it instead of stopping and restarting

End stops: the aim is clamped to the angles the lifts can reach (TILT_MARGIN_MM inside each
lift's calibrated ends) and to +-TRACK_LIMIT_DEG; the sketch also refuses to step past each
motor's soft limits.
"""
from __future__ import annotations

import base64
import math
import os
import threading
import time

import cv2

import config
from body_detector import BodyDetector

SINGLE, MULTI = "single", "multi"


class Tracker:
    def __init__(self, mcu, console, send):
        self.mcu, self.console, self.send = mcu, console, send
        self.active = False           # tracking mode (False = manual)
        self.people_mode = SINGLE
        self.reverse = False          # flip if tracking turns away from the person
        self.positions = None         # latest motor positions {"a": steps, "b": steps}
        self.following = False        # the sketch is gliding to a tracking target
        self.turning = False          # a tracking turn is under way (False = holding inside the deadband)
        self.message = ""             # why tracking last stopped or couldn't start
        self.camera_error = ""
        self.aim = None               # smoothed TV angle that faces the target
        self._aim_raw = 0.0           # one-euro filter state: last unsmoothed goal,
        self._aim_speed = 0.0         #   its smoothed rate of change (deg/s),
        self._aim_t = 0.0             #   and when it was updated
        self.last_seen = 0.0
        self.last_sent = None
        self.last_save = 0.0
        self.overlay = {"people": []}
        self.rate = 0.0
        self.infer_ms = 0.0
        self.focal_px = None          # set from the first frame
        self.frame_w = 0
        self.picked = False           # following a person picked on the page (click in the picture)
        self._pick = None             # (x, y) 0..1 of a click, applied to the next detection
        self.pick_bearing = None      # where the picked person was last seen (unsmoothed TV angle)
        self.log = print              # main.py points this at the page's console

        model = os.path.join(os.path.dirname(os.path.abspath(__file__)), config.MODEL_FILE)
        threads = max(1, (os.cpu_count() or 4) - 1)   # leave a core for the camera and the page
        self.detector = BodyDetector(model, threads, config.PERSON_CONF, config.KEYPOINT_CONF)
        print(f"[INFO] body detection: {config.MODEL_FILE} on {self.detector.backend}")

        self._cond = threading.Condition()
        self._latest = None           # (seq, frame, tv angle when it arrived)
        self._seq = 0
        self._running = True
        self._threads = [threading.Thread(target=f, daemon=True) for f in (self._camera_loop, self._detect_loop)]
        for t in self._threads:
            t.start()

    # --- mode -----------------------------------------------------------------
    def start(self) -> str | None:
        """Switch to tracking. Returns why it can't, or None."""
        if self.active:
            return None
        if self.camera_error:
            return f"the camera isn't working: {self.camera_error}"
        st = self.mcu.status()
        if st["estop"]:
            return "the emergency stop is on; clear it first"
        if st.get("stall"):
            return "a stall was detected; check nothing is in the way and clear it on the page first"
        if st["busy"]:
            return "wait for the current move to finish"
        if not self.console.restored:
            return ("no saved positions and limits: set both lifts' limits on the Manual page first "
                    "(or copy the data folder over from scissor_motors)")
        free = [m.name for m in self.console.motors.values() if not m.limits_enabled]
        if free:
            return f"untick Free jog for motor {', '.join(free)} first: tracking needs the end stops on"
        try:
            self.console.tilt_windows()
        except ValueError as e:
            return str(e)
        for m in self.console.motors.values():
            m.enable()
        if not self.picked:           # keep a picked person's aim; otherwise start fresh
            self.aim = None
        self.last_sent, self.message = None, ""
        self.turning = False
        self.active = True
        return None

    def stop(self, reason: str = ""):
        if not self.active:
            return
        self.active = False
        self.turning = False
        self.message = reason
        try:
            self.mcu.cmd("stop")      # glide to a stop
        except RuntimeError:
            pass
        self.console.save_state()

    def on_status(self, st: dict):
        self.positions = {"a": st["pos"][0], "b": st["pos"][1]}
        self.following = st.get("following", False)
        if st.get("estop") and self.active:
            self.stop("emergency stop")
        elif st.get("stall") and self.active:
            self.stop("stall detected: a lift pushed against something")

    def info(self) -> dict:
        """Tracking state for the page."""
        n = len(self.overlay.get("people", []))
        if not self.active:
            state = "manual control"
        elif not n:
            state = "no one in view: holding"
        elif self.following:
            state = "turning to follow"
        else:
            state = "on target"
        return {"active": self.active, "people_mode": self.people_mode, "reverse": self.reverse,
                "state": state, "message": self.message, "camera_error": self.camera_error,
                "people": n, "rate": round(self.rate, 1), "infer_ms": round(self.infer_ms),
                "backend": self.detector.backend, "picked": self.picked,
                "aim": None if self.aim is None else round(self.aim, 1)}

    def pick(self, x: float, y: float):
        """Follow the person at (x, y) in the picture (0..1, unmirrored), from the next detection."""
        self._pick = (min(max(float(x), 0.0), 1.0), min(max(float(y), 0.0), 1.0))

    def unpick(self, why: str = ""):
        if self.picked:
            self.picked = False
            if why:
                self.log(why)

    def _apply_pick(self, people, tv, shape, now):
        x, y = self._pick
        self._pick = None
        h, w = shape[:2]
        px, py = x * w, y * h
        inside = [i for i, p in enumerate(people) if p.box[0] <= px <= p.box[2] and p.box[1] <= py <= p.box[3]]
        if inside:   # boxes can overlap: the smallest one is the person in front
            i = min(inside, key=lambda i: (people[i].box[2] - people[i].box[0]) * (people[i].box[3] - people[i].box[1]))
        else:        # a click just outside a box still counts, if it's close to someone
            near = [(abs(p.com[0] - px) / w + abs(p.com[1] - py) / h, i) for i, p in enumerate(people)]
            if not near or min(near)[0] > 0.15:
                self.log("[TRACK] no one there: click inside a person's box to follow them")
                return
            i = min(near)[1]
        self.people_mode = SINGLE
        self.picked = True
        self.aim = self.pick_bearing = self.bearing(people[i].com[0], tv)
        self._reset_filter(self.aim, now)
        self.last_seen = now
        self.last_sent = None
        self.log("[TRACK] following the person you picked" + ("" if self.active else " (switch to Tracking to turn the TV)"))

    def close(self):
        self._running = False

    # --- geometry -------------------------------------------------------------
    def tv_angle(self) -> float | None:
        if self.positions is None:
            return None
        c, m = self.console, self.console.motors
        return c.angle_of(c.ext(m["a"], self.positions["a"]), c.ext(m["b"], self.positions["b"]))

    def _sign(self) -> int:
        return -1 if self.reverse else 1

    def bearing(self, x: float, tv_angle: float) -> float:
        """TV angle that faces something at x pixels across the frame."""
        off = math.degrees(math.atan((x - self.frame_w / 2) / self.focal_px)) * self._sign()
        return (tv_angle + off) if config.CAMERA_ON_TV else (config.CAMERA_OFFSET_DEG + off)

    def x_for(self, angle: float, tv_angle: float) -> float | None:
        """Where in the frame (0..1) the TV angle `angle` is, as the camera sees it now."""
        off = (angle - tv_angle if config.CAMERA_ON_TV else angle - config.CAMERA_OFFSET_DEG) * self._sign()
        if abs(off) >= 89:
            return None
        return 0.5 + self.focal_px * math.tan(math.radians(off)) / self.frame_w

    # --- camera ---------------------------------------------------------------
    def _open_camera(self):
        indices = [config.CAMERA_INDEX] if config.CAMERA_INDEX is not None else range(10)
        for i in indices:
            # V4L2 directly: the default GStreamer backend stalls with "Internal data stream
            # error" on webcams that don't offer the requested FPS (the Macally only does 30)
            c = cv2.VideoCapture(i, cv2.CAP_V4L2)
            if c.isOpened():
                c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # less USB bandwidth
                c.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAPTURE_SIZE[0])
                c.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAPTURE_SIZE[1])
                c.set(cv2.CAP_PROP_FPS, 15)              # more than detection can use only costs CPU
                c.set(cv2.CAP_PROP_BUFFERSIZE, 1)        # always the newest frame
                ok, frame = c.read()
                if ok and frame is not None:
                    print(f"[INFO] camera: /dev/video{i}, {frame.shape[1]}x{frame.shape[0]}")
                    return c
            c.release()
        raise RuntimeError("no USB camera found; is the webcam plugged in? Check `ls /dev/video*` on the board")

    def _camera_loop(self):
        cap, last_view = None, 0.0
        while self._running:
            if cap is None:
                try:
                    cap = self._open_camera()
                    self.camera_error = ""
                except RuntimeError as e:
                    self.camera_error = str(e)
                    time.sleep(3)
                    continue
            ok, frame = cap.read()
            if not ok or frame is None:
                print("[WARN] camera read failed, reopening")
                cap.release()
                cap = None
                continue
            if self.focal_px is None:
                self.frame_w = frame.shape[1]
                self.focal_px = (self.frame_w / 2) / math.tan(math.radians(config.CAMERA_HFOV_DEG / 2))
            with self._cond:
                self._seq += 1
                self._latest = (self._seq, frame, self.tv_angle())
                self._cond.notify_all()
            now = time.monotonic()
            if now - last_view >= 1 / config.VIEW_FPS:
                last_view = now
                self._publish_view(frame)

    def _publish_view(self, frame):
        h, w = frame.shape[:2]
        img = cv2.resize(frame, (config.VIEW_WIDTH, h * config.VIEW_WIDTH // w), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        overlay = dict(self.overlay)
        tv = self.tv_angle()
        if tv is not None and self.focal_px:
            overlay["aim_x"] = None if self.aim is None else self.x_for(self.aim, tv)
            if config.CAMERA_ON_TV:   # the deadband sits around the middle of the picture
                overlay["deadband"] = [self.x_for(tv - config.DEADBAND_DEG, tv), self.x_for(tv + config.DEADBAND_DEG, tv)]
        self.send("view", {"image": "data:image/jpeg;base64," + base64.b64encode(jpg.tobytes()).decode(),
                           "overlay": overlay})

    # --- detection and aiming ---------------------------------------------------
    def _detect_loop(self):
        seq, frames, started = 0, 0, time.monotonic()
        while self._running:
            with self._cond:
                self._cond.wait_for(lambda: self._seq > seq or not self._running, timeout=1.0)
                if self._latest is None or self._latest[0] <= seq:
                    continue
                seq, frame, tv = self._latest
            t0 = time.monotonic()
            people = self.detector.detect(frame)
            self.infer_ms = (time.monotonic() - t0) * 1000
            now = time.monotonic()
            if self._pick is not None and tv is not None:
                self._apply_pick(people, tv, frame.shape, now)
            chosen = self._update_aim(people, tv, now) if tv is not None else []
            self._set_overlay(people, chosen, frame.shape)
            if self.active and self.aim is not None and chosen:
                self._drive(self.aim)
            if self.active and now - self.last_save > 5:   # keep saved positions fresh while tracking
                self.last_save = now
                self.console.save_state()
            frames += 1
            if now - started >= 2:
                self.rate, frames, started = frames / (now - started), 0, now

    def _update_aim(self, people, tv: float, now: float) -> list[int]:
        """Update the smoothed aim from this frame's people; returns the indices being followed."""
        if self.picked and now - self.last_seen > config.PICK_FORGET_S:
            self.unpick(f"[TRACK] lost the person you picked for {config.PICK_FORGET_S:g} s: following the closest person again")
        if not people:
            return []
        bearings = [self.bearing(p.com[0], tv) for p in people]
        # A picked person is waited for longer before anyone else is aimed at
        lost_after = config.PICK_FORGET_S if self.picked else config.LOST_AFTER_S
        recent = self.aim is not None and now - self.last_seen <= lost_after
        if self.people_mode == SINGLE:
            pool = range(len(people))
            if recent:
                # Keep following the same person: only those near the current aim count. A picked
                # person is matched to where they were last seen, not the smoothed aim, which lags
                # behind a quick step.
                ref = self.pick_bearing if self.picked and self.pick_bearing is not None else self.aim
                if self.picked:
                    stick = min(config.PICK_STICK_DEG + config.PICK_SPREAD_DEG_S * (now - self.last_seen),
                                config.PICK_STICK_MAX_DEG)
                else:
                    stick = config.STICK_DEG
                pool = [i for i in pool if abs(bearings[i] - ref) <= stick]
                if not pool:
                    return []          # they've gone for now; hold rather than jump to someone else
            if self.picked and recent:   # the picked person: whoever is nearest where they were
                chosen = [min(pool, key=lambda i: abs(bearings[i] - ref))]
                self.pick_bearing = bearings[chosen[0]]
            else:
                chosen = [max(pool, key=lambda i: people[i].area)]   # biggest = usually the closest
        else:
            chosen = list(range(len(people)))
        goal = sum(bearings[i] for i in chosen) / len(chosen)
        if recent:
            self.aim = self._filter(goal, now)
        else:
            self.aim = goal
            self._reset_filter(goal, now)
        self.last_seen = now
        return chosen

    def _reset_filter(self, value: float, now: float):
        self._aim_raw, self._aim_speed, self._aim_t = value, 0.0, now

    def _filter(self, goal: float, now: float) -> float:
        """One-euro filter step (Casiez et al. 2012): a low-pass whose cutoff rises with speed."""
        dt = max(now - self._aim_t, 1e-3)

        def alpha(cutoff_hz):
            tau = 1.0 / (2 * math.pi * cutoff_hz)
            return 1.0 / (1.0 + tau / dt)

        speed = (goal - self._aim_raw) / dt
        self._aim_speed += alpha(config.AIM_D_CUTOFF_HZ) * (speed - self._aim_speed)
        cutoff = config.AIM_MIN_CUTOFF_HZ + config.AIM_BETA * abs(self._aim_speed)
        self._aim_raw, self._aim_t = goal, now
        return self.aim + alpha(cutoff) * (goal - self.aim)

    def _drive(self, aim: float):
        c, a, b = self.console, self.console.motors["a"], self.console.motors["b"]
        try:
            wins = c.tilt_windows()
            lo, hi = c.angle_limits(wins)
            lo, hi = max(lo, -config.TRACK_LIMIT_DEG), min(hi, config.TRACK_LIMIT_DEG)
            target = min(max(aim, lo), hi)
            now_angle = self.tv_angle()
            if now_angle is None:
                return
            off = abs(target - now_angle)
            if not self.turning:
                if off < config.DEADBAND_DEG:
                    return                 # holding: they're inside the deadband
                self.turning = True
            elif off <= config.CENTER_DEG:
                self.turning = False       # centred: the lifts finish their last target, then hold
                return
            ea, eb = c.tilt_pose(target, wins)
            ta, tb = c.steps_for(a, ea), c.steps_for(b, eb)
            if (self.last_sent and self.following
                    and max(abs(ta - self.last_sent[0]), abs(tb - self.last_sent[1])) < config.TRACK_MIN_CHANGE_STEPS):
                return
            spm = config.STEPS_PER_MM
            speed = min(config.TRACK_SPEED_MM_S, config.SPEED_LIMIT_MM_S) * spm
            accel = min(config.TRACK_ACCEL_MM_S2, config.ACCEL_LIMIT_MM_S2) * spm
            self.mcu.track(ta, tb, speed, accel, config.TRACK_EASE)
            self.last_sent = (ta, tb)
            self.following = True
        except (ValueError, RuntimeError) as e:
            self.stop(f"tracking stopped: {e}")

    def _set_overlay(self, people, chosen, shape):
        """Detections in 0..1 frame coordinates, for the page to draw."""
        h, w = shape[:2]
        self.overlay = {"people": [{
            "box": [round(p.box[0] / w, 4), round(p.box[1] / h, 4), round(p.box[2] / w, 4), round(p.box[3] / h, 4)],
            "kpts": [[round(float(k[0]) / w, 4), round(float(k[1]) / h, 4), round(float(k[2]), 2)] for k in p.keypoints],
            "com": [round(p.com[0] / w, 4), round(p.com[1] / h, 4)],
            "score": round(p.score, 2),
            "target": i in chosen,
        } for i, p in enumerate(people)], "multi": self.people_mode == MULTI}
