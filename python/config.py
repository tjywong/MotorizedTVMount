"""Hardware and geometry settings for the scissor-lift actuators.

Everything marked TBD is a placeholder until the mechanism is built and measured.
Pin numbers are BCM GPIO numbers (not physical header pin numbers).
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class MotorConfig:
    name: str
    step_pin: int
    dir_pin: int
    enable_pin: int | None          # TMC2209 EN is active LOW (low = driver on)
    invert_dir: bool = False        # flip if "+" steps move the nut the wrong way
    limit_pin: int | None = None    # optional homing switch at the collapsed end
    limit_active_low: bool = True   # NO switch to GND with internal pull-up -> pressed reads 0


# --- Motors -----------------------------------------------------------------
# "+" steps = nut moves toward the fixed pivot (motor end) to EXTEND the scissor (pivot gap shrinks).
MOTORS = {
    # invert_dir=True: both motors were wired so "+" retracted. The UNO Q page can flip each one
    # ("Reverse direction"); that choice is saved on the board and overrides these defaults.
    "a": MotorConfig(name="a", step_pin=17, dir_pin=27, enable_pin=22, invert_dir=True, limit_pin=None),  # suggested limit: GPIO5
    "b": MotorConfig(name="b", step_pin=23, dir_pin=24, enable_pin=25, invert_dir=True, limit_pin=None),  # suggested limit: GPIO6
}

# --- Drive train ------------------------------------------------------------
FULL_STEPS_PER_REV = 200    # 1.8 deg NEMA 17
MICROSTEPS = 8              # TMC2209 standalone: MS1=GND, MS2=GND -> 1/8 (driver interpolates to 1/256)
LEAD_MM = 8.0               # T8 lead screws, 4 starts x 2 mm pitch = 8 mm per turn (measured: the app's
                            # 10 mm moved the nut 20 mm at 4.0) -> 200 steps/mm. Was a 2 mm single start.

STEPS_PER_MM = FULL_STEPS_PER_REV * MICROSTEPS / LEAD_MM

# --- Motion (in mm/s of nut travel along the lead screw) --------------------
MAX_SPEED_MM_S = 5.0        # start slow; raise once things work
ACCEL_MM_S2 = 20.0
SPEED_LIMIT_MM_S = 20.0     # most the page/console will accept (4000 steps/s); the motors may stall well before
ACCEL_LIMIT_MM_S2 = 200.0
HOMING_SPEED_MM_S = 2.0
HOMING_BACKOFF_MM = 1.0     # distance to back off the switch after homing

# ---- Stall detection (TMC2209 StallGuard). Needs the UART and DIAG wiring in README.md and
# STALLGUARD = true in sketch/sketch.ino. A lift that pushes against something stops both
# lifts, backs off STALL_BACKOFF_MM, and new moves wait until the stall is cleared on the page.
# Threshold per lift (0-255, 0 = off): a stall is flagged when the driver's StallGuard reading
# drops to 2 x this. Find a value with the console's 'sgtest' command, then put it here.
STALL_THRESHOLD = {"a": 40, "b": 40}
STALL_MIN_SPEED_MM_S = 3.0  # not checked below this nut speed: StallGuard can't measure load there
STALL_BLANK_S = 0.15        # ignored for this long after a lift speeds up past that (it's accelerating)
STALL_BACKOFF_MM = 2.0      # after a stall, the stalled lift reverses this far to release what it hit

# --- Scissor geometry -------------------------------------------------------
# See scissor_kinematics.py / docs/scissor_layout.png for the diagram and definitions.
LONG_BAR_MM = 215.0         # long bars, pin-to-pin, crossed at their midpoints (bottom X)
SHORT_BAR_MM = 110.0        # short bars, pin-to-pin, pinned together at the output (top)
HOME_GAP_MM = 200.0         # TBD: base pivot gap when collapsed (position 0). Must be <= 215
MIN_GAP_MM = 60.0           # TBD: base pivot gap at full extension. Travel (HOME-MIN) must fit the 200 mm screw
EXTENSION_OFFSET_MM = 0.0   # TBD: fixed depth of brackets/plates added to the scissor depth

# --- TV angle (both lifts together) -------------------------------------------
TV_LIFT_SPACING_MM = 510.0  # centre-to-centre distance between lifts a and b
TILT_MARGIN_MM = 10.0       # TV moves keep each lift at least this far inside its calibrated ends
TILT_MODE = "compact"       # "compact": lifts as retracted as possible; "fast": both lifts share every turn

# --- Person tracking (tracker.py) ---------------------------------------------
# Body detection: YOLOv8n-pose. The model's input size is in its file name; make others
# with ../export_model.py. 224x384 finds people across a room; a 192x320 model is faster
# but misses people far away.
MODEL_FILE = "yolov8n-pose-224x384.onnx"
PERSON_CONF = 0.4           # lowest detection score that counts as a person
KEYPOINT_CONF = 0.5         # lowest score for a body point (shoulder, hip, ...) to be used

# Camera: the first /dev/videoN that gives frames, unless CAMERA_INDEX is set
CAMERA_INDEX = None
CAPTURE_SIZE = (640, 360)   # requested from the webcam; 16:9 keeps its full width of view
CAMERA_HFOV_DEG = 120.0     # Macally MZoomCam's advertised field of view; measure yours if
                            # tracking stops short of the person (raise) or overshoots (lower)
# True: the camera is fixed to the TV and turns with it (aim to put the person in the middle
# of the picture). False: the camera is fixed to the wall (aim at where the person is).
CAMERA_ON_TV = True
CAMERA_OFFSET_DEG = 0.0     # CAMERA_ON_TV = False only: TV angle that faces the camera's centre

# Following: the TV aims at the body's centre of mass (between shoulders and hips)
# The aim is smoothed with a "one-euro" filter: heavy smoothing while the person is still (no
# jitter reaches the motors), light smoothing while they move (little lag). Cutoffs are in Hz.
AIM_MIN_CUTOFF_HZ = 0.2     # smoothing while still: lower = steadier, but slower to settle
AIM_BETA = 0.02             # how fast smoothing eases off with movement (per deg/s): higher = less lag
AIM_D_CUTOFF_HZ = 0.5       # smoothing of the speed estimate the filter uses
                            # (tuned in simulation at 4 detections/s, +-2 deg noise: 25% less jitter
                            # than the old 0.5 average, with the same 0.8 s to follow a 20 deg step)
DEADBAND_DEG = 9.0          # a still TV doesn't start turning for a person less than this far off centre
CENTER_DEG = 1.0            # a turn ends once the TV is this close to facing them; then it holds
                            # still (no more targets sent) until they're DEADBAND_DEG off again
LOST_AFTER_S = 1.5          # after this long with nobody seen, the next person is aimed at directly
STICK_DEG = 12.0            # single mode keeps following the same person while they stay this close
                            # to the aim, instead of jumping to whoever is biggest in the picture
PICK_FORGET_S = 10.0        # a person picked on the page (click them in the picture) is waited for this
                            # long after they're lost, then the closest person is followed again
PICK_STICK_DEG = 25.0       # the picked person is whoever is nearest where they were last seen, up to
                            # this far away (wider than STICK_DEG: a quick step or a turn of the TV
                            # mustn't lose them)
PICK_SPREAD_DEG_S = 40.0    # while the picked person isn't matched, that window widens this much per
PICK_STICK_MAX_DEG = 45.0   # second (they may be moving), up to this
TRACK_LIMIT_DEG = 30.0      # tracking never turns the TV further than this either way (it also stays
                            # inside the reachable range and TILT_MARGIN_MM from each lift's ends)
TRACK_EASE = 0.0            # > 0 slows the lifts as they near the target (speed = EASE x distance left);
                            # 0 = full speed until the normal braking distance
TRACK_MIN_CHANGE_STEPS = 10 # smaller target changes than this aren't sent (0.05 mm of nut travel)
TRACK_SPEED_MM_S = 10.0     # top nut speed while tracking (the page's speed setting is for manual moves)
TRACK_ACCEL_MM_S2 = 30.0    # nut acceleration while tracking

# Web page view
VIEW_FPS = 8                # camera frames per second sent to the page
VIEW_WIDTH = 480            # their width in pixels
