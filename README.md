# TV Tracker (Arduino UNO Q)

Turns the TV on its two scissor lifts to follow the person in front of it. It combines
`scissor_motors` (lifts, limits, calibration, tilt) with body tracking from a USB webcam.

- **Body tracking:** YOLOv8n-pose at 224x384 finds each person's 17 body points. The tracker
  follows the **centre of mass**, a point 80% of the way from the shoulders to the hips.
  That point doesn't jump when an arm moves.
- **Smooth motion:**
  - The aim is averaged over frames.
  - There is a deadband of ±9° before a still TV starts turning. A turn centres the person
    to within 1°, then the TV holds still until they leave the deadband again.
  - Small target changes aren't sent to the sketch.
  - The sketch's follow mode glides to each new target with limited acceleration, and both
    lifts arrive together.
- **End stops:**
  - Each lift's soft limits are sent to the sketch, and the sketch refuses to step past them.
  - Tracking is also kept inside the reachable angle and within ±30° (`TRACK_LIMIT_DEG`).
  - Tracking won't start until both lifts have saved limits.
- **Modes:** Manual uses all the scissor_motors controls. Tracking follows either the closest
  person or the middle of the group.
- **Stopping:**
  - **STOP** glides to a halt and returns to Manual.
  - **EMERGENCY STOP** (page button, Esc key, or a physical button) stops both motors at
    once and switches the drivers off. It stays latched until you clear it on the page.
- **Web page** on port 7000 shows:
  - the live camera with each person's box, skeleton and centre of mass
  - the smoothed aim line, the centre of the picture and the deadband
  - detection rate, people count and TV angle
  - all the controls

## Wiring

The motors are wired the same as scissor_motors: two TMC2209 drivers on D2/D3/D4 and D5/D6/D7.

The **emergency stop button** is optional. Connect a normally open button between **D10 and
GND**. For a normally closed mushroom switch, set `ESTOP_NC = true` in
`sketch/sketch.ino`. With that setting, a broken wire also triggers the stop.

## First run

1. Put the app on the board. On the UNO Q's Linux side, clone this repository into the
   App Lab apps folder:
   `git clone https://github.com/tjywong/MotorizedTVMount.git ~/ArduinoApps/tv_tracker`
2. Start **TV Tracker** from Arduino App Lab, or on the board run
   `arduino-app-cli app start ~/ArduinoApps/tv_tracker`. The page is on port 7000.
3. If you already used the `scissor_motors` app, you can reuse its saved positions, limits
   and calibration. Copy its data folder before the first start:
   `cp -rn ~/ArduinoApps/scissor_motors/data ~/ArduinoApps/tv_tracker/`
   The two apps then keep **separate** saved positions. Only run one at a time. If you
   move the lifts with the other app, set the limits again.
4. Otherwise, set the limits on the Manual page:
   1. Tick Free jog.
   2. Jog to the collapsed end and press Set lower limit.
   3. Jog to the far end and press Set upper limit.
   4. Untick Free jog.
5. Switch to **Tracking**. If the TV turns away from you, tick *Reverse tracking direction*.

## Settings (`python/config.py`, tracking section)

| Setting | Default | Meaning |
|---|---|---|
| `CAMERA_HFOV_DEG` | 120 | Macally MZoomCam's advertised field of view. If the TV overshoots, lower it; if it undershoots, raise it. |
| `CAMERA_ON_TV` | True | The camera turns with the TV. Set False if it's fixed to the wall or stand. |
| `AIM_MIN_CUTOFF_HZ` | 0.2 | Aim smoothing while the person stands still. Lower is steadier but slower to settle. |
| `AIM_BETA` | 0.02 | How quickly smoothing eases off when they move. Higher means less lag, more jitter. |
| `DEADBAND_DEG` | 9 | How far off centre the person must be before a still TV turns. |
| `CENTER_DEG` | 1 | A turn ends once the TV is this close to facing the person. It then holds still until they leave the deadband. |
| `TRACK_LIMIT_DEG` | 30 | Most the TV turns either way while tracking. |
| `TRACK_SPEED_MM_S` | 10 | Top nut speed while tracking (separate from the page's speed setting, which is for manual moves). |
| `TRACK_EASE` | 0 | Above 0, the lifts slow down as they near the target. 0 = full speed until braking. |

The model runs on ONNX Runtime. If that won't install on the board, delete the
`onnxruntime` line from `python/requirements.txt`. The tracker then runs the same model with
the board's OpenCV, at about half the speed. Don't add opencv to `requirements.txt`: the
board already has it, and listing it breaks the install.

To make a different model size: `python3 export_model.py 224 384` (needs `ultralytics`).
