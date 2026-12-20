// TV tracker: scissor-lift stepper controller, Arduino UNO Q, STM32U585 (MCU) side.
//
// Generates STEP/DIR pulses for two BigTreeTech TMC2209 drivers. Two kinds of motion:
//
//   move    a trapezoidal move to fixed targets (manual control). Both motors finish
//           together: the motor with the longer move sets the pace, the other is
//           stepped proportionally (DDA).
//   track   follow mode (person tracking). Python sends new targets several times a
//           second and each motor glides toward its latest target: speed changes are
//           limited by the acceleration, so a new target bends the motion smoothly
//           instead of stopping and restarting. Speeds are scaled so both motors
//           arrive at about the same time.
//
// Safety, enforced here so nothing on the Linux side can get around it:
//   - soft end stops ("lim"): with them on, no step is ever taken past a motor's limits
//   - limit switches (optional): a motor moving toward home stops when its switch closes
//   - emergency stop: "estop" from the page, or the physical button on ESTOP_PIN, stops
//     both motors at once and switches the drivers off. It stays latched until "reset",
//     and while latched every move and "en 1" is refused.
//
// Timing: stepping runs in its own thread, one priority level below Bridge's thread.
// It busy-waits between steps for accurate timing, and Bridge can still interrupt it
// to answer "status" or "stop" during a move. (Stepping from loop() would be capped
// near 1000 steps/s: the Bridge library sleeps 1 ms every time loop() returns.)
//
// The Linux side (python/main.py) sends text commands with Bridge.call("motor", line):
//   "en <m> <0|1>"                           enable/disable driver m (0 = a, 1 = b)
//   "setpos <m> <steps>"                     redefine position of motor m
//   "inv <m> <0|1>"                          reverse motor m's DIR pin (1 = reversed)
//   "lim <m> <0|1> <min> <max>"              soft end stops for motor m (1 = on)
//   "move <ta> <tb> <max_sps> <accel> <lim>" absolute targets (steps), speed (steps/s),
//                                            accel (steps/s^2), lim=1 stops a motor
//                                            moving toward home when its switch closes
//   "track <ta> <tb> <max_sps> <accel> <ease>" follow mode: glide to these targets,
//                                            replacing any earlier ones. ease > 0 caps the
//                                            speed at ease * steps to go, for a gentle arrival
//   "stop"                                   decelerate to a stop
//   "halt"                                   stop immediately (may lose steps at speed)
//   "estop"                                  emergency stop: halt, drivers off, latched
//   "reset"                                  clear the emergency stop (drivers stay off)
//   "status"                                 -> "ok busy pos_a pos_b lim_a lim_b en_a en_b halted_mask
//                                                 max_late_us estop following"
//                                               lim: -1 = no switch, 0 = open, 1 = pressed
// Replies start with "ok" or "err".

#include <Arduino_RouterBridge.h>

// ---- Emergency stop button (optional). -1 = no button.
// Default: a normally open push button between this pin and GND (pressed = LOW), so
// nothing happens if no button is wired. For a real mushroom-head E-stop with a
// normally closed contact, set ESTOP_NC to true: then a cut wire also stops the motors.
const int8_t ESTOP_PIN = 10;
const bool ESTOP_NC = false;

// ---- Pins (UNO Q header, 3.3 V logic). D0/D1 are the serial port; leave them free.
struct Motor {
  uint8_t stepPin, dirPin, enPin;
  int8_t limitPin;          // -1 = no limit switch. Switch: normally open, pin -> GND
  bool invertDir;           // flip if "+" steps retract instead of extend
  // runtime state
  long position = 0;
  bool enabled = false;
  long count = 0, done = 0, accum = 0;  // per-move DDA state
  int dir = 1;              // direction the DIR pin is set to (0 = not set yet)
  bool halted = false;
  // soft end stops
  bool limOn = false;
  long limMin = 0, limMax = 0;
  // follow mode
  long target = 0;
  float vel = 0;            // steps/s, signed
  uint32_t lastStepAt = 0, nextStepAt = 0;
};

Motor motors[2] = {
  // step dir en  limit  invert
  {2, 3, 4, -1, false},    // motor a   (suggested limit pin: 8)
  {5, 6, 7, -1, false},    // motor b   (suggested limit pin: 9)
};

// ---- Move state. Shared by the step thread and Bridge's thread: hold motionLock.
struct k_mutex motionLock;
bool busy = false;
bool following = false;     // busy in follow mode rather than a trapezoidal move
bool estop = false;
bool stopOnLimit = true;
long masterTotal = 0;       // steps of the longest move (DDA denominator)
long profileEnd = 0;        // master step count where the move ends (shrinks on "stop")
long masterIndex = 0;       // master steps done
float maxSps = 1000, accelSps2 = 4000;
float followEase = 0;
uint32_t nextStepAt = 0;
uint32_t maxLateUs = 0;
uint32_t lastControlAt = 0;
const uint32_t CONTROL_US = 1000;   // follow mode updates its speeds every 1 ms

static bool atLimit(const Motor &m) {
  return m.limitPin >= 0 && digitalRead(m.limitPin) == LOW;
}

static bool estopPressed() {
  if (ESTOP_PIN < 0) return false;
  return (digitalRead(ESTOP_PIN) == LOW) != ESTOP_NC;
}

// Would one more step in this direction leave the soft end stops? (Moving back inside is allowed.)
static bool pastSoftLimit(const Motor &m, int dir) {
  if (!m.limOn) return false;
  return dir > 0 ? m.position + 1 > m.limMax : m.position - 1 < m.limMin;
}

static long clampToLimits(const Motor &m, long t) {
  if (!m.limOn) return t;
  return t < m.limMin ? m.limMin : (t > m.limMax ? m.limMax : t);
}

static float speedAt(long i) {
  float v = maxSps;
  float up = sqrtf(2.0f * accelSps2 * (i + 0.5f));
  float down = sqrtf(2.0f * accelSps2 * ((float)(profileEnd - i) - 0.5f));
  if (up < v) v = up;
  if (down < v) v = down;
  return v < 1.0f ? 1.0f : v;
}

static void setEnabled(Motor &m, bool on) {
  digitalWrite(m.enPin, on ? LOW : HIGH);   // TMC2209 EN is active low
  m.enabled = on;
}

static void setDir(Motor &m, int dir) {
  if (m.dir == dir) return;
  m.dir = dir;
  digitalWrite(m.dirPin, ((dir > 0) != m.invertDir) ? HIGH : LOW);
  delayMicroseconds(5);                     // DIR setup time before the next STEP edge
}

static void pulse(Motor &m) {
  digitalWrite(m.stepPin, HIGH);            // TMC2209 needs >100 ns high; digitalWrite is slower than that
  digitalWrite(m.stepPin, LOW);
  m.position += m.dir;
}

static void stopAll() {
  busy = false;
  following = false;
  for (Motor &m : motors) {
    m.vel = 0;
    m.target = m.position;
  }
}

static void triggerEstop() {
  stopAll();
  for (Motor &m : motors) setEnabled(m, false);
  estop = true;
}

// ---- Trapezoidal moves
static void masterStep() {
  masterIndex++;
  for (Motor &m : motors) {
    if (m.halted || m.done >= m.count) continue;
    m.accum += m.count;
    if (m.accum < masterTotal) continue;
    m.accum -= masterTotal;
    if (stopOnLimit && m.dir < 0 && atLimit(m)) {
      m.halted = true;
      continue;
    }
    pulse(m);
    m.done++;
  }
}

// Take the next step if it is due. Call with motionLock held.
void serviceStep() {
  if (!busy) return;
  uint32_t now = micros();
  if ((int32_t)(now - nextStepAt) < 0) return;
  uint32_t late = now - nextStepAt;
  if (late > maxLateUs) maxLateUs = late;

  masterStep();
  if (masterIndex >= profileEnd) {
    busy = false;
    return;
  }
  uint32_t interval = (uint32_t)(1e6f / speedAt(masterIndex));
  // If we fell behind, slip the schedule rather than bursting catch-up steps (which can stall the motor)
  nextStepAt = (late > 500 ? now : nextStepAt) + interval;
}

static String startMove(long ta, long tb, float sps, float acc, bool lim) {
  if (estop) return "err emergency stop is on";
  if (busy) return "err busy";
  if (sps <= 0 || acc <= 0) return "err speed and accel must be > 0";
  long targets[2] = {ta, tb};
  long longest = 0;
  for (int k = 0; k < 2; k++) {
    Motor &m = motors[k];
    long delta = targets[k] - m.position;
    if (delta != 0 && !m.enabled) return String("err motor ") + (k == 0 ? "a" : "b") + " disabled";
    if (delta != 0 && m.limOn && clampToLimits(m, targets[k]) != targets[k])
      return String("err motor ") + (k == 0 ? "a" : "b") + " target outside its end stops";
    m.count = delta >= 0 ? delta : -delta;
    m.done = 0;
    m.halted = false;
    if (m.count > longest) longest = m.count;
  }
  if (longest == 0) return "ok";
  for (int k = 0; k < 2; k++) {
    motors[k].accum = longest / 2;
    setDir(motors[k], targets[k] - motors[k].position >= 0 ? 1 : -1);
  }
  masterTotal = profileEnd = longest;
  masterIndex = 0;
  maxSps = sps;
  accelSps2 = acc;
  stopOnLimit = lim;
  maxLateUs = 0;
  nextStepAt = micros() + (uint32_t)(1e6f / speedAt(0));
  following = false;
  busy = true;
  return "ok";
}

// ---- Follow mode
static String startTrack(long ta, long tb, float sps, float acc, float ease) {
  if (estop) return "err emergency stop is on";
  if (busy && !following) return "err busy";
  if (sps <= 0 || acc <= 0) return "err speed and accel must be > 0";
  long targets[2] = {ta, tb};
  for (int k = 0; k < 2; k++) {
    if (targets[k] != motors[k].position && !motors[k].enabled)
      return String("err motor ") + (k == 0 ? "a" : "b") + " disabled";
  }
  uint32_t now = micros();
  if (!following) {
    for (Motor &m : motors) {
      m.vel = 0;
      m.halted = false;
      m.lastStepAt = now;
    }
    lastControlAt = now;
  }
  for (int k = 0; k < 2; k++) motors[k].target = clampToLimits(motors[k], targets[k]);
  maxSps = sps;
  accelSps2 = acc;
  followEase = ease;
  stopOnLimit = true;
  following = true;
  busy = true;
  return "ok";
}

// Update both motors' speeds toward their targets. Call with motionLock held.
static void followControl(uint32_t now) {
  float dt = (now - lastControlAt) * 1e-6f;
  if (dt > 0.01f) dt = 0.01f;
  lastControlAt = now;

  long longest = 0;
  for (Motor &m : motors) {
    long d = labs(m.target - m.position);
    if (d > longest) longest = d;
  }
  // Slow enough to stop on the spot: below this it settles instead of creeping past the target
  float settle = 2.0f * sqrtf(2.0f * accelSps2);
  bool moving = false;
  for (Motor &m : motors) {
    long d = m.target - m.position;
    if (d == 0 && fabsf(m.vel) <= settle) {
      m.vel = 0;
      continue;
    }
    // Fastest speed it can still stop from at the target, capped at its share of the top speed
    float want = sqrtf(2.0f * accelSps2 * labs(d));
    if (followEase > 0) {
      float glide = followEase * labs(d);
      float floorSps = sqrtf(2.0f * accelSps2);   // never slower than it can stop from in one step
      want = fminf(want, fmaxf(glide, floorSps));
    }
    float share = longest > 0 ? maxSps * (float)labs(d) / (float)longest : maxSps;
    if (want > share) want = share;
    float desired = d > 0 ? want : (d < 0 ? -want : 0.0f);
    float change = accelSps2 * dt;
    float diff = desired - m.vel;
    if (diff > change) diff = change;
    if (diff < -change) diff = -change;
    m.vel += diff;
    if (m.vel != 0) {
      m.nextStepAt = m.lastStepAt + (uint32_t)(1e6f / fabsf(m.vel));
      moving = true;
    }
  }
  if (!moving) stopAll();
}

void serviceFollow() {
  if (!following) return;
  uint32_t now = micros();
  if ((int32_t)(now - (lastControlAt + CONTROL_US)) >= 0) {
    followControl(now);
    if (!following) return;
  }
  for (Motor &m : motors) {
    if (m.vel == 0 || (int32_t)(now - m.nextStepAt) < 0) continue;
    int dir = m.vel > 0 ? 1 : -1;
    bool limitSwitch = dir < 0 && atLimit(m);
    if (limitSwitch || pastSoftLimit(m, dir)) {
      if (limitSwitch) m.halted = true;
      m.vel = 0;
      m.target = m.position;
      continue;
    }
    setDir(m, dir);
    pulse(m);
    m.lastStepAt = now;
    m.nextStepAt = now + (uint32_t)(1e6f / fabsf(m.vel));
  }
}

// When the step thread should next wake up in follow mode
static uint32_t nextFollowDue() {
  uint32_t due = lastControlAt + CONTROL_US;
  for (Motor &m : motors) {
    if (m.vel != 0 && (int32_t)(m.nextStepAt - due) < 0) due = m.nextStepAt;
  }
  return due;
}

static void decelerateToStop() {
  if (!busy) return;
  if (following) {
    // Aim each motor at the spot it can brake to; follow mode then slows it down there
    for (Motor &m : motors) {
      long brake = (long)(m.vel * m.vel / (2.0f * accelSps2)) + 1;
      m.target = clampToLimits(m, m.position + (m.vel > 0 ? brake : (m.vel < 0 ? -brake : 0)));
    }
    followEase = 0;
    return;
  }
  float v = speedAt(masterIndex);
  long stopSteps = (long)(v * v / (2.0f * accelSps2)) + 1;
  if (masterIndex + stopSteps < profileEnd) profileEnd = masterIndex + stopSteps;
}

// ---- Command parsing helpers
static bool nextLong(const char *&p, long &out) {
  char *end;
  out = strtol(p, &end, 10);
  if (end == p) return false;
  p = end;
  return true;
}

static bool nextFloat(const char *&p, float &out) {
  char *end;
  out = (float)strtod(p, &end);
  if (end == p) return false;
  p = end;
  return true;
}

static bool startsWord(const char *&p, const char *word) {
  size_t n = strlen(word);
  if (strncmp(p, word, n) != 0 || (p[n] != '\0' && p[n] != ' ')) return false;
  p += n;
  return true;
}

static String handleCommand(const char *p) {
  while (*p == ' ') p++;
  if (startsWord(p, "status")) {
    String r = "ok ";
    r += busy ? "1 " : "0 ";
    r += String(motors[0].position) + " " + String(motors[1].position) + " ";
    for (Motor &m : motors) r += String(m.limitPin < 0 ? -1 : (atLimit(m) ? 1 : 0)) + " ";
    for (Motor &m : motors) r += m.enabled ? "1 " : "0 ";
    r += String((motors[0].halted ? 1 : 0) | (motors[1].halted ? 2 : 0)) + " ";
    r += String((long)maxLateUs) + " ";
    r += estop ? "1 " : "0 ";
    r += following ? "1" : "0";
    return r;
  }
  if (startsWord(p, "move")) {
    long ta, tb, lim;
    float sps, acc;
    if (!nextLong(p, ta) || !nextLong(p, tb) || !nextFloat(p, sps) || !nextFloat(p, acc) || !nextLong(p, lim))
      return "err usage: move <ta> <tb> <max_sps> <accel> <lim 0|1>";
    return startMove(ta, tb, sps, acc, lim != 0);
  }
  if (startsWord(p, "track")) {
    long ta, tb;
    float sps, acc, ease;
    if (!nextLong(p, ta) || !nextLong(p, tb) || !nextFloat(p, sps) || !nextFloat(p, acc) || !nextFloat(p, ease))
      return "err usage: track <ta> <tb> <max_sps> <accel> <ease>";
    return startTrack(ta, tb, sps, acc, ease);
  }
  if (startsWord(p, "stop")) { decelerateToStop(); return "ok"; }
  if (startsWord(p, "halt")) { stopAll(); return "ok"; }
  if (startsWord(p, "estop")) { triggerEstop(); return "ok"; }
  if (startsWord(p, "reset")) {
    if (estopPressed()) return "err the emergency stop button is still pressed";
    estop = false;
    return "ok";
  }
  if (startsWord(p, "en")) {
    long m, on;
    if (!nextLong(p, m) || !nextLong(p, on) || m < 0 || m > 1) return "err usage: en <0|1> <0|1>";
    if (on && estop) return "err emergency stop is on";
    if (!on && busy) stopAll();               // never keep stepping a driver that is switched off
    setEnabled(motors[m], on != 0);
    return "ok";
  }
  if (startsWord(p, "lim")) {
    long m, on, lo, hi;
    if (!nextLong(p, m) || !nextLong(p, on) || !nextLong(p, lo) || !nextLong(p, hi) || m < 0 || m > 1 || lo > hi)
      return "err usage: lim <0|1> <0|1> <min> <max>";
    motors[m].limOn = on != 0;
    motors[m].limMin = lo;
    motors[m].limMax = hi;
    if (following) motors[m].target = clampToLimits(motors[m], motors[m].target);
    return "ok";
  }
  if (startsWord(p, "inv")) {
    long m, on;
    if (!nextLong(p, m) || !nextLong(p, on) || m < 0 || m > 1) return "err usage: inv <0|1> <0|1>";
    if (busy) return "err busy";
    motors[m].invertDir = on != 0;
    motors[m].dir = 0;                        // DIR pin is rewritten before the next step
    return "ok";
  }
  if (startsWord(p, "setpos")) {
    long m, pos;
    if (!nextLong(p, m) || !nextLong(p, pos) || m < 0 || m > 1) return "err usage: setpos <0|1> <steps>";
    if (busy) return "err busy";
    motors[m].position = pos;
    motors[m].target = pos;
    return "ok";
  }
  return String("err unknown command: ") + p;
}

// Bridge handler (runs in Bridge's thread)
String motor_cmd(String line) {
  char buf[128];
  line.toCharArray(buf, sizeof(buf));
  k_mutex_lock(&motionLock, K_FOREVER);
  String reply = handleCommand(buf);
  k_mutex_unlock(&motionLock);
  return reply;
}

// ---- Step thread
#define STEP_THREAD_STACK_SIZE 1024
#ifdef K_FP_REGS
#define STEP_THREAD_OPTIONS K_FP_REGS     // the profile math uses the FPU
#else
#define STEP_THREAD_OPTIONS 0
#endif
struct k_thread stepThreadData;

static void stepThread(void *, void *, void *) {
  while (true) {
    k_mutex_lock(&motionLock, K_FOREVER);
    if (!estop && estopPressed()) triggerEstop();
    bool moving = busy;
    uint32_t due = following ? nextFollowDue() : nextStepAt;
    k_mutex_unlock(&motionLock);
    if (!moving) {
      k_msleep(1);
      continue;
    }
    while ((int32_t)(micros() - due) < 0) {
      // busy-wait: Bridge's higher-priority thread still preempts us when it has work
    }
    k_mutex_lock(&motionLock, K_FOREVER);
    if (following) serviceFollow();
    else serviceStep();
    k_mutex_unlock(&motionLock);
  }
}

void setup() {
  k_mutex_init(&motionLock);
  for (Motor &m : motors) {
    pinMode(m.stepPin, OUTPUT);
    pinMode(m.dirPin, OUTPUT);
    pinMode(m.enPin, OUTPUT);
    digitalWrite(m.stepPin, LOW);
    setEnabled(m, false);
    m.dir = 0;
    if (m.limitPin >= 0) pinMode(m.limitPin, INPUT_PULLUP);
  }
  if (ESTOP_PIN >= 0) pinMode(ESTOP_PIN, INPUT_PULLUP);

  k_thread_stack_t *stack = k_thread_stack_alloc(STEP_THREAD_STACK_SIZE, 0);
  if (stack) {
    k_tid_t tid = k_thread_create(&stepThreadData, stack, STEP_THREAD_STACK_SIZE, stepThread,
                                  NULL, NULL, NULL, UPDATE_THREAD_PRIORITY + 1, STEP_THREAD_OPTIONS, K_NO_WAIT);
    k_thread_name_set(tid, "stepper");
  }

  Bridge.begin();
  Bridge.provide("motor", motor_cmd);
}

void loop() {
  // Nothing to do: stepping has its own thread and Bridge handles commands.
}
