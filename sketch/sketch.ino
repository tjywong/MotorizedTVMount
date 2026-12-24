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
//   - stall detection (StallGuard, optional): the drivers are set up over UART and each one's
//     DIAG pin is watched. If a lift running fast enough for StallGuard to work pushes against
//     something, both motors stop, that lift backs off a little to release it, and new moves
//     are refused until "reset". The drivers stay on.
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
//   "reset"                                  clear the emergency stop (drivers stay off) and
//                                            any latched stall
//   "status"                                 -> "ok busy pos_a pos_b lim_a lim_b en_a en_b halted_mask
//                                                 max_late_us estop following stall stall_mask tmc_mask"
//                                               lim: -1 = no switch, 0 = open, 1 = pressed
//                                               stall_mask / tmc_mask: bit 0 = a, bit 1 = b
//                                               (tmc_mask: driver set up over UART and answering)
// StallGuard commands (error replies when STALLGUARD is false):
//   "tmcinit"                                set up both drivers over UART -> "ok <a ok> <b ok>"
//   "sg"                                     StallGuard readings -> "ok <sg_a> <sg_b>" (0-510,
//                                            lower = more load; -1 = no reply). Works during moves
//   "sgthrs <m> <0-255>"                     stall threshold: a stall is flagged when the reading
//                                            drops to 2 x this. 0 = stall detection off
//   "stallcfg <min_sps> <blank_ms> <backoff>" only check above min_sps (StallGuard can't measure
//                                            load at low speed), ignore the first blank_ms of
//                                            each move above that speed, and back the stalled
//                                            motor off by <backoff> steps
// Replies start with "ok" or "err".

#include <Arduino_RouterBridge.h>

// ---- Emergency stop button (optional). -1 = no button.
// Default: a normally open push button between this pin and GND (pressed = LOW), so
// nothing happens if no button is wired. For a real mushroom-head E-stop with a
// normally closed contact, set ESTOP_NC to true: then a cut wire also stops the motors.
const int8_t ESTOP_PIN = 10;
const bool ESTOP_NC = false;

// ---- StallGuard: TMC2209 UART + DIAG pins (wiring in README.md). Set to false to run the
// drivers in standalone STEP/DIR mode as before; then put driver b's MS1 back on GND.
const bool STALLGUARD = true;
// The UART on header pins D0 (RX) / D1 (TX). Current UNO Q cores name it Serial1. (Early
// cores used Serial1 for the Bridge itself: if the page stops getting status after this
// change, update the "Arduino UNO Q Board" core.)
#define TMC_SERIAL Serial1
const uint32_t TMC_BAUD = 115200;
const uint8_t TMC_MRES = 5;    // microstepping, now set over UART: 5 = 1/8 (config.py MICROSTEPS = 8)
const uint8_t TMC_IHOLD = 31;  // standstill current, 0-31 as a share of the Vref-set run current
                               // (31 = full holding torque, like before)

// ---- Pins (UNO Q header, 3.3 V logic). D0/D1 are the drivers' UART when STALLGUARD is on.
struct Motor {
  uint8_t stepPin, dirPin, enPin;
  int8_t limitPin;          // -1 = no limit switch. Switch: normally open, pin -> GND
  bool invertDir;           // flip if "+" steps retract instead of extend
  int8_t diagPin;           // driver's DIAG output (high = stall or driver fault); -1 = not wired
  uint8_t uartAddr;         // driver's UART address, set by its MS1/MS2 pins (MS1 = bit 0)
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
  // StallGuard
  bool tmcOk = false;       // set up over UART and answering
  uint8_t sgThrs = 0;       // 0 = no stall detection for this motor
  uint32_t fastSince = 0;   // when it last rose above the minimum speed (0 = below it)
};

Motor motors[2] = {
  // step dir en  limit  invert  diag  uart address
  {2, 3, 4, -1, false,  11,   0},   // motor a: MS1 = GND, MS2 = GND  (suggested limit pin: 8)
  {5, 6, 7, -1, false,  12,   1},   // motor b: MS1 = 3.3 V, MS2 = GND (suggested limit pin: 9)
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

// Stall detection state (motionLock)
bool stallLatched = false;
uint8_t stallMask = 0;
bool backingOff = false;            // the short reverse move after a stall is running
float stallMinSps = 600;            // python/config.py sends the real values ("stallcfg")
uint32_t stallBlankUs = 150000;
long stallBackoffSteps = 400;
volatile bool diagHit[2] = {false, false};   // set by the DIAG interrupts
struct k_mutex tmcLock;             // one UART transaction at a time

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
  backingOff = false;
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
    backingOff = false;
    return;
  }
  uint32_t interval = (uint32_t)(1e6f / speedAt(masterIndex));
  // If we fell behind, slip the schedule rather than bursting catch-up steps (which can stall the motor)
  nextStepAt = (late > 500 ? now : nextStepAt) + interval;
}

static String startMoveCore(long ta, long tb, float sps, float acc, bool lim);

static String startMove(long ta, long tb, float sps, float acc, bool lim) {
  if (estop) return "err emergency stop is on";
  if (stallLatched) return "err a stall was detected; clear it first";
  if (busy) return "err busy";
  return startMoveCore(ta, tb, sps, acc, lim);
}

static String startMoveCore(long ta, long tb, float sps, float acc, bool lim) {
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
  if (stallLatched) return "err a stall was detected; clear it first";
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

static bool nextLong(const char *&p, long &out);
static bool nextFloat(const char *&p, float &out);
static bool startsWord(const char *&p, const char *word);

// ---- StallGuard: TMC2209 UART (single wire: TX through 1 kOhm and RX both on PDN_UART)
enum : uint8_t {
  REG_GCONF = 0x00, REG_GSTAT = 0x01, REG_IFCNT = 0x02, REG_IOIN = 0x06, REG_IHOLD_IRUN = 0x10,
  REG_TCOOLTHRS = 0x14, REG_SGTHRS = 0x40, REG_SG_RESULT = 0x41, REG_CHOPCONF = 0x6C,
};

static uint8_t tmcCrc(const uint8_t *d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    uint8_t b = d[i];
    for (int j = 0; j < 8; j++) {
      crc = ((crc >> 7) ^ (b & 1)) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
      b >>= 1;
    }
  }
  return crc;
}

// Read n bytes or give up. Sleeps between polls so the step thread keeps running.
static bool tmcReadBytes(uint8_t *buf, int n, uint32_t timeoutUs) {
  uint32_t start = micros();
  for (int i = 0; i < n;) {
    if (TMC_SERIAL.available()) {
      buf[i++] = (uint8_t)TMC_SERIAL.read();
    } else {
      if (micros() - start > timeoutUs) return false;
      k_usleep(50);
    }
  }
  return true;
}

// Send a datagram and swallow its echo (TX and RX share the wire, so we hear ourselves)
static bool tmcSend(const uint8_t *d, int n) {
  while (TMC_SERIAL.available()) TMC_SERIAL.read();
  TMC_SERIAL.write(d, n);
  uint8_t echo[8];
  return tmcReadBytes(echo, n, 5000);
}

static bool tmcWrite(uint8_t addr, uint8_t reg, uint32_t v) {
  uint8_t d[8] = {0x05, addr, (uint8_t)(reg | 0x80), (uint8_t)(v >> 24), (uint8_t)(v >> 16),
                  (uint8_t)(v >> 8), (uint8_t)v, 0};
  d[7] = tmcCrc(d, 7);
  return tmcSend(d, 8);
}

static bool tmcRead(uint8_t addr, uint8_t reg, uint32_t &v) {
  uint8_t d[4] = {0x05, addr, reg, 0};
  d[3] = tmcCrc(d, 3);
  if (!tmcSend(d, 4)) return false;
  uint8_t r[8];
  if (!tmcReadBytes(r, 8, 5000)) return false;
  if (r[0] != 0x05 || r[1] != 0xFF || r[2] != reg || r[7] != tmcCrc(r, 7)) return false;
  v = ((uint32_t)r[3] << 24) | ((uint32_t)r[4] << 16) | ((uint32_t)r[5] << 8) | r[6];
  return true;
}

// TCOOLTHRS: StallGuard reports only while the time between 1/256 microsteps (TSTEP, in
// 12 MHz clock ticks) is at most this, i.e. above the minimum speed
static uint32_t tcoolthrsFor(float minSps) {
  float t = 12e6f / ((float)(1 << TMC_MRES) * (minSps > 1 ? minSps : 1));
  return t > 0xFFFFF ? 0xFFFFF : (uint32_t)t;
}

// Set one driver up for UART control, StealthChop and StallGuard. Call without motionLock.
static bool tmcConfigure(int k) {
  Motor &m = motors[k];
  k_mutex_lock(&tmcLock, K_FOREVER);
  uint32_t ioin = 0, before = 0, after = 0;
  bool ok = tmcRead(m.uartAddr, REG_IOIN, ioin) && (ioin >> 24) == 0x21   // TMC2209 version
            && tmcRead(m.uartAddr, REG_IFCNT, before);
  if (ok) {
    // GCONF: current from the Vref pot (I_scale_analog), PDN_UART pin is the UART (pdn_disable),
    // microsteps from MRES (mstep_reg_select), step pulse filter on; en_SpreadCycle = 0, i.e.
    // StealthChop, which the TMC2209's StallGuard needs
    tmcWrite(m.uartAddr, REG_GCONF, 0x01 | 0x40 | 0x80 | 0x100);
    tmcWrite(m.uartAddr, REG_CHOPCONF, 0x10000053UL | ((uint32_t)TMC_MRES << 24));
    tmcWrite(m.uartAddr, REG_IHOLD_IRUN, (1UL << 16) | (31UL << 8) | TMC_IHOLD);
    tmcWrite(m.uartAddr, REG_TCOOLTHRS, tcoolthrsFor(stallMinSps));
    tmcWrite(m.uartAddr, REG_SGTHRS, m.sgThrs);
    tmcWrite(m.uartAddr, REG_GSTAT, 0x07);              // clear the reset / fault flags
    // The interface counter goes up once per write it accepted
    ok = tmcRead(m.uartAddr, REG_IFCNT, after) && (uint8_t)(after - before) == 6;
  }
  m.tmcOk = ok;
  k_mutex_unlock(&tmcLock);
  return ok;
}

// Once a second (from loop()): set up drivers that lost their settings, e.g. because the
// 12 V supply went off and back on, which resets them
static void tmcHealthCheck() {
  for (int k = 0; k < 2; k++) {
    Motor &m = motors[k];
    k_mutex_lock(&tmcLock, K_FOREVER);
    uint32_t gstat = 0;
    bool answered = tmcRead(m.uartAddr, REG_GSTAT, gstat);
    k_mutex_unlock(&tmcLock);
    if (!answered) {
      m.tmcOk = false;
    } else if (!m.tmcOk || (gstat & 1)) {               // GSTAT bit 0: the driver was reset
      tmcConfigure(k);
    }
  }
}

static int tmcSgResult(int k) {
  k_mutex_lock(&tmcLock, K_FOREVER);
  uint32_t v = 0;
  bool ok = tmcRead(motors[k].uartAddr, REG_SG_RESULT, v);
  k_mutex_unlock(&tmcLock);
  return ok ? (int)(v & 0x3FF) : -1;
}

static void diagIsrA() { diagHit[0] = true; }
static void diagIsrB() { diagHit[1] = true; }

// How fast a motor is being stepped right now (steps/s). Call with motionLock held.
static float motorSps(const Motor &m) {
  if (!busy) return 0;
  if (following) return fabsf(m.vel);
  if (m.halted || m.done >= m.count || masterTotal == 0) return 0;
  return speedAt(masterIndex) * (float)m.count / (float)masterTotal;
}

// A lift pushed against something: stop both, reverse the stalled one a little to release
// it, and refuse new moves until "reset". Call with motionLock held.
static void onStall(int k) {
  Motor &m = motors[k];
  int dir = m.dir;                                       // the way it was going
  stallLatched = true;
  stallMask |= (uint8_t)(1 << k);
  stopAll();
  long goal[2] = {motors[0].position, motors[1].position};
  goal[k] = clampToLimits(m, m.position - (long)dir * stallBackoffSteps);
  float sps = stallMinSps * 0.5f;                        // below the checking speed: can't re-trigger
  if (goal[k] != m.position && m.enabled) {
    backingOff = true;
    if (!startMoveCore(goal[0], goal[1], sps, sps * 5, true).startsWith("ok")) backingOff = false;
  }
}

// Check the DIAG pins. Call with motionLock held, often (each pass of the step thread).
static void checkStalls() {
  uint32_t now = micros();
  for (int k = 0; k < 2; k++) {
    Motor &m = motors[k];
    bool armed = false;
    if (m.sgThrs && m.tmcOk && m.enabled && !backingOff && motorSps(m) >= stallMinSps) {
      if (m.fastSince == 0) m.fastSince = now | 1;
      armed = (now - m.fastSince) >= stallBlankUs;
    } else {
      m.fastSince = 0;
    }
    bool hit = diagHit[k] || (m.diagPin >= 0 && digitalRead(m.diagPin) == HIGH);
    diagHit[k] = false;
    if (armed && hit) {
      onStall(k);
      return;
    }
  }
}

// Commands that talk to the drivers over UART. Handled outside motionLock so a running
// move keeps its timing. Returns false if the line isn't one of them.
static bool handleTmcCommand(const char *p, String &reply) {
  const char *q = p;
  if (startsWord(q, "tmcinit")) {
    if (!STALLGUARD) { reply = "err stall detection is off in sketch.ino (STALLGUARD)"; return true; }
    bool a = tmcConfigure(0), b = tmcConfigure(1);
    reply = String("ok ") + (a ? "1 " : "0 ") + (b ? "1" : "0");
    return true;
  }
  if (startsWord(q, "sg")) {
    if (!STALLGUARD) { reply = "err stall detection is off in sketch.ino (STALLGUARD)"; return true; }
    reply = String("ok ") + tmcSgResult(0) + " " + tmcSgResult(1);
    return true;
  }
  if (startsWord(q, "sgthrs")) {
    long m, thr;
    if (!nextLong(q, m) || !nextLong(q, thr) || m < 0 || m > 1 || thr < 0 || thr > 255) {
      reply = "err usage: sgthrs <0|1> <0-255>";
      return true;
    }
    k_mutex_lock(&motionLock, K_FOREVER);
    motors[m].sgThrs = (uint8_t)thr;
    k_mutex_unlock(&motionLock);
    if (STALLGUARD && motors[m].tmcOk) {
      k_mutex_lock(&tmcLock, K_FOREVER);
      tmcWrite(motors[m].uartAddr, REG_SGTHRS, (uint32_t)thr);
      k_mutex_unlock(&tmcLock);
    }
    reply = "ok";
    return true;
  }
  if (startsWord(q, "stallcfg")) {
    float minSps;
    long blankMs, backoff;
    if (!nextFloat(q, minSps) || !nextLong(q, blankMs) || !nextLong(q, backoff) || minSps <= 0 ||
        blankMs < 0 || backoff < 0) {
      reply = "err usage: stallcfg <min_sps> <blank_ms> <backoff_steps>";
      return true;
    }
    k_mutex_lock(&motionLock, K_FOREVER);
    stallMinSps = minSps;
    stallBlankUs = (uint32_t)blankMs * 1000;
    stallBackoffSteps = backoff;
    k_mutex_unlock(&motionLock);
    if (STALLGUARD) {
      for (Motor &m : motors) {
        if (!m.tmcOk) continue;
        k_mutex_lock(&tmcLock, K_FOREVER);
        tmcWrite(m.uartAddr, REG_TCOOLTHRS, tcoolthrsFor(minSps));
        k_mutex_unlock(&tmcLock);
      }
    }
    reply = "ok";
    return true;
  }
  return false;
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
    r += following ? "1 " : "0 ";
    r += stallLatched ? "1 " : "0 ";
    r += String(stallMask) + " ";
    r += String((motors[0].tmcOk ? 1 : 0) | (motors[1].tmcOk ? 2 : 0));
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
  if (startsWord(p, "stop")) {
    if (!backingOff) decelerateToStop();    // let the release move after a stall finish
    return "ok";
  }
  if (startsWord(p, "halt")) { stopAll(); return "ok"; }
  if (startsWord(p, "estop")) { triggerEstop(); return "ok"; }
  if (startsWord(p, "reset")) {
    if (estopPressed()) return "err the emergency stop button is still pressed";
    estop = false;
    stallLatched = false;
    stallMask = 0;
    return "ok";
  }
  if (startsWord(p, "en")) {
    long m, on;
    if (!nextLong(p, m) || !nextLong(p, on) || m < 0 || m > 1) return "err usage: en <0|1> <0|1>";
    if (on && estop) return "err emergency stop is on";
    if (on && STALLGUARD && motors[m].uartAddr != 0 && !motors[m].tmcOk)
      // Its MS1/MS2 pins now hold its UART address; without the UART settings they'd select
      // the wrong microstepping, and the lift would move the wrong distance
      return String("err motor ") + (m == 0 ? "a" : "b") +
             ": driver isn't answering on the UART (check the D0/D1 wiring); not enabling it";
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
  const char *p = buf;
  while (*p == ' ') p++;
  String reply;
  if (handleTmcCommand(p, reply)) return reply;
  // "en <m> 1": set the driver up over UART first if it isn't (outside the lock: it takes a few ms)
  if (STALLGUARD && strncmp(p, "en ", 3) == 0) {
    int m = atoi(p + 3);
    const char *on = strchr(p + 3, ' ');
    if ((m == 0 || m == 1) && on && atoi(on) == 1 && !motors[m].tmcOk) tmcConfigure(m);
  }
  k_mutex_lock(&motionLock, K_FOREVER);
  reply = handleCommand(buf);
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
    if (STALLGUARD && busy) checkStalls();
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

  k_mutex_init(&tmcLock);
  if (STALLGUARD) {
    if (motors[0].diagPin >= 0) {
      pinMode(motors[0].diagPin, INPUT_PULLDOWN);
      attachInterrupt(digitalPinToInterrupt(motors[0].diagPin), diagIsrA, RISING);
    }
    if (motors[1].diagPin >= 0) {
      pinMode(motors[1].diagPin, INPUT_PULLDOWN);
      attachInterrupt(digitalPinToInterrupt(motors[1].diagPin), diagIsrB, RISING);
    }
    TMC_SERIAL.begin(TMC_BAUD);
    tmcConfigure(0);          // drivers without 12 V yet are set up later (loop / "en")
    tmcConfigure(1);
  }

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
  // Stepping has its own thread and Bridge handles commands. Here: keep the drivers set up.
  static uint32_t lastCheck = 0;
  if (STALLGUARD && millis() - lastCheck >= 1000) {
    lastCheck = millis();
    tmcHealthCheck();
  }
  delay(10);
}
