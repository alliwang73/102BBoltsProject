// EDIT THESE VALUES (0–100 percent). Re-upload after changing.
const float FLAP_PWM_PERCENT = 65.0f;  // tested drive duty for flap pulses
const float INSPECTION_PWM_PERCENT = 75.0f; // PID maximum duty, not speed
// Inspection motion settings (output shaft, not motor rotor).
constexpr float INSPECTION_SPEED_RPM = 20.0f;    // target cruise speed; 20 RPM = 120 deg/s
const int INSPECTION_ROTATION_COUNTS = 1800; // relative corrected encoder counts; negative reverses 1 rot 910
constexpr float INSPECTION_ACCEL_RPM_PER_SEC = 40.0f; // 40 RPM/s = 240 deg/s^2
const float FUNNEL_PWM_PERCENT = 100.0f;
// Flap uses encoder feedback with short drive/brake pulses, not PID.
const int FLAP_OPEN_COUNTS = 400;  // 230 was slightly short; tune mechanically
const int FLAP_OPEN_TOL_COUNTS = 5; // /- counts; ~2.4 deg at 910 CPR
const int FLAP_CLOSE_TOL_COUNTS = 10; // maximum shortfall from closed reference
const int FLAP_CLOSE_MAX_OVERSHOOT_COUNTS = 15; // extra closed: accept without reverse drive
// Opening only: one long stroke, then use the existing fine/coarse corrections.
const unsigned long FLAP_OPEN_FIRST_PULSE_MS = 350;
const int FLAP_OPEN_BRAKE_RESERVE_COUNTS = 70; // brake before target on first stroke
const unsigned long FLAP_COARSE_PULSE_MS = 45; // closing and subsequent corrections
const unsigned long FLAP_FINE_PULSE_MS = 20;
const unsigned long FLAP_MAX_FINE_PULSE_MS = 30;
const int FLAP_FINE_ZONE_COUNTS = 50;
const float FLAP_BRAKE_LEAD_MS = 25.0f; // initial braking estimate, tune from logs
const int FLAP_MAX_LEAD_COUNTS = 45;
const unsigned long FLAP_BRAKE_MS = 150;
const unsigned long FLAP_TIMEOUT_MS = 12000;
const unsigned int FLAP_MAX_PULSES = 35;
const unsigned int FLAP_MAX_REVERSALS = 5;
const float INSPECTION_START_PWM_PERCENT = 45.0f;
const float FLAP_FRICTION_PWM_PERCENT = 45.0f; // retained parameter, unused for flap
const float INSPECTION_FRICTION_PWM_PERCENT = 30.0f;
const int INSPECTION_TOL_COUNTS = 5; // +/- corrected encoder counts
// Positive physical drive opens the flap, per the fixed-PWM test.
// Set true if 1+ produced negative raw encoder counts in that test.
const bool FLAP_FLIP_ENCODER = true;
const bool INSPECTION_FLIP_ENCODER = true; // previously verified correction

// ---------------- BOLT FLIPPER SERVO (SG90) ----------------
const int SERVO_PIN    = 32;     // pin 13 is used by the BAD funnel switch
const int SERVO_MIN_US = 500;    // pulse for 0 deg   (lower if 0 deg falls short)
const int SERVO_MAX_US = 2400;   // pulse for 180 deg (raise if 180 deg falls short)
const int SERVO_START  = 180;    // home position (bolt loading)
const int SERVO_END    = 0;      // flipped position (bolt drops)
                                 // swap START and END to reverse direction
const int SERVO_STEP   = 2;                 // degrees per step
const unsigned long SERVO_STEP_MS = 10;     // ms between steps (higher = slower)
const unsigned long SERVO_HOLD_MS = 2000;   // wait at END so the bolt drops
const unsigned long SERVO_HOME_WAIT_MS = 500; // wait at START before each flip

#include <Arduino.h>
#include <Preferences.h>
#include <stdlib.h>
static_assert(INSPECTION_SPEED_RPM > 0.0f, "Inspection speed must be positive");
static_assert(INSPECTION_ACCEL_RPM_PER_SEC > 0.0f, "Inspection acceleration must be positive");
static_assert(INSPECTION_ROTATION_COUNTS != 0, "Inspection rotation counts must not be zero");
static_assert(INSPECTION_TOL_COUNTS > 0, "Inspection tolerance must be positive");
static_assert(FLAP_CLOSE_MAX_OVERSHOOT_COUNTS >= FLAP_CLOSE_TOL_COUNTS, "Closing overshoot limit must be at least the closing tolerance");
static_assert(FLAP_OPEN_FIRST_PULSE_MS > 0 && FLAP_OPEN_FIRST_PULSE_MS <= FLAP_TIMEOUT_MS, "Invalid fast flap pulse duration");
static_assert(FLAP_OPEN_BRAKE_RESERVE_COUNTS > 0 && FLAP_OPEN_BRAKE_RESERVE_COUNTS < FLAP_OPEN_COUNTS, "Opening brake reserve must be less than opening travel");
struct MotorPins { uint8_t in1, in2, encA, encB; };
// Actual DRV1 wiring, as confirmed for the integration test.
// Order: driver IN1, driver IN2, encoder A, encoder B.
const MotorPins PINS[2] = {
  {25, 26, 20, 27},   // M1 FLAP: BIN1=A1, BIN2=A0; encoder SCL (20),27
  {19, 21, 33, 15},   // M2 INSPECTION: AIN1=MO, AIN2=MI; encoder 33,15
};
const uint8_t  BTN_PIN  = 38;               // on-board SW38, LOW when pressed
const uint32_t PWM_FREQ = 20000;
const uint8_t  PWM_RES  = 8;
const uint32_t DUTY_FULL = (1U << PWM_RES) - 1; // 255; Arduino LEDC full duty
int pwmPercent(float pct) { return (int)lroundf(constrain(pct, 0.0f, 100.0f) * 255.0f / 100.0f); }

// ------------------------ CONTROL CONSTANTS ----------------------
const uint32_t CTRL_PERIOD_MS   = 2;        // 500 Hz control loop (hardware timer interrupt)
const float    I_LIMIT          = 80.0f;    // max PWM from the integral term
const float    FF_RAMP          = 2.0f;     // friction comp fades in over this much |u|
const float    SETTLE_VEL       = 8.0f;     // deg/s, must be slower than this
const uint32_t SETTLE_MS        = 150;      // ...for this long
const float    CLOSE_ENOUGH_DEG = 3.0f;     // after profile ends, accept this after...
const uint32_t CLOSE_ENOUGH_MS  = 4000;     // ...this long (stops endless hunting)
const float    REENGAGE_DEG     = 1.5f;     // pushed this far while holding -> correct
const float    MAX_LAG_DEG      = 20.0f;    // setpoint never runs further ahead than this
// anti-stall
const float    STALL_ERR_DEG    = 3.0f;     // behind by this much...
const uint32_t STALL_MS         = 300;      // ...without real progress this long = stuck
const float    PROGRESS_DEG     = 1.0f;     // "real progress" = this far toward the target
const uint16_t JITTER_COUNTS    = 150;      // hundreds of count flips with no progress = bad encoder
const uint8_t  MAX_KICKS        = 4;        // failed unstick attempts before faulting
const uint32_t KICK_REV_MS      = 40;       // rock back...
const uint32_t KICK_FWD_MS      = 120;      // ...then shove forward
const int      KICK_REV_PWM     = 150;      // short bursts may exceed Max PWM to break free,
const int      KICK_FWD_PWM     = 255;      // and end the moment the shaft moves KICK_FREE_DEG
const float    KICK_FREE_DEG    = 2.0f;     // stop the shove as soon as it moves this much
const uint32_t WRONG_WAY_MS     = 250;      // driving one way, moving the other this long = fault

// ----------------------------- TYPES -----------------------------
enum MState : uint8_t { M_HOLD, M_MOVING, M_CAL, M_FAULT };

struct Params {
  float cpr;        // encoder counts per OUTPUT shaft revolution
  float kp, ki, kd; // PWM per deg, per deg*s, per deg/s
  float vmax, acc;  // deg/s, deg/s^2
  float ff;         // PWM to overcome friction
  float maxPwm;     // hard cap on drive strength (also caps top speed)
  float step;       // degrees per button press / spin
  bool  flipMotor, flipEnc;
};

struct Motor {
  Params   p;
  MState   st = M_HOLD;
  float    angle = 0, lastAngle = 0, vel = 0;
  float    target = 0, sp = 0, spVel = 0, integ = 0, holdAngle = 0, moveStart = 0;
  int      pwm = 0;
  bool flapBraking = false;
  bool flapClosing = false; // one-sided acceptance only for closing moves
  bool flapFastOpeningPulse = false;
  int flapDriveDir = 0;
  unsigned int flapPulses = 0, flapReversals = 0, flapNoProgress = 0;
  unsigned int flapNoImprovement = 0, flapFineExtra = 0;
  uint32_t flapBrakeStart = 0, flapPulseStart = 0, flapPulseMs = 0;
  int32_t flapPulseCount = 0;
  int flapTolCounts = FLAP_OPEN_TOL_COUNTS;
  float flapBestError = 0;
  bool     counted = false;
  uint32_t moveT0 = 0, settledSince = 0, profDoneSince = 0, wrongWaySince = 0;
  int32_t  lastCount = 0;
  uint32_t lastCountMs = 0;
  float    progRef = 0;
  uint32_t progMs = 0;
  uint16_t jitter = 0;
  uint8_t  boost = 0;       // how hard it's allowed to push after struggling
  bool     everMoved = false;
  uint8_t  kicks = 0, kickPhase = 0;
  int8_t   kickDir = 1;
  uint32_t kickUntil = 0, kickEndMs = 0;
  float    kickRef = 0;
  uint32_t moves = 0, lastMoveMs = 0, totalKicks = 0;
  float    lastErr = 0;
  char     fault[110] = "";
};

struct Enc { volatile int32_t count; volatile uint8_t last; uint8_t a, b; };

// ----------------------------- GLOBALS ---------------------------
Motor M[2];
Enc   enc[2];

portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

Preferences prefs;

// ----------------------------- TIMER INTERRUPT -------------------
// Hardware timer fires every 2 ms (500 Hz). The ISR only sets a flag;
// loop() sees the flag and runs one motor control step.
hw_timer_t* ctrlTimer = nullptr;
volatile bool ctrlTick = false;
void IRAM_ATTR onCtrlTimer() { ctrlTick = true; }

// State diagram boolean flags (matching Mermaid diagram exactly)
bool flapAligned = false;
bool boltOriented = false;
bool boltSeated = false;
bool spinComplete = false;
bool inspectionPass = false;
bool sorterAligned = false;
bool flapRelease = false;
bool flapClosing = false;
bool faultRecorded = false;

void setDefaults() {
  //            cpr          kp     ki     kd    vmax   acc     ff    maxPwm  step   flipM  flipE
  M[0].p = { 12.0f*75.81f, 8.0f,  25.0f, 0.15f, 60.0f, 120.0f, 40.0f, 160.0f, 120.0f, false, false };  // 120 deg in ~2.5 s
  M[1].p = { 12.0f*75.81f, 10.0f, 30.0f, 0.10f, 15.0f,  30.0f, 40.0f, 130.0f, 360.0f, false, false };  // 1 turn in ~24 s
}

// ----------------------------- ENCODERS --------------------------
DRAM_ATTR static const int8_t QEM[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void IRAM_ATTR encISR(void* arg) {
  Enc* e = (Enc*)arg;
  uint8_t s = (digitalRead(e->a) << 1) | digitalRead(e->b);
  portENTER_CRITICAL_ISR(&encMux);
  e->count += QEM[(e->last << 2) | s];
  e->last = s;
  portEXIT_CRITICAL_ISR(&encMux);
}

int32_t readCount(int i) {
  portENTER_CRITICAL(&encMux);
  int32_t c = enc[i].count;
  portEXIT_CRITICAL(&encMux);
  return M[i].p.flipEnc ? -c : c;
}
void zeroCount(int i) {
  portENTER_CRITICAL(&encMux);
  enc[i].count = 0;
  portEXIT_CRITICAL(&encMux);
}
inline float cpd(int i) { return M[i].p.cpr / 360.0f; }
inline uint32_t stamp(uint32_t now) { return now ? now : 1; }        // 0 means "not set"
inline int32_t  since(uint32_t now, uint32_t t) { return (int32_t)(now - t); }

// ----------------------------- MOTOR OUTPUT ----------------------
// DRV8833 slow-decay drive (drive/brake chopping): much smoother at low speed
// than drive/coast, which is what keeps the slow Spinner from stuttering.
void driveRaw(int i, int pwm) {
  const MotorPins& P = PINS[i];
  if (M[i].p.flipMotor) pwm = -pwm;
  int cap = (int)M[i].p.maxPwm;
  if(cap<=0){ledcWrite(P.in1,0);ledcWrite(P.in2,0);return;}
  pwm = constrain(pwm, -cap, cap);
  // 255 = full duty on Arduino ESP32 LEDC
  uint32_t chop = DUTY_FULL - (uint32_t)abs(pwm) * DUTY_FULL / 255;   // high time of the chopping pin
  if (pwm > 0)      { ledcWrite(P.in1, DUTY_FULL); ledcWrite(P.in2, chop); }
  else if (pwm < 0) { ledcWrite(P.in1, chop);      ledcWrite(P.in2, DUTY_FULL); }
  else              { ledcWrite(P.in1, DUTY_FULL); ledcWrite(P.in2, DUTY_FULL); }  // brake
}
void coast(int i) { ledcWrite(PINS[i].in1, 0); ledcWrite(PINS[i].in2, 0); }

// ----------------------------- MOTION API (call with lock held) --
void beginMove(int i, float tgt, bool counted) {
  Motor& m = M[i];
  if (m.st == M_CAL) return;
  if (m.p.maxPwm <= 0) { m.st = M_FAULT; snprintf(m.fault, sizeof(m.fault), "Motor PWM is set to 0%%"); coast(i); return; }
  uint32_t now = millis();
  if (m.st != M_MOVING) {
    m.angle = m.lastAngle = readCount(i)/cpd(i);
    m.vel = 0;
    m.sp = m.angle; m.spVel = 0; m.integ = 0;
    m.moveStart = m.angle; m.moveT0 = now;
    m.kicks = 0; m.kickPhase = 0;
    m.lastCount = readCount(i); m.lastCountMs = now;
    m.progRef = m.angle; m.progMs = now; m.jitter = 0;
    m.boost = 0; m.everMoved = false;
    m.settledSince = m.profDoneSince = m.wrongWaySince = 0;
    m.counted = false;
    m.flapBraking = false; m.flapDriveDir = 0;
    m.flapFastOpeningPulse = false;
    m.flapPulses = m.flapReversals = m.flapNoProgress = 0;
    m.flapNoImprovement = m.flapFineExtra = 0;
    m.flapPulseMs = 0;
  }
  if (counted) m.counted = true;
  m.target = roundf(tgt * cpd(i)) / cpd(i);
  m.flapBestError = fabsf(m.target * cpd(i) - readCount(i));
  m.fault[0] = 0;
  m.st = M_MOVING;
}

void stopMotor(int i) {
  Motor& m = M[i];
  if (m.st == M_CAL) return;
  m.target = m.sp = m.holdAngle = m.angle;
  m.spVel = 0; m.integ = 0; m.kickPhase = 0; m.counted = false;
  m.fault[0] = 0;
  m.st = M_HOLD;
}

void relMove(int i, float d) {
  if (M[i].st == M_FAULT) stopMotor(i);   // start from where it really is
  beginMove(i, M[i].target + d, true);
}

void zeroMotor(int i) {
  Motor& m = M[i];
  zeroCount(i);
  m.angle = m.lastAngle = m.target = m.sp = m.holdAngle = m.moveStart = 0;
  m.spVel = 0; m.integ = 0; m.kickPhase = 0; m.counted = false;
  m.fault[0] = 0;
  if (m.st != M_CAL) m.st = M_HOLD;
}

void rebaseMotor(int i) {   // after cpr change: keep physical position, recompute degrees
  Motor& m = M[i];
  m.angle = m.lastAngle = readCount(i) / cpd(i);
  if (m.st != M_CAL) stopMotor(i);
}

void setFault(int i, const char* msg) {
  Motor& m = M[i];
  m.st = M_FAULT; m.pwm = 0; m.integ = 0; m.kickPhase = 0; m.counted = false;
  strncpy(m.fault, msg, sizeof(m.fault) - 1);
  m.fault[sizeof(m.fault) - 1] = 0;
  driveRaw(i, 0);
}

void finishMove(int i, uint32_t now, float finalErr) {
  Motor& m = M[i];
  m.st = M_HOLD; m.integ = 0; m.kicks = 0;
  m.settledSince = m.profDoneSince = 0;
  m.holdAngle = m.angle;
  if (m.counted) { m.moves++; m.lastMoveMs = now - m.moveT0; m.lastErr = finalErr; m.counted = false; }
  m.pwm = 0;
  driveRaw(i, 0);
}

// Flap: bounded high-torque pulses, then brake and measure from rest.
// Inspection retains the existing PID controller.
void flapControlStep(float dt, uint32_t now) {
  Motor& m = M[0];
  const int32_t c = readCount(0);
  m.angle = c / cpd(0);
  m.vel += 0.1f * ((m.angle - m.lastAngle) / dt - m.vel);
  m.lastAngle = m.angle;
  const int32_t target = (int32_t)lroundf(m.target * cpd(0));
  const int32_t error = target - c;
  const long absErr = labs((long)error);
  const int dir = error >= 0 ? 1 : -1;
  const int cap = (int)m.p.maxPwm;
  if (now - m.moveT0 >= FLAP_TIMEOUT_MS) {
    setFault(0, "Flap timeout; check position and pulse settings."); return;
  }
  // Corrected encoder counts increase when opening. During closing,
  // positive error means the flap is already beyond the closed reference.
  // Never drive farther closed or reverse just to correct modest overshoot.
  const bool atFlapTarget = m.flapClosing
    ? (error >= -m.flapTolCounts && error <= FLAP_CLOSE_MAX_OVERSHOOT_COUNTS)
    : (absErr <= m.flapTolCounts);
  if (m.flapClosing && error > FLAP_CLOSE_MAX_OVERSHOOT_COUNTS) {
    setFault(0, "Excessive flap closing overshoot; check mechanism and pulse settings."); return;
  }
  if (m.flapBraking) {
    if (now - m.flapBrakeStart < FLAP_BRAKE_MS || fabsf(m.vel) >= SETTLE_VEL) return;
    const long delta = (long)c - m.flapPulseCount;
    Serial.printf("Flap pulse %u: count %ld, target %ld, error %+ld, travel %+ld counts\n",
      m.flapPulses, (long)c, (long)target, (long)error, delta);
    if (atFlapTarget) {
      if (m.flapClosing && error > m.flapTolCounts)
        Serial.printf("Flap extra closed by %ld counts; accepted without reversal.\n", (long)error);
      finishMove(0, now, error / cpd(0)); return;
    }
    if (delta * m.flapDriveDir < -4) {
      setFault(0, "Flap moved opposite commanded direction."); return;
    }
    if (labs(delta) < 2) {
      if (++m.flapNoProgress >= 4) { setFault(0, "Flap no progress under pulses; check binding, power or encoder."); return; }
      m.flapFineExtra += 6;
    } else {
      m.flapNoProgress = 0; m.flapFineExtra = 0;
    }
    if (absErr < m.flapBestError - 1) {
      m.flapBestError = absErr; m.flapNoImprovement = 0;
    } else if (++m.flapNoImprovement >= 6) {
      setFault(0, "Flap not converging; adjust pulse duration or tolerance."); return;
    }
    m.flapBraking = false; m.flapPulseMs = 0;
  }
  if (m.flapPulseMs == 0) {
    if (atFlapTarget) {
      if (m.flapClosing && error > m.flapTolCounts)
        Serial.printf("Flap extra closed by %ld counts; accepted without reversal.\n", (long)error);
      finishMove(0, now, error / cpd(0)); return;
    }
    if (m.flapPulses >= FLAP_MAX_PULSES) { setFault(0, "Flap exceeded pulse limit."); return; }
    if (m.flapDriveDir && dir != m.flapDriveDir && ++m.flapReversals > FLAP_MAX_REVERSALS) {
      setFault(0, "Flap exceeded correction reversal limit."); return;
    }
    m.flapDriveDir = dir;
    m.flapPulseCount = c;
    m.flapPulseStart = now;
    // Positive corrected motion opens. Only the first pulse gets extended.
    m.flapFastOpeningPulse = (m.flapPulses == 0 && dir > 0 &&
      absErr > FLAP_OPEN_BRAKE_RESERVE_COUNTS && absErr > FLAP_FINE_ZONE_COUNTS);
    m.flapPulseMs = m.flapFastOpeningPulse ? FLAP_OPEN_FIRST_PULSE_MS :
      (absErr > FLAP_FINE_ZONE_COUNTS ? FLAP_COARSE_PULSE_MS :
      min(FLAP_MAX_FINE_PULSE_MS, FLAP_FINE_PULSE_MS + (unsigned long)m.flapFineExtra));
    if (m.flapFastOpeningPulse) Serial.println("Flap: fast opening stroke");
    ++m.flapPulses;
    m.pwm = dir * cap; driveRaw(0, m.pwm);
    return;
  }
  const long moved = ((long)c - m.flapPulseCount) * m.flapDriveDir;
  if (moved < -8) { setFault(0, "Flap moved away from target. Check polarity."); return; }
  // Estimate braking lead from measured velocity, in encoder counts.
  const float speed = max(0.0f, m.vel * cpd(0) * m.flapDriveDir);
  int lead = constrain((int)lroundf(speed * FLAP_BRAKE_LEAD_MS / 1000.0f), 0, FLAP_MAX_LEAD_COUNTS);
  // A larger reserve on the fast initial stroke reduces overshoot.
  if (m.flapFastOpeningPulse) lead = max(lead, FLAP_OPEN_BRAKE_RESERVE_COUNTS);
  if (now - m.flapPulseStart >= m.flapPulseMs || atFlapTarget ||
      dir != m.flapDriveDir || (moved > 0 && absErr <= lead)) {
    m.pwm = 0; driveRaw(0, 0);
    m.flapBraking = true; m.flapBrakeStart = now;
  }
}

// ----------------------------- CONTROL LOOP ----------------------
void controlStep(int i, float dt, uint32_t now) {
  Motor& m = M[i];
  int32_t c = readCount(i);
  const int32_t targetCount = (int32_t)lroundf(m.target * cpd(i));
  const bool inTolerance = labs((long)targetCount - (long)c) <= INSPECTION_TOL_COUNTS;
  m.angle = c / cpd(i);
  float vRaw = (m.angle - m.lastAngle) / dt;
  m.lastAngle = m.angle;
  m.vel += 0.1f * (vRaw - m.vel);

  if (m.st == M_CAL)   { coast(i); m.pwm = 0; return; }
  if (m.st == M_FAULT) { driveRaw(i, 0); m.pwm = 0; return; }
  if (m.st == M_HOLD) {
    driveRaw(i, 0); m.pwm = 0;
    // No automatic re-engagement during manual test.  // got bumped
    return;
  }

  // ---- unstick kick in progress: rock back, then shove forward ----
  if (m.kickPhase) {
    bool freed = m.kickPhase == 2 && fabsf(m.angle - m.kickRef) > KICK_FREE_DEG;  // moving again: stop shoving
    if (freed && m.kicks) m.kicks--;     // a kick that worked doesn't use up the budget
    if (!freed && since(now, m.kickUntil) < 0) {
      int k = (m.kickPhase == 1 ? -KICK_REV_PWM : KICK_FWD_PWM) * m.kickDir;
      driveRaw(i, k); m.pwm = k; return;
    }
    if (!freed && m.kickPhase == 1) {
      m.kickPhase = 2; m.kickUntil = now + KICK_FWD_MS;
      m.kickRef = m.angle;
      int k = KICK_FWD_PWM * m.kickDir;
      driveRaw(i, k); m.pwm = k; return;
    }
    m.kickPhase = 0; m.kickEndMs = stamp(now);
    m.lastCount = c; m.lastCountMs = now;
    m.progRef = m.angle; m.progMs = now; m.jitter = 0;
  }

  // Abort if the motor travels substantially away from its commanded target.
  // Useful when motor/encoder wiring or saved direction settings have changed.
  if (fabsf(m.target - m.angle) > fabsf(m.target - m.moveStart) + 3.0f) {
    setFault(i, "Motor moved away from target. Check motor/encoder polarity.");
    return;
  }

  // ---- 1) trapezoidal motion profile for the setpoint ----
  float dist  = m.target - m.sp;
  float vDes  = copysignf(fminf(m.p.vmax, sqrtf(2.0f * m.p.acc * fabsf(dist))), dist);
  float maxDv = m.p.acc * dt;
  m.spVel += constrain(vDes - m.spVel, -maxDv, maxDv);
  m.sp    += m.spVel * dt;
  bool profDone = false;
  if (fabsf(m.target - m.sp) < 0.05f && fabsf(m.spVel) <= 2.0f * maxDv) {
    m.sp = m.target; m.spVel = 0; profDone = true;
  }
  // if the motor falls behind (sticky spot), the setpoint waits for it instead of
  // running away, so there's no lurch when it breaks free
  float lag = m.sp - m.angle;
  bool  aheadOfMotor = (lag > 0) == (m.target - m.angle > 0);
  if (aheadOfMotor && fabsf(lag) > MAX_LAG_DEG) m.sp = m.angle + copysignf(MAX_LAG_DEG, lag);

  // ---- 2) PID + friction compensation ----
  float e  = m.sp - m.angle;
  float ve = m.spVel - m.vel;
  if (m.p.ki > 0) {
    m.integ += e * dt;
    float lim = I_LIMIT / m.p.ki;
    m.integ = constrain(m.integ, -lim, lim);
  } else m.integ = 0;
  float u   = m.p.kp * e + m.p.ki * m.integ + m.p.kd * ve;
  float ffs = m.p.ff * fminf(1.0f, fabsf(u) / FF_RAMP);
  // normal cap is Max PWM; each unstick try lets it push a bit harder
  int lim   = (int)fminf(255.0f, m.p.maxPwm + m.boost * (255.0f - m.p.maxPwm) / MAX_KICKS);
  int pwm   = constrain((int)(u + copysignf(ffs, u)), -lim, lim);

  // ---- 3) arrival and breakaway compensation ----
  float fe = m.target - m.angle;
  // Only boost a nearly stationary motor in the direction of its target.
  // Do not apply the minimum when PID is trying to brake or when in tolerance.
  if (fabsf(m.vel) < SETTLE_VEL && !inTolerance &&
      fabsf(e) > 0.15f && u * fe > 0.0f) {
    int floorPwm = min(lim, pwmPercent(i == 0 ? FLAP_PWM_PERCENT : INSPECTION_START_PWM_PERCENT));
    if (abs(pwm) < floorPwm) pwm = fe > 0 ? floorPwm : -floorPwm;
  }
  if (profDone) {
    if (!m.profDoneSince) m.profDoneSince = stamp(now);
    if (inTolerance) {
      // Brake instead of driving through the target while waiting to settle.
      // If it drifts outside tolerance, PID correction resumes.
      m.integ = 0;
      pwm = 0;
      if (fabsf(m.vel) < SETTLE_VEL) {
        if (!m.settledSince) m.settledSince = stamp(now);
        if (since(now, m.settledSince) >= (int32_t)SETTLE_MS) { finishMove(i, now, fe); return; }
      } else m.settledSince = 0;
    } else m.settledSince = 0;
  } else { m.profDoneSince = 0; m.settledSince = 0;
