/*
 * GimbalControl.ino  --  Scissor-pair gimbal control template
 * Teensy 4.1 + 2x SimpleFOC Mini (DRV8313) + 2x AS5600 (one per I2C bus)
 *
 * Conventions (match the MATLAB sim):
 *   alpha = gimbal A angle, beta = gimbal B angle      [rad]
 *   theta = (alpha + beta)/2      gamma = alpha - beta
 *   alpha = theta + gamma/2       beta  = theta - gamma/2
 *
 * Layers:
 *   1. Axis layer       : per-motor PIDF + feedforward -> Uq (voltage torque mode)
 *   2. Pair layer       : theta/gamma commands -> alpha/beta references
 *   3. Supervisor layer : STUBS for trajectory generation and fall logic
 *
 * NEW (tuning tools):
 *   - Live plotting: "log on" (CSV for gimbal_plotter.py) or "plot on"
 *     (labelled stream for the Arduino IDE Serial Plotter)
 *   - Pure step commands:  "stp th <deg>" / "stp ga <deg>"  (reference jumps, no trapezoid)
 *   - Auto square wave:    "sq th <amp_deg> <period_s>"     (repeating steps, "sq off" to stop)
 *   - Step-response metrics per gimbal, printed after every step:
 *       rise time (10-90%), settling time (band), overshoot, peak time,
 *       steady-state error, % of time the output was saturated
 *
 * Status legend:  [DONE]
 *                 [TODO] = incomplete, needs  input
 */

#include <SimpleFOC.h>

// ===================================================================
//  1. CONFIGURATION
// ===================================================================

// --- 1a. Pins [fill from the Teensy 4.1 pinout] -----------------
#define A_PWM1   37
#define A_PWM2   36
#define A_PWM3   33
#define A_EN     32
#define B_PWM1   0
#define B_PWM2   1
#define B_PWM3   2
#define B_EN     3
// I2C: Wire (SDA 18/SCL 19) for A, Wire1 (SDA 17/SCL 16) for B

// --- 1b. Motor / driver ---------------------------------------------
const int   POLE_PAIRS     = 11;
const float V_SUPPLY       = 20.0f;  // [V]
const float UQ_LIMIT       = 12.0f;   // [V] same value as hw.Uq_lim in MATLAB
const float PWM_FREQ_HZ    = 25000;  // [Hz]
const float ALIGN_VOLTAGE  = 4.0f;   // [V] voltage used by initFOC alignment
const float GEAR_RATIO     = 1.0f;   // motor:gimbal (1 = direct drive)
const float AXIS_SIGN_A    = 1.0f;   // flip to -1 if positive motion is backwards
const float AXIS_SIGN_B    = 1.0f;

// --- 1c. Timing: copy the values you MEASURE and re-tune in MATLAB ---
const uint32_t TS_US       = 1000;   // control period [us]
const float    TS          = TS_US*1e-6f;

// --- 1d. Nominal plant
const float J_NOM    = 6.4e-5f;      // [kg m^2]    [TODO] update after inertia is measured
const float B_NOM    = 0.017f;       // [N m s/rad] B_eff
const float KM_NOM   = 0.056f;       // [N m/V]
float FF_VEL_SCALE   = 1.0f;         // 0..1, matches ctrl.ff_vel
float FF_ACC_SCALE   = 1.0f;         // 0..1, matches ctrl.ff_acc

// --- 1e. Controller gains (live-tunable over serial: kp/ki/kd/tf)
const float KP = 40.0f;              // V/rad
const float KI = 0.5f;             // V/(rad s)
const float KD = 0.5f;               // V s/rad
const float TF = 1e-3f;              // derivative filter [s]

// --- 1f. Soft limits [PLACEHOLDERS -- set from the mechanical stops
//         BEFORE enabling closed loop] -------------------------------
const float DEG2RAD = 0.017453292519943295f;
const float RAD2DEG = 57.29577951308232f;
const float ALPHA_MIN = -360.0f*DEG2RAD, ALPHA_MAX = 360.0f*DEG2RAD;
const float BETA_MIN  = -360.0f*DEG2RAD, BETA_MAX  = 360.0f*DEG2RAD;

// --- 1g. Manual command defaults ------------------------------------
const float THETA_VMAX_DEFAULT = 6000.0f*DEG2RAD;   // [rad/s]
const float GAMMA_VMAX_DEFAULT = 360.0f*DEG2RAD;   // [rad/s]

// --- 1g2. Trapezoid acceleration limits ---
const float AXIS_ACCEL_FRACTION = 0.3f;   // fraction of torque-limited accel to use [TODO tune]
const float AXIS_ACCEL_MAX = AXIS_ACCEL_FRACTION * KM_NOM * UQ_LIMIT / J_NOM;  // [rad/s^2] per gimbal
// alpha accel = theta_acc + gamma_acc/2, so budget them so the sum stays <= AXIS_ACCEL_MAX
const float THETA_AMAX_DEFAULT = 0.5f * AXIS_ACCEL_MAX;   // [rad/s^2]
const float GAMMA_AMAX_DEFAULT = 1.0f * AXIS_ACCEL_MAX;   // [rad/s^2] (gamma/2 on each axis)
const bool SEQUENCE_GAMMA_AFTER_THETA = true;   // gamma waits for theta move to finish

// --- 1h. Logging / plotting -------------------------------------------
const uint32_t LOG_DECIM = 2;       // default: stream every Nth control tick (change live: "dec <n>")

// --- 1i. Step-response metric settings ---------------------------------
const float MET_MIN_STEP_RAD = 0.5f*DEG2RAD;  // ignore steps smaller than this on a gimbal
const float MET_HOLD_S       = 0.30f;         // must stay inside the band this long to count as settled
const float MET_TIMEOUT_S    = 3.0f;          // give up and report "not settled" after this
float       metBand          = 0.02f;         // settling band as fraction of step (0.02 = +/-2%); live: "bnd <pct>"

// ===================================================================
//  2. TYPES
// ===================================================================

struct Reference { float pos = 0, vel = 0, acc = 0; };   // [rad, rad/s, rad/s^2]

// [DONE] Discrete PID, filtered derivative on measurement, conditional
// integration anti-windup.
struct PIDF {
  float Kp, Ki, Kd, Tf, Ts, ulim;
  float I = 0, D = 0, yPrev = 0;

  void reset(float y0) { I = 0; D = 0; yPrev = y0; }

  float update(float ref, float y, float uff) {
    float e = ref - y;
    D = (Tf*D - Kd*(y - yPrev)) / (Tf + Ts);
    yPrev = y;

    float Itry = I + Ki*Ts*e;
    float uTry = Kp*e + Itry + D + uff;
    float uRaw;
    if (fabsf(uTry) > ulim && ((uTry > 0) == (e > 0))) {
      uRaw = Kp*e + I + D + uff;          // saturated and pushing: hold integrator
    } else {
      I = Itry;  uRaw = uTry;
    }
    return constrain(uRaw, -ulim, ulim);
  }
};

// One-DOF rest-to-rest move: accelerate at accelMax, cruise at velPeak, decelerate.
// Short moves become triangular (velPeak < velMax). Handy sizing rule for a triangular
// move of distance D in time T:  accelMax = 4*D/T^2,  velPeak = 2*D/T.
struct TrapezoidMove {
  // --- inputs (set by plan) ---
  float startPos = 0, endPos = 0;     // [rad]
  float velMax = 0, accelMax = 0;     // [rad/s], [rad/s^2]
  // --- derived by plan ---
  float direction  = 1;               // +1 or -1
  float distance   = 0;               // |endPos - startPos| [rad]
  float velPeak    = 0;               // actual peak speed [rad/s]
  float timeAccel  = 0;               // accel phase duration (= decel phase) [s]
  float timeCruise = 0;               // constant-velocity phase duration [s]
  float timeTotal  = 0;               // total move time [s]
  float distAccel  = 0;               // distance covered during accel phase [rad]
  // --- runtime ---
  float timeElapsed = 0;              // [s]
  bool  active      = false;

  void plan(float p0, float p1, float vMax, float aMax) {
    startPos = p0;  endPos = p1;
    velMax = fabsf(vMax);  accelMax = fabsf(aMax);
    distance  = fabsf(p1 - p0);
    direction = (p1 >= p0) ? 1.0f : -1.0f;
    timeElapsed = 0;

    if (distance < 1e-9f || velMax <= 0 || accelMax <= 0) {   // nothing to do: just hold
      active = false;  velPeak = timeAccel = timeCruise = timeTotal = distAccel = 0;
      return;
    }
    float distToReachVelMax = velMax*velMax / accelMax;       // accel + decel distance
    if (distance >= distToReachVelMax) {                      // trapezoid
      velPeak    = velMax;
      timeAccel  = velMax / accelMax;
      timeCruise = (distance - distToReachVelMax) / velMax;
    } else {                                                  // triangle
      velPeak    = sqrtf(distance * accelMax);
      timeAccel  = velPeak / accelMax;
      timeCruise = 0;
    }
    distAccel = 0.5f * accelMax * timeAccel * timeAccel;
    timeTotal = 2*timeAccel + timeCruise;
    active = true;
  }

  // Advance by dt and return pos/vel/acc in the move's direction.
  void sample(float dt, Reference& out) {
    if (!active) { out.pos = endPos; out.vel = 0; out.acc = 0; return; }
    timeElapsed += dt;
    float t = timeElapsed;
    float s, v, a;                                            // along-path distance, speed, accel
    if (t >= timeTotal) {                                     // finished
      s = distance;  v = 0;  a = 0;  active = false;
    } else if (t < timeAccel) {                               // accelerate
      a = accelMax;  v = accelMax*t;  s = 0.5f*accelMax*t*t;
    } else if (t < timeAccel + timeCruise) {                  // cruise
      a = 0;  v = velPeak;  s = distAccel + velPeak*(t - timeAccel);
    } else {                                                  // decelerate
      float td = t - timeAccel - timeCruise;
      a = -accelMax;  v = velPeak - accelMax*td;
      s = distAccel + velPeak*timeCruise + velPeak*td - 0.5f*accelMax*td*td;
    }
    out.pos = startPos + direction*s;
    out.vel = direction*v;
    out.acc = direction*a;
  }
};

// [NEW] Step-response tracker for one gimbal. Everything is normalised to the
// step size: s = (y - y0)/(target - y0), so 0 = start, 1 = target, for either direction.
struct StepMetrics {
  bool  active = false, settled = false;
  float y0 = 0, target = 0, step = 0;     // [rad]
  float t = 0;                            // time since step [s]
  float tR10 = -1, tR90 = -1;             // first crossings of 10% / 90% [s]
  float maxS = 0, tPeak = 0;              // peak normalised value and when it occurred
  float tLastOutside = 0;                 // last time the response was outside the band [s]
  float satTime = 0;                      // time with |u| at the limit [s]
  float yFinal = 0;                       // value when the measurement ended [rad]

  void start(float y, float tgt) {
    y0 = y;  target = tgt;  step = tgt - y;
    if (fabsf(step) < MET_MIN_STEP_RAD) { active = false; return; }
    active = true;  settled = false;  t = 0;
    tR10 = tR90 = -1;  maxS = 0;  tPeak = 0;  tLastOutside = 0;  satTime = 0;
  }

  // returns true on the tick the measurement finishes (settled or timed out)
  bool update(float y, float u, float ulim, float dt) {
    if (!active) return false;
    t += dt;
    float s = (y - y0) / step;
    if (s > maxS) { maxS = s;  tPeak = t; }
    if (tR10 < 0 && s >= 0.10f) tR10 = t;
    if (tR90 < 0 && s >= 0.90f) tR90 = t;
    if (fabsf(s - 1.0f) > metBand) tLastOutside = t;
    if (fabsf(u) >= 0.99f*ulim) satTime += dt;

    yFinal = y;
    if (tR90 >= 0 && (t - tLastOutside) >= MET_HOLD_S) { settled = true;  active = false;  return true; }
    if (t >= MET_TIMEOUT_S)                            { settled = false; active = false;  return true; }
    return false;
  }
};

struct Axis {
  const char*      name;
  BLDCMotor*       motor;
  float            sign;
  float            zeroOffset = 0;   // [rad] gimbal-angle zero
  PIDF             pid;
  Reference        ref;              // reference for this gimbal
  float            y = 0;            // measured gimbal angle [rad]
  float            u = 0;            // commanded Uq [V]
  float            uff = 0;          // feedforward part of u [V]
  StepMetrics      met;              // [NEW] step-response metrics
};

enum class SysState  { DISABLED, CLOSED_LOOP, FAULT };
enum class RefSource { MANUAL, TRAJECTORY, FALL_RESPONSE };   // last two are stubs
enum class LogMode   { OFF, CSV, LABELLED };                  // [NEW]

// ===================================================================
//  3. HARDWARE OBJECTS
// ===================================================================
BLDCMotor          motorA(POLE_PAIRS), motorB(POLE_PAIRS);
BLDCDriver3PWM     driverA(A_PWM1, A_PWM2, A_PWM3, A_EN);
BLDCDriver3PWM     driverB(B_PWM1, B_PWM2, B_PWM3, B_EN);
MagneticSensorI2C  sensorA(AS5600_I2C), sensorB(AS5600_I2C);

Axis axisA, axisB;

// ===================================================================
//  4. STATE
// ===================================================================
SysState  sysState  = SysState::DISABLED;
RefSource refSource = RefSource::MANUAL;

// Manual (serial) command state
struct ManualCmd {
  float thetaTarget = 0, gammaTarget = 0;
  float thetaVmax = THETA_VMAX_DEFAULT, gammaVmax = GAMMA_VMAX_DEFAULT;
  float thetaAmax = THETA_AMAX_DEFAULT, gammaAmax = GAMMA_AMAX_DEFAULT;
  float thetaRef = 0, gammaRef = 0;
  bool  gammaPending = false;        // gamma move queued, waiting for theta to finish
} manual;

TrapezoidMove thetaMove, gammaMove;

// [NEW] Auto square-wave generator for continuous tuning
struct SquareCmd {
  bool     active = false;
  bool     onTheta = true;           // true: steps theta, false: steps gamma
  float    amp = 0;                  // [rad]
  uint32_t halfTicks = 0;            // ticks per half period
  uint32_t ticks = 0;
  bool     high = false;
} sq;

bool metArmPending = false;          // [NEW] set by commandStep, consumed in metricsUpdate

uint32_t tLastUs = 0, tickCount = 0, overruns = 0;
LogMode  logMode = LogMode::OFF;
uint32_t logDecim = LOG_DECIM;
char     faultReason[40] = "";

// ===================================================================
//  5. FUNCTION PROTOTYPES
// ===================================================================

// --- Mode control ---
bool  enableClosedLoop();                       // [DONE] bumpless start from current position
void  disableClosedLoop(const char* reason);    // [DONE] zero output, disable drivers

// --- Manual commands (units: radians, rad/s; serial layer converts from deg) ---
void  commandTheta(float theta);                // [DONE]
void  commandGamma(float gamma);                // [DONE]
void  commandThetaGamma(float theta, float gamma);   // [DONE]
void  commandStep(bool onTheta, float target);  // [NEW] instant reference jump + arm metrics
void  startSquare(bool onTheta, float amp, float periodS);   // [NEW]
void  squareUpdate();                           // [NEW]
void  setThetaSpeedLimit(float vmax);           // [DONE]
void  setGammaSpeedLimit(float vmax);           // [DONE]
void  setThetaAccelLimit(float amax);
void  setGammaAccelLimit(float amax);
void  holdPosition();                           // [DONE] freeze at current refs
void  zeroAxes();                               // [DONE] current pose becomes alpha = beta = 0

// --- Control tick pieces ---
void  controlTick();                            // [DONE] runs every TS_US
void  readAxes();                               // [DONE]
void  updateReference();                        // [DONE] dispatch on refSource
void  manualReferenceStep(Reference& th, Reference& ga);   // [DONE] velocity-limited slew
void  computeFeedforward(Axis& ax);             // [DONE]
void  checkFaults();                            // [TODO] stub
void  metricsUpdate();                          // [NEW]
void  printMetrics(const char* name, const StepMetrics& m);   // [NEW]

// --- Serial ---
void  serialPoll();                             // [DONE] non-blocking line reader
void  handleCommand(char* line);                // [DONE] parser (stub entries for traj/fall)
void  printStatus();
void  printHelp();
void  logSample();

// --- Supervisor layer (future larger control model) ---
void  supervisorUpdate();                       // [TODO] mode logic, runs every tick before updateReference
bool  trajectoryStart();                        // [TODO] load / start a trajectory
bool  trajectoryNext(Reference& th, Reference& ga);        // [TODO] one sample of theta/gamma reference
bool  fallDetected();                           // [TODO] detection logic (inputs TBD)
void  fallResponseNext(Reference& th, Reference& ga);      // [TODO] reference during fall response

// ===================================================================
//  6. SETUP / LOOP
// ===================================================================

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}

  // Refuse to run with unfilled config
  if (POLE_PAIRS <= 0 || A_PWM1 < 0 || B_PWM1 < 0 || A_EN < 0 || B_EN < 0) {
    Serial.println("CONFIG ERROR: set pins and POLE_PAIRS in section 1.");
    while (true) { delay(1000); }
  }

  // Sensors: one AS5600 per bus
  sensorA.init(&Wire);
  Wire.setClock(400000);
  sensorB.init(&Wire1);
  Wire1.setClock(400000);


  // Drivers
  driverA.voltage_power_supply = V_SUPPLY;  driverA.voltage_limit = UQ_LIMIT;
  driverB.voltage_power_supply = V_SUPPLY;  driverB.voltage_limit = UQ_LIMIT;
  driverA.pwm_frequency = PWM_FREQ_HZ;      driverB.pwm_frequency = PWM_FREQ_HZ;
  driverA.init();  driverB.init();

  // Motors: voltage torque mode, command = Uq [V].
  // Do NOT set phase_resistance: that switches move() to current semantics
  // in newer SimpleFOC versions and would double-count back-EMF.
  motorA.linkSensor(&sensorA);  motorA.linkDriver(&driverA);
  motorB.linkSensor(&sensorB);  motorB.linkDriver(&driverB);
  for (BLDCMotor* m : {&motorA, &motorB}) {
    m->controller        = MotionControlType::torque;
    m->torque_controller = TorqueControlType::voltage;
    m->voltage_limit     = UQ_LIMIT;
    m->voltage_sensor_align = ALIGN_VOLTAGE;
    m->useMonitoring(Serial);
    m->init();
  }
  // initFOC moves the rotor during alignment: keep the flywheel clear.

  // [TODO] store sensor_direction / zero_electric_angle to skip calibration

  motorA.initFOC();
  motorB.initFOC();
  motorA.disable();  motorB.disable();

  // Axes
  axisA.name = "A"; axisA.motor = &motorA; axisA.sign = AXIS_SIGN_A;
  axisB.name = "B"; axisB.motor = &motorB; axisB.sign = AXIS_SIGN_B;
  for (Axis* ax : {&axisA, &axisB}) {
    ax->pid.Kp = KP; ax->pid.Ki = KI; ax->pid.Kd = KD; ax->pid.Tf = TF;
    ax->pid.Ts = TS; ax->pid.ulim = UQ_LIMIT;
  }

  tLastUs = micros();
  Serial.println("Gimbal controller ready (DISABLED). Type 'help'.");
}

void loop() {
  motorA.loopFOC();
  motorB.loopFOC();

  uint32_t now = micros();
  uint32_t lag = now - tLastUs;
  if (lag >= TS_US) {
    if (lag > 2*TS_US) overruns++;
    tLastUs += TS_US;
    if (lag > 5*TS_US) tLastUs = now;      // fell far behind: resync, don't burst
    controlTick();
  }

  motorA.move(axisA.u);                    // zero-order hold between ticks
  motorB.move(axisB.u);

  serialPoll();
}

// ===================================================================
//  7. CONTROL TICK
// ===================================================================

void controlTick() {
  readAxes();
  checkFaults();
  supervisorUpdate();

  if (sysState == SysState::CLOSED_LOOP) {
    squareUpdate();                        // [NEW] may issue a step this tick
    updateReference();
    metricsUpdate();                       // [NEW] arm on new step, then track
    computeFeedforward(axisA);
    computeFeedforward(axisB);
    axisA.u = axisA.pid.update(axisA.ref.pos, axisA.y, axisA.uff);
    axisB.u = axisB.pid.update(axisB.ref.pos, axisB.y, axisB.uff);
    // note: metrics for this tick use the u computed on the previous tick (1 tick lag, negligible)
  } else {
    axisA.u = 0;  axisB.u = 0;
  }

  tickCount++;
  if (logMode != LogMode::OFF && (tickCount % logDecim == 0)) logSample();
}

void readAxes() {
  // shaft_angle is refreshed inside loopFOC()
  axisA.y = axisA.sign*motorA.shaft_angle/GEAR_RATIO - axisA.zeroOffset;
  axisB.y = axisB.sign*motorB.shaft_angle/GEAR_RATIO - axisB.zeroOffset;
}

void updateReference() {
  Reference th, ga;
  switch (refSource) {
    case RefSource::MANUAL:        manualReferenceStep(th, ga);   break;
    case RefSource::TRAJECTORY:    if (!trajectoryNext(th, ga)) { refSource = RefSource::MANUAL; holdPosition(); manualReferenceStep(th, ga); } break;
    case RefSource::FALL_RESPONSE: fallResponseNext(th, ga);      break;
  }

  axisA.ref.pos = th.pos + ga.pos;  axisA.ref.vel = th.vel + ga.vel;  axisA.ref.acc = th.acc + ga.acc;
  axisB.ref.pos = th.pos - ga.pos;  axisB.ref.vel = th.vel - ga.vel;  axisB.ref.acc = th.acc - ga.acc;


  // Soft limits on each gimbal [TODO: also zero vel/acc when clamped]
  axisA.ref.pos = constrain(axisA.ref.pos, ALPHA_MIN, ALPHA_MAX);
  axisB.ref.pos = constrain(axisB.ref.pos, BETA_MIN,  BETA_MAX);
}

// Steps theta and gamma trapezoids together, starting gamma only after theta finishes.
void stepTrapezoidPair(Reference& th, Reference& ga) {
  thetaMove.sample(TS, th);

  if (manual.gammaPending && !thetaMove.active) {
    manual.gammaPending = false;
    gammaMove.plan(manual.gammaRef, manual.gammaTarget, manual.gammaVmax, manual.gammaAmax);
  }

  gammaMove.sample(TS, ga);
  manual.thetaRef = th.pos;
  manual.gammaRef = ga.pos;
}

void manualReferenceStep(Reference& th, Reference& ga) {
  stepTrapezoidPair(th, ga);
}


// [DONE] u_ff = (J*a*scale + B_eff*v*scale)/Km, from the nominal model
// NOTE: currently disabled (uff = 0) -- uncomment the line below to enable.
void computeFeedforward(Axis& ax) {
  ax.uff = 0;
  //(FF_ACC_SCALE*J_NOM*ax.ref.acc + FF_VEL_SCALE*B_NOM*ax.ref.vel)/KM_NOM;
}

// [TODO] fault checks that call disableClosedLoop(reason), e.g.:
//   - following error |ref - y| above a limit for N ticks
//   - measured speed above a limit
//   - loop overrun count above a limit
//   - sensor read failure / angle jump
//   - Uq saturated for more than T seconds
void checkFaults() {
}

// ===================================================================
//  7b. STEP-RESPONSE METRICS  [NEW]
// ===================================================================

void metricsUpdate() {
  if (metArmPending) {
    metArmPending = false;
    for (Axis* ax : {&axisA, &axisB}) ax->met.start(ax->y, ax->ref.pos);
  }
  for (Axis* ax : {&axisA, &axisB}) {
    if (ax->met.update(ax->y, ax->u, UQ_LIMIT, TS)) printMetrics(ax->name, ax->met);
  }
}

// One machine-parsable line per gimbal:  MET A step=10.00deg rise=42.0ms settle=180ms os=8.5% ...
void printMetrics(const char* name, const StepMetrics& m) {
  Serial.print("MET ");  Serial.print(name);
  Serial.print(" step=");   Serial.print(RAD2DEG*m.step, 2);  Serial.print("deg");

  Serial.print(" rise=");
  if (m.tR90 >= 0 && m.tR10 >= 0) { Serial.print(1000.0f*(m.tR90 - m.tR10), 1); Serial.print("ms"); }
  else Serial.print("n/a");

  Serial.print(" settle=");
  if (m.settled) { Serial.print(1000.0f*m.tLastOutside, 0); Serial.print("ms"); }
  else { Serial.print(">"); Serial.print(1000.0f*MET_TIMEOUT_S, 0); Serial.print("ms"); }

  float os = (m.maxS > 1.0f) ? 100.0f*(m.maxS - 1.0f) : 0.0f;
  Serial.print(" os=");     Serial.print(os, 1);                    Serial.print("%");
  Serial.print(" peak=");   Serial.print(1000.0f*m.tPeak, 0);       Serial.print("ms");
  Serial.print(" sse=");    Serial.print(RAD2DEG*(m.target - m.yFinal), 3);  Serial.print("deg");
  Serial.print(" sat=");    Serial.print(100.0f*m.satTime/m.t, 1);  Serial.print("%");
  Serial.print(" band=");   Serial.print(100.0f*metBand, 1);        Serial.print("%");
  Serial.print(" kp=");     Serial.print(axisA.pid.Kp, 3);
  Serial.print(" ki=");     Serial.print(axisA.pid.Ki, 3);
  Serial.print(" kd=");     Serial.println(axisA.pid.Kd, 4);
}

// ===================================================================
//  8. MODE CONTROL
// ===================================================================

bool enableClosedLoop() {
  manual.gammaPending = false;
  if (sysState == SysState::FAULT) { Serial.println("In FAULT: clear with 'dis' first."); return false; }
  readAxes();
  for (Axis* ax : {&axisA, &axisB}) {
    ax->pid.reset(ax->y);
    ax->u = 0;  ax->uff = 0;  ax->met.active = false;
  }
  // Bumpless: start from where the gimbals are now
  manual.thetaRef = manual.thetaTarget = (axisA.y + axisB.y)/2;
  manual.gammaRef = manual.gammaTarget = (axisA.y - axisB.y)/2;
  thetaMove.plan(manual.thetaRef, manual.thetaRef, 0, 0);   // start at rest, holding
  gammaMove.plan(manual.gammaRef, manual.gammaRef, 0, 0);
  refSource = RefSource::MANUAL;
  sq.active = false;  metArmPending = false;
  tLastUs = micros();
  motorA.enable();  motorB.enable();
  sysState = SysState::CLOSED_LOOP;
  Serial.println("Closed loop ENABLED");
  return true;
}

void disableClosedLoop(const char* reason) {
  sysState = (reason && strncmp(reason, "fault", 5) == 0) ? SysState::FAULT : SysState::DISABLED;
  axisA.u = 0;  axisB.u = 0;
  sq.active = false;  metArmPending = false;
  axisA.met.active = false;  axisB.met.active = false;
  motorA.move(0);  motorB.move(0);
  motorA.disable();  motorB.disable();
  strncpy(faultReason, reason ? reason : "", sizeof(faultReason) - 1);
  Serial.print("Closed loop DISABLED: ");  Serial.println(reason ? reason : "");
}

// ===================================================================
//  9. MANUAL COMMANDS
// ===================================================================

void commandTheta(float theta) {
  sq.active = false;
  manual.thetaTarget = theta;  refSource = RefSource::MANUAL;
  thetaMove.plan(manual.thetaRef, theta, manual.thetaVmax, manual.thetaAmax);
}

void commandGamma(float gamma) {
  sq.active = false;
  manual.gammaTarget = gamma;
  refSource = RefSource::MANUAL;
  if (SEQUENCE_GAMMA_AFTER_THETA && thetaMove.active) {
    manual.gammaPending = true;      // start it later, when theta is done
  } else {
    manual.gammaPending = false;
    gammaMove.plan(manual.gammaRef, gamma, manual.gammaVmax, manual.gammaAmax);
  }
}

void commandThetaGamma(float theta, float gamma) { commandTheta(theta); commandGamma(gamma); }

// [NEW] Instant reference jump (no trapezoid) on theta or gamma, and arm the metrics.
// plan(target, target, 0, 0) makes sample() return endPos = target immediately.
void commandStep(bool onTheta, float target) {
  if (sysState != SysState::CLOSED_LOOP) { Serial.println("Enable closed loop first ('en')."); return; }
  refSource = RefSource::MANUAL;
  manual.gammaPending = false;
  if (onTheta) { manual.thetaTarget = target;  thetaMove.plan(target, target, 0, 0); }
  else         { manual.gammaTarget = target;  gammaMove.plan(target, target, 0, 0); }
  metArmPending = true;
}

// [NEW] Repeating +/-amp square wave on theta or gamma (about the current other-axis value).
void startSquare(bool onTheta, float amp, float periodS) {
  if (sysState != SysState::CLOSED_LOOP) { Serial.println("Enable closed loop first ('en')."); return; }
  if (periodS <= 0 || amp == 0) { Serial.println("sq: need amp != 0 and period > 0"); return; }
  sq.onTheta = onTheta;  sq.amp = fabsf(amp);
  sq.halfTicks = (uint32_t)(0.5f*periodS/TS);
  if (sq.halfTicks < 1) sq.halfTicks = 1;
  sq.ticks = 0;  sq.high = false;  sq.active = true;
  if (0.5f*periodS < MET_TIMEOUT_S)
    Serial.println("note: half period < metric timeout; slow steps may be cut off.");
}

void squareUpdate() {
  if (!sq.active) return;
  if (sq.ticks == 0) {
    sq.high = !sq.high;
    commandStep(sq.onTheta, sq.high ? sq.amp : -sq.amp);
  }
  if (++sq.ticks >= sq.halfTicks) sq.ticks = 0;
}

void setThetaSpeedLimit(float vmax) { manual.thetaVmax = fabsf(vmax); }
void setGammaSpeedLimit(float vmax) { manual.gammaVmax = fabsf(vmax); }

void setThetaAccelLimit(float amax) { manual.thetaAmax = fabsf(amax); }
void setGammaAccelLimit(float amax) { manual.gammaAmax = fabsf(amax); }

void holdPosition() {
  sq.active = false;
  manual.gammaPending = false;
  manual.thetaTarget = manual.thetaRef;
  manual.gammaTarget = manual.gammaRef;
  thetaMove.plan(manual.thetaRef, manual.thetaRef, 0, 0);   // distance 0 -> cancels the move
  gammaMove.plan(manual.gammaRef, manual.gammaRef, 0, 0);
  refSource = RefSource::MANUAL;
}

void zeroAxes() {
  if (sysState == SysState::CLOSED_LOOP) { Serial.println("Disable closed loop before zeroing."); return; }
  axisA.zeroOffset += axisA.y;
  axisB.zeroOffset += axisB.y;
  readAxes();
  Serial.println("Zeroed: alpha = beta = 0 at current pose");
}

// ===================================================================
//  10. SERIAL INTERFACE   (angles in DEGREES, speeds in DEG/S)
// ===================================================================

void serialPoll() {
  static char buf[64];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) { buf[n] = 0; handleCommand(buf); n = 0; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = tolower(c);
    }
  }
}

void handleCommand(char* line) {
  char* cmd = strtok(line, " ,");
  char* a1  = strtok(NULL, " ,");
  char* a2  = strtok(NULL, " ,");
  char* a3  = strtok(NULL, " ,");
  if (!cmd) return;

  if      (!strcmp(cmd, "en"))     enableClosedLoop();
  else if (!strcmp(cmd, "dis"))    disableClosedLoop("user request");
  else if (!strcmp(cmd, "th")  && a1)  commandTheta(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "ga")  && a1)  commandGamma(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "pos") && a1 && a2) commandThetaGamma(DEG2RAD*atof(a1), DEG2RAD*atof(a2));
  else if (!strcmp(cmd, "stp") && a1 && a2) {           // stp th|ga <deg>
    if      (!strcmp(a1, "th")) commandStep(true,  DEG2RAD*atof(a2));
    else if (!strcmp(a1, "ga")) commandStep(false, DEG2RAD*atof(a2));
    else Serial.println("usage: stp th|ga <deg>");
  }
  else if (!strcmp(cmd, "sq")) {                        // sq th|ga <amp_deg> <period_s> | sq off
    if (a1 && !strcmp(a1, "off")) { sq.active = false; Serial.println("square wave stopped"); }
    else if (a1 && a2 && a3) {
      if      (!strcmp(a1, "th")) startSquare(true,  DEG2RAD*atof(a2), atof(a3));
      else if (!strcmp(a1, "ga")) startSquare(false, DEG2RAD*atof(a2), atof(a3));
      else Serial.println("usage: sq th|ga <amp_deg> <period_s> | sq off");
    } else Serial.println("usage: sq th|ga <amp_deg> <period_s> | sq off");
  }
  else if (!strcmp(cmd, "vth") && a1)  setThetaSpeedLimit(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "vga") && a1)  setGammaSpeedLimit(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "hold"))   holdPosition();
  else if (!strcmp(cmd, "zero"))   zeroAxes();
  else if (!strcmp(cmd, "log"))    logMode = (a1 && !strcmp(a1, "on")) ? LogMode::CSV      : LogMode::OFF;
  else if (!strcmp(cmd, "plot"))   logMode = (a1 && !strcmp(a1, "on")) ? LogMode::LABELLED : LogMode::OFF;
  else if (!strcmp(cmd, "dec") && a1)  { long d = atol(a1); logDecim = (d < 1) ? 1 : d; }
  else if (!strcmp(cmd, "bnd") && a1)  { float b = atof(a1)/100.0f; if (b > 0.001f && b < 0.5f) metBand = b; }
  else if (!strcmp(cmd, "status")) printStatus();
  else if (!strcmp(cmd, "traj"))   { if (!trajectoryStart()) Serial.println("trajectory: not implemented"); }
  else if (!strcmp(cmd, "help"))   printHelp();
  else if (!strcmp(cmd, "kp")  && a1)  { axisA.pid.Kp = atof(a1); axisB.pid.Kp = atof(a1); }
  else if (!strcmp(cmd, "ki")  && a1)  { axisA.pid.Ki = atof(a1); axisB.pid.Ki = atof(a1); }
  else if (!strcmp(cmd, "kd")  && a1)  { axisA.pid.Kd = atof(a1); axisB.pid.Kd = atof(a1); }
  else if (!strcmp(cmd, "tf")  && a1)  { axisA.pid.Tf = atof(a1); axisB.pid.Tf = atof(a1); }
  else if (!strcmp(cmd, "ath") && a1) setThetaAccelLimit(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "aga") && a1) setGammaAccelLimit(DEG2RAD*atof(a1));
  // [TODO] "ffv/ffa <0..1>", "fall" test trigger
  else Serial.println("? (type 'help')");
}

void printHelp() {
  Serial.println("en | dis            enable / disable closed loop");
  Serial.println("th <deg>            theta target       ga <deg>   gamma target");
  Serial.println("pos <theta> <gamma> both targets [deg]");
  Serial.println("stp th|ga <deg>     instant step (no trapezoid) + step metrics");
  Serial.println("sq th|ga <amp> <T>  repeating +/-amp [deg] square wave, period T [s]; 'sq off'");
  Serial.println("vth <deg/s>         theta speed limit  vga <deg/s> gamma speed limit");
  Serial.println("ath <deg/s2>        theta accel limit  aga <deg/s2> gamma accel limit");
  Serial.println("kp|ki|kd|tf <val>   live PID gains (both axes)");
  Serial.println("bnd <pct>           settling band, e.g. 2 for +/-2%");
  Serial.println("hold | zero         freeze refs | set current pose as zero (disabled only)");
  Serial.println("log on|off          CSV: t_ms,refA,yA,uA,refB,yB,uB (deg, V) for gimbal_plotter.py");
  Serial.println("plot on|off         labelled stream for Arduino IDE Serial Plotter");
  Serial.println("dec <n>             stream every nth control tick");
  Serial.println("status | traj | help");
}

void printStatus() {
  Serial.print("state=");
  Serial.print(sysState == SysState::CLOSED_LOOP ? "CLOSED_LOOP" : sysState == SysState::FAULT ? "FAULT" : "DISABLED");
  if (sysState == SysState::FAULT) { Serial.print(" ("); Serial.print(faultReason); Serial.print(")"); }
  Serial.print("  alpha="); Serial.print(RAD2DEG*axisA.y, 2);
  Serial.print("  beta=");  Serial.print(RAD2DEG*axisB.y, 2);
  Serial.print("  theta="); Serial.print(RAD2DEG*(axisA.y + axisB.y)/2, 2);
Serial.print("  gamma="); Serial.print(RAD2DEG*(axisA.y - axisB.y)/2, 2);
  Serial.print("  targets(th,ga)="); Serial.print(RAD2DEG*manual.thetaTarget, 1);
  Serial.print(","); Serial.print(RAD2DEG*manual.gammaTarget, 1);
  Serial.print("  Kp="); Serial.print(axisA.pid.Kp, 3);
  Serial.print(" Ki=");  Serial.print(axisA.pid.Ki, 3);
  Serial.print(" Kd=");  Serial.print(axisA.pid.Kd, 4);
  Serial.print(" Tf=");  Serial.print(axisA.pid.Tf, 4);
  Serial.print("  overruns="); Serial.println(overruns);
}

void logSample() {
  if (logMode == LogMode::LABELLED) {
    // Arduino IDE Serial Plotter format (name:value pairs)
    Serial.print("refA:");  Serial.print(RAD2DEG*axisA.ref.pos, 3);
    Serial.print(",yA:");   Serial.print(RAD2DEG*axisA.y, 3);
    Serial.print(",refB:"); Serial.print(RAD2DEG*axisB.ref.pos, 3);
    Serial.print(",yB:");   Serial.print(RAD2DEG*axisB.y, 3);
    Serial.print(",uA:");   Serial.print(axisA.u, 3);
    Serial.print(",uB:");   Serial.println(axisB.u, 3);
    return;
  }
  Serial.print(millis());                      Serial.print(',');
  Serial.print(RAD2DEG*axisA.ref.pos, 3);      Serial.print(',');
  Serial.print(RAD2DEG*axisA.y, 3);            Serial.print(',');
  Serial.print(axisA.u, 3);                    Serial.print(',');
  Serial.print(RAD2DEG*axisB.ref.pos, 3);      Serial.print(',');
  Serial.print(RAD2DEG*axisB.y, 3);            Serial.print(',');
  Serial.println(axisB.u, 3);
}

// ===================================================================
//  11. SUPERVISOR LAYER  (STUBS for the larger control model)
//  Intended flow, each tick, before updateReference():
//    supervisorUpdate() decides refSource:
//       normal balance/hold  -> MANUAL or TRAJECTORY
//       fallDetected()       -> FALL_RESPONSE (and may override limits)
//  The axis layer never changes: it only sees alpha/beta references.
//  ===================================================================

// [TODO] mode logic, e.g. switch refSource on fallDetected(), handle
// trajectory completion, log mode transitions.
void supervisorUpdate() {
}

// [TODO] start a trajectory. Options: port point_to_point() from the MATLAB
// script and generate online, or stream a precomputed table (export from MATLAB).
bool trajectoryStart() {

  return false;
}

// [TODO] fill th/ga with one sample (pos, vel, acc) per tick; return false when done.
bool trajectoryNext(Reference& th, Reference& ga) {
  (void)th; (void)ga;
  return false;
}


// [TODO] fall detection: inputs and thresholds to be decided (IMU, etc.).
bool fallDetected() {
  return false;
}

// [TODO] reference generation during a fall response.
void fallResponseNext(Reference& th, Reference& ga) {
  (void)th; (void)ga;
}