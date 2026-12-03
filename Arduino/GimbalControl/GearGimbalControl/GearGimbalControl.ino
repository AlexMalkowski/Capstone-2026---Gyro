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
 * Status legend:  [DONE] 
 *                 [TODO] = incomplete, needs  input
 *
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
// I2C: Wire (SDA 18/SCL 19) for A, Wire1 (SDA 17/SCL 16) for B, Wire2 (SDA 25/SCL 24) for IMU

// --- 1aa MPU config --------------------------------------------

// ----------- MPU Decimation -------------

static const int IMU_DECIM = 6;

// ---------- Register addresses ----------
static const uint8_t REG_GYRO_CONFIG  = 0x1B;
static const uint8_t REG_ACCEL_CONFIG = 0x1C;
static const uint8_t REG_SENSOR_START = 0x3B;  // ACCEL_XOUT_H, start of the burst block
static const uint8_t REG_PWR_MGMT_1   = 0x6B;
static const uint8_t REG_CONFIG = 0x1A;
static const uint8_t GYRO_DLPF_CFG = 2;
// ---------- Burst read layout: accel XYZ, temp, gyro XYZ ----------
static const uint8_t BYTES_PER_VALUE  = 2;  // 16-bit, big-endian
static const uint8_t VALUES_PER_BURST = 7;  // ax, ay, az, temp, gx, gy, gz
static const uint8_t SENSOR_BURST_LEN = VALUES_PER_BURST * BYTES_PER_VALUE;  // 14

static const uint8_t REG_ACCEL_START = 0x3B;  // ACCEL_XOUT_H
static const uint8_t REG_GYRO_START  = 0x43;  // GYRO_XOUT_H
static const uint8_t AXIS_SET_LEN    = 3 * BYTES_PER_VALUE;  // 6 bytes: one XYZ triplet


// ---------- Full-scale range settings ----------
// Each enum value is the 2-bit field written to the config register AND the
// index into the matching lookup table below, so the scale factor can never
// disagree with what was sent to the sensor.
enum AccelRange : uint8_t { ACCEL_2G = 0, ACCEL_4G = 1, ACCEL_8G = 2, ACCEL_16G = 3 };
enum GyroRange  : uint8_t { GYRO_250DPS = 0, GYRO_500DPS = 1, GYRO_1000DPS = 2, GYRO_2000DPS = 3 };
enum IMUReadMode : uint8_t { READ_ALL = 0, READ_GYRO = 1, READ_ACCEL = 2 };


static const uint8_t RANGE_SHIFT = 3;  // AFS_SEL / FS_SEL live in bits 4:3 of their registers

static const float ACCEL_LSB_PER_G[4]  = {16384.0f, 8192.0f, 4096.0f, 2048.0f};
static const float GYRO_LSB_PER_DPS[4] = {131.0f, 65.5f, 32.8f, 16.4f};

// ---------- Temperature (fixed scaling, no range setting) ----------
// degC = raw / TEMP_LSB_PER_C + TEMP_OFFSET_C
static const float TEMP_LSB_PER_C = 340.0f;
static const float TEMP_OFFSET_C  = 36.53f;

// ---------- Gyro calibration ----------
static const uint16_t GYRO_CAL_SAMPLES  = 500;
static const uint8_t  GYRO_CAL_DELAY_MS = 2;  // 500 samples * 2 ms = ~1 s, sensor must be still

// ---------- Data structures ----------
 struct IMUSensor {
  uint8_t     chip_address;
  AccelRange  accel_range;
  GyroRange   gyro_range;
  IMUReadMode read_mode;    
  float accel_lsb_per_g;                         // filled in by MPUConfig from the lookup table
  float gyro_lsb_per_dps;                        // filled in by MPUConfig from the lookup table
  float gyro_bias_x, gyro_bias_y, gyro_bias_z;   // deg/s, filled in by calibrateGyro
  float axg, ayg, azg;                           // g
  float gxd, gyd, gzd;                           // deg/s, bias-corrected
  float temp_c;                                  // degC
};

struct IMURaw {
  int16_t ax, ay, az, t, gx, gy, gz;
};

// IMUSensor MPU6050_1 = {0x68, ACCEL_2G, GYRO_2000DPS, READ_GYRO};
// IMUSensor MPU6050_2 = {0x68, ACCEL_2G, GYRO_2000DPS, READ_GYRO};
IMUSensor MPU6050_3 = {0x68, ACCEL_2G, GYRO_2000DPS, READ_ACCEL};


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

// --- 1e. Controller gains
const float KP = 35.0f;              // V/rad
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


// --- 1h. Logging -----------------------------------------------------
const uint32_t LOG_DECIM = 6;       // print every Nth control tick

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
};

enum class SysState  { DISABLED, CLOSED_LOOP, FAULT };
enum class RefSource { MANUAL, TRAJECTORY, FALL_RESPONSE };   // last two are stubs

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
  bool  gammaPending = false;        // new: gamma move queued, waiting for theta to finish
} manual;

TrapezoidMove thetaMove, gammaMove;

uint32_t tLastUs = 0, tickCount = 0, overruns = 0;
bool     logEnabled = false;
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
void  setThetaSpeedLimit(float vmax);           // [DONE]
void  setGammaSpeedLimit(float vmax);           // [DONE]
void  holdPosition();                           // [DONE] freeze at current refs
void  zeroAxes();                               // [DONE] current pose becomes alpha = beta = 0

// --- MPU6050 ---
void MPUConfig(IMUSensor* sensor, TwoWire* wire);
bool calibrateGyro(IMUSensor* sensor, TwoWire* wire, uint16_t samples);
bool readSensor(IMUSensor* sensor, TwoWire* wire);

// --- Control tick pieces ---
void  controlTick();                            // [DONE] runs every TS_US
void  readAxes();                               // [DONE]
void  updateReference();                        // [DONE] dispatch on refSource
void  manualReferenceStep(Reference& th, Reference& ga);   // [DONE] velocity-limited slew
void  computeFeedforward(Axis& ax);             // [DONE]
void  checkFaults();                            // [TODO] stub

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
  
  // MPUConfig(&MPU6050_1, &Wire);

  sensorB.init(&Wire1);
  Wire1.setClock(400000);
  // MPUConfig(&MPU6050_2, &Wire1);

  // MPU sensors
  Wire2.begin();  // once per bus, not per sensor
  Wire2.setClock(400000);
  MPUConfig(&MPU6050_3, &Wire2);
  delay(100);

    
  Serial.println("Calibrating gyros, keep sensors still...");
  // if (!calibrateGyro(&MPU6050_1, &Wire, GYRO_CAL_SAMPLES)) Serial.println("IMU 1 calibration failed");
  // if (!calibrateGyro(&MPU6050_2, &Wire1, GYRO_CAL_SAMPLES)) Serial.println("IMU 2 calibration failed");

  // Drivers
  // driverA.voltage_power_supply = V_SUPPLY;  driverA.voltage_limit = UQ_LIMIT; 
  driverB.voltage_power_supply = V_SUPPLY;  driverB.voltage_limit = UQ_LIMIT;
  // driverA.pwm_frequency = PWM_FREQ_HZ;  
  driverB.pwm_frequency = PWM_FREQ_HZ;
  driverA.init();  driverB.init();

  // Motors: voltage torque mode, command = Uq [V].
  // Do NOT set phase_resistance: that switches move() to current semantics
  // in newer SimpleFOC versions and would double-count back-EMF.
  // motorA.linkSensor(&sensorA);  motorA.linkDriver(&driverA); 
  motorB.linkSensor(&sensorB);  motorB.linkDriver(&driverB);
  for (BLDCMotor* m : {/*&motorA,*/&motorB}) { 
    m->controller        = MotionControlType::torque;
    m->torque_controller = TorqueControlType::voltage;
    m->voltage_limit     = UQ_LIMIT;
    m->voltage_sensor_align = ALIGN_VOLTAGE;
    m->useMonitoring(Serial);
    m->init();
  }
  // initFOC moves the rotor during alignment: keep the flywheel clear.

  // [TODO] store sensor_direction / zero_electric_angle to skip calibration

  // motorA.initFOC();
  motorB.initFOC();
  // motorA.disable();
  motorB.disable();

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
  // motorA.loopFOC();
  motorB.loopFOC();

  uint32_t now = micros();
  uint32_t lag = now - tLastUs;
  if (lag >= TS_US) {
    if (lag > 2*TS_US) overruns++;
    tLastUs += TS_US;
    if (lag > 5*TS_US) tLastUs = now;      // fell far behind: resync, don't burst
    controlTick();
  }

  // motorA.move(axisA.u);                    // zero-order hold between ticks
  motorB.move(axisB.u);

  serialPoll();
}

// ===================================================================
//  7. CONTROL TICK
// ===================================================================

void controlTick() {
  readAxes();
  // if (tickCount % IMU_DECIM == 0) readSensor(&MPU6050_1, &Wire);
  // if (tickCount % IMU_DECIM == 2) readSensor(&MPU6050_2, &Wire1);
  if (tickCount % IMU_DECIM == 4) readSensor(&MPU6050_3, &Wire2);

  checkFaults();
  supervisorUpdate();

  if (sysState == SysState::CLOSED_LOOP) {
    updateReference();
    computeFeedforward(axisA);
    computeFeedforward(axisB);
    axisA.u = axisA.pid.update(axisA.ref.pos, axisA.y, axisA.uff);
    axisB.u = axisB.pid.update(axisB.ref.pos, axisB.y, axisB.uff);
  } else {
    axisA.u = 0;  axisB.u = 0;
  }

  tickCount++;
  if (logEnabled && (tickCount % LOG_DECIM == 0)) logSample();
}

void readAxes() {
  sensorA.update();   // motorA isn't running loopFOC() anymore, so refresh it manually
  axisA.y = axisA.sign*sensorA.getAngle()/GEAR_RATIO - axisA.zeroOffset;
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
//  8. MODE CONTROL
// ===================================================================

bool enableClosedLoop() {
  manual.gammaPending = false;
  if (sysState == SysState::FAULT) { Serial.println("In FAULT: clear with 'dis' first."); return false; }
  readAxes();
  for (Axis* ax : {&axisA, &axisB}) {
    ax->pid.reset(ax->y);
    ax->u = 0;  ax->uff = 0;
  }
  // Bumpless: start from where the gimbals are now
  manual.thetaRef = manual.thetaTarget = (axisA.y + axisB.y)/2;
  manual.gammaRef = manual.gammaTarget = (axisA.y - axisB.y)/2;
  thetaMove.plan(manual.thetaRef, manual.thetaRef, 0, 0);   // start at rest, holding
  gammaMove.plan(manual.gammaRef, manual.gammaRef, 0, 0);
  refSource = RefSource::MANUAL;
  tLastUs = micros();
  // motorA.enable();  
  motorB.enable();
  sysState = SysState::CLOSED_LOOP;
  Serial.println("Closed loop ENABLED");
  return true;
}

void disableClosedLoop(const char* reason) {
  sysState = (reason && strncmp(reason, "fault", 5) == 0) ? SysState::FAULT : SysState::DISABLED;
  axisA.u = 0;  axisB.u = 0;
  // motorA.move(0);  
  motorB.move(0);
  // motorA.disable();  
  motorB.disable();
  strncpy(faultReason, reason ? reason : "", sizeof(faultReason) - 1);
  Serial.print("Closed loop DISABLED: ");  Serial.println(reason ? reason : "");
}

// ===================================================================
//  9. MANUAL COMMANDS
// ===================================================================

void commandTheta(float theta) {
  manual.thetaTarget = theta;  refSource = RefSource::MANUAL;
  thetaMove.plan(manual.thetaRef, theta, manual.thetaVmax, manual.thetaAmax);
}

void commandGamma(float gamma) {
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
void setThetaSpeedLimit(float vmax) { manual.thetaVmax = fabsf(vmax); }
void setGammaSpeedLimit(float vmax) { manual.gammaVmax = fabsf(vmax); }

void setThetaAccelLimit(float amax) { manual.thetaAmax = fabsf(amax); }
void setGammaAccelLimit(float amax) { manual.gammaAmax = fabsf(amax); }

void holdPosition() {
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
  if (!cmd) return;

  if      (!strcmp(cmd, "en"))     enableClosedLoop();
  else if (!strcmp(cmd, "dis"))    disableClosedLoop("user request");
  else if (!strcmp(cmd, "th")  && a1)  commandTheta(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "ga")  && a1)  commandGamma(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "pos") && a1 && a2) commandThetaGamma(DEG2RAD*atof(a1), DEG2RAD*atof(a2));
  else if (!strcmp(cmd, "vth") && a1)  setThetaSpeedLimit(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "vga") && a1)  setGammaSpeedLimit(DEG2RAD*atof(a1));
  else if (!strcmp(cmd, "hold"))   holdPosition();
  else if (!strcmp(cmd, "zero"))   zeroAxes();
  else if (!strcmp(cmd, "log"))    logEnabled = (a1 && !strcmp(a1, "on"));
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
  Serial.println("vth <deg/s>         theta speed limit  vga <deg/s> gamma speed limit");
  Serial.println("ath <deg/s2>        theta accel limit  aga <deg/s2> gamma accel limit");
  Serial.println("hold | zero         freeze refs | set current pose as zero (disabled only)");
  Serial.println("log on|off          CSV stream: t_ms,refA,yA,uA,refB,yB,uB,gxA,gyA,gzA,gxB,gyB,gzB,axFrame,ayFrame,azFrame (deg, V,deg/s, g)");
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
  Serial.print("  overruns="); Serial.println(overruns);
}

void logSample() {
  Serial.print(millis());                      Serial.print(',');

  Serial.print(RAD2DEG*axisA.ref.pos, 3);      Serial.print(',');
  Serial.print(RAD2DEG*axisA.y, 3);            Serial.print(',');
  Serial.print(axisA.u, 3);                    Serial.print(',');

  Serial.print(RAD2DEG*axisB.ref.pos, 3);      Serial.print(',');
  Serial.print(RAD2DEG*axisB.y, 3);            Serial.print(',');
  Serial.print(axisB.u, 3);                  Serial.print(',');
  
  // Serial.print(MPU6050_1.gxd);                 Serial.print(',');
  // Serial.print(MPU6050_1.gyd);                 Serial.print(',');
  // Serial.print(MPU6050_1.gzd);                 Serial.print(',');
  
  // Serial.print(MPU6050_2.gxd);                 Serial.print(',');
  // Serial.print(MPU6050_2.gyd);                 Serial.print(',');
  // Serial.print(MPU6050_2.gzd);                 Serial.print(',');

  Serial.print(MPU6050_3.axg);                 Serial.print(',');
  Serial.print(MPU6050_3.ayg);                 Serial.print(',');
  Serial.println(MPU6050_3.azg);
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


// ============================================================
// MPU6050 driver functions
// ============================================================

// ---------- Low-level helpers ----------
static void writeReg(TwoWire* wire, uint8_t addr, uint8_t reg, uint8_t val) {
  wire->beginTransmission(addr);
  wire->write(reg);
  wire->write(val);
  wire->endTransmission(true);
}

static int16_t read16(TwoWire* wire) {
  uint8_t hi = wire->read();  // separate statements guarantee byte order
  uint8_t lo = wire->read();
  return (int16_t)((hi << 8) | lo);
}

// Burst-reads the full block into raw counts. Returns false on any bus error.

static bool readRaw(IMUSensor* sensor, TwoWire* wire, IMURaw* raw) {
  *raw = IMURaw{};   // zero everything, so fields we don't read are 0 rather than garbage

  uint8_t startReg, len;
  switch (sensor->read_mode) {
    case READ_GYRO:  startReg = REG_GYRO_START;   len = AXIS_SET_LEN;     break;
    case READ_ACCEL: startReg = REG_ACCEL_START;  len = AXIS_SET_LEN;     break;
    default:         startReg = REG_SENSOR_START; len = SENSOR_BURST_LEN; break;
  }

  wire->beginTransmission(sensor->chip_address);
  wire->write(startReg);
  if (wire->endTransmission(false) != 0) return false;  // false = repeated start

  uint8_t got = wire->requestFrom(sensor->chip_address, len, (uint8_t)true);
  if (got != len) return false;

  switch (sensor->read_mode) {
    case READ_GYRO:
      raw->gx = read16(wire);
      raw->gy = read16(wire);
      raw->gz = read16(wire);
      break;
    case READ_ACCEL:
      raw->ax = read16(wire);
      raw->ay = read16(wire);
      raw->az = read16(wire);
      break;
    default:
      raw->ax = read16(wire);
      raw->ay = read16(wire);
      raw->az = read16(wire);
      raw->t  = read16(wire);
      raw->gx = read16(wire);
      raw->gy = read16(wire);
      raw->gz = read16(wire);
      break;
  }
  return true;
}

// ---------- Public functions ----------
// Set sensor->accel_range / gyro_range before calling; scale factors follow automatically.
void MPUConfig(IMUSensor* sensor, TwoWire* wire) {
  writeReg(wire, sensor->chip_address, REG_PWR_MGMT_1, 0x01);  // wake up
  writeReg(wire, sensor->chip_address, REG_GYRO_CONFIG,  (uint8_t)(sensor->gyro_range  << RANGE_SHIFT));
  writeReg(wire, sensor->chip_address, REG_ACCEL_CONFIG, (uint8_t)(sensor->accel_range << RANGE_SHIFT));
  writeReg(wire, sensor->chip_address, REG_CONFIG, GYRO_DLPF_CFG);
  
  sensor->gyro_lsb_per_dps = GYRO_LSB_PER_DPS[sensor->gyro_range];
  sensor->accel_lsb_per_g  = ACCEL_LSB_PER_G[sensor->accel_range];
}

// Averages gyro output while the sensor is stationary and stores it as the bias.
// Call after MPUConfig (needs the scale factor). Returns false if a read fails.
bool calibrateGyro(IMUSensor* sensor, TwoWire* wire, uint16_t samples) {
  if (sensor->read_mode == READ_ACCEL) return false;  // no gyro data to calibrate

  int32_t sx = 0, sy = 0, sz = 0;
  IMURaw raw;

  for (uint16_t i = 0; i < samples; i++) {
    if (!readRaw(sensor, wire, &raw)) return false;
    sx += raw.gx;
    sy += raw.gy;
    sz += raw.gz;
    delay(GYRO_CAL_DELAY_MS);
  }

  // Stored in deg/s so the bias stays valid if you later change the gyro range
  sensor->gyro_bias_x = ((float)sx / samples) / sensor->gyro_lsb_per_dps;
  sensor->gyro_bias_y = ((float)sy / samples) / sensor->gyro_lsb_per_dps;
  sensor->gyro_bias_z = ((float)sz / samples) / sensor->gyro_lsb_per_dps;
  return true;
}

bool readSensor(IMUSensor* sensor, TwoWire* wire) {
  IMURaw raw;
  if (!readRaw(sensor, wire, &raw)) return false;

  const bool doAccel = (sensor->read_mode != READ_GYRO);
  const bool doGyro  = (sensor->read_mode != READ_ACCEL);
  const bool doTemp  = (sensor->read_mode == READ_ALL);

  if (doAccel) {
    sensor->axg = raw.ax / sensor->accel_lsb_per_g;
    sensor->ayg = raw.ay / sensor->accel_lsb_per_g;
    sensor->azg = raw.az / sensor->accel_lsb_per_g;
  }
  if (doTemp) {
    sensor->temp_c = raw.t / TEMP_LSB_PER_C + TEMP_OFFSET_C;
  }
  if (doGyro) {
    sensor->gxd = raw.gx / sensor->gyro_lsb_per_dps - sensor->gyro_bias_x;
    sensor->gyd = raw.gy / sensor->gyro_lsb_per_dps - sensor->gyro_bias_y;
    sensor->gzd = raw.gz / sensor->gyro_lsb_per_dps - sensor->gyro_bias_z;
  }
  return true;
}
