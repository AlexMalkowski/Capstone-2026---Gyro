#include <SimpleFOC.h>

// Gimbal motor A
#define PWM_A1 37
#define PWM_A2 36
#define PWM_A3 33
#define EN_A   32
#define POLEPAIR 11

BLDCMotor motorA = BLDCMotor(POLEPAIR);
BLDCDriver3PWM driverA = BLDCDriver3PWM(PWM_A1, PWM_A2, PWM_A3, EN_A);

// AS5600: 12-bit, angle register 0x0E, 4 bits used in MSB register
MagneticSensorI2C sensorA = MagneticSensorI2C(0x36, 12, 0x0E, 4);
// sensorB: the AS5600 address is fixed at 0x36, so it must go on Wire1 (see notes)
// MagneticSensorI2C sensorB = MagneticSensorI2C(0x36, 12, 0x0E, 4);

Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motorA, cmd); }
void doTarget(char* cmd) { command.scalar(&motorA.target, cmd); }

// ---- Custom controller ----
// PIDController(P, I, D, output_ramp, limit); ramp = 0 disables ramping
PIDController custom_PID = PIDController(5.0f, 0, 0.00f, 0, 5.0f);

// Returns a voltage command (Uq), since torque_controller = voltage
float customControl(FOCMotor* motor) {
  float error = motor->target - motor->shaft_angle;   // radians
  return custom_PID(error);
  // Later: replace with your gyro/IMU-based law, e.g.
  // return Kp*error - Kd*motor->shaft_velocity + feedforward;
}

void doPID(char* cmd) { command.pid(&custom_PID, cmd); }

void setup() {
  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);

  // Sensor
  Wire.begin();
  sensorA.init(&Wire);
  Wire.setClock(1000000);          // AS5600 supports fast-mode plus (1 MHz); drop to 400000 if flaky
  motorA.linkSensor(&sensorA);

  // Driver
  driverA.voltage_power_supply = 20;
  driverA.voltage_limit = 8;
  driverA.pwm_frequency = 25000;   // Teensy 4.x handles this easily
  if (!driverA.init()) {
    Serial.println("Driver init failed!");
    while (1);
  }
  motorA.linkDriver(&driverA);

  // Control config
  motorA.torque_controller = TorqueControlType::voltage;
  motorA.controller = MotionControlType::custom;
  motorA.linkCustomMotionControl(customControl);
  motorA.voltage_limit = 8;
  motorA.voltage_sensor_align = 8;

  motorA.useMonitoring(Serial);
  motorA.monitor_downsample = 0;   // disabled initially; enable via command (e.g. A#?)
  motorA.monitor_variables = _MON_TARGET | _MON_VEL | _MON_ANGLE;

  if (!motorA.init()) {
    Serial.println("Motor init failed!");
    while (1);
  }
  

  if (!motorA.initFOC()) {
    Serial.println("FOC init failed!");
    while (1);
  }

  motorA.target = motorA.shaft_angle;  // hold current position on startup (no jump)

  command.add('T', doTarget, "target angle [rad]");
  command.add('C', doPID, "custom PID");

  Serial.println(F("Motor ready."));
  Serial.println(F("Set target with A<rad> (e.g. A1.5). Tune PID with CP/CI/CD."));
  _delay(1000);
}

void loop() {
  motorA.loopFOC();
  motorA.move();
  motorA.monitor();
  command.run();
}