#include <SimpleFOC.h>

/*Gimbal Motor A*/ 
#define PWM_A1 37
#define PWM_A2 36
#define PWM_A3 33
#define EN_A   32
#define POLEPAIR 11

BLDCMotor motorA = BLDCMotor(POLEPAIR);
BLDCDriver3PWM driverA = BLDCDriver3PWM(PWM_A1, PWM_A2, PWM_A3, EN_A);

// AS5600: 12-bit, angle register 0x0E, 4 bits used in MSB register
MagneticSensorI2C sensorA = MagneticSensorI2C(0x36, 12, 0x0E, 4);

/*Gimbal Motor B*/
#define PWM_B1 0
#define PWM_B2 1
#define PWM_B3 2
#define EN_B   3

BLDCMotor motorB = BLDCMotor(POLEPAIR);
BLDCDriver3PWM driverB = BLDCDriver3PWM(PWM_B1, PWM_B2, PWM_B3, EN_B);

// sensorB: the AS5600 address is fixed at 0x36, so it must go on Wire1 (see notes)
MagneticSensorI2C sensorB = MagneticSensorI2C(0x36, 12, 0x0E, 4);


/* Controllers*/
PIDController pidA = PIDController(5.0f, 0, 0.0f, 0, 8.0f);
//PIDController pidB = PIDController(5.0f, 0, 0.0f, 0, 8.0f);

float customControl(FOCMotor* motor) {
  //PIDController& pid = (motor == &motorB) ? pidB : pidA;   // pick this motor's PID
  PIDController& pid = pidA;
  float error = motor->target - motor->shaft_angle;
  return pid(error);
}


/*Serial Commander*/
Commander command = Commander(Serial);

void doMotorA(char* cmd)  { command.motor(&motorA, cmd); }
void doMotorB(char* cmd)  { command.motor(&motorB, cmd); }
void doTargetA(char* cmd) { command.scalar(&motorA.target, cmd); }
void doTargetB(char* cmd) { command.scalar(&motorB.target, cmd); }

/*
void doSync(char* cmd) { 
    command.scalar(&motorA.target, cmd);
    command.scalar(&motorB.target, cmd);
}
void doScissor(char* cmd) { 
  command.scalar(&motorA.target, cmd); 
  command.scalar(&motorB.target, -cmd); 
  } 
*/

void doPIDA(char* cmd)    { command.pid(&pidA, cmd); }
//void doPIDB(char* cmd)    { command.pid(&pidB, cmd); }

bool initMotorSensorPair(BLDCMotor& motor, BLDCDriver3PWM& driver,
                         MagneticSensorI2C& sensor, TwoWire& wire,
                         float (*controlFn)(FOCMotor*)) {

  // Sensor on its own bus
  sensor.init(&wire);
  wire.setClock(400000);            // set after init(); raise to 1 MHz once stable
  motor.linkSensor(&sensor);

  // Driver
  driver.voltage_power_supply = 20;
  driver.voltage_limit = 8;
  driver.pwm_frequency = 25000;
  if (!driver.init()) {
    Serial.println("Driver init failed!");
    return false;
  }
  motor.linkDriver(&driver);

  /*Control config*/
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::custom;
  motor.linkCustomMotionControl(controlFn);
  motor.voltage_limit = 8;
  motor.voltage_sensor_align = 3;

  motor.useMonitoring(Serial);
  motor.monitor_downsample = 0;
  motor.monitor_variables = _MON_TARGET | _MON_VEL | _MON_ANGLE;

  if (!motor.init())    { Serial.println("Motor init failed!"); return false; }
  if (!motor.initFOC()) { Serial.println("FOC init failed!");   return false; }

  motor.target = motor.shaft_angle;   // hold current position on startup
  return true;
}

void setup() {
  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);

  //Initialize Motor-sensor pairs
  if (!initMotorSensorPair(motorA, driverA, sensorA, Wire,  customControl)) while (1);
  if (!initMotorSensorPair(motorB, driverB, sensorB, Wire1, customControl)) while (1);

  // Set up serial commands
  command.add('A', doMotorA,  "motor A");
  command.add('B', doMotorB,  "motor B");
  command.add('T', doTargetA, "target A [rad]");
  command.add('U', doTargetB, "target B [rad]");

  // command.add('S', doSync, "Amount [rad]");
  // command.add('X', doScissor, "Amount [rad]");

  command.add('C', doPIDA,    "PID A");
  //command.add('D', doPIDB,    "PID B");

  Serial.println(F("Motor ready."));
  Serial.println(F("Set target with T<rad> (e.g. T1.5). Tune PID with CP/CI/CD."));
  _delay(1000);
}

void loop() {
  motorA.loopFOC();
  motorB.loopFOC();
  motorA.move();
  motorB.move();
  command.run();
}