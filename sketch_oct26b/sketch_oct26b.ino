// /*
//   TWO-WHEEL SELF-BALANCING ROBOT
//   ESP8266 NodeMCU + MPU6050 DMP + L298N

//   MPU6050:
//     SDA -> D2 (GPIO4)
//     SCL -> D1 (GPIO5)
//     VCC -> 3.3V (verify your module specification)
//     GND -> GND

//   L298N:
//     ENA -> D5 (GPIO14) -> Right motor PWM
//     ENB -> D6 (GPIO12) -> Left motor PWM

//     IN1 -> D3 (GPIO0)  -> Right motor direction
//     IN2 -> D4 (GPIO2)  -> Right motor direction
//     IN3 -> D7 (GPIO13) -> Left motor direction
//     IN4 -> D8 (GPIO15) -> Left motor direction

//     Right motor -> OUT1 and OUT2
//     Left motor  -> OUT3 and OUT4

//   IMPORTANT:
//     D3, D4 and D8 are ESP8266 boot-configuration pins.
//     They can prevent startup if their electrical states are incorrect.

//     Test motor direction with the wheels raised before floor testing.
// */

// // =====================================================
// // LIBRARIES
// // =====================================================

// #include <Wire.h>
// #include "I2Cdev.h"
// #include "MPU6050_6Axis_MotionApps20.h"
// #include <math.h>

// // =====================================================
// // MPU6050 VARIABLES
// // =====================================================

// MPU6050 mpu;

// bool dmpReady = false;
// bool angleCalibrated = false;
// bool safetyFault = false;

// uint8_t devStatus = 0;
// uint16_t packetSize = 0;
// uint16_t fifoCount = 0;

// uint8_t fifoBuffer[64];

// Quaternion q;
// VectorFloat gravity;
// float ypr[3];

// // =====================================================
// // MOTOR PIN CONFIGURATION
// // =====================================================

// // Motor PWM pins
// const uint8_t RIGHT_PWM = D5;
// const uint8_t LEFT_PWM  = D6;

// // Right motor direction pins
// const uint8_t RIGHT_IN1 = D3;
// const uint8_t RIGHT_IN2 = D4;

// // Left motor direction pins
// const uint8_t LEFT_IN1 = D7;
// const uint8_t LEFT_IN2 = D8;

// // =====================================================
// // MOTOR DIRECTION CONFIGURATION
// // =====================================================

// // Set to -1 if an individual motor runs in the wrong
// // direction during a separate motor-direction test.
// const int RIGHT_MOTOR_DIRECTION = 1;
// const int LEFT_MOTOR_DIRECTION  = 1;

// // Reverse the balancing response only if testing proves
// // that the controller consistently corrects in reverse.
// const int BALANCE_DIRECTION = 1;

// // =====================================================
// // PID CONTROLLER SETTINGS
// // =====================================================

// // Initial tuning values. These require real-world tuning.
// float Kp = 25.0;
// float Ki = 0.0;
// float Kd = 1.0;

// // Desired upright angle after startup calibration.
// float targetAngle = 0.0;

// // =====================================================
// // CONTROL LOOP SETTINGS
// // =====================================================

// // Target control-loop interval: 10 ms = approximately 100 Hz.
// const unsigned long CONTROL_INTERVAL_US = 10000;

// // Stop if valid sensor data is unavailable for this long.
// const unsigned long SENSOR_TIMEOUT_MS = 150;

// // Stop if the robot tilts beyond this angle.
// const float MAX_TILT_ANGLE = 60.0;

// // Angle low-pass filter.
// // Higher values respond faster but may pass more noise.
// const float FILTER_ALPHA = 0.40;

// // Derivative low-pass filter.
// const float DERIVATIVE_FILTER_ALPHA = 0.25;

// // PID integral limit.
// const float INTEGRAL_LIMIT = 50.0;

// // ESP8266 PWM range.
// const int PWM_MAX = 255;

// // PWM minimum compensation.
// // Start at zero and increase only after testing shows
// // that the motors fail to move at low PWM commands.
// const int MOTOR_MIN_PWM = 0;

// // Ignore tiny motor commands to prevent unnecessary jitter.
// // Set to zero initially; adjust only after observing the motors.
// const int MOTOR_OUTPUT_DEADBAND = 0;

// // PWM frequency in Hz.
// const int MOTOR_PWM_FREQUENCY = 1000;

// // =====================================================
// // CALIBRATION VARIABLES
// // =====================================================

// const int CALIBRATION_SAMPLES = 300;

// float angleOffset = 0.0;
// float filteredAngle = 0.0;

// bool filterInitialized = false;

// // =====================================================
// // PID VARIABLES
// // =====================================================

// float error = 0.0;
// float previousError = 0.0;

// float integral = 0.0;

// float rawDerivative = 0.0;
// float derivative = 0.0;

// float pidOutput = 0.0;

// unsigned long previousControlTime = 0;
// unsigned long lastValidSensorTime = 0;
// unsigned long lastDebugTime = 0;

// // =====================================================
// // MOTOR STOP FUNCTION
// // =====================================================

// void stopMotors() {
//   analogWrite(RIGHT_PWM, 0);
//   analogWrite(LEFT_PWM, 0);

//   digitalWrite(RIGHT_IN1, LOW);
//   digitalWrite(RIGHT_IN2, LOW);

//   digitalWrite(LEFT_IN1, LOW);
//   digitalWrite(LEFT_IN2, LOW);
// }

// // =====================================================
// // CONTROL ONE MOTOR
// // =====================================================

// void setOneMotor(
//   int command,
//   uint8_t in1,
//   uint8_t in2,
//   uint8_t pwmPin,
//   int directionMultiplier
// ) {
//   command *= directionMultiplier;

//   command = constrain(command, -PWM_MAX, PWM_MAX);

//   // Stop for zero or very small commands.
//   if (abs(command) <= MOTOR_OUTPUT_DEADBAND) {
//     digitalWrite(in1, LOW);
//     digitalWrite(in2, LOW);
//     analogWrite(pwmPin, 0);
//     return;
//   }

//   // Set motor direction.
//   if (command > 0) {
//     digitalWrite(in1, HIGH);
//     digitalWrite(in2, LOW);
//   } else {
//     digitalWrite(in1, LOW);
//     digitalWrite(in2, HIGH);
//   }

//   // Convert signed command to PWM magnitude.
//   int pwmValue = abs(command);

//   // Optional compensation for motor dead zone.
//   if (MOTOR_MIN_PWM > 0) {
//     pwmValue = max(pwmValue, MOTOR_MIN_PWM);
//   }

//   pwmValue = constrain(pwmValue, 0, PWM_MAX);

//   analogWrite(pwmPin, pwmValue);
// }

// // =====================================================
// // DRIVE BOTH MOTORS
// // =====================================================

// void driveMotors(int command) {
//   command = constrain(command, -PWM_MAX, PWM_MAX);

//   setOneMotor(
//     command,
//     RIGHT_IN1,
//     RIGHT_IN2,
//     RIGHT_PWM,
//     RIGHT_MOTOR_DIRECTION
//   );

//   setOneMotor(
//     command,
//     LEFT_IN1,
//     LEFT_IN2,
//     LEFT_PWM,
//     LEFT_MOTOR_DIRECTION
//   );
// }

// // =====================================================
// // READ MPU6050 DMP PITCH
// // =====================================================

// bool readDMP(float &pitchDegrees) {
//   if (!dmpReady) {
//     return false;
//   }

//   fifoCount = mpu.getFIFOCount();

//   // Recover if the FIFO overflows.
//   if (fifoCount >= 1024) {
//     mpu.resetFIFO();
//     return false;
//   }

//   // Wait until at least one complete packet is available.
//   if (fifoCount < packetSize) {
//     return false;
//   }

//   // Discard old packets and retain the newest available one.
//   while (fifoCount >= packetSize * 2) {
//     mpu.getFIFOBytes(fifoBuffer, packetSize);
//     fifoCount -= packetSize;
//   }

//   // Read one complete DMP packet.
//   mpu.getFIFOBytes(fifoBuffer, packetSize);

//   mpu.dmpGetQuaternion(&q, fifoBuffer);
//   mpu.dmpGetGravity(&gravity, &q);
//   mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

//   // DMP pitch is returned in radians.
//   pitchDegrees = ypr[1] * 180.0f / PI;

//   return true;
// }

// // =====================================================
// // STARTUP ANGLE CALIBRATION
// // =====================================================

// void calibrateAngle() {
//   Serial.println();
//   Serial.println("Hold the robot upright and keep it still.");
//   Serial.println("Starting angle calibration...");

//   delay(1500);

//   mpu.resetFIFO();

//   float pitchSum = 0.0f;
//   int samples = 0;

//   unsigned long lastPacketTime = millis();

//   while (samples < CALIBRATION_SAMPLES) {
//     float rawPitch = 0.0f;

//     if (readDMP(rawPitch)) {
//       pitchSum += rawPitch;
//       samples++;

//       lastPacketTime = millis();
//     }

//     // Stop calibration if the IMU stops providing data.
//     if (millis() - lastPacketTime > 2000) {
//       Serial.println(
//         "ERROR: No MPU6050 data during calibration."
//       );

//       safetyFault = true;
//       stopMotors();
//       return;
//     }

//     delay(1);
//   }

//   angleOffset = pitchSum / CALIBRATION_SAMPLES;

//   filteredAngle = 0.0f;
//   filterInitialized = true;
//   angleCalibrated = true;

//   lastValidSensorTime = millis();

//   // Reset controller state after calibration.
//   error = 0.0f;
//   previousError = 0.0f;
//   integral = 0.0f;
//   rawDerivative = 0.0f;
//   derivative = 0.0f;
//   pidOutput = 0.0f;

//   Serial.print("Calibration offset: ");
//   Serial.println(angleOffset, 3);

//   Serial.println("Calibration complete.");
// }

// // =====================================================
// // SETUP
// // =====================================================

// void setup() {
//   Serial.begin(115200);
//   delay(300);

//   // Configure motor pins.
//   pinMode(RIGHT_PWM, OUTPUT);
//   pinMode(LEFT_PWM, OUTPUT);

//   pinMode(RIGHT_IN1, OUTPUT);
//   pinMode(RIGHT_IN2, OUTPUT);

//   pinMode(LEFT_IN1, OUTPUT);
//   pinMode(LEFT_IN2, OUTPUT);

//   // Ensure the motors remain stopped during startup.
//   stopMotors();

//   // Configure ESP8266 PWM.
//   analogWriteRange(PWM_MAX);
//   analogWriteFreq(MOTOR_PWM_FREQUENCY);

//   // Initialize I2C: SDA = D2, SCL = D1.
//   Wire.begin(D2, D1);
//   Wire.setClock(400000);

//   delay(500);

//   Serial.println();
//   Serial.println("================================");
//   Serial.println(" TWO-WHEEL SELF-BALANCING ROBOT");
//   Serial.println(" ESP8266 + MPU6050 DMP + L298N");
//   Serial.println("================================");

//   // Initialize MPU6050.
//   Serial.println("Connecting to MPU6050...");

//   mpu.initialize();

//   if (!mpu.testConnection()) {
//     Serial.println("ERROR: MPU6050 connection failed.");

//     safetyFault = true;
//     stopMotors();

//     while (true) {
//       delay(1000);
//     }
//   }

//   Serial.println("MPU6050 connected.");

//   // Initialize the DMP.
//   devStatus = mpu.dmpInitialize();

//   // These are sensor-specific starting offsets.
//   // Recalibrate if necessary for your actual MPU6050.
//   mpu.setXGyroOffset(220);
//   mpu.setYGyroOffset(76);
//   mpu.setZGyroOffset(-85);
//   mpu.setZAccelOffset(1788);

//   if (devStatus != 0) {
//     Serial.print("ERROR: DMP initialization failed. Code: ");
//     Serial.println(devStatus);

//     safetyFault = true;
//     stopMotors();

//     while (true) {
//       delay(1000);
//     }
//   }

//   mpu.setDMPEnabled(true);

//   packetSize = mpu.dmpGetFIFOPacketSize();

//   if (packetSize == 0 || packetSize > sizeof(fifoBuffer)) {
//     Serial.println("ERROR: Invalid DMP packet size.");

//     safetyFault = true;
//     stopMotors();

//     while (true) {
//       delay(1000);
//     }
//   }

//   dmpReady = true;

//   // Calibrate the upright reference angle.
//   calibrateAngle();

//   if (safetyFault || !angleCalibrated) {
//     stopMotors();

//     while (true) {
//       delay(1000);
//     }
//   }

//   previousControlTime = micros();
//   lastValidSensorTime = millis();

//   Serial.println();
//   Serial.println("Robot controller initialized.");
//   Serial.println("Keep the robot supported for initial tests.");
//   Serial.println(
//     "Serial output: Angle, Error, PID, PWM"
//   );
//   Serial.println();
// }

// // =====================================================
// // MAIN CONTROL LOOP
// // =====================================================

// void loop() {
//   // A safety fault permanently stops the motors
//   // until the robot is restarted.
//   if (safetyFault) {
//     stopMotors();
//     delay(10);
//     return;
//   }

//   // -----------------------------------------------
//   // 1. Read sensor data
//   // -----------------------------------------------

//   float rawPitch = 0.0f;

//   if (readDMP(rawPitch)) {
//     lastValidSensorTime = millis();

//     float correctedAngle = rawPitch - angleOffset;

//     // Low-pass filter the measured pitch.
//     if (!filterInitialized) {
//       filteredAngle = correctedAngle;
//       filterInitialized = true;
//     } else {
//       filteredAngle += FILTER_ALPHA *
//                        (correctedAngle - filteredAngle);
//     }
//   }

//   // -----------------------------------------------
//   // 2. Sensor timeout protection
//   // -----------------------------------------------

//   if (millis() - lastValidSensorTime >
//       SENSOR_TIMEOUT_MS) {

//     Serial.println(
//       "SAFETY STOP: MPU6050 data timeout."
//     );

//     stopMotors();
//     safetyFault = true;
//     return;
//   }

//   // -----------------------------------------------
//   // 3. Run controller at approximately 100 Hz
//   // -----------------------------------------------

//   unsigned long now = micros();

//   if ((unsigned long)(now - previousControlTime) <
//       CONTROL_INTERVAL_US) {
//     return;
//   }

//   float dt =
//     (now - previousControlTime) / 1000000.0f;

//   previousControlTime = now;

//   // Reject abnormal loop timing.
//   if (dt <= 0.0f || dt > 0.05f) {
//     integral = 0.0f;
//     previousError = targetAngle - filteredAngle;
//     derivative = 0.0f;
//     return;
//   }

//   // -----------------------------------------------
//   // 4. Excessive-tilt safety cutoff
//   // -----------------------------------------------

//   if (fabsf(filteredAngle) > MAX_TILT_ANGLE) {
//     Serial.println(
//       "SAFETY STOP: Excessive tilt."
//     );

//     stopMotors();
//     safetyFault = true;
//     return;
//   }

//   // -----------------------------------------------
//   // 5. Calculate PID error
//   // -----------------------------------------------

//   error = targetAngle - filteredAngle;

//   // -----------------------------------------------
//   // 6. Integral term
//   // -----------------------------------------------

//   integral += error * dt;

//   integral = constrain(
//     integral,
//     -INTEGRAL_LIMIT,
//     INTEGRAL_LIMIT
//   );

//   // -----------------------------------------------
//   // 7. Filtered derivative term
//   // -----------------------------------------------

//   rawDerivative = (error - previousError) / dt;

//   derivative += DERIVATIVE_FILTER_ALPHA *
//                 (rawDerivative - derivative);

//   previousError = error;

//   // -----------------------------------------------
//   // 8. Calculate PID output
//   // -----------------------------------------------

//   pidOutput = (Kp * error)
//             + (Ki * integral)
//             + (Kd * derivative);

//   // Apply the selected balance direction.
//   pidOutput *= BALANCE_DIRECTION;

//   int motorCommand = (int)roundf(pidOutput);

//   motorCommand = constrain(
//     motorCommand,
//     -PWM_MAX,
//     PWM_MAX
//   );

//   // -----------------------------------------------
//   // 9. Drive motors
//   // -----------------------------------------------

//   driveMotors(motorCommand);

//   // -----------------------------------------------
//   // 10. Serial debugging output
//   // -----------------------------------------------

//   if (millis() - lastDebugTime >= 50) {
//     lastDebugTime = millis();

//     Serial.print("Angle: ");
//     Serial.print(filteredAngle, 2);

//     Serial.print("\tError: ");
//     Serial.print(error, 2);

//     Serial.print("\tDerivative: ");
//     Serial.print(derivative, 2);

//     Serial.print("\tPID: ");
//     Serial.print(pidOutput, 2);

//     Serial.print("\tPWM: ");
//     Serial.println(motorCommand);
//   }
// }


/*
  ESP8266 NodeMCU + MPU6050 + L298N
  Self-Balancing Robot — Responsive PID Controller

  MPU6050:
    SDA -> D2
    SCL -> D1
    VCC -> 3.3V
    GND -> GND

  L298N:
    ENA -> D5 (Right motor PWM)
    ENB -> D6 (Left motor PWM)

    IN1 -> D3
    IN2 -> D4
    IN3 -> D7
    IN4 -> D8

    Right motor -> OUT1 / OUT2
    Left motor  -> OUT3 / OUT4

  WARNING:
  D3, D4 and D8 are ESP8266 boot-configuration pins.
  This wiring can affect startup reliability.
*/

#include <Wire.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <math.h>

// ====================================================
// MPU6050
// ====================================================

MPU6050 mpu;

uint8_t devStatus = 0;
uint16_t packetSize = 0;
uint16_t fifoCount = 0;

uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];

bool dmpReady = false;

// ====================================================
// MOTOR PINS — YOUR CURRENT WIRING
// ====================================================

const uint8_t RIGHT_PWM = D5;  // ENA
const uint8_t LEFT_PWM  = D6;  // ENB

const uint8_t RIGHT_IN1 = D3;  // IN1
const uint8_t RIGHT_IN2 = D4;  // IN2

const uint8_t LEFT_IN1 = D7;   // IN3
const uint8_t LEFT_IN2 = D8;   // IN4

// ====================================================
// MOTOR DIRECTIONS
// ====================================================

// Reverse an individual motor by changing its multiplier
// to -1, after testing with the robot safely supported.

const int RIGHT_MOTOR_DIRECTION = 1;
const int LEFT_MOTOR_DIRECTION  = 1;

// Reverse the overall balancing correction only if
// the wheels are verified to correct in the wrong direction.
const int BALANCE_DIRECTION = 1;

// ====================================================
// PID SETTINGS
// ====================================================

// More responsive initial tuning values.
// These are starting values, not guaranteed final values.

float Kp = 25.0;
float Ki = 0.0;
float Kd = 1.0;

const float TARGET_ANGLE = 0.0;

// Control loop: approximately 100 Hz
const unsigned long CONTROL_INTERVAL_US = 10000;

// ====================================================
// SAFETY
// ====================================================

// Stop if angle exceeds +50 or -50 degrees.
const float MAX_TILT_ANGLE = 50.0;

// Stop if valid sensor data is lost.
const unsigned long SENSOR_TIMEOUT_MS = 150;

// ====================================================
// FILTERING
// ====================================================

// Higher alpha gives faster response but more noise.
// Start here; increase only if the angle remains too delayed.

const float FILTER_ALPHA = 0.40;

// ====================================================
// PWM / MOTOR RESPONSE
// ====================================================

const int PWM_MAX = 255;

// Minimum useful motor PWM.
// This value is hardware-dependent; adjust after testing.
const int MOTOR_MIN_PWM = 65;

// Ignore extremely small PID outputs to prevent
// motor buzzing due to tiny sensor fluctuations.
const int MOTOR_OUTPUT_DEADBAND = 12;

// Integral protection
const float INTEGRAL_LIMIT = 30.0;

// ====================================================
// CALIBRATION
// ====================================================

const int CALIBRATION_SAMPLES = 300;

float angleOffset = 0.0;
float filteredAngle = 0.0;

bool filterInitialized = false;
bool angleCalibrated = false;

// ====================================================
// PID VARIABLES
// ====================================================

float error = 0.0;
float previousError = 0.0;

float integral = 0.0;
float derivative = 0.0;
float pidOutput = 0.0;

unsigned long previousControlTime = 0;
unsigned long lastValidSensorTime = 0;
unsigned long lastDebugTime = 0;

bool safetyFault = false;

// ====================================================
// STOP MOTORS
// ====================================================

void stopMotors() {
  analogWrite(RIGHT_PWM, 0);
  analogWrite(LEFT_PWM, 0);

  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, LOW);

  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, LOW);
}

// ====================================================
// INDIVIDUAL MOTOR CONTROL
// ====================================================

void setOneMotor(
  int command,
  uint8_t in1,
  uint8_t in2,
  uint8_t pwmPin,
  int directionMultiplier
) {
  command *= directionMultiplier;

  command = constrain(command, -PWM_MAX, PWM_MAX);

  // Suppress tiny commands that cannot reliably
  // move the motor and may cause buzzing.
  if (abs(command) <= MOTOR_OUTPUT_DEADBAND) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, 0);
    return;
  }

  // Set motor direction.
  if (command > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }

  int pwmValue = abs(command);

  // Compensate for motor friction / starting threshold.
  // For example, a command of 25 becomes PWM 65.
  if (pwmValue < MOTOR_MIN_PWM) {
    pwmValue = MOTOR_MIN_PWM;
  }

  pwmValue = constrain(pwmValue, 0, PWM_MAX);

  analogWrite(pwmPin, pwmValue);
}

// ====================================================
// DRIVE BOTH MOTORS
// ====================================================

void driveMotors(int command) {
  command = constrain(command, -PWM_MAX, PWM_MAX);

  setOneMotor(
    command,
    RIGHT_IN1,
    RIGHT_IN2,
    RIGHT_PWM,
    RIGHT_MOTOR_DIRECTION
  );

  setOneMotor(
    command,
    LEFT_IN1,
    LEFT_IN2,
    LEFT_PWM,
    LEFT_MOTOR_DIRECTION
  );
}

// ====================================================
// READ MPU6050 DMP ANGLE
// ====================================================

bool readDMP(float &pitchDegrees) {
  if (!dmpReady) {
    return false;
  }

  fifoCount = mpu.getFIFOCount();

  // Recover from FIFO overflow.
  if (fifoCount >= 1024) {
    mpu.resetFIFO();
    return false;
  }

  if (fifoCount < packetSize) {
    return false;
  }

  // Discard older packets if several accumulated.
  while (fifoCount >= packetSize * 2) {
    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;
  }

  mpu.getFIFOBytes(fifoBuffer, packetSize);

  mpu.dmpGetQuaternion(&q, fifoBuffer);
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

  pitchDegrees = ypr[1] * 180.0 / M_PI;

  return true;
}

// ====================================================
// CALIBRATE UPRIGHT POSITION AS ZERO
// ====================================================

void calibrateAngle() {
  Serial.println();
  Serial.println("Hold robot in its intended upright position.");
  Serial.println("Keep it completely still during calibration.");

  delay(1500);
  mpu.resetFIFO();

  float pitchSum = 0.0;
  int samples = 0;

  unsigned long lastPacketTime = millis();

  while (samples < CALIBRATION_SAMPLES) {
    float rawPitch;

    if (readDMP(rawPitch)) {
      pitchSum += rawPitch;
      samples++;

      lastPacketTime = millis();
    }

    if (millis() - lastPacketTime > 2000) {
      Serial.println("ERROR: MPU6050 calibration timeout.");

      safetyFault = true;
      stopMotors();
      return;
    }

    delay(1);
  }

  angleOffset = pitchSum / CALIBRATION_SAMPLES;

  filteredAngle = 0.0;
  filterInitialized = true;
  angleCalibrated = true;

  lastValidSensorTime = millis();

  Serial.print("Zero reference offset: ");
  Serial.println(angleOffset, 3);

  Serial.println("Calibration complete.");
}

// ====================================================
// SETUP
// ====================================================

void setup() {
  Serial.begin(115200);
  delay(300);

  // Configure motor outputs.
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);

  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);

  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);

  stopMotors();

  // PWM range: 0 to 255.
  analogWriteRange(PWM_MAX);

  // PWM frequency: 10 kHz.
  analogWriteFreq(10000);

  // MPU6050 I2C.
  Wire.begin(D2, D1);
  Wire.setClock(400000);

  delay(500);

  Serial.println();
  Serial.println("Responsive Self-Balancing Robot");
  Serial.println("Connecting to MPU6050...");

  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("ERROR: MPU6050 connection failed.");

    safetyFault = true;
    stopMotors();

    while (true) {
      delay(1000);
    }
  }

  Serial.println("MPU6050 connected.");

  devStatus = mpu.dmpInitialize();

  // Existing example offsets.
  // They may need sensor-specific calibration.
  mpu.setXGyroOffset(220);
  mpu.setYGyroOffset(76);
  mpu.setZGyroOffset(-85);
  mpu.setZAccelOffset(1788);

  if (devStatus != 0) {
    Serial.print("DMP initialization failed: ");
    Serial.println(devStatus);

    safetyFault = true;
    stopMotors();

    while (true) {
      delay(1000);
    }
  }

  mpu.setDMPEnabled(true);

  packetSize = mpu.dmpGetFIFOPacketSize();

  if (packetSize == 0 || packetSize > sizeof(fifoBuffer)) {
    Serial.println("ERROR: Invalid DMP packet size.");

    safetyFault = true;
    stopMotors();

    while (true) {
      delay(1000);
    }
  }

  dmpReady = true;

  calibrateAngle();

  if (safetyFault || !angleCalibrated) {
    stopMotors();

    while (true) {
      delay(1000);
    }
  }

  previousControlTime = micros();
  lastValidSensorTime = millis();

  Serial.println();
  Serial.println("Controller ready.");
  Serial.println("Safety cutoff: +/-50 degrees");
  Serial.println("Target angle: 0 degrees");
  Serial.println("Output: Angle, Error, PID, PWM");
  Serial.println();
}

// ====================================================
// MAIN CONTROL LOOP
// ====================================================

void loop() {
  if (safetyFault) {
    stopMotors();
    delay(10);
    return;
  }

  // --------------------------------------------------
  // Read the sensor as frequently as the DMP provides
  // fresh packets.
  // --------------------------------------------------

  float rawPitch;

  if (readDMP(rawPitch)) {
    lastValidSensorTime = millis();

    float correctedAngle = rawPitch - angleOffset;

    // Low-pass filtering.
    if (!filterInitialized) {
      filteredAngle = correctedAngle;
      filterInitialized = true;
    } else {
      filteredAngle += FILTER_ALPHA *
                       (correctedAngle - filteredAngle);
    }
  }

  // --------------------------------------------------
  // Sensor timeout protection.
  // --------------------------------------------------

  if (millis() - lastValidSensorTime > SENSOR_TIMEOUT_MS) {
    Serial.println("SAFETY STOP: MPU6050 data timeout.");

    stopMotors();
    safetyFault = true;
    return;
  }

  // --------------------------------------------------
  // Run the PID controller at approximately 100 Hz.
  // --------------------------------------------------

  unsigned long now = micros();

  if ((unsigned long)(now - previousControlTime) <
      CONTROL_INTERVAL_US) {
    return;
  }

  float dt = (now - previousControlTime) / 1000000.0;

  previousControlTime = now;

  if (dt <= 0.0 || dt > 0.05) {
    integral = 0.0;
    previousError = 0.0;
    return;
  }

  // --------------------------------------------------
  // Safety cutoff: +/-50 degrees.
  // --------------------------------------------------

  if (fabsf(filteredAngle) > MAX_TILT_ANGLE) {
    Serial.println("SAFETY STOP: Excessive tilt.");

    stopMotors();
    safetyFault = true;
    return;
  }

  // --------------------------------------------------
  // PID calculation.
  //
  // Any measurable angle error can produce a correction.
  // There is no 5-degree or 10-degree activation threshold.
  // --------------------------------------------------

  error = TARGET_ANGLE - filteredAngle;

  integral += error * dt;

  integral = constrain(
    integral,
    -INTEGRAL_LIMIT,
    INTEGRAL_LIMIT
  );

  derivative = (error - previousError) / dt;

  previousError = error;

  pidOutput = (Kp * error)
            + (Ki * integral)
            + (Kd * derivative);

  pidOutput *= BALANCE_DIRECTION;

  int motorCommand = (int)roundf(pidOutput);

  motorCommand = constrain(
    motorCommand,
    -PWM_MAX,
    PWM_MAX
  );

  // Apply correction to both motors.
  driveMotors(motorCommand);

  // --------------------------------------------------
  // SERIAL MONITOR DEBUGGING
  // --------------------------------------------------

  if (millis() - lastDebugTime >= 50) {
    last DebugTime = millis();

    Serial.print("Angle:");
    Serial.print(filteredAngle, 2);

    Serial.print("\tError:");
    Serial.print(error, 2);

    Serial.print("\tPID:");
    Serial.print(pidOutput, 2);

    Serial.print("\tPWM:");
    Serial.println(motorCommand);
  }
}