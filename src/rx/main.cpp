#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <math.h>

#define NRF_CE_PIN   PA4
#define NRF_CSN_PIN  PB10

#define MPU_SCL_PIN  PB6
#define MPU_SDA_PIN  PB7

#define L_FRONT_PWM  PA0
#define L_FRONT_IN1  PB0
#define L_FRONT_IN2  PB1

#define L_REAR_PWM   PA1
#define L_REAR_IN3   PB12
#define L_REAR_IN4   PB13

#define R_FRONT_PWM  PA2
#define R_FRONT_IN1  PB14
#define R_FRONT_IN2  PB15

#define R_REAR_PWM   PA3
#define R_REAR_IN3   PB8
#define R_REAR_IN4   PB9

constexpr int ADC_CENTER   = 2048;
constexpr int ADC_DEADZONE = 180;
constexpr uint32_t FAILSAFE_TIMEOUT_MS = 350;
constexpr uint32_t CONTROL_DT_MS       = 10;
constexpr uint32_t LOG_INTERVAL_MS     = 200;

constexpr uint8_t MPU_ADDR          = 0x68;
constexpr uint8_t MPU_REG_SMPLRT    = 0x19;
constexpr uint8_t MPU_REG_CONFIG    = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CFG  = 0x1B;
constexpr uint8_t MPU_REG_GYRO_ZOUT = 0x47;
constexpr uint8_t MPU_REG_PWR_MGMT1 = 0x6B;

constexpr float GYRO_SENS_500DPS   = 65.5f;
constexpr int   MPU_YAW_SIGN       = 1;

constexpr float PID_KP             = 3.2f;
constexpr float PID_KI             = 0.4f;
constexpr float PID_KD             = 0.15f;
constexpr float PID_INTEGRAL_LIMIT = 40.0f;
constexpr float MAX_PID_CORRECTION = 80.0f;

constexpr float MAX_TURN_RATE_DPS  = 180.0f;
constexpr float K_TURN_RATE        = 0.35f;
constexpr float GYRO_LPF_ALPHA     = 0.35f;

constexpr uint8_t SPEED_LEVELS[3]  = {50, 75, 100};

struct __attribute__((packed)) TxCommand_t {
  uint16_t joy1_x;
  uint16_t joy1_y;
  uint16_t joy2_x;
  uint16_t joy2_y;
  uint8_t  buttons;
};

struct __attribute__((packed)) RxTelemetry_t {
  uint8_t  battery_pct;
  uint8_t  speed_pct;
  uint16_t uptime_sec;
  uint8_t  status;
  int16_t  yaw_deg10;
};

RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);
const uint8_t rfAddress[6] = "CAR01";

TxCommand_t rxCmd = {ADC_CENTER, ADC_CENTER, ADC_CENTER, ADC_CENTER, 0};
RxTelemetry_t txTelem = {85, 0, 0, 0, 0};

uint32_t lastRxMs      = 0;
uint32_t lastControlMs = 0;
uint32_t lastLogMs     = 0;
uint8_t currentSpeedPct = 0;
uint8_t speedLevelIdx   = 1;

bool rfOk             = false;
bool mpuReady         = false;
bool mpuAssistEnabled = true;
bool prevJoy1Btn      = false;
bool prevJoy2Btn      = false;
bool motorsStopped    = true;

float gyroZBias    = 0.0f;
float gyroZDpsFilt = 0.0f;
float yawDeg       = 0.0f;
float targetYawDeg = 0.0f;
float yawIntegral  = 0.0f;

float clampf(float val, float lo, float hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

void resetPidState() {
  targetYawDeg = yawDeg;
  yawIntegral  = 0.0f;
}

void mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadGyroZRaw(int16_t &rawGz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_GYRO_ZOUT);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2) < 2) {
    return false;
  }

  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  rawGz = (int16_t)((hi << 8) | lo);
  return true;
}

void mpuInit() {
  Wire.setSDA(MPU_SDA_PIN);
  Wire.setSCL(MPU_SCL_PIN);
  Wire.begin();
  Wire.setClock(400000);

  mpuWriteReg(MPU_REG_PWR_MGMT1, 0x01);
  delay(50);
  mpuWriteReg(MPU_REG_SMPLRT, 0x04);
  mpuWriteReg(MPU_REG_CONFIG, 0x03);
  mpuWriteReg(MPU_REG_GYRO_CFG, 0x08);
}

void mpuCalibrateGyroZ() {
  constexpr int CALIB_SAMPLES = 500;
  int32_t sum = 0;
  int validCount = 0;

  for (int i = 0; i < CALIB_SAMPLES; ++i) {
    int16_t rawGz = 0;
    if (mpuReadGyroZRaw(rawGz)) {
      sum += rawGz;
      validCount++;
    }
    delay(2);
  }

  if (validCount > 0) {
    gyroZBias = (float)sum / (float)validCount;
    mpuReady = true;
    Serial.print("MPU6050 calibrated, gyroZBias = ");
    Serial.println(gyroZBias);
  } else {
    mpuReady = false;
    mpuAssistEnabled = false;
    Serial.println("MPU6050 not detected, assist disabled");
  }

  yawDeg       = 0.0f;
  targetYawDeg = 0.0f;
  gyroZDpsFilt = 0.0f;
}

void mpuUpdateYaw(float dtSec) {
  int16_t rawGz = 0;
  if (!mpuReadGyroZRaw(rawGz)) {
    return;
  }

  float gyroZDps = ((float)rawGz - gyroZBias) / GYRO_SENS_500DPS;
  gyroZDps *= (float)MPU_YAW_SIGN;

  if (gyroZDps > -0.4f && gyroZDps < 0.4f) {
    gyroZDps = 0.0f;
  }

  gyroZDpsFilt = (GYRO_LPF_ALPHA * gyroZDps) + ((1.0f - GYRO_LPF_ALPHA) * gyroZDpsFilt);
  yawDeg += gyroZDpsFilt * dtSec;
}

void setMotorChannel(uint8_t pwmPin, uint8_t in1, uint8_t in2, int cmd) {
  cmd = constrain(cmd, -255, 255);
  if (cmd > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, cmd);
  } else if (cmd < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -cmd);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, 0);
  }
}

void stopAllMotors() {
  setMotorChannel(L_FRONT_PWM, L_FRONT_IN1, L_FRONT_IN2, 0);
  setMotorChannel(L_REAR_PWM,  L_REAR_IN3,  L_REAR_IN4,  0);
  setMotorChannel(R_FRONT_PWM, R_FRONT_IN1, R_FRONT_IN2, 0);
  setMotorChannel(R_REAR_PWM,  R_REAR_IN3,  R_REAR_IN4,  0);
  currentSpeedPct = 0;
  motorsStopped = true;
  resetPidState();
}

int applyDeadzoneAndMap(int rawVal, int outMax) {
  int delta = rawVal - ADC_CENTER;
  if (abs(delta) <= ADC_DEADZONE) return 0;

  if (delta > 0) {
    return map(delta - ADC_DEADZONE, 0, (4095 - ADC_CENTER) - ADC_DEADZONE, 0, outMax);
  } else {
    return -map((-delta) - ADC_DEADZONE, 0, ADC_CENTER - ADC_DEADZONE, 0, outMax);
  }
}

void updateDriveControl(const TxCommand_t &cmd, float dtSec) {
  int speedLimitPct = SPEED_LEVELS[speedLevelIdx];
  int maxPwm = (255 * speedLimitPct) / 100;

  int throttle = applyDeadzoneAndMap((int)cmd.joy1_y, maxPwm);
  int steer    = applyDeadzoneAndMap((int)cmd.joy1_x, maxPwm);

  if (throttle == 0 && steer == 0) {
    if (!motorsStopped) {
      stopAllMotors();
    }
    return;
  }

  float correction = 0.0f;

  if (mpuReady && mpuAssistEnabled) {
    if (steer == 0) {
      float yawError = yawDeg - targetYawDeg;
      yawIntegral = clampf(yawIntegral + yawError * dtSec, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
      correction = (PID_KP * yawError) + (PID_KI * yawIntegral) + (PID_KD * gyroZDpsFilt);
      correction = clampf(correction, -MAX_PID_CORRECTION, MAX_PID_CORRECTION);
    } else {
      targetYawDeg = yawDeg;
      yawIntegral  = 0.0f;

      float targetTurnRate = ((float)steer / (float)maxPwm) * MAX_TURN_RATE_DPS;
      float actualTurnRate = -gyroZDpsFilt;
      float rateError      = targetTurnRate - actualTurnRate;

      correction = clampf(K_TURN_RATE * rateError, -MAX_PID_CORRECTION, MAX_PID_CORRECTION);
    }
  } else {
    resetPidState();
  }

  int totalSteer = steer + (int)correction;
  int leftPwm    = constrain(throttle + totalSteer, -255, 255);
  int rightPwm   = constrain(throttle - totalSteer, -255, 255);

  setMotorChannel(L_FRONT_PWM, L_FRONT_IN1, L_FRONT_IN2, leftPwm);
  setMotorChannel(L_REAR_PWM,  L_REAR_IN3,  L_REAR_IN4,  leftPwm);
  setMotorChannel(R_FRONT_PWM, R_FRONT_IN1, R_FRONT_IN2, rightPwm);
  setMotorChannel(R_REAR_PWM,  R_REAR_IN3,  R_REAR_IN4,  rightPwm);
  motorsStopped = false;

  int avgMag = (abs(leftPwm) + abs(rightPwm)) / 2;
  currentSpeedPct = (uint8_t)map(avgMag, 0, 255, 0, 100);
}

void updateAckPayload() {
  uint32_t now = millis();

  float yawWrapped = fmodf(yawDeg, 360.0f);
  if (yawWrapped >= 180.0f) yawWrapped -= 360.0f;
  if (yawWrapped < -180.0f) yawWrapped += 360.0f;

  txTelem.uptime_sec  = (uint16_t)(now / 1000);
  txTelem.speed_pct   = currentSpeedPct;
  txTelem.battery_pct = 85;
  txTelem.status      = (uint8_t)(0x01
                      | ((mpuReady && mpuAssistEnabled) ? 0x02 : 0x00)
                      | ((speedLevelIdx & 0x03) << 2));
  txTelem.yaw_deg10   = (int16_t)(yawWrapped * 10.0f);

  if (rfOk) {
    radio.writeAckPayload(1, &txTelem, sizeof(txTelem));
  }
}

void logStatus(uint32_t now) {
  if (now - lastLogMs < LOG_INTERVAL_MS) {
    return;
  }
  lastLogMs = now;

  bool rfConnected = rfOk && ((now - lastRxMs) <= FAILSAFE_TIMEOUT_MS);
  Serial.print("RF:");
  Serial.print(rfConnected ? "OK" : "LOST");
  Serial.print(" | MPU:");
  Serial.print((mpuReady && mpuAssistEnabled) ? "ON" : "OFF");
  Serial.print(" | LIM:");
  Serial.print(SPEED_LEVELS[speedLevelIdx]);
  Serial.print("% | Yaw:");
  Serial.print(yawDeg, 1);
  Serial.print(" | Gz:");
  Serial.print(gyroZDpsFilt, 1);
  Serial.print(" | Spd:");
  Serial.print(currentSpeedPct);
  Serial.print("% | J1:");
  Serial.print(rxCmd.joy1_x);
  Serial.print(",");
  Serial.println(rxCmd.joy1_y);
}

void setup() {
  Serial.begin(115200);

  uint8_t dirPins[] = {
    L_FRONT_IN1, L_FRONT_IN2, L_REAR_IN3, L_REAR_IN4,
    R_FRONT_IN1, R_FRONT_IN2, R_REAR_IN3, R_REAR_IN4
  };
  for (uint8_t p : dirPins) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }

  uint8_t pwmPins[] = {L_FRONT_PWM, L_REAR_PWM, R_FRONT_PWM, R_REAR_PWM};
  for (uint8_t p : pwmPins) {
    pinMode(p, OUTPUT);
    analogWrite(p, 0);
  }

  mpuInit();
  mpuCalibrateGyroZ();

  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);

  if (radio.begin()) {
    rfOk = true;
    radio.setPALevel(RF24_PA_LOW);
    radio.setDataRate(RF24_1MBPS);
    radio.setChannel(76);
    radio.enableAckPayload();
    radio.openReadingPipe(1, rfAddress);
    radio.startListening();
    updateAckPayload();
    Serial.println("NRF24L01 RX + MPU6050 ready");
  } else {
    rfOk = false;
    Serial.println("NRF24L01 init failed");
  }

  uint32_t now = millis();
  lastRxMs      = now;
  lastControlMs = now;
  lastLogMs     = now;
}

void loop() {
  uint32_t now = millis();

  while (rfOk && radio.available()) {
    radio.read(&rxCmd, sizeof(rxCmd));
    lastRxMs = now;

    bool joy1BtnNow = (rxCmd.buttons & (1 << 0)) != 0;
    if (joy1BtnNow && !prevJoy1Btn && mpuReady) {
      mpuAssistEnabled = !mpuAssistEnabled;
      resetPidState();
      Serial.print("MPU6050 Assist: ");
      Serial.println(mpuAssistEnabled ? "ON" : "OFF");
    }
    prevJoy1Btn = joy1BtnNow;

    bool joy2BtnNow = (rxCmd.buttons & (1 << 1)) != 0;
    if (joy2BtnNow && !prevJoy2Btn) {
      speedLevelIdx = (speedLevelIdx + 1) % 3;
      Serial.print("Speed Limit: ");
      Serial.print(SPEED_LEVELS[speedLevelIdx]);
      Serial.println("%");
    }
    prevJoy2Btn = joy2BtnNow;

    updateAckPayload();
  }

  if (now - lastRxMs > FAILSAFE_TIMEOUT_MS) {
    if (!motorsStopped) {
      stopAllMotors();
    }
    lastControlMs = now;
  } else if (now - lastControlMs >= CONTROL_DT_MS) {
    float dtSec = clampf((float)(now - lastControlMs) / 1000.0f, 0.001f, 0.05f);
    lastControlMs = now;

    if (mpuReady) {
      mpuUpdateYaw(dtSec);
    }
    updateDriveControl(rxCmd, dtSec);
  }

  logStatus(now);
}