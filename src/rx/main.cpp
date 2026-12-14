#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>

// ======================== CAU HINH CHAN CAM ========================
// NRF24L01 (SPI1: PA5=SCK, PA6=MISO, PA7=MOSI)
#define NRF_CE_PIN   PA4
#define NRF_CSN_PIN  PB10

// MPU6050 (I2C1 mac dinh tren STM32)
#define MPU_SCL_PIN  PB6
#define MPU_SDA_PIN  PB7

// L298N #1 (Ben trai: Truoc = Kenh A, Sau = Kenh B)
#define L_FRONT_PWM  PA0
#define L_FRONT_IN1  PB0
#define L_FRONT_IN2  PB1

#define L_REAR_PWM   PA1
#define L_REAR_IN3   PB12
#define L_REAR_IN4   PB13

// L298N #2 (Ben phai: Truoc = Kenh A, Sau = Kenh B)
#define R_FRONT_PWM  PA2
#define R_FRONT_IN1  PB14
#define R_FRONT_IN2  PB15

#define R_REAR_PWM   PA3
#define R_REAR_IN3   PC13
#define R_REAR_IN4   PC14

// ======================== THAM SO HE THONG =========================
// Nguong trung tam ADC (12-bit: 0..4095) va vung chet (deadzone)
constexpr int ADC_CENTER   = 2048;
constexpr int ADC_DEADZONE = 180;
constexpr uint32_t FAILSAFE_TIMEOUT_MS = 350;

// Chu ky vong lap dieu khien MPU6050 + PID (10 ms = 100 Hz)
constexpr uint32_t CONTROL_DT_MS = 10;

// Dia chi I2C va thanh ghi MPU6050 (AD0 noi GND -> 0x68)
constexpr uint8_t MPU_ADDR          = 0x68;
constexpr uint8_t MPU_REG_SMPLRT    = 0x19;
constexpr uint8_t MPU_REG_CONFIG    = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CFG  = 0x1B;
constexpr uint8_t MPU_REG_GYRO_ZOUT = 0x47;
constexpr uint8_t MPU_REG_PWR_MGMT1 = 0x6B;

// Dai do +/-500 deg/s -> do nhay 65.5 LSB/(deg/s)
constexpr float GYRO_SENS_500DPS = 65.5f;

// Doi thanh -1 neu gan nguoc mat MPU6050 hoac xe tu lai nguoc chieu khi test that
constexpr int MPU_YAW_SIGN = 1;

// Tham so PID giu huong thang (Heading Hold) - tinh chinh khi chay mach that
constexpr float PID_KP = 3.2f;
constexpr float PID_KI = 0.4f;
constexpr float PID_KD = 0.15f;
constexpr float PID_INTEGRAL_LIMIT = 40.0f;
constexpr float MAX_PID_CORRECTION = 80.0f;  // Gioi han bu PWM (+/-80)

// Tham so dieu khien toc do xoay khi re (Yaw-Rate Assist)
constexpr float MAX_TURN_RATE_DPS = 180.0f;  // Toc do xoay toi da mong muon (do/giay)
constexpr float K_TURN_RATE       = 0.35f;   // He so bu toc do xoay

// Bo loc thong thap (EMA) cho Gyro Z de giam rung dong tu 4 dong co
constexpr float GYRO_LPF_ALPHA = 0.35f;

// ======================== GOI TIN RF (GIU NGUYEN VOI TX) ===========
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
};

// ======================== BIEN TOAN CUC ============================
RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);
const uint8_t rfAddress[6] = "CAR01";

TxCommand_t rxCmd = {ADC_CENTER, ADC_CENTER, ADC_CENTER, ADC_CENTER, 0};
RxTelemetry_t txTelem = {100, 0, 0, 0};

uint32_t lastRxMs = 0;
uint32_t lastTelemUpdateMs = 0;
uint32_t lastControlMs = 0;
uint8_t currentSpeedPct = 0;

// Bien trang thai MPU6050 & PID
float gyroZBias     = 0.0f;
float gyroZDpsFilt  = 0.0f;
float yawDeg        = 0.0f;
float targetYawDeg  = 0.0f;
float yawIntegral   = 0.0f;

// Bat/tat che do on dinh MPU6050 bang nut nhan Joystick 1 (bit 0 cua buttons)
bool mpuAssistEnabled = true;
bool prevJoy1Btn      = false;

// ======================== HAM TIEN ICH =============================
float clampf(float val, float lo, float hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

void resetPidState() {
  targetYawDeg = yawDeg;
  yawIntegral  = 0.0f;
}

// ======================== DRIVER MPU6050 (I2C) =====================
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
  Wire.setClock(400000);  // I2C Fast Mode 400 kHz

  // Danh thuc MPU6050, dung xung PLL truc X on dinh hon dao dong noi
  mpuWriteReg(MPU_REG_PWR_MGMT1, 0x01);
  delay(50);

  // Tan so lay mau noi = 1000 Hz / (1 + 4) = 200 Hz
  mpuWriteReg(MPU_REG_SMPLRT, 0x04);
  // Bo loc thong thap phan cung DLPF ~44 Hz de loc rung dong co
  mpuWriteReg(MPU_REG_CONFIG, 0x03);
  // Dai do Gyro +/-500 deg/s (FS_SEL = 1 -> 0x08)
  mpuWriteReg(MPU_REG_GYRO_CFG, 0x08);
}

void mpuCalibrateGyroZ() {
  // Giu xe dung yen trong ~1 giay khi bat nguon de do sai so tinh (bias)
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
  }
  yawDeg       = 0.0f;
  targetYawDeg = 0.0f;
  gyroZDpsFilt = 0.0f;

  Serial.print("MPU6050 calibrated, gyroZBias = ");
  Serial.println(gyroZBias);
}

void mpuUpdateYaw(float dtSec) {
  int16_t rawGz = 0;
  // Bo qua mau loi neu bus I2C bi nhieu nhat thoi tu dong co
  if (!mpuReadGyroZRaw(rawGz)) {
    return;
  }

  float gyroZDps = ((float)rawGz - gyroZBias) / GYRO_SENS_500DPS;
  gyroZDps *= (float)MPU_YAW_SIGN;

  // Vung chet nho (< 0.4 deg/s) de giam troi goc (drift) khi xe dung yen
  if (gyroZDps > -0.4f && gyroZDps < 0.4f) {
    gyroZDps = 0.0f;
  }

  // Loc thong thap EMA
  gyroZDpsFilt = (GYRO_LPF_ALPHA * gyroZDps) + ((1.0f - GYRO_LPF_ALPHA) * gyroZDpsFilt);

  // Tich phan van toc goc -> goc xoay Yaw (don vi: do)
  yawDeg += gyroZDpsFilt * dtSec;
}

// ======================== DIEU KHIEN DONG CO =======================
void setMotorChannel(uint8_t pwmPin, uint8_t in1, uint8_t in2, int cmd) {
  // cmd trong khoang [-255 .. +255]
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
  // Joy1: Y = Tien/Lui, X = Re Trai/Phai; Joy2 Y = gioi han toc do (tu 40% den 100%)
  int speedLimitPct = map(constrain((int)cmd.joy2_y, 0, 4095), 0, 4095, 40, 100);
  int maxPwm = (255 * speedLimitPct) / 100;

  // Dao chieu Y neu day len ma xe lui
  int throttle = applyDeadzoneAndMap((int)cmd.joy1_y, maxPwm);
  int steer    = applyDeadzoneAndMap((int)cmd.joy1_x, maxPwm);

  // Xe dung yen -> dung dong co va khoa lai goc tham chieu
  if (throttle == 0 && steer == 0) {
    stopAllMotors();
    return;
  }

  float correction = 0.0f;

  if (mpuAssistEnabled) {
    if (steer == 0) {
      // CHE DO 1: GIU HUONG THANG (Heading Hold PID)
      // Quy uoc MPU6050 truc Z huong len: lech trai => yawDeg > targetYawDeg (error > 0)
      // => correction > 0 tang leftPwm, giam rightPwm de keo xe ve phai (thang lai)
      float yawError = yawDeg - targetYawDeg;
      yawIntegral = clampf(yawIntegral + yawError * dtSec, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);

      // Dao ham tren tin hieu do (gyroZDpsFilt) giup giam dao dong va tranh derivative kick
      correction = (PID_KP * yawError) + (PID_KI * yawIntegral) + (PID_KD * gyroZDpsFilt);
      correction = clampf(correction, -MAX_PID_CORRECTION, MAX_PID_CORRECTION);
    } else {
      // CHE DO 2: TOI UU TOC DO XOAY KHI RE (Yaw-Rate Assist)
      // Cap nhat targetYawDeg lien tuc de khi nha tay lai, xe giu luon huong moi
      targetYawDeg = yawDeg;
      yawIntegral  = 0.0f;

      // steer > 0 => re phai (CW), trong khi gyroZ > 0 la CCW nen actualTurnRate = -gyroZDpsFilt
      float targetTurnRate = ((float)steer / (float)maxPwm) * MAX_TURN_RATE_DPS;
      float actualTurnRate = -gyroZDpsFilt;
      float rateError      = targetTurnRate - actualTurnRate;

      correction = clampf(K_TURN_RATE * rateError, -MAX_PID_CORRECTION, MAX_PID_CORRECTION);
    }
  } else {
    // Khi tat ho tro MPU6050, luon dong bo goc de khi bat lai khong bi giat
    resetPidState();
  }

  int totalSteer = steer + (int)correction;
  int leftPwm    = constrain(throttle + totalSteer, -255, 255);
  int rightPwm   = constrain(throttle - totalSteer, -255, 255);

  setMotorChannel(L_FRONT_PWM, L_FRONT_IN1, L_FRONT_IN2, leftPwm);
  setMotorChannel(L_REAR_PWM,  L_REAR_IN3,  L_REAR_IN4,  leftPwm);
  setMotorChannel(R_FRONT_PWM, R_FRONT_IN1, R_FRONT_IN2, rightPwm);
  setMotorChannel(R_REAR_PWM,  R_REAR_IN3,  R_REAR_IN4,  rightPwm);

  int avgMag = (abs(leftPwm) + abs(rightPwm)) / 2;
  currentSpeedPct = (uint8_t)map(avgMag, 0, 255, 0, 100);
}

// ======================== TELEMETRY ACK PAYLOAD ====================
void updateAckPayload() {
  uint32_t now = millis();
  if (now - lastTelemUpdateMs >= 200) {
    lastTelemUpdateMs = now;
    txTelem.uptime_sec = (uint16_t)(now / 1000);
    txTelem.speed_pct = currentSpeedPct;
    // Tam thoi gan % pin mau; khi co cau chia ap ADC cho pin 2S thi thay bang gia tri do thuc te
    txTelem.battery_pct = 85;
    // Bit 0: he thong hoat dong; Bit 1: trang thai bat/tat on dinh MPU6050
    txTelem.status = (uint8_t)(0x01 | (mpuAssistEnabled ? 0x02 : 0x00));
  }
  radio.writeAckPayload(1, &txTelem, sizeof(txTelem));
}

// ======================== SETUP & LOOP =============================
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

  // Khoi tao va hieu chuan MPU6050 (giu xe dung yen ~1 giay khi cap nguon)
  mpuInit();
  mpuCalibrateGyroZ();

  // Khoi tao NRF24L01 tren SPI1
  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);

  if (radio.begin()) {
    radio.setPALevel(RF24_PA_LOW);
    radio.setDataRate(RF24_1MBPS);
    radio.setChannel(76);
    radio.enableAckPayload();
    radio.openReadingPipe(1, rfAddress);
    radio.startListening();
    updateAckPayload();
    Serial.println("NRF24L01 RX + MPU6050 ready");
  } else {
    Serial.println("NRF24L01 init failed");
  }

  uint32_t now = millis();
  lastRxMs      = now;
  lastControlMs = now;
}

void loop() {
  uint32_t now = millis();

  // 1. Nhan lenh tu TX qua NRF24L01
  while (radio.available()) {
    radio.read(&rxCmd, sizeof(rxCmd));
    lastRxMs = now;

    // Phat hien nhan nut Joystick 1 (canh len) de bat/tat ho tro MPU6050
    bool joy1BtnNow = (rxCmd.buttons & (1 << 0)) != 0;
    if (joy1BtnNow && !prevJoy1Btn) {
      mpuAssistEnabled = !mpuAssistEnabled;
      resetPidState();
      Serial.print("MPU6050 Assist: ");
      Serial.println(mpuAssistEnabled ? "ON" : "OFF");
    }
    prevJoy1Btn = joy1BtnNow;

    updateAckPayload();
  }

  // 2. Fail-safe: mat song qua lau thi dung han dong co
  if (now - lastRxMs > FAILSAFE_TIMEOUT_MS) {
    stopAllMotors();
    lastControlMs = now;
    return;
  }

  // 3. Vong lap dieu khien co dinh 100 Hz (doc MPU6050 + tinh PID + xuat PWM)
  if (now - lastControlMs >= CONTROL_DT_MS) {
    float dtSec = (float)(now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    mpuUpdateYaw(dtSec);
    updateDriveControl(rxCmd, dtSec);
  }
}
