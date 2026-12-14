#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// ======================== CAU HINH CHAN CAM ========================
// NRF24L01 (SPI1: PA5=SCK, PA6=MISO, PA7=MOSI)
#define NRF_CE_PIN   PA4
#define NRF_CSN_PIN  PB10

// Man hinh TFT 2.2 SPI ILI9341 (dung chung SCK=PA5, MOSI=PA7; doi chan neu can)
#define TFT_CS_PIN   PB11
#define TFT_DC_PIN   PA8
#define TFT_RST_PIN  PB3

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
constexpr int ADC_CENTER   = 2048;
constexpr int ADC_DEADZONE = 180;
constexpr uint32_t FAILSAFE_TIMEOUT_MS = 350;

// Chu ky vong lap dieu khien MPU6050 + PID (10 ms = 100 Hz)
constexpr uint32_t CONTROL_DT_MS = 10;

// Chu ky cap nhat man hinh TFT (150 ms de khong anh huong toi vong PID)
constexpr uint32_t TFT_UPDATE_MS = 150;

// Dia chi I2C va thanh ghi MPU6050 (AD0 noi GND -> 0x68)
constexpr uint8_t MPU_ADDR          = 0x68;
constexpr uint8_t MPU_REG_SMPLRT    = 0x19;
constexpr uint8_t MPU_REG_CONFIG    = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CFG  = 0x1B;
constexpr uint8_t MPU_REG_GYRO_ZOUT = 0x47;
constexpr uint8_t MPU_REG_PWR_MGMT1 = 0x6B;

constexpr float GYRO_SENS_500DPS = 65.5f;
constexpr int MPU_YAW_SIGN = 1;

constexpr float PID_KP = 3.2f;
constexpr float PID_KI = 0.4f;
constexpr float PID_KD = 0.15f;
constexpr float PID_INTEGRAL_LIMIT = 40.0f;
constexpr float MAX_PID_CORRECTION = 80.0f;

constexpr float MAX_TURN_RATE_DPS = 180.0f;
constexpr float K_TURN_RATE       = 0.35f;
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

Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN);

TxCommand_t rxCmd = {ADC_CENTER, ADC_CENTER, ADC_CENTER, ADC_CENTER, 0};
RxTelemetry_t txTelem = {100, 0, 0, 0};

uint32_t lastRxMs = 0;
uint32_t lastTelemUpdateMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastTftMs = 0;
uint8_t currentSpeedPct = 0;
bool rfOk = false;

float gyroZBias     = 0.0f;
float gyroZDpsFilt  = 0.0f;
float yawDeg        = 0.0f;
float targetYawDeg  = 0.0f;
float yawIntegral   = 0.0f;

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
  }
  yawDeg       = 0.0f;
  targetYawDeg = 0.0f;
  gyroZDpsFilt = 0.0f;

  Serial.print("MPU6050 calibrated, gyroZBias = ");
  Serial.println(gyroZBias);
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

// ======================== DIEU KHIEN DONG CO =======================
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
  int speedLimitPct = map(constrain((int)cmd.joy2_y, 0, 4095), 0, 4095, 40, 100);
  int maxPwm = (255 * speedLimitPct) / 100;

  int throttle = applyDeadzoneAndMap((int)cmd.joy1_y, maxPwm);
  int steer    = applyDeadzoneAndMap((int)cmd.joy1_x, maxPwm);

  if (throttle == 0 && steer == 0) {
    stopAllMotors();
    return;
  }

  float correction = 0.0f;

  if (mpuAssistEnabled) {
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
    txTelem.battery_pct = 85;
    txTelem.status = (uint8_t)(0x01 | (mpuAssistEnabled ? 0x02 : 0x00));
  }
  if (rfOk) {
    radio.writeAckPayload(1, &txTelem, sizeof(txTelem));
  }
}

// ======================== HIEN THI MAN TFT 2.2 ILI9341 ===========
void tftInitUi() {
  pinMode(NRF_CSN_PIN, OUTPUT);
  digitalWrite(NRF_CSN_PIN, HIGH);
  pinMode(TFT_CS_PIN, OUTPUT);
  digitalWrite(TFT_CS_PIN, HIGH);

  tft.begin();
  tft.setRotation(1);  // Man ngang 320x240
  tft.fillScreen(ILI9341_BLACK);

  tft.fillRect(0, 0, 320, 32, ILI9341_NAVY);
  tft.setCursor(12, 9);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.print("STM32 RX MONITOR");

  tft.drawFastHLine(0, 125, 320, ILI9341_DARKGREY);
  tft.setTextSize(2);
  tft.setTextColor(ILI9341_CYAN);
  tft.setCursor(12, 46);
  tft.print("RF Link:");

  tft.setCursor(12, 74);
  tft.print("MPU PID:");

  tft.setCursor(12, 102);
  tft.print("Speed  :");

  tft.setCursor(12, 140);
  tft.print("Yaw    :");

  tft.setCursor(12, 168);
  tft.print("Gyro Z :");

  tft.setCursor(12, 196);
  tft.print("Joy1 XY:");
}

template <typename T>
void printValueBox(int x, int y, int w, int h, uint16_t fgColor, const T &val, int decimals = 1) {
  tft.fillRect(x, y, w, h, ILI9341_BLACK);
  tft.setCursor(x, y);
  tft.setTextColor(fgColor);
  tft.setTextSize(2);
  tft.print(val, decimals);
}

void printTextBox(int x, int y, int w, int h, uint16_t fgColor, const char *txt) {
  tft.fillRect(x, y, w, h, ILI9341_BLACK);
  tft.setCursor(x, y);
  tft.setTextColor(fgColor);
  tft.setTextSize(2);
  tft.print(txt);
}

void updateTftDisplay(uint32_t now) {
  if (now - lastTftMs < TFT_UPDATE_MS) {
    return;
  }
  lastTftMs = now;

  bool rfConnected = rfOk && ((now - lastRxMs) <= FAILSAFE_TIMEOUT_MS);

  // Trang thai song RF
  if (!rfOk) {
    printTextBox(125, 46, 185, 20, ILI9341_RED, "INIT FAIL");
  } else if (rfConnected) {
    printTextBox(125, 46, 185, 20, ILI9341_GREEN, "CONNECTED");
  } else {
    printTextBox(125, 46, 185, 20, ILI9341_ORANGE, "FAILSAFE");
  }

  // Trang thai ho tro MPU6050
  printTextBox(125, 74, 185, 20,
               mpuAssistEnabled ? ILI9341_GREEN : ILI9341_YELLOW,
               mpuAssistEnabled ? "ON (PID)" : "OFF");

  // Toc do (%)
  char buf[32];
  snprintf(buf, sizeof(buf), "%3u %%", currentSpeedPct);
  printTextBox(125, 102, 185, 20, ILI9341_WHITE, buf);

  // Goc Yaw va van toc goc Gyro Z
  printValueBox(125, 140, 185, 20, ILI9341_CYAN, yawDeg, 1);
  printValueBox(125, 168, 185, 20, ILI9341_MAGENTA, gyroZDpsFilt, 1);

  // Gia tri Joy1 X, Y
  snprintf(buf, sizeof(buf), "%4u,%4u", rxCmd.joy1_x, rxCmd.joy1_y);
  printTextBox(125, 196, 185, 20, ILI9341_LIGHTGREY, buf);

  // Dam bao NRF24L01 luon o trang thai san sang nghe sau khi SPI ve TFT
  if (rfOk) {
    digitalWrite(TFT_CS_PIN, HIGH);
    radio.startListening();
  }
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

  mpuInit();
  mpuCalibrateGyroZ();

  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);

  tftInitUi();

  if (radio.begin()) {
    rfOk = true;
    radio.setPALevel(RF24_PA_LOW);
    radio.setDataRate(RF24_1MBPS);
    radio.setChannel(76);
    radio.enableAckPayload();
    radio.openReadingPipe(1, rfAddress);
    radio.startListening();
    updateAckPayload();
    Serial.println("NRF24L01 RX + MPU6050 + TFT ready");
  } else {
    rfOk = false;
    Serial.println("NRF24L01 init failed");
  }

  uint32_t now = millis();
  lastRxMs      = now;
  lastControlMs = now;
  lastTftMs     = now;
}

void loop() {
  uint32_t now = millis();

  while (rfOk && radio.available()) {
    radio.read(&rxCmd, sizeof(rxCmd));
    lastRxMs = now;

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

  if (now - lastRxMs > FAILSAFE_TIMEOUT_MS) {
    stopAllMotors();
  } else if (now - lastControlMs >= CONTROL_DT_MS) {
    float dtSec = (float)(now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    mpuUpdateYaw(dtSec);
    updateDriveControl(rxCmd, dtSec);
  }

  updateTftDisplay(now);
}