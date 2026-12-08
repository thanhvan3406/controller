#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>

// NRF24L01
#define NRF_CE_PIN   PA4
#define NRF_CSN_PIN  PB10

// L298N #1 (Ben trai: Truoc = Kênh A, Sau = Kênh B)
#define L_FRONT_PWM  PA0
#define L_FRONT_IN1  PB0
#define L_FRONT_IN2  PB1

#define L_REAR_PWM   PA1
#define L_REAR_IN3   PB12
#define L_REAR_IN4   PB13

// L298N #2 (Ben phai: Truoc = Kênh A, Sau = Kênh B)
#define R_FRONT_PWM  PA2
#define R_FRONT_IN1  PB14
#define R_FRONT_IN2  PB15

#define R_REAR_PWM   PA3
#define R_REAR_IN3   PC13
#define R_REAR_IN4   PC14

// Nguong trung tam ADC (12-bit: 0..4095) va vung chet (deadzone)
constexpr int ADC_CENTER   = 2048;
constexpr int ADC_DEADZONE = 180;
constexpr uint32_t FAILSAFE_TIMEOUT_MS = 350;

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

RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);
const uint8_t rfAddress[6] = "CAR01";

TxCommand_t rxCmd = {ADC_CENTER, ADC_CENTER, ADC_CENTER, ADC_CENTER, 0};
RxTelemetry_t txTelem = {100, 0, 0, 0};

uint32_t lastRxMs = 0;
uint32_t lastTelemUpdateMs = 0;
uint8_t currentSpeedPct = 0;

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

void driveFromJoystick(const TxCommand_t &cmd) {
  // Joy1: Y = Tien/Lui, X = Re Trai/Phai; Joy2 Y = gioi han toc do (tu 40% den 100%)
  int speedLimitPct = map(constrain((int)cmd.joy2_y, 0, 4095), 0, 4095, 40, 100);
  int maxPwm = (255 * speedLimitPct) / 100;

  // Dao chieu Y neu ban thay day len ma xe lui
  int throttle = applyDeadzoneAndMap((int)cmd.joy1_y, maxPwm);
  int steer    = applyDeadzoneAndMap((int)cmd.joy1_x, maxPwm);

  int leftPwm  = constrain(throttle + steer, -255, 255);
  int rightPwm = constrain(throttle - steer, -255, 255);

  setMotorChannel(L_FRONT_PWM, L_FRONT_IN1, L_FRONT_IN2, leftPwm);
  setMotorChannel(L_REAR_PWM,  L_REAR_IN3,  L_REAR_IN4,  leftPwm);
  setMotorChannel(R_FRONT_PWM, R_FRONT_IN1, R_FRONT_IN2, rightPwm);
  setMotorChannel(R_REAR_PWM,  R_REAR_IN3,  R_REAR_IN4,  rightPwm);

  int avgMag = (abs(leftPwm) + abs(rightPwm)) / 2;
  currentSpeedPct = (uint8_t)map(avgMag, 0, 255, 0, 100);
}

void updateAckPayload() {
  uint32_t now = millis();
  if (now - lastTelemUpdateMs >= 200) {
    lastTelemUpdateMs = now;
    txTelem.uptime_sec = (uint16_t)(now / 1000);
    txTelem.speed_pct = currentSpeedPct;
    // Tam thoi gan % pin mau; khi co cau chia ap ADC cho pin 2S thi thay bang gia tri do thuc te
    txTelem.battery_pct = 85;
    txTelem.status = 1;
  }
  radio.writeAckPayload(1, &txTelem, sizeof(txTelem));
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
    Serial.println("NRF24L01 RX ready");
  } else {
    Serial.println("NRF24L01 init failed");
  }

  lastRxMs = millis();
}

void loop() {
  uint32_t now = millis();

  while (radio.available()) {
    radio.read(&rxCmd, sizeof(rxCmd));
    lastRxMs = now;
    driveFromJoystick(rxCmd);
    updateAckPayload();
  }

  // Fail-safe: mat song qua lau thi dung han dong co
  if (now - lastRxMs > FAILSAFE_TIMEOUT_MS) {
    stopAllMotors();
  }
}