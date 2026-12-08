#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RF24.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C

// Doi chan CE/CSN theo cach dau thuc te cua ban
#define NRF_CE_PIN  PA4
#define NRF_CSN_PIN PB10

// Chan 2 joystick
#define JOY1_X_PIN PA0
#define JOY1_Y_PIN PA1
#define JOY1_SW_PIN PB0

#define JOY2_X_PIN PA2
#define JOY2_Y_PIN PA3
#define JOY2_SW_PIN PB1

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
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

const uint8_t rfAddress[6] = "CAR01";

TxCommand_t txCmd;
RxTelemetry_t rxTelem = {0, 0, 0, 0};

bool rfConnected = false;
uint32_t lastTxMs = 0;
uint32_t lastOledMs = 0;
uint32_t lastOkMs = 0;

uint8_t readButtons() {
  uint8_t b = 0;
  if (digitalRead(JOY1_SW_PIN) == LOW) b |= (1 << 0);
  if (digitalRead(JOY2_SW_PIN) == LOW) b |= (1 << 1);
  return b;
}

void drawOled() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // Dong 1: Trang thai RF va % Pin xe
  display.setCursor(0, 0);
  display.print(rfConnected ? "RF:OK" : "RF:LOST");
  display.setCursor(72, 0);
  display.print("BAT:");
  display.print(rxTelem.battery_pct);
  display.print("%");

  display.drawFastHLine(0, 12, SCREEN_WIDTH, SSD1306_WHITE);

  // Dong 2 & 3: Toc do va thoi gian chay
  display.setCursor(0, 20);
  display.print("SPD: ");
  display.print(rxTelem.speed_pct);
  display.print("%");

  uint16_t mins = rxTelem.uptime_sec / 60;
  uint16_t secs = rxTelem.uptime_sec % 60;
  display.setCursor(0, 34);
  display.print("TIME: ");
  if (mins < 10) display.print('0');
  display.print(mins);
  display.print(':');
  if (secs < 10) display.print('0');
  display.print(secs);

  // Dong 4: Gia tri joystick chinh
  display.setCursor(0, 52);
  display.print("J1 X:");
  display.print(txCmd.joy1_x);
  display.print(" Y:");
  display.print(txCmd.joy1_y);

  display.display();
}

void setup() {
  Serial.begin(115200);

  pinMode(JOY1_SW_PIN, INPUT_PULLUP);
  pinMode(JOY2_SW_PIN, INPUT_PULLUP);

  Wire.setSDA(PB7);
  Wire.setSCL(PB6);
  Wire.begin();

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED init failed");
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("TX Booting...");
    display.display();
  }

  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);

  if (radio.begin()) {
    radio.setPALevel(RF24_PA_LOW);   // Tang len RF24_PA_HIGH neu dung module co PA/LNA va nguon 3.3V du khoe
    radio.setDataRate(RF24_1MBPS);
    radio.setChannel(76);
    radio.enableAckPayload();
    radio.setRetries(5, 10);
    radio.openWritingPipe(rfAddress);
    radio.stopListening();
    Serial.println("NRF24L01 TX ready");
  } else {
    Serial.println("NRF24L01 init failed");
  }
}

void loop() {
  uint32_t now = millis();

  // Gui goi lenh moi 30ms (~33Hz)
  if (now - lastTxMs >= 30) {
    lastTxMs = now;

    txCmd.joy1_x = analogRead(JOY1_X_PIN);
    txCmd.joy1_y = analogRead(JOY1_Y_PIN);
    txCmd.joy2_x = analogRead(JOY2_X_PIN);
    txCmd.joy2_y = analogRead(JOY2_Y_PIN);
    txCmd.buttons = readButtons();

    bool ok = radio.write(&txCmd, sizeof(txCmd));
    if (ok) {
      rfConnected = true;
      lastOkMs = now;
      while (radio.isAckPayloadAvailable()) {
        radio.read(&rxTelem, sizeof(rxTelem));
      }
    } else if (now - lastOkMs > 300) {
      rfConnected = false;
    }
  }

  // Cap nhat OLED moi 150ms
  if (now - lastOledMs >= 150) {
    lastOledMs = now;
    drawOled();
  }
}