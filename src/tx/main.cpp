#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <Arduino_GFX_Library.h>

// Dinh nghia mau RGB565 chuan cho Arduino_GFX
#define C_BLACK     0x0000
#define C_NAVY      0x000F
#define C_RED       0xF800
#define C_GREEN     0x07E0
#define C_CYAN      0x07FF
#define C_YELLOW    0xFFE0
#define C_WHITE     0xFFFF
#define C_LIGHTGREY 0xC618
#define C_DARKGREY  0x7BEF

// TFT 2.2" (ILI9341) tren SPI1 (PA5=SCK, PA6=MISO, PA7=MOSI)
#define TFT_CS   PA4
#define TFT_DC   PB0
#define TFT_RST  PB1

// NRF24L01 tren SPI2 (PB13=SCK, PB14=MISO, PB15=MOSI)
#define NRF_CE_PIN   PA8
#define NRF_CSN_PIN  PB12

// Joystick 1 (Chinh)
#define JOY1_X_PIN   PA0
#define JOY1_Y_PIN   PA1
#define JOY1_SW_PIN  PB5

// Joystick 2 (Phu)
#define JOY2_X_PIN   PA2
#define JOY2_Y_PIN   PA3
#define JOY2_SW_PIN  PB6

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

// Bus SPI1 cho man hinh TFT: (dc, cs, spi)
Arduino_DataBus *bus = new Arduino_HWSPI(TFT_DC, TFT_CS, &SPI);
Arduino_GFX *gfx = new Arduino_ILI9341(bus, GFX_NOT_DEFINED, 1 /* rotation ngang 320x240 */);

// SPI2 cho NRF24L01
SPIClass spi2(PB15, PB14, PB13);
RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);

const uint8_t rfAddress[6] = "CAR01";

TxCommand_t txCmd = {2048, 2048, 2048, 2048, 0};
RxTelemetry_t rxTelem = {0, 0, 0, 0};

bool rfConnected = false;
uint32_t lastTxMs = 0;
uint32_t lastTftMs = 0;
uint32_t lastOkMs = 0;

uint8_t readButtons() {
  uint8_t b = 0;
  if (digitalRead(JOY1_SW_PIN) == LOW) b |= (1 << 0);
  if (digitalRead(JOY2_SW_PIN) == LOW) b |= (1 << 1);
  return b;
}

void resetTftHard() {
  pinMode(TFT_RST, OUTPUT);
  digitalWrite(TFT_RST, HIGH);
  delay(20);
  digitalWrite(TFT_RST, LOW);
  delay(50);
  digitalWrite(TFT_RST, HIGH);
  delay(120);
}

void drawStaticUi() {
  gfx->fillScreen(C_BLACK);
  gfx->fillRect(0, 0, 320, 36, C_NAVY);
  gfx->drawFastHLine(0, 36, 320, C_WHITE);
  gfx->drawFastHLine(0, 175, 320, C_DARKGREY);

  gfx->setTextSize(2);
  gfx->setTextColor(C_CYAN, C_NAVY);
  gfx->setCursor(12, 10);
  gfx->print("STM32 TX");

  gfx->setTextColor(C_WHITE, C_BLACK);
  gfx->setTextSize(3);
  gfx->setCursor(16, 55);
  gfx->print("SPEED:");

  gfx->setCursor(16, 115);
  gfx->print("TIME :");
}

void updateDynamicUi() {
  // Trang thai RF goc tren phai
  gfx->setTextSize(2);
  gfx->setCursor(135, 10);
  if (rfConnected) {
    gfx->setTextColor(C_GREEN, C_NAVY);
    gfx->print("RF:OK ");
  } else {
    gfx->setTextColor(C_RED, C_NAVY);
    gfx->print("RF:LOST");
  }

  // % Pin xe
  gfx->setCursor(235, 10);
  gfx->setTextColor(C_YELLOW, C_NAVY);
  gfx->print("B:");
  if (rxTelem.battery_pct < 100) gfx->print(' ');
  if (rxTelem.battery_pct < 10)  gfx->print(' ');
  gfx->print(rxTelem.battery_pct);
  gfx->print("%");

  // Toc do
  gfx->setTextSize(3);
  gfx->setCursor(145, 55);
  gfx->setTextColor(C_CYAN, C_BLACK);
  if (rxTelem.speed_pct < 100) gfx->print(' ');
  if (rxTelem.speed_pct < 10)  gfx->print(' ');
  gfx->print(rxTelem.speed_pct);
  gfx->print("% ");

  // Thoi gian hoat dong (MM:SS)
  uint16_t mins = rxTelem.uptime_sec / 60;
  uint16_t secs = rxTelem.uptime_sec % 60;
  gfx->setCursor(145, 115);
  gfx->setTextColor(C_WHITE, C_BLACK);
  if (mins < 10) gfx->print('0');
  gfx->print(mins);
  gfx->print(':');
  if (secs < 10) gfx->print('0');
  gfx->print(secs);

  // Thong tin 2 joystick o vung duoi
  gfx->setTextSize(2);
  gfx->setTextColor(C_LIGHTGREY, C_BLACK);
  gfx->setCursor(16, 188);
  gfx->print("J1 X:");
  gfx->print(txCmd.joy1_x);
  gfx->print(" Y:");
  gfx->print(txCmd.joy1_y);
  gfx->print("   ");

  gfx->setCursor(16, 212);
  gfx->print("J2 X:");
  gfx->print(txCmd.joy2_x);
  gfx->print(" Y:");
  gfx->print(txCmd.joy2_y);
  gfx->print(" BTN:");
  gfx->print(txCmd.buttons);
  gfx->print(" ");
}

void setup() {
  Serial.begin(115200);

  pinMode(JOY1_SW_PIN, INPUT_PULLUP);
  pinMode(JOY2_SW_PIN, INPUT_PULLUP);

  // Khoi tao man hinh TFT tren SPI1
  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);
  resetTftHard();
  gfx->begin();
  drawStaticUi();
  updateDynamicUi();

  // Khoi tao NRF24L01 tren SPI2
  if (radio.begin(&spi2)) {
    radio.setPALevel(RF24_PA_LOW);
    radio.setDataRate(RF24_1MBPS);
    radio.setChannel(76);
    radio.enableAckPayload();
    radio.setRetries(5, 10);
    radio.openWritingPipe(rfAddress);
    radio.stopListening();
    Serial.println("NRF24L01 TX ready on SPI2");
  } else {
    Serial.println("NRF24L01 init failed on SPI2");
  }
}

void loop() {
  uint32_t now = millis();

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

  if (now - lastTftMs >= 150) {
    lastTftMs = now;
    updateDynamicUi();
  }
}
//them comment