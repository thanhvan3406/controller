#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <Arduino_GFX_Library.h>
#include <stdio.h>
#include <stdlib.h>

#define C_BLACK     0x0000
#define C_NAVY      0x000F
#define C_RED       0xF800
#define C_GREEN     0x07E0
#define C_CYAN      0x07FF
#define C_YELLOW    0xFFE0
#define C_WHITE     0xFFFF
#define C_LIGHTGREY 0xC618
#define C_DARKGREY  0x7BEF

#define TFT_CS       PA4
#define TFT_DC       PB0
#define TFT_RST      PB1

#define NRF_CE_PIN   PA8
#define NRF_CSN_PIN  PB12

#define JOY1_X_PIN   PA0
#define JOY1_Y_PIN   PA1
#define JOY1_SW_PIN  PB5

#define JOY2_X_PIN   PA2
#define JOY2_Y_PIN   PA3
#define JOY2_SW_PIN  PB6

constexpr uint16_t PLR_WINDOW = 100;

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

Arduino_DataBus *bus = new Arduino_HWSPI(TFT_DC, TFT_CS, &SPI);
Arduino_GFX *gfx = new Arduino_ILI9341(bus, GFX_NOT_DEFINED, 1);

SPIClass spi2(PB15, PB14, PB13);
RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);

const uint8_t rfAddress[6] = "CAR01";
const uint8_t speedTable[3] = {50, 75, 100};

TxCommand_t txCmd = {2048, 2048, 2048, 2048, 0};
RxTelemetry_t rxTelem = {0, 0, 0, 0, 0};

bool rfConnected = false;
uint32_t lastTxMs  = 0;
uint32_t lastTftMs = 0;
uint32_t lastOkMs  = 0;
uint32_t lastLogMs = 0;

uint8_t  pktHist[PLR_WINDOW] = {0};
uint16_t pktHistIdx   = 0;
uint16_t pktHistCount = 0;
uint16_t pktHistLost  = 0;
uint32_t totalTxPkt   = 0;
uint32_t totalLostPkt = 0;
uint8_t  packetLossPct = 0;

uint8_t readButtons() {
  uint8_t b = 0;
  if (digitalRead(JOY1_SW_PIN) == LOW) b |= (1 << 0);
  if (digitalRead(JOY2_SW_PIN) == LOW) b |= (1 << 1);
  return b;
}

void updatePacketLoss(bool ok) {
  uint8_t isLost = ok ? 0 : 1;
  totalTxPkt++;
  totalLostPkt += isLost;

  if (pktHistCount == PLR_WINDOW) {
    pktHistLost -= pktHist[pktHistIdx];
  } else {
    pktHistCount++;
  }
  pktHist[pktHistIdx] = isLost;
  pktHistLost += isLost;
  pktHistIdx = (pktHistIdx + 1) % PLR_WINDOW;

  packetLossPct = (uint8_t)((pktHistLost * 100U) / pktHistCount);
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
  gfx->drawFastHLine(0, 168, 320, C_DARKGREY);

  gfx->setTextSize(2);
  gfx->setTextColor(C_CYAN, C_NAVY);
  gfx->setCursor(8, 10);
  gfx->print("STM32 TX");

  gfx->setTextColor(C_WHITE, C_BLACK);
  gfx->setTextSize(3);
  gfx->setCursor(14, 44);
  gfx->print("SPEED:");

  gfx->setCursor(14, 76);
  gfx->print("YAW  :");
  gfx->drawCircle(244, 80, 3, C_CYAN);

  gfx->setTextSize(2);
  gfx->setCursor(14, 112);
  gfx->print("TIME:");

  gfx->setCursor(166, 112);
  gfx->print("LOSS:");

  gfx->setCursor(14, 140);
  gfx->print("MPU :");

  gfx->setCursor(166, 140);
  gfx->print("LIM :");
}

void updateDynamicUi() {
  char buf[32];

  gfx->setTextSize(2);
  gfx->setCursor(116, 10);
  if (rfConnected) {
    gfx->setTextColor(C_GREEN, C_NAVY);
    gfx->print("RF:OK  ");
  } else {
    gfx->setTextColor(C_RED, C_NAVY);
    gfx->print("RF:LOST");
  }

  gfx->setCursor(216, 10);
  gfx->setTextColor(C_YELLOW, C_NAVY);
  snprintf(buf, sizeof(buf), "B:%3u%%", (unsigned int)rxTelem.battery_pct);
  gfx->print(buf);

  gfx->setTextSize(3);
  gfx->setCursor(130, 44);
  gfx->setTextColor(C_CYAN, C_BLACK);
  snprintf(buf, sizeof(buf), "%3u%%", (unsigned int)rxTelem.speed_pct);
  gfx->print(buf);

  char yawSign = (rxTelem.yaw_deg10 < 0) ? '-' : '+';
  uint16_t absYaw = (uint16_t)abs((int)rxTelem.yaw_deg10);
  gfx->setCursor(130, 76);
  gfx->setTextColor(C_CYAN, C_BLACK);
  snprintf(buf, sizeof(buf), "%c%3u.%u", yawSign,
           (unsigned int)(absYaw / 10), (unsigned int)(absYaw % 10));
  gfx->print(buf);

  uint16_t mins = rxTelem.uptime_sec / 60;
  uint16_t secs = rxTelem.uptime_sec % 60;
  gfx->setTextSize(2);
  gfx->setCursor(78, 112);
  gfx->setTextColor(C_WHITE, C_BLACK);
  snprintf(buf, sizeof(buf), "%02u:%02u", (unsigned int)mins, (unsigned int)secs);
  gfx->print(buf);

  uint16_t lossColor = C_GREEN;
  if (packetLossPct > 20) {
    lossColor = C_RED;
  } else if (packetLossPct > 5) {
    lossColor = C_YELLOW;
  }
  gfx->setCursor(230, 112);
  gfx->setTextColor(lossColor, C_BLACK);
  snprintf(buf, sizeof(buf), "%3u%%", (unsigned int)packetLossPct);
  gfx->print(buf);

  bool mpuOn = (rxTelem.status & 0x02) != 0;
  uint8_t spdIdx = (rxTelem.status >> 2) & 0x03;
  uint8_t limPct = (spdIdx < 3) ? speedTable[spdIdx] : 100;

  gfx->setCursor(78, 140);
  gfx->setTextColor(mpuOn ? C_GREEN : C_RED, C_BLACK);
  gfx->print(mpuOn ? "ON " : "OFF");

  gfx->setCursor(230, 140);
  gfx->setTextColor(C_YELLOW, C_BLACK);
  snprintf(buf, sizeof(buf), "%3u%%", (unsigned int)limPct);
  gfx->print(buf);

  gfx->setTextColor(C_LIGHTGREY, C_BLACK);
  gfx->setCursor(14, 180);
  snprintf(buf, sizeof(buf), "J1 X:%4u Y:%4u",
           (unsigned int)txCmd.joy1_x, (unsigned int)txCmd.joy1_y);
  gfx->print(buf);

  gfx->setCursor(14, 208);
  snprintf(buf, sizeof(buf), "J2 X:%4u Y:%4u B:%u",
           (unsigned int)txCmd.joy2_x, (unsigned int)txCmd.joy2_y,
           (unsigned int)txCmd.buttons);
  gfx->print(buf);
}

void logTxStats(uint32_t now) {
  if (now - lastLogMs < 1000) {
    return;
  }
  lastLogMs = now;

  uint32_t totalLossPct = (totalTxPkt > 0) ? ((totalLostPkt * 100UL) / totalTxPkt) : 0;
  Serial.print("RF:");
  Serial.print(rfConnected ? "OK" : "LOST");
  Serial.print(" | WIN_LOSS:");
  Serial.print(packetLossPct);
  Serial.print("% | TOTAL_LOSS:");
  Serial.print(totalLostPkt);
  Serial.print("/");
  Serial.print(totalTxPkt);
  Serial.print(" (");
  Serial.print(totalLossPct);
  Serial.print("%) | YAW:");
  Serial.print((float)rxTelem.yaw_deg10 / 10.0f, 1);
  Serial.print(" | SPD:");
  Serial.print(rxTelem.speed_pct);
  Serial.println("%");
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(JOY1_SW_PIN, INPUT_PULLUP);
  pinMode(JOY2_SW_PIN, INPUT_PULLUP);

  SPI.setMOSI(PA7);
  SPI.setMISO(PA6);
  SPI.setSCLK(PA5);
  resetTftHard();
  gfx->begin();
  drawStaticUi();
  updateDynamicUi();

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

    txCmd.joy1_x  = analogRead(JOY1_X_PIN);
    txCmd.joy1_y  = analogRead(JOY1_Y_PIN);
    txCmd.joy2_x  = analogRead(JOY2_X_PIN);
    txCmd.joy2_y  = analogRead(JOY2_Y_PIN);
    txCmd.buttons = readButtons();

    bool ok = radio.write(&txCmd, sizeof(txCmd));
    updatePacketLoss(ok);

    if (ok) {
      rfConnected = true;
      lastOkMs = now;
      while (radio.isAckPayloadAvailable()) {
        radio.read(&rxTelem, sizeof(rxTelem));
      }
    } else if (now - lastOkMs > 300) {
      rfConnected = false;
      rxTelem.speed_pct = 0;
    }
  }

  if (now - lastTftMs >= 150) {
    lastTftMs = now;
    updateDynamicUi();
  }

  logTxStats(now);
}