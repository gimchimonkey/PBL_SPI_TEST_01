#include <Arduino.h>
#include <SPI.h>

// ESP32-S3 DevKitC-1 SPI(FSPI) 핀 — Arduino-ESP32 기본값
static constexpr int PIN_SCK  = 12;
static constexpr int PIN_MISO = 13;
static constexpr int PIN_MOSI = 11;
static constexpr int PIN_CS   = 10;

// 첫 테스트는 1 MHz로 시작. 동작 확인 후 단계적으로 올리기.
static constexpr uint32_t SPI_CLOCK_HZ = 1000000;

static const char    TX_MESSAGE[] = "HELLO1";
static constexpr size_t MSG_LEN   = sizeof(TX_MESSAGE) - 1;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("[ESP32 Master] SPI start");

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
}

void loop() {
  uint8_t tx[MSG_LEN];
  uint8_t rx[MSG_LEN] = {0};
  memcpy(tx, TX_MESSAGE, MSG_LEN);

  SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(10);            // 슬레이브가 CS 하강 엣지 인식할 여유
  SPI.transferBytes(tx, rx, MSG_LEN);
  
  delayMicroseconds(10);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();

  Serial.print("TX=\"");
  Serial.write(tx, MSG_LEN);
  Serial.print("\" RX=\"");
  for (size_t i = 0; i < MSG_LEN; i++) {
    char c = (char)rx[i];
    Serial.write(isPrintable(c) ? c : '.');
  }
  Serial.print("\" HEX:");
  for (size_t i = 0; i < MSG_LEN; i++) {
    Serial.printf(" %02X", rx[i]);
  }
  Serial.println();

  delay(1000);
}
