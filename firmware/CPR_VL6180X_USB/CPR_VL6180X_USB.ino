#include <Wire.h>
#include <Adafruit_VL6180X.h>
#include <esp_timer.h>

Adafruit_VL6180X vl;
constexpr int KAYITLI_OFFSET = 40;
uint32_t nextMeasurementMs = 0;

uint64_t clockUs() {
  return (uint64_t)esp_timer_get_time();
}

void writeReg(uint16_t reg, uint8_t value) {
  Wire.beginTransmission(0x29);
  Wire.write((reg >> 8) & 0xFF);
  Wire.write(reg & 0xFF);
  Wire.write(value);
  Wire.endTransmission();
}

void handleCommands() {
  static String command;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      uint64_t received = clockUs();
      if (command.startsWith("SYNC,")) {
        unsigned long id = strtoul(command.c_str()+5, nullptr, 10);
        uint64_t sent = clockUs();
        Serial.printf("SYNC,%lu,%llu,%llu\n", id,
                      (unsigned long long)received,
                      (unsigned long long)sent);
      }
      command = "";
    } else if (command.length() < 64) {
      command += c;
    } else {
      command = "";
    }
  }
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  delay(1000);
  Serial.println("#BOOT,VL6180X");

  Wire.begin(21, 22);
  if (!vl.begin()) {
    Serial.println("# HATA: VL6180X bulunamadi.");
    while (true) delay(1000);
  }

  writeReg(0x0024, 0x00);
  writeReg(0x0024, (uint8_t)(KAYITLI_OFFSET & 0xFF));
  Serial.println("# VL6180X hazir. SDA21/SCL22, offset40.");
}

void loop() {
  handleCommands();

  if ((int32_t)(millis()-nextMeasurementMs) >= 0) {
    uint64_t start = clockUs();
    uint8_t range = vl.readRange();
    uint64_t end = clockUs();
    uint8_t status = vl.readRangeStatus();

    Serial.printf("T,%llu,%llu,%u,%u\n",
                  (unsigned long long)start,
                  (unsigned long long)end,
                  (unsigned int)status,
                  (unsigned int)range);

    // Onceki okumalar gibi, olcumden sonra yaklasik 100 ms bekle.
    nextMeasurementMs = millis()+100;
  }

  delay(1);
}

