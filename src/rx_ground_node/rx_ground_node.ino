#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include "../../include/ccsds_fsm.hpp"

constexpr int LORA_SCK  = 9;
constexpr int LORA_MISO = 11;
constexpr int LORA_MOSI = 10;
constexpr int LORA_CS   = 8;
constexpr int LORA_RST  = 12;
constexpr int LORA_BUSY = 13;
constexpr int LORA_DIO1 = 14;

SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY);

void setup() {
    Serial.begin(115200);
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
    int state = radio.begin(915.0, 125.0, 9, 7, 0x12, 14);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[ERR] SX1262 RX init failed: %d\n", state);
        while (true) { delay(1000); }
    }
    Serial.println("[OK] Ground Station RX listening @ 915.0 MHz");
}

void loop() {
    uint8_t buf[flatsat::FRAME_SIZE]{};
    int state = radio.receive(buf, flatsat::FRAME_SIZE);
    if (state == RADIOLIB_ERR_NONE) {
        Serial.print("RX,");
        for (size_t i = 0; i < flatsat::FRAME_SIZE; ++i) {
            if (buf[i] < 0x10) Serial.print('0');
            Serial.print(buf[i], HEX);
        }
        Serial.printf(",%.2f,%.2f\n", radio.getRSSI(), radio.getSNR());
    }
}
