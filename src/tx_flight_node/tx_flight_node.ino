#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include "../../include/ccsds_fsm.hpp"

// Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262) Pinout
constexpr int LORA_SCK   = 9;
constexpr int LORA_MISO  = 11;
constexpr int LORA_MOSI  = 10;
constexpr int LORA_CS    = 8;
constexpr int LORA_RST   = 12;
constexpr int LORA_BUSY  = 13;
constexpr int LORA_DIO1  = 14;
constexpr int FAULT_BTN  = 0;   // Onboard PRG button (Active LOW)
constexpr int STATUS_LED = 35;  // Onboard white LED

SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY);
flatsat::ConOpsFSM fsm;
uint32_t tick_count = 0;
uint16_t seq_count  = 0;

void setup() {
    Serial.begin(115200);
    pinMode(FAULT_BTN, INPUT_PULLUP);
    pinMode(STATUS_LED, OUTPUT);

    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
    // 915.0 MHz (US ISM Band), 125 kHz BW, SF9, CR 4/7, Sync 0x12, +14 dBm TX
    int state = radio.begin(915.0, 125.0, 9, 7, 0x12, 14);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[ERR] SX1262 init failed: %d\n", state);
        while (true) { delay(1000); }
    }
    Serial.println("[OK] Flight Node TX online @ 915.0 MHz");
}

void loop() {
    uint16_t bus_mv = (digitalRead(FAULT_BTN) == LOW) ? 22400 : 27200;
    int16_t temp_x100 = -2001;

    flatsat::TelemetryPayload payload = fsm.step(++tick_count, bus_mv, temp_x100);
    uint8_t frame[flatsat::FRAME_SIZE]{};
    flatsat::pack_ccsds_frame(flatsat::DEFAULT_APID, seq_count++, payload, frame);

    digitalWrite(STATUS_LED, HIGH);
    int tx_state = radio.transmit(frame, flatsat::FRAME_SIZE);
    digitalWrite(STATUS_LED, LOW);

    Serial.printf("TX tick=%lu seq=%u state=%u bus=%.2fV load=%.1fW status=%d\n",
                  (unsigned long)payload.tick, (unsigned)(seq_count - 1),
                  payload.state, payload.bus_mv / 1000.0f, payload.load_mw / 100.0f, tx_state);
    delay(1000);
}
