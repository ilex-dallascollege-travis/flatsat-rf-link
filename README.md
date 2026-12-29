# FlatSat HIL RF Telemetry Link (915 MHz LoRa)

Hardware-in-the-Loop (HIL) CubeSat "FlatSat" upgrading the **Artemis-Class Lunar South Pole ConOps FSM** and **CCSDS 133.0-B-2** binary telemetry stack from localhost UDP to physical 915 MHz LoRa RF hardware (Heltec WiFi LoRa 32 V3: ESP32-S3 + SX1262, FCC Part 15 ISM band).

## Architecture
- **Portable Flight Header (`include/ccsds_fsm.hpp`):** Zero-dependency C++17 header shared identically between x86/Linux CI tests and ESP32-S3 firmware. Implements CCSDS 133.0-B-2 framing, CRC-16/CCITT-FALSE (`0x29B1` check vector), and deterministic `SAFE_MODE` load shedding (85 W to 25 W on `<24.0 V` bus sag).
- **Flight Computer Node (`src/tx_flight_node/`):** Transmits 20-byte CCSDS frames at 915.0 MHz; onboard PRG button injects a physical `<24.0 V` bus fault.
- **Ground Station Node (`src/rx_ground_node/`):** Captures over-the-air frames, extracts hardware RSSI (dBm) and SNR (dB), and streams raw hex over USB Serial.
- **Ground Station Logger (`ground_station/rf_logger.py`):** Independently validates CRC-16, logs telemetry to JSONL, computes Packet Delivery Rate (PDR), and generates link verification plots.

## Verification Plot (Dry-Run Simulation)
![RF Link Verification](rf_link_verification.png)
