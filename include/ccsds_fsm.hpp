#pragma once
#include <cstdint>
#include <cstddef>

namespace flatsat {

// CCSDS 133.0-B-2 Primary Header (6 bytes) + Payload (12 bytes) + CRC-16 (2 bytes) = 20 bytes
constexpr size_t CCSDS_HEADER_SIZE  = 6;
constexpr size_t PAYLOAD_SIZE       = 12;
constexpr size_t CRC_SIZE           = 2;
constexpr size_t FRAME_SIZE         = CCSDS_HEADER_SIZE + PAYLOAD_SIZE + CRC_SIZE;
constexpr uint16_t DEFAULT_APID     = 0x01A2; // Lunar FlatSat Telemetry APID

enum class MissionState : uint8_t {
    LAUNCH      = 0,
    TRANS_LUNAR = 1,
    DESCENT     = 2,
    SURFACE_OPS = 3,
    SAFE_MODE   = 4
};

struct TelemetryPayload {
    uint32_t tick;
    uint16_t bus_mv;       // Bus voltage in millivolts (e.g., 27200 = 27.2 V)
    uint16_t load_mw;      // Power draw in milliwatts (85000 = 85 W, 25000 = 25 W)
    int16_t  temp_c_x100;  // Electronics temp in 0.01 C (e.g., -2001 = -20.01 C)
    uint8_t  state;        // MissionState
    uint8_t  fault_flags;  // Bit 0: Bus undervoltage (<24.0 V)
};

// CRC-16/CCITT-FALSE (Poly 0x1021, Init 0xFFFF, Check "123456789" == 0x29B1)
inline uint16_t crc16_ccitt_false(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

// Deterministic ConOps Finite State Machine
class ConOpsFSM {
public:
    static constexpr uint16_t FAULT_THRESHOLD_MV = 24000; // 24.0 V
    static constexpr uint16_t NOMINAL_LOAD_MW    = 8500;  // 85.0 W (scaled x0.1 W or use 8500 cW)
    static constexpr uint16_t SAFE_LOAD_MW       = 2500;  // 25.0 W

    MissionState state() const { return state_; }
    bool fault_latched() const { return fault_latched_; }
    uint16_t load_cw() const { return (state_ == MissionState::SAFE_MODE) ? SAFE_LOAD_MW : NOMINAL_LOAD_MW; }

    void advance_phase(MissionState next) {
        if (!fault_latched_) {
            state_ = next;
        }
    }

    // Evaluates bus voltage and latches SAFE_MODE on <24.0 V sag
    TelemetryPayload step(uint32_t tick, uint16_t bus_mv, int16_t temp_c_x100) {
        if (bus_mv < FAULT_THRESHOLD_MV) {
            fault_latched_ = true;
            state_ = MissionState::SAFE_MODE;
        }
        TelemetryPayload p{};
        p.tick        = tick;
        p.bus_mv      = bus_mv;
        p.load_mw     = load_cw(); // centiwatts (8500 = 85.0 W, 2500 = 25.0 W)
        p.temp_c_x100 = temp_c_x100;
        p.state       = static_cast<uint8_t>(state_);
        p.fault_flags = fault_latched_ ? 0x01 : 0x00;
        return p;
    }

private:
    MissionState state_ = MissionState::SURFACE_OPS;
    bool fault_latched_ = false;
};

// Big-endian CCSDS frame serializer
inline void pack_ccsds_frame(uint16_t apid, uint16_t seq_count, const TelemetryPayload& p, uint8_t out[FRAME_SIZE]) {
    // Primary Header (6 bytes)
    uint16_t packet_id  = static_cast<uint16_t>((0x0 << 13) | (0x0 << 12) | (0x0 << 11) | (apid & 0x07FF));
    uint16_t seq_ctrl   = static_cast<uint16_t>((0x3 << 14) | (seq_count & 0x3FFF));
    uint16_t data_len   = static_cast<uint16_t>((PAYLOAD_SIZE + CRC_SIZE) - 1);

    out[0] = static_cast<uint8_t>(packet_id >> 8);
    out[1] = static_cast<uint8_t>(packet_id & 0xFF);
    out[2] = static_cast<uint8_t>(seq_ctrl >> 8);
    out[3] = static_cast<uint8_t>(seq_ctrl & 0xFF);
    out[4] = static_cast<uint8_t>(data_len >> 8);
    out[5] = static_cast<uint8_t>(data_len & 0xFF);

    // Payload (12 bytes, big-endian)
    out[6]  = static_cast<uint8_t>((p.tick >> 24) & 0xFF);
    out[7]  = static_cast<uint8_t>((p.tick >> 16) & 0xFF);
    out[8]  = static_cast<uint8_t>((p.tick >> 8)  & 0xFF);
    out[9]  = static_cast<uint8_t>(p.tick & 0xFF);
    out[10] = static_cast<uint8_t>(p.bus_mv >> 8);
    out[11] = static_cast<uint8_t>(p.bus_mv & 0xFF);
    out[12] = static_cast<uint8_t>(p.load_mw >> 8);
    out[13] = static_cast<uint8_t>(p.load_mw & 0xFF);
    out[14] = static_cast<uint8_t>(static_cast<uint16_t>(p.temp_c_x100) >> 8);
    out[15] = static_cast<uint8_t>(static_cast<uint16_t>(p.temp_c_x100) & 0xFF);
    out[16] = p.state;
    out[17] = p.fault_flags;

    // CRC-16 over header + payload (18 bytes)
    uint16_t crc = crc16_ccitt_false(out, CCSDS_HEADER_SIZE + PAYLOAD_SIZE);
    out[18] = static_cast<uint8_t>(crc >> 8);
    out[19] = static_cast<uint8_t>(crc & 0xFF);
}

// Validates CRC-16 and unpacks frame
inline bool unpack_ccsds_frame(const uint8_t in[FRAME_SIZE], uint16_t& apid, uint16_t& seq_count, TelemetryPayload& p) {
    uint16_t expected_crc = crc16_ccitt_false(in, CCSDS_HEADER_SIZE + PAYLOAD_SIZE);
    uint16_t received_crc = static_cast<uint16_t>((in[18] << 8) | in[19]);
    if (expected_crc != received_crc) return false;

    apid      = static_cast<uint16_t>(((in[0] << 8) | in[1]) & 0x07FF);
    seq_count = static_cast<uint16_t>(((in[2] << 8) | in[3]) & 0x3FFF);

    p.tick        = (static_cast<uint32_t>(in[6]) << 24) | (static_cast<uint32_t>(in[7]) << 16) |
                    (static_cast<uint32_t>(in[8]) << 8)  |  static_cast<uint32_t>(in[9]);
    p.bus_mv      = static_cast<uint16_t>((in[10] << 8) | in[11]);
    p.load_mw     = static_cast<uint16_t>((in[12] << 8) | in[13]);
    p.temp_c_x100 = static_cast<int16_t>((in[14] << 8)  | in[15]);
    p.state       = in[16];
    p.fault_flags = in[17];
    return true;
}

} // namespace flatsat
