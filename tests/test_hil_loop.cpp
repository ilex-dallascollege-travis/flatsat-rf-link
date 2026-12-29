#include <cassert>
#include <cstdio>
#include "../include/ccsds_fsm.hpp"

using namespace flatsat;

int main() {
    // 1. Verify CRC-16/CCITT-FALSE standard check vector
    const uint8_t check_str[] = "123456789";
    assert(crc16_ccitt_false(check_str, 9) == 0x29B1);

    // 2. Nominal SURFACE_OPS frame (27.2 V, -20.01 C)
    ConOpsFSM fsm;
    TelemetryPayload p1 = fsm.step(1, 27200, -2001);
    assert(p1.state == static_cast<uint8_t>(MissionState::SURFACE_OPS));
    assert(p1.load_mw == 8500);
    assert(p1.fault_flags == 0x00);

    uint8_t frame[FRAME_SIZE]{};
    pack_ccsds_frame(DEFAULT_APID, 0, p1, frame);

    uint16_t apid = 0, seq = 0;
    TelemetryPayload decoded{};
    assert(unpack_ccsds_frame(frame, apid, seq, decoded));
    assert(apid == DEFAULT_APID && seq == 0 && decoded.bus_mv == 27200 && decoded.temp_c_x100 == -2001);

    // 3. Inject <24.0 V bus sag -> autonomous SAFE_MODE (85 W -> 25 W)
    TelemetryPayload p2 = fsm.step(2, 22400, -2001);
    assert(p2.state == static_cast<uint8_t>(MissionState::SAFE_MODE));
    assert(p2.load_mw == 2500);
    assert(p2.fault_flags == 0x01);

    pack_ccsds_frame(DEFAULT_APID, 1, p2, frame);
    assert(unpack_ccsds_frame(frame, apid, seq, decoded));
    assert(decoded.state == static_cast<uint8_t>(MissionState::SAFE_MODE));

    // 4. Simulate 1-bit RF noise corruption -> CRC must reject
    frame[10] ^= 0x01;
    assert(!unpack_ccsds_frame(frame, apid, seq, decoded));

    std::printf("[PASS] All 4 FlatSat CCSDS + ConOps FSM tests passed (CRC check 0x29B1).\n");
    return 0;
}
