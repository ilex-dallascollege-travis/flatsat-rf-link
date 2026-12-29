import argparse
import json
import struct
import time
import random
import matplotlib.pyplot as plt

STATES = {0: "LAUNCH", 1: "TRANS_LUNAR", 2: "DESCENT", 3: "SURFACE_OPS", 4: "SAFE_MODE"}

def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc

def pack_sim_frame(seq: int, tick: int, bus_mv: int, load_cw: int, temp_x100: int, state: int, fault: int) -> bytes:
    pkt_id = 0x01A2
    seq_ctrl = (0x3 << 14) | (seq & 0x3FFF)
    data_len = 13
    body = struct.pack(">HHHIHHhBB", pkt_id, seq_ctrl, data_len, tick, bus_mv, load_cw, temp_x100, state, fault)
    crc = crc16_ccitt_false(body)
    return body + struct.pack(">H", crc)

def decode_frame(raw: bytes):
    if len(raw) != 20:
        return None
    if crc16_ccitt_false(raw[:18]) != struct.unpack(">H", raw[18:20])[0]:
        return None
    pkt_id, seq_ctrl, _, tick, bus_mv, load_cw, temp_x100, state, fault = struct.unpack(">HHHIHHhBB", raw[:18])
    return {
        "apid": pkt_id & 0x07FF,
        "seq": seq_ctrl & 0x3FFF,
        "tick": tick,
        "bus_v": bus_mv / 1000.0,
        "load_w": load_cw / 100.0,
        "temp_c": temp_x100 / 100.0,
        "state": STATES.get(state, "UNKNOWN"),
        "fault": bool(fault),
    }

def generate_simulated_stream(n=40):
    random.seed(42)
    fault_latched = False
    for i in range(n):
        if i == 22:
            continue  # Simulate 1 dropped RF packet
        bus_mv = 22400 if i >= 20 else 27200
        if bus_mv < 24000:
            fault_latched = True
        state = 4 if fault_latched else 3
        load_cw = 2500 if fault_latched else 8500
        frame = pack_sim_frame(i, i + 1, bus_mv, load_cw, -2001, state, int(fault_latched))
        rssi = -65.0 - (i * 0.9) + random.uniform(-1.5, 1.5)
        snr = 10.5 - (i * 0.25) + random.uniform(-0.5, 0.5)
        yield f"RX,{frame.hex()},{rssi:.2f},{snr:.2f}"

def plot_results(records, out_path="rf_link_verification.png"):
    ticks = [r["tick"] for r in records]
    rssi = [r["rssi"] for r in records]
    snr = [r["snr"] for r in records]
    bus_v = [r["bus_v"] for r in records]
    load_w = [r["load_w"] for r in records]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    ax1.plot(ticks, rssi, color="#1f77b4", marker="o", markersize=3, label="RSSI (dBm)")
    ax1.set_ylabel("RSSI (dBm)", color="#1f77b4")
    ax1.grid(True, alpha=0.3)
    ax1_r = ax1.twinx()
    ax1_r.plot(ticks, snr, color="#ff7f0e", linestyle="--", label="SNR (dB)")
    ax1_r.set_ylabel("SNR (dB)", color="#ff7f0e")
    ax1.set_title("FlatSat 915 MHz LoRa RF Link Telemetry & Autonomous SAFE_MODE Verification")

    ax2.plot(ticks, bus_v, color="#2ca02c", label="Bus Voltage (V)")
    ax2.axhline(24.0, color="#d62728", linestyle=":", label="Fault Threshold (24.0 V)")
    ax2.set_ylabel("Bus Voltage (V)", color="#2ca02c")
    ax2.set_xlabel("Telemetry Tick (1 Hz)")
    ax2.grid(True, alpha=0.3)
    ax2_r = ax2.twinx()
    ax2_r.step(ticks, load_w, where="post", color="#9467bd", label="Power Load (W)")
    ax2_r.set_ylabel("Load (W)", color="#9467bd")

    fig.tight_layout()
    plt.savefig(out_path, dpi=150)
    print(f"[OK] Saved verification plot to {out_path}")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", help="Serial COM port (e.g. COM4)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--simulate", action="store_true", help="Run dry-run RF simulation")
    args = parser.parse_args()

    records = []
    if args.simulate:
        lines = generate_simulated_stream(40)
    else:
        import serial
        ser = serial.Serial(args.port, args.baud, timeout=2)
        lines = (ser.readline().decode(errors="ignore").strip() for _ in iter(int, 1))

    with open("rf_telemetry.jsonl", "w", encoding="utf-8") as logf:
        try:
            for line in lines:
                if not line.startswith("RX,"):
                    continue
                _, hex_str, rssi_s, snr_s = line.split(",")
                decoded = decode_frame(bytes.fromhex(hex_str))
                if not decoded:
                    print("[WARN] CRC-16 mismatch - frame rejected")
                    continue
                decoded["rssi"] = float(rssi_s)
                decoded["snr"] = float(snr_s)
                decoded["ts"] = round(time.time(), 3)
                records.append(decoded)
                logf.write(json.dumps(decoded) + "\n")
        except KeyboardInterrupt:
            pass

    if records:
        expected = (records[-1]["seq"] - records[0]["seq"]) + 1
        pdr = (len(records) / expected) * 100.0
        print(f"[SUMMARY] Valid Frames: {len(records)}/{expected} ({pdr:.1f}% PDR) | Min RSSI: {min(r['rssi'] for r in records):.1f} dBm")
        plot_results(records)

if __name__ == "__main__":
    main()
