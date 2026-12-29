import json
from pathlib import Path

REQUIRED_KEYS = [
    "ts_ms",
    "node_id",
    "ax_g",
    "ay_g",
    "az_g",
    "temp_c",
    "bus_v",
    "rpm",
]

def to_icd_v1_and_sidecar(rf_frame: dict) -> tuple[dict, dict]:
    icd = {k: rf_frame[k] for k in REQUIRED_KEYS}
    sidecar = {
        "ts_ms": rf_frame["ts_ms"],
        "node_id": rf_frame["node_id"],
        "rssi_dbm": rf_frame.get("rssi_dbm"),
        "snr_db": rf_frame.get("snr_db"),
    }
    return icd, sidecar

def main() -> None:
    fixture_path = Path(__file__).parent / "fixtures" / "rf_icd_v1_golden.jsonl"
    lines = fixture_path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 1, f"Expected 1 golden frame, got {len(lines)}"

    expected = json.loads(lines[0])
    assert list(expected.keys()) == REQUIRED_KEYS

    sample_rx = {
        **expected,
        "rssi_dbm": -74.0,
        "snr_db": 8.5,
    }
    icd, sidecar = to_icd_v1_and_sidecar(sample_rx)
    assert icd == expected
    assert "rssi_dbm" not in icd and "snr_db" not in icd
    assert sidecar["rssi_dbm"] == -74.0 and sidecar["snr_db"] == 8.5
    print("PASS: RadioLib-to-ICD v1.0 golden fixture verified.")

if __name__ == "__main__":
    main()
