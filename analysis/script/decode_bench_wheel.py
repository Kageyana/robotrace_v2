"""Convert a completed RVB1 SRAM snapshot into a CSV and print phase statistics."""
import argparse
import csv
import hashlib
import json
import statistics
import struct
from pathlib import Path

HEADER = struct.Struct("<8I")
ROW = struct.Struct("<hhhH")
MAGIC = 0x31425652
SAMPLES = 700
STOPPED = 4


def decode(data):
    """Reject incomplete, mismatched, or implausible captures before exporting."""
    if len(data) != HEADER.size + ROW.size * SAMPLES:
        raise ValueError("snapshot size mismatch")
    magic, version, state, reason, count, period, ppm, command = HEADER.unpack_from(data)
    if (magic, version, period) != (MAGIC, 1, 5) or not 20000 <= ppm <= 200000:
        raise ValueError("snapshot format or encoder scale mismatch")
    if not 100 <= command <= 400:
        raise ValueError("bench command outside the supported range")
    if (state, reason, count) != (STOPPED, 0, SAMPLES):
        raise ValueError(f"capture incomplete: state={state} reason={reason} count={count}")
    records = []
    for index, (z, left, right, millivolts) in enumerate(ROW.iter_unpack(data[HEADER.size:])):
        t = index * period
        phase = ("baseline" if t < 500 else "ramp" if t < 850 else
                 "cruise" if t < 3000 else "coast")
        if not 7500 <= millivolts <= 8500 or abs(z) > 24000:
            raise ValueError(f"invalid sensor reading at {t} ms")
        if max(abs(left), abs(right)) > ppm * 35 // 10000:
            raise ValueError(f"wheel speed above bench limit at {t} ms")
        requested = (0 if phase in {"baseline", "coast"} else
                     (t - 500) * command // 350 if phase == "ramp" else command)
        records.append((t, phase, requested, z / 1000, left, right,
                        left * 1000 / ppm, right * 1000 / ppm, millivolts))
    return records, ppm, command


def summarize(records):
    """Report population standard deviation (demeaned RMS) without filtering."""
    summary = {}
    for phase in ("baseline", "cruise", "coast"):
        rows = [row for row in records if row[1] == phase]
        summary[phase] = {
            "samples": len(rows),
            "z_ac_rms_g": statistics.pstdev(row[3] for row in rows),
            "left_mean_mps_equivalent": statistics.mean(row[6] for row in rows),
            "right_mean_mps_equivalent": statistics.mean(row[7] for row in rows),
            "voltage_min_mv": min(row[8] for row in rows),
            "voltage_max_mv": max(row[8] for row in rows),
        }
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("output_csv", type=Path)
    args = parser.parse_args()
    try:
        data = args.snapshot.read_bytes()
        records, ppm, command = decode(data)
        summary = summarize(records)
        with args.output_csv.open("x", encoding="utf-8", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(("time_ms", "phase", "requested_command", "accel_z_g",
                             "left_pulse_per_ms", "right_pulse_per_ms",
                             "left_mps_equivalent", "right_mps_equivalent", "supply_mv"))
            writer.writerows(records)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    print(json.dumps({"snapshot_sha256": hashlib.sha256(data).hexdigest(),
                      "encoder_pulse_per_m": ppm, "max_requested_command": command,
                      "phases": summary}, indent=2))


if __name__ == "__main__":
    main()
