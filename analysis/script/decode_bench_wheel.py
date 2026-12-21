"""Convert an authenticated-length RVB1/RVB2 bench snapshot into CSV."""
import argparse
import csv
import hashlib
import json
import statistics
import struct
from pathlib import Path

HEADER = struct.Struct("<8I")
HEADER_V2 = struct.Struct("<10I")
ROW = struct.Struct("<hhhH")
ROW_V2 = struct.Struct("<hhhHBB")
MAGIC = 0x31425652
MAGIC_V2 = 0x32425652
SAMPLES = 700
SAMPLES_V2 = 1270
STOPPED = 4
ABORTED = 5
COLUMNS = ("time_ms", "phase", "requested_command", "accel_z_g",
           "left_pulse_per_ms", "right_pulse_per_ms", "left_mps_equivalent",
           "right_mps_equivalent", "supply_mv")
V2_COLUMNS = ("left_pwm_ccr", "right_pwm_ccr", "pwm_period_counts",
              "capture_state", "stop_reason_code")


def decode_capture(data, allow_partial=False):
    """Verify format and count, and export only the written prefix of an abort."""
    if len(data) < HEADER.size:
        raise ValueError("snapshot size mismatch")
    magic, version, state, reason, count, period, ppm, command = HEADER.unpack_from(data)
    if period != 5 or not 20000 <= ppm <= 200000:
        raise ValueError("snapshot format or encoder scale mismatch")
    if (magic, version) == (MAGIC, 1):
        header, row, expected, drive_end = HEADER, ROW, SAMPLES, 3000
        timer_counts = ceiling = None
        if not 100 <= command <= 400:
            raise ValueError("bench command outside the supported range")
    elif (magic, version) == (MAGIC_V2, 2):
        header, row, expected, drive_end = HEADER_V2, ROW_V2, SAMPLES_V2, 5850
        if len(data) < header.size:
            raise ValueError("snapshot size mismatch")
        timer_counts, ceiling = header.unpack_from(data)[-2:]
        if not 2 <= timer_counts <= 256 or ceiling != 200 or command not in (0, 100, 200):
            raise ValueError("bench timer or command allowlist mismatch")
    else:
        raise ValueError("snapshot format or encoder scale mismatch")
    if len(data) != header.size + row.size * expected:
        raise ValueError("snapshot size mismatch")
    complete = (state, reason, count) == (STOPPED, 0, expected)
    partial = (allow_partial and version == 2 and state == ABORTED and
               1 <= reason <= 7 and 1 <= count <= expected)
    if not (complete or partial):
        raise ValueError(f"capture incomplete: state={state} reason={reason} count={count}")
    status = "complete" if complete else "aborted"
    records = []
    for index in range(count):
        z, left, right, millivolts, *pwm = row.unpack_from(data, header.size + row.size * index)
        t = index * period
        phase = ("baseline" if t < 500 else "ramp" if t < 850 else
                 "cruise" if t < drive_end else "coast")
        if not 7500 <= millivolts <= 8500 or abs(z) > 24000:
            raise ValueError(f"invalid sensor reading at {t} ms")
        if max(abs(left), abs(right)) > ppm * 35 // 10000:
            raise ValueError(f"wheel speed above bench limit at {t} ms")
        requested = (0 if phase in {"baseline", "coast"} else
                     (t - 500) * command // 350 if phase == "ramp" else command)
        base = (t, phase, requested, z / 1000, left, right,
                left * 1000 / ppm, right * 1000 / ppm, millivolts)
        if pwm:
            if any(ccr >= timer_counts for ccr in pwm) or (requested == 0 and any(pwm)):
                raise ValueError(f"invalid PWM compare at {t} ms")
            base += (*pwm, timer_counts, status, reason)
        records.append(base)
    return records, ppm, command, {
        "layout_version": version, "capture_state": status, "stop_reason_code": reason,
        "rows_recorded": count, "timer_period_counts": timer_counts, "command_ceiling": ceiling,
    }


def decode(data):
    """Preserve the exact complete-capture interface used for earlier RVB1 data."""
    records, ppm, command, _ = decode_capture(data)
    return records, ppm, command


def summarize(records):
    """Report population standard deviation (demeaned RMS) without filtering."""
    summary = {}
    for phase in ("baseline", "cruise", "coast"):
        rows = [row for row in records if row[1] == phase]
        if not rows:
            continue
        result = {
            "samples": len(rows),
            "z_ac_rms_g": statistics.pstdev(row[3] for row in rows),
            "left_mean_mps_equivalent": statistics.mean(row[6] for row in rows),
            "right_mean_mps_equivalent": statistics.mean(row[7] for row in rows),
            "voltage_min_mv": min(row[8] for row in rows),
            "voltage_max_mv": max(row[8] for row in rows),
        }
        if len(rows[0]) > len(COLUMNS):
            result["left_pwm_duty_percent"] = statistics.mean(row[9] * 100 / row[11] for row in rows)
            result["right_pwm_duty_percent"] = statistics.mean(row[10] * 100 / row[11] for row in rows)
        summary[phase] = result
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("output_csv", type=Path)
    parser.add_argument("--allow-partial", action="store_true", help="include only the written prefix of an RVB2 abort")
    args = parser.parse_args()
    try:
        data = args.snapshot.read_bytes()
        records, ppm, command, meta = decode_capture(data, args.allow_partial)
        summary = summarize(records)
        with args.output_csv.open("x", encoding="utf-8", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(COLUMNS + (V2_COLUMNS if meta["layout_version"] == 2 else ()))
            writer.writerows(records)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    print(json.dumps({"snapshot_sha256": hashlib.sha256(data).hexdigest(),
                      "encoder_pulse_per_m": ppm, "max_requested_command": command,
                      **meta, "phases": summary}, indent=2))


if __name__ == "__main__":
    main()
