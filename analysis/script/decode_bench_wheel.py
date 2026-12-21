"""Validate the RVB1–RVB4 bench snapshot layout and export CSV."""
import argparse
import csv
import hashlib
import json
import statistics
import struct
from pathlib import Path

HEADER = struct.Struct("<8I")
HEADER_V2 = struct.Struct("<10I")
HEADER_V3 = struct.Struct("<11I")
HEADER_V4 = struct.Struct("<17I")
POINT_STATS = struct.Struct("<4H")
ROW = struct.Struct("<hhhH")
ROW_V2 = struct.Struct("<hhhHBB")
ROW_V4 = struct.Struct("<hhhHBBHHHH")
MAGIC = 0x31425652
MAGIC_V2 = 0x32425652
MAGIC_V3 = 0x33425652
MAGIC_V4 = 0x34425652
SWEEP_ROWS_PER_POINT = 1000
SAMPLES = 700
SAMPLES_V2 = 1270
STOPPED = 4
ABORTED = 5
COLUMNS = ("time_ms", "phase", "requested_command", "accel_z_g",
           "left_pulse_per_ms", "right_pulse_per_ms", "left_mps_equivalent",
           "right_mps_equivalent", "supply_mv")
V2_COLUMNS = ("left_pwm_ccr", "right_pwm_ccr", "pwm_period_counts",
              "capture_state", "stop_reason_code")
V3_COLUMNS = ("point_index", "point_time_ms")
V4_COLUMNS = ("left_sense_adc_mean_count", "right_sense_adc_mean_count",
              "left_zero_adc_count", "right_zero_adc_count", "current_adc_ref_mv",
              "current_flags", "left_zero_windows", "right_zero_windows",
              "left_sense_estimate_ma", "right_sense_estimate_ma",
              "bench_low_voltage_mv", "bench_hard_speed_mm_s")
CURRENT_R_EQ_OHM = 1350
CURRENT_MIRROR_RATIO = 10000
ADC_Q4_MASK = 65535

def current_fields(raw, offsets, zero_counts, floor, speed, time):
    left, right, ref, flags = raw
    if (flags & ~7 or (ref != 0 and not 2500 <= ref <= 3600) or
            any(value > 4095 * 16 and value != ADC_Q4_MASK for value in (left, right)) or
            any(value == ADC_Q4_MASK and flags & mask for value, mask in ((left, 1), (right, 2)))):
        raise ValueError(f"invalid motor current record at {time} ms")

    def q4(value):
        return None if value == ADC_Q4_MASK else value / 16

    def nominal_ma(value, zero, mask):
        if not flags & mask or zero == ADC_Q4_MASK or not ref:
            return None
        return (value - zero) / 16 * ref / 4095 * CURRENT_MIRROR_RATIO / CURRENT_R_EQ_OHM

    return (q4(left), q4(right), *(q4(offset) for offset in offsets), ref, flags, *zero_counts,
            nominal_ma(left, offsets[0], 1), nominal_ma(right, offsets[1], 2), floor, speed)



def decode_sweep(data, allow_partial, version=3):
    """Decode full-rate plateaus and per-point 1 ms safety summaries."""
    header, row = (HEADER_V4, ROW_V4) if version == 4 else (HEADER_V3, ROW_V2)
    if len(data) < header.size:
        raise ValueError("sweep snapshot size mismatch")
    _, _, state, reason, count, period, ppm, stopped_command, timer_counts, ceiling, point_count, *extras = (
        header.unpack_from(data))
    floor, speed = 7500, 3500
    current_meta = {}
    if version == 4:
        floor, speed, zero_l, zero_r, n_l, n_r = extras
        if ceiling != 400 or floor not in (6000, 7500) or speed not in (3500, 4500):
            raise ValueError("current snapshot profile mismatch")
        for offset, n in ((zero_l, n_l), (zero_r, n_r)):
            if not 0 <= n <= 400 or (n < 300 and offset != ADC_Q4_MASK) or (
                    n >= 300 and not 1024 * 16 <= offset <= 3072 * 16):
                raise ValueError("invalid current zero calibration")
        current_meta = {
            "low_voltage_mv": floor, "hard_speed_mm_s": speed,
            "left_zero_windows": n_l, "right_zero_windows": n_r,
            "left_zero_adc_count": None if zero_l == ADC_Q4_MASK else zero_l / 16,
            "right_zero_adc_count": None if zero_r == ADC_Q4_MASK else zero_r / 16,
            "current_nominal_gain_mirror": CURRENT_MIRROR_RATIO, "current_nominal_r_eq_ohm": CURRENT_R_EQ_OHM,
            "current_window_adc_samples": 32, "current_is_external_meter": False,
        }
    if (period != 5 or not 20000 <= ppm <= 200000 or not 2 <= timer_counts <= 256 or
            not 200 <= ceiling <= 1000 or ceiling % 100 or point_count != ceiling // 100 + 1 or
            stopped_command % 100 or stopped_command > ceiling):
        raise ValueError("sweep header or command allowlist mismatch")
    expected = point_count * SWEEP_ROWS_PER_POINT
    row_offset = header.size + point_count * POINT_STATS.size
    if len(data) != row_offset + expected * row.size:
        raise ValueError("sweep snapshot size mismatch")
    complete = (state, reason, count, stopped_command) == (STOPPED, 0, expected, ceiling)
    partial = allow_partial and state == ABORTED and 1 <= reason <= 12 and 1 <= count <= expected
    if not (complete or partial):
        raise ValueError(f"sweep incomplete: state={state} reason={reason} count={count} command={stopped_command}")
    if partial and count > (stopped_command // 100 + 1) * SWEEP_ROWS_PER_POINT:
        raise ValueError("sweep contains rows after the recorded stop point")
    limit_pulse = ppm * speed // 1_000_000
    safety = {}
    for point in range(point_count):
        left, right, vmin, vmax = POINT_STATS.unpack_from(data, header.size + point * POINT_STATS.size)
        if (left, right, vmin, vmax) == (0, 0, 65535, 0):
            if point * SWEEP_ROWS_PER_POINT < count:
                raise ValueError(f"missing safety summary for point {point}")
            continue
        if max(left, right) > limit_pulse or not floor <= vmin <= vmax <= 8500:
            raise ValueError(f"invalid safety summary for point {point}")
        safety[str(point * 100)] = {
            "max_abs_left_mps_equivalent": left * 1000 / ppm,
            "max_abs_right_mps_equivalent": right * 1000 / ppm,
            "voltage_min_mv": vmin,
            "voltage_max_mv": vmax,
        }
    status = "complete" if complete else "aborted"
    records = []
    for index in range(count):
        point, within = divmod(index, SWEEP_ROWS_PER_POINT)
        point_time = 850 + within * period
        time = point * 6350 + point_time
        command = point * 100
        z, left, right, voltage, ccr_l, ccr_r, *current = row.unpack_from(data, row_offset + index * row.size)
        limits = safety[str(command)]
        if (abs(z) > 24000 or max(abs(left), abs(right)) > limit_pulse or
                not limits["voltage_min_mv"] <= voltage <= limits["voltage_max_mv"] or
                max(ccr_l, ccr_r) >= timer_counts or (command == 0 and (ccr_l or ccr_r))):
            raise ValueError(f"invalid plateau record at {time} ms")
        base = (time, "plateau", command, z / 1000, left, right, left * 1000 / ppm,
                right * 1000 / ppm, voltage, ccr_l, ccr_r, timer_counts, status, reason,
                point, point_time)
        if version == 4:
            base += current_fields(current, (zero_l, zero_r), (n_l, n_r), floor, speed, time)
        records.append(base)
    return records, ppm, stopped_command, {
        "layout_version": version, "capture_state": status, "stop_reason_code": reason,
        "rows_recorded": count, "timer_period_counts": timer_counts, "command_ceiling": ceiling,
        "planned_points": point_count, "completed_plateaus": count // SWEEP_ROWS_PER_POINT,
        "stopped_command": stopped_command, "point_safety_1ms": safety, **current_meta,
    }


def decode_capture(data, allow_partial=False):
    """Verify format and count, and export only the written prefix of an abort."""
    if len(data) < HEADER.size:
        raise ValueError("snapshot size mismatch")
    magic, version, state, reason, count, period, ppm, command = HEADER.unpack_from(data)
    if period != 5 or not 20000 <= ppm <= 200000:
        raise ValueError("snapshot format or encoder scale mismatch")
    if (magic, version) in ((MAGIC_V3, 3), (MAGIC_V4, 4)):
        return decode_sweep(data, allow_partial, version)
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
    for phase in ("baseline", "cruise", "coast", "plateau"):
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
        if len(rows[0]) == len(COLUMNS + V2_COLUMNS + V3_COLUMNS + V4_COLUMNS):
            for side, field in (("left", "left_sense_estimate_ma"), ("right", "right_sense_estimate_ma")):
                index = (COLUMNS + V2_COLUMNS + V3_COLUMNS + V4_COLUMNS).index(field)
                estimates = [row[index] for row in rows if row[index] is not None]
                result[f"{side}_current_valid_windows"] = len(estimates)
                result[f"{side}_current_signed_mean_nominal_ma"] = statistics.mean(estimates) if estimates else None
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
        version = meta["layout_version"]
        if version >= 3:
            groups = {}
            for row in records:
                groups.setdefault(str(row[2]), []).append(row)
            summary = {"points": {key: summarize(rows)["plateau"] for key, rows in groups.items()}}
        else:
            summary = {"phases": summarize(records)}
        with args.output_csv.open("x", encoding="utf-8", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(COLUMNS + (V2_COLUMNS if version >= 2 else ()) +
                            (V3_COLUMNS if version >= 3 else ()) + (V4_COLUMNS if version >= 4 else ()))
            writer.writerows(records)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    print(json.dumps({"snapshot_sha256": hashlib.sha256(data).hexdigest(),
                      "encoder_pulse_per_m": ppm, "max_requested_command": command,
                      **meta, **summary}, indent=2))


if __name__ == "__main__":
    main()
