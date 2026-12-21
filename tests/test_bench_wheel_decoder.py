import csv
import importlib.util
import json
import pathlib
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "analysis" / "script" / "decode_bench_wheel.py"
SPEC = importlib.util.spec_from_file_location("decode_bench_wheel", SCRIPT)
decoder = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(decoder)


def snapshot(state=4, reason=0, count=700, voltage=8000, left=0, right=0):
    data = bytearray(struct.pack("<8I", 0x31425652, 1, state, reason, count, 5, 91458, 200))
    for i in range(700):
        z = 1000 + (4 if i % 2 else -4)
        data += struct.pack("<hhhH", z, left if 170 <= i < 600 else 0,
                            right if 170 <= i < 600 else 0, voltage)
    return bytes(data)


def snapshot_v2(state=4, reason=0, count=1270, command=100, timer_counts=75):
    data = bytearray(struct.pack("<10I", 0x32425652, 2, state, reason, count, 5,
                                 91458, command, timer_counts, 200))
    for i in range(1270):
        cruise = 170 <= i < 1170
        data += struct.pack("<hhhHBB", 1000, 91 if cruise else 0, 90 if cruise else 0,
                            7770, 6 if cruise and command else 0, 7 if cruise and command else 0)
    return bytes(data)


def sweep_v3(cap=1000, state=4, reason=0, count=None, stopped=None):
    points = cap // 100 + 1
    expected = points * 1000
    count = expected if count is None else count
    stopped = cap if stopped is None else stopped
    data = bytearray(struct.pack("<11I", 0x33425652, 3, state, reason, count, 5,
                                 91458, stopped, 75, cap, points))
    for point in range(points):
        if point * 100 <= stopped:
            data += struct.pack("<4H", point * 10, point * 10, 7700, 7800)
        else:
            data += struct.pack("<4H", 0, 0, 65535, 0)
    for index in range(expected):
        point = index // 1000
        data += struct.pack("<hhhHBB", 1000, point * 10, point * 10, 7770, point, point)
    return bytes(data)


class DecoderTest(unittest.TestCase):
    def test_v3_all_11_plateaus_and_partial_prefix(self):
        rows, _, command, meta = decoder.decode_capture(sweep_v3())
        self.assertEqual((len(rows), command, meta["completed_plateaus"]), (11000, 1000, 11))
        self.assertEqual([rows[i][0] for i in (0, 999, 1000, 10999)], [850, 5845, 7200, 69345])
        self.assertEqual(rows[1000][-2:], (1, 850))
        self.assertEqual(meta["point_safety_1ms"]["1000"]["voltage_min_mv"], 7700)
        self.assertEqual(decoder.summarize(rows[1000:2000])["plateau"]["samples"], 1000)
        raw = sweep_v3(state=5, reason=9, count=2000, stopped=100)
        with self.assertRaises(ValueError):
            decoder.decode_capture(raw)
        rows, _, command, meta = decoder.decode_capture(raw, allow_partial=True)
        self.assertEqual((len(rows), command, meta["completed_plateaus"]), (2000, 100, 2))
        self.assertEqual(set(meta["point_safety_1ms"]), {"0", "100"})
        self.assertEqual(rows[-1][-4:-2], ("aborted", 9))

    def test_v2_plateau_timer_readbacks_and_partial(self):
        data = snapshot_v2()
        rows, ppm, command, meta = decoder.decode_capture(data)
        self.assertEqual((len(rows), ppm, command), (1270, 91458, 100))
        self.assertEqual((rows[170][0], rows[1169][0], rows[1170][0]), (850, 5845, 5850))
        self.assertEqual(decoder.summarize(rows)["cruise"]["samples"], 1000)
        self.assertEqual(decoder.summarize(rows)["cruise"]["left_pwm_duty_percent"], 8.0)
        self.assertEqual(rows[170][-5:], (6, 7, 75, "complete", 0))
        self.assertEqual(meta["capture_state"], "complete")
        raw = snapshot_v2(state=5, reason=2, count=202)
        with self.assertRaises(ValueError):
            decoder.decode_capture(raw)
        partial, _, _, partial_meta = decoder.decode_capture(raw, allow_partial=True)
        self.assertEqual(len(partial), 202)
        self.assertEqual(partial[-1][-2:], ("aborted", 2))
        self.assertEqual(partial_meta["rows_recorded"], 202)
        for wrong in (snapshot_v2(state=5, reason=1, count=0), snapshot_v2(command=300),
                      snapshot_v2(timer_counts=4)):
            with self.assertRaises(ValueError):
                decoder.decode_capture(wrong, allow_partial=True)

    def test_time_phases_and_scale(self):
        rows, ppm, command = decoder.decode(snapshot(left=180, right=160))
        self.assertEqual((len(rows), ppm, command), (700, 91458, 200))
        self.assertEqual([rows[i][1] for i in (99, 100, 169, 170, 599, 600)],
                         ["baseline", "ramp", "ramp", "cruise", "cruise", "coast"])
        self.assertEqual([rows[i][2] for i in (99, 101, 170, 600)], [0, 2, 200, 0])
        self.assertAlmostEqual(rows[170][6], 180000 / ppm)
        self.assertAlmostEqual(decoder.summarize(rows)["cruise"]["z_ac_rms_g"], 0.004)

    def test_reject_incomplete_or_corrupt(self):
        for data in (snapshot()[:-1], b"fail" + snapshot()[4:],
                     snapshot(state=5, reason=1, count=123), snapshot(count=699),
                     snapshot(voltage=7300), snapshot(left=400)):
            with self.subTest(data=data[:32]), self.assertRaises(ValueError):
                decoder.decode(data)

    def test_cli_exports_and_does_not_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            source = pathlib.Path(directory) / "capture.bin"
            dest = pathlib.Path(directory) / "capture.csv"
            source.write_bytes(snapshot(left=180, right=160))
            run = [sys.executable, "-B", str(SCRIPT), str(source), str(dest)]
            first = subprocess.run(run, check=True, capture_output=True, text=True)
            self.assertEqual(json.loads(first.stdout)["phases"]["baseline"]["samples"], 100)
            with dest.open(newline="", encoding="utf-8") as file:
                self.assertEqual(len(list(csv.DictReader(file))), 700)
            self.assertNotEqual(subprocess.run(run, capture_output=True).returncode, 0)


if __name__ == "__main__":
    unittest.main()
