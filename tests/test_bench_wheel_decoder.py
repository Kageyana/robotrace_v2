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


class DecoderTest(unittest.TestCase):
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
