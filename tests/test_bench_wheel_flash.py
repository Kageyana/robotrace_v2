"""Offline contract checks for the bench-only OpenOCD profile."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from bench_wheel_flash import SAFE_WRITE, verify_profile, write_profile

STOCK = """
stm32f4x.cpu configure -event examine-end {
    mmw 0xE0042004 0x00000007 0
    mmw 0xE0042008 0x00001800 0
}
"""


class BenchFlashTests(unittest.TestCase):
    def test_profile_changes_only_watchdog_mask(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stock = root / "stock.cfg"
            stock.write_text(STOCK, encoding="utf-8")
            overlay = write_profile(stock, root)
            self.assertEqual(overlay.read_text(), STOCK.replace("mmw 0xE0042008 0x00001800 0", SAFE_WRITE))
            self.assertEqual(stock.read_text(), STOCK)

    def test_refuses_unknown_or_duplicated_vendor_write(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stock = root / "stock.cfg"
            for script in (STOCK.replace("0x00001800", "0x00001000"), STOCK * 2):
                stock.write_text(script, encoding="utf-8")
                with self.assertRaises(ValueError):
                    write_profile(stock, root)

    def test_actual_handler_must_match_and_noinit_is_used(self):
        profile = Path("profile/target/stm32f4x.cfg").resolve()
        root = Path("ble")
        exe = Path("openocd.exe")
        for selected, write, valid in (
            (profile, SAFE_WRITE, True),
            (root / "target/stm32f4x.cfg", SAFE_WRITE, False),
            (profile, "mmw 0xe0042008 0x00001800 0", False),
            (profile, SAFE_WRITE + "\nmmw 0xe0042008 0x1000 0", False),
        ):
            output = (f"BENCH_PROFILE={selected}\nBENCH_HOOK_BEGIN\n"
                      f"mmw 0xE0042004 0x00000007 0\n{write}\nBENCH_HOOK_END\n")
            with patch("bench_wheel_flash.subprocess.run",
                       return_value=subprocess.CompletedProcess([], 0, "", output)) as run:
                if valid:
                    verify_profile(exe, root, profile, {})
                else:
                    with self.assertRaises(ValueError):
                        verify_profile(exe, root, profile, {})
                self.assertEqual(run.call_args.args[0][1:3], ["-c", "noinit"])
                self.assertNotIn("init", run.call_args.args[0])


if __name__ == "__main__":
    unittest.main()
