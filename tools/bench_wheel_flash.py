"""Check or use a private IWDG-safe OpenOCD profile for the wheel bench."""
import argparse
import hashlib
import importlib.util
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

STOCK_WRITE = re.compile(r"^([ \t]*)mmw 0xe0042008 0x00001800 0[ \t]*$", re.I | re.M)
SAFE_WRITE = "mmw 0xE0042008 0 0x00001800"


def write_profile(stock, directory):
    """Replace only the known STM32F4 debug hook's watchdog-freeze write."""
    text = stock.read_text(encoding="utf-8")
    updated, count = STOCK_WRITE.subn(lambda m: m.group(1) + SAFE_WRITE, text)
    if count != 1:
        raise ValueError("Unsupported stock STM32F4 script: expected exactly one known freeze write")
    target = directory / "target" / "stm32f4x.cfg"
    target.parent.mkdir()
    target.write_text(updated, encoding="utf-8")
    return target


def verify_profile(executable, ble_root, profile, env):
    """Run the exact installed OpenOCD from the flasher cwd, with no target init."""
    try:
        run = subprocess.run(
            [str(executable), "-c", "noinit", "-f", str(ble_root / "robotrace-swd.cfg"),
             "-c", 'echo "BENCH_PROFILE=[find target/stm32f4x.cfg]"',
             "-c", 'echo "BENCH_HOOK_BEGIN"',
             "-c", 'echo [stm32f4x.cpu cget -event examine-end]',
             "-c", 'echo "BENCH_HOOK_END"', "-c", "shutdown"],
            cwd=ble_root, env=env, capture_output=True, text=True, encoding="utf-8",
            errors="replace", check=True, timeout=15,
        )
    except subprocess.CalledProcessError as exc:
        raise ValueError(f"OpenOCD configuration check failed: {exc.stderr.strip()}") from exc
    output = run.stdout + run.stderr
    selected = re.search(r"BENCH_PROFILE=([^\r\n]+)", output)
    hook = re.search(r"BENCH_HOOK_BEGIN\s*(.*?)\s*BENCH_HOOK_END", output, re.S)
    if not selected or Path(selected.group(1).strip()).resolve() != profile.resolve() or not hook:
        raise ValueError("OpenOCD did not select the temporary bench profile")
    active = [line.strip() for line in hook.group(1).splitlines()
              if line.strip() and not line.lstrip().startswith("#")]
    if active != ["mmw 0xE0042004 0x00000007 0", SAFE_WRITE]:
        raise ValueError(f"Unexpected active debug handler: {active}")
    print("OpenOCD noinit passed: private profile selected; watchdog freeze bits are cleared.",
          flush=True)


def require_image(path, expected):
    data = path.read_bytes()
    if not re.fullmatch(r"[0-9a-f]{64}", expected, re.I):
        raise ValueError("A full SHA-256 is required")
    if hashlib.sha256(data).hexdigest() != expected.lower():
        raise ValueError(f"Image SHA-256 mismatch: {path.name}")
    return data


def verify_rollback(ble_root, source, wrapper, sha):
    expected = require_image(source, sha)
    if len(expected) != 512 * 1024:
        raise ValueError("Rollback snapshot is not the complete 512 KiB bank")
    # Import the formatter used by the existing BLE flasher without starting its CLI.
    sys.path.insert(0, str(ble_root))
    try:
        spec = importlib.util.spec_from_file_location("bench_flash_payload", ble_root / "flash-full.py")
        if spec is None or spec.loader is None:
            raise ValueError("Unable to inspect installed BLE flasher")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        if module.flash_payload(wrapper) != expected:
            raise ValueError("Rollback ELF differs from the verified raw snapshot")
    finally:
        sys.path.pop(0)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ble-root", type=Path, required=True)
    parser.add_argument("--openocd", type=Path, required=True)
    parser.add_argument("--stock-scripts", type=Path)
    parser.add_argument("--flash", type=Path, help="bench ELF; omitted means noinit validation only")
    parser.add_argument("--elf-sha256")
    parser.add_argument("--address", help="explicit paired BLE probe address")
    parser.add_argument("--rollback-bin", type=Path)
    parser.add_argument("--rollback-elf", type=Path)
    parser.add_argument("--rollback-sha256")
    parser.add_argument("--supervised", action="store_true",
                        help="operator is present and can cut power immediately")
    args = parser.parse_args(argv)
    try:
        executable = args.openocd.resolve(strict=True)
        ble_root = args.ble_root.resolve(strict=True)
        stock_scripts = (args.stock_scripts or executable.parent.parent / "share" / "openocd" / "scripts")
        stock = stock_scripts / "target" / "stm32f4x.cfg"
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
        env["PATH"] = str(executable.parent) + os.pathsep + env.get("PATH", "")
        resolved = shutil.which("openocd", path=env["PATH"])
        if not resolved or Path(resolved).resolve() != executable:
            raise ValueError("Selected OpenOCD directory cannot be used by the BLE flasher")
        with tempfile.TemporaryDirectory(prefix="robotrace-wheel-bench-") as tmp:
            profile = write_profile(stock, Path(tmp))
            env["OPENOCD_SCRIPTS"] = tmp
            verify_profile(executable, ble_root, profile, env)
            if args.flash is None:
                return 0
            if not all((args.elf_sha256, args.address, args.rollback_bin,
                        args.rollback_elf, args.rollback_sha256, args.supervised)):
                raise ValueError("Writing requires an attended fixture, exact image and probe, and rollback files")
            if not re.fullmatch(r"[0-9a-f]{2}(?::[0-9a-f]{2}){5}", args.address, re.I):
                raise ValueError("Expected a specific BLE probe address")
            elf = args.flash.resolve(strict=True)
            require_image(elf, args.elf_sha256)
            verify_rollback(ble_root, args.rollback_bin, args.rollback_elf, args.rollback_sha256)
            if sha256_path(args.rollback_elf) == args.elf_sha256.lower():
                raise ValueError("Bench and rollback ELF files must be distinct")
            return subprocess.run(
                [sys.executable, "-B", str(ble_root / "flash-full.py"), str(elf), "--address", args.address],
                cwd=ble_root, env=env, check=False,
            ).returncode
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"{exc}\n")


def sha256_path(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


if __name__ == "__main__":
    sys.exit(main())
