"""Build the ESP32 image and write the matching resource and hash report. Requires PlatformIO."""
import hashlib
import json
import os
import platform
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parent
CHECKS = FIRMWARE.parent / "checks"
CORE = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio")).resolve()
ENV = "esp32dev"


def sha(data):
    return hashlib.sha256(data).hexdigest()


def usage(text, kind):
    matched = re.search(rf"^{kind}:.*?used\s+(\d+) bytes from (\d+) bytes", text, re.MULTILINE)
    if not matched:
        raise RuntimeError("No link resource total for " + kind)
    used, capacity = map(int, matched.groups())
    return {"used_bytes": used, "capacity_bytes": capacity, "free_bytes": capacity - used}


def native_profile(work):
    compiler = os.environ.get("CXX", "c++")
    executable = work / "host-profile"
    subprocess.run([compiler, "-std=c++17", "-O2", FIRMWARE / "test/host/profile.cpp", "-o", executable], check=True)
    result = subprocess.check_output([executable], text=True)
    numbers = {}
    for row in result.splitlines():
        name, median, p95, longest, checksum = row.split()
        if not float(checksum):
            raise RuntimeError("Empty native profile for " + name)
        numbers[name] = dict(zip(("median", "p95", "maximum"), map(float, (median, p95, longest))))
    return {"execution": "native C++ -O2, math only, no device I/O", "os": platform.system(),
            "machine": platform.machine(), "ticks_per_batch": 1000, "batches": 100,
            "microseconds_per_tick_from_batch_means": numbers}


def build():
    with tempfile.TemporaryDirectory(prefix="fs90-build-") as temporary:
        work = Path(temporary).resolve()
        project = work / "firmware"
        shutil.copytree(FIRMWARE / "RoboDogTest", project / "RoboDogTest")
        shutil.copy2(FIRMWARE / "platformio.ini", project / "platformio.ini")
        flags = [f"-ffile-prefix-map={CORE}=/platformio", f"-ffile-prefix-map={work}=/fs90"]
        env = dict(os.environ, PLATFORMIO_BUILD_FLAGS=shlex.join(flags), SOURCE_DATE_EPOCH="1735689600")
        compiled = subprocess.run(["pio", "run", "-j", "4"], cwd=project, env=env, capture_output=True, text=True)
        if compiled.returncode:
            sys.stderr.write(compiled.stdout + compiled.stderr)
            compiled.check_returncode()
        output = re.sub(r"\x1b\[[\d;]*m", "", compiled.stdout)
        print("\n".join(row for row in output.splitlines() if row.startswith(("RAM:", "Flash:"))))
        artifacts = project / ".pio/build" / ENV
        pieces = {0x1000: artifacts / "bootloader.bin", 0x8000: artifacts / "partitions.bin",
                  0xe000: CORE / "packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin",
                  0x10000: artifacts / "firmware.bin"}
        merged = work / "FS90_ESP32_4MB.bin"
        esptool = CORE / "packages/tool-esptoolpy/esptool.py"
        subprocess.run([sys.executable, esptool, "--chip", "esp32", "merge_bin", "-o", merged,
                        "--flash_mode", "dio", "--flash_freq", "40m", "--flash_size", "4MB",
                        *(item for addr, path in pieces.items() for item in (hex(addr), path))], check=True)
        image = merged.read_bytes()
        segments = {}
        for address, path in pieces.items():
            source = path.read_bytes()
            if image[address:address + len(source)] != source:
                raise RuntimeError(f"Wrong merged segment at {address:#x}")
            segments[hex(address)] = sha(source)
        if any(str(folder).encode() in image for folder in (FIRMWARE, CORE, work)):
            raise RuntimeError("A local build path leaked into the image")
        board = json.loads((CORE / "platforms/espressif32/boards/esp32dev.json").read_text())
        sources = sorted((project / "RoboDogTest").iterdir()) + [project / "platformio.ini"]
        report = {
            "board": "ESP32 DevKitC V4 WROOM-32E 4 MB", "platform": "espressif32@6.12.0",
            "pio_result": "SUCCESS", "image_sha256": sha(image), "image_bytes": len(image),
            "flash_offset": 0, "segments_verified": segments,
            "source_sha256": {str(p.relative_to(project)): sha(p.read_bytes()) for p in sources if p.is_file()},
            "app_flash": usage(output, "Flash"), "static_ram": usage(output, "RAM"),
            "configured_cpu_hz": int(board["build"]["f_cpu"].rstrip("L")),
            "scheduled_controller_hz": 50, "physical_board": False,
            "native_profile": native_profile(work),
        }
        shutil.copy2(merged, FIRMWARE / merged.name)
        (CHECKS / "firmware_build.json").write_text(json.dumps(report, indent=2) + "\n")
        print("Verified merged image", report["image_sha256"])


if __name__ == "__main__":
    build()
