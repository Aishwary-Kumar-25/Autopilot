#!/usr/bin/env python3
"""
Build the STM32 firmware image for every board file (and, with --modules, for
the full build minus one module at a time) and print a flash / RAM table.

    python3 tools/firmware_sizes.py              # one row per boards/*.cmake
    python3 tools/firmware_sizes.py --modules    # + what each module costs

Needs the GNU Arm toolchain (arm-none-eabi-gcc; Ubuntu/WSL:
`sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib`).
Build directories go to build-size/<name>. See docs/BUILD_CONFIG.md.
"""
import argparse
import concurrent.futures
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
MODULES = ["ENABLE_VEHICLE_UAV", "ENABLE_VEHICLE_UGV", "ENABLE_VEHICLE_USV", "ENABLE_VEHICLE_ROV",
           "ENABLE_DRIVER_MPU6050", "ENABLE_DRIVER_ICM20689", "ENABLE_DRIVER_BMP280",
           "ENABLE_DRIVER_QMC5883L", "ENABLE_DRIVER_NMEA_GPS", "ENABLE_CAN_DRONECAN"]


def build(name, board, extra, out_dir, jobs):
    bdir = out_dir / name
    cfg = ["cmake", "-S", str(ROOT), "-B", str(bdir), "-DCMAKE_TOOLCHAIN_FILE=" + str(ROOT / "cmake/arm-none-eabi.cmake"),
           "-DSTM32_TARGET=ON", "-DAP_BOARD=" + board, "-DCMAKE_BUILD_TYPE=MinSizeRel"] + extra
    r = subprocess.run(cfg, capture_output=True, text=True)
    if r.returncode != 0:
        return name, None, r.stdout + r.stderr
    r = subprocess.run(["cmake", "--build", str(bdir), "-j", str(jobs)], capture_output=True, text=True)
    m = re.search(r"autopilot_fw \[.*?\]: flash (\d+) B.*?static RAM (\d+) B", r.stdout + r.stderr)
    if r.returncode != 0 or not m:
        return name, None, r.stdout + r.stderr
    return name, (int(m.group(1)), int(m.group(2))), ""


def kb(n):
    return f"{n / 1024:.1f} KB"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--modules", action="store_true", help="also measure each module's cost (full build minus it)")
    ap.add_argument("--out", default=str(ROOT / "build-size"), help="build directory root")
    ap.add_argument("-j", "--jobs", type=int, default=4, help="parallel builds")
    args = ap.parse_args()
    out = pathlib.Path(args.out)

    boards = sorted(p.stem for p in (ROOT / "boards").glob("*.cmake"))
    jobs = [(b, b, []) for b in boards]
    if args.modules:
        jobs.append(("all", "", []))
        jobs += [("no_" + m, "", ["-D" + m + "=OFF"]) for m in MODULES]
        # a rover and a boat share the UGV controller: its cost shows only with both off
        jobs.append(("no_UGV+USV", "", ["-DENABLE_VEHICLE_UGV=OFF", "-DENABLE_VEHICLE_USV=OFF"]))

    results, failed = {}, False
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        for name, size, log in ex.map(lambda j: build(*j, out, 2), jobs):
            results[name] = size
            if size is None:
                failed = True
                print(f"{name}: build failed\n{log[-3000:]}", file=sys.stderr)

    print("| Board | Flash | Static RAM |")
    print("|---|---:|---:|")
    for b in boards:
        if results.get(b):
            print(f"| `{b}` | {kb(results[b][0])} | {kb(results[b][1])} |")
    if args.modules and results.get("all"):
        full = results["all"][0]
        print(f"\nFull build (every module): {kb(full)} flash\n")
        print("| Module | Flash it costs |")
        print("|---|---:|")
        for name, size in results.items():
            if name.startswith("no_") and size:
                print(f"| {name[3:].replace('ENABLE_', '')} | {kb(full - size[0])} |")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
