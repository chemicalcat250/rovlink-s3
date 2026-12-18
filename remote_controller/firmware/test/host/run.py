"""Run the portable controller tests and the actual ROV command loop on a host."""

import argparse
import os
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--unit", action="store_true", help="skip integration with the ROV firmware")
    options = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    peer = root.parents[1] / "rov_firmware"
    build = root / ".pio" / "host-tests"
    build.mkdir(parents=True, exist_ok=True)
    cc = os.environ.get("CC", "gcc")
    cxx = os.environ.get("CXX", "g++")
    # The tests use assert(), including on compilers that define NDEBUG at -O2.
    common = ["-Wall", "-Wextra", "-Werror", "-O2", "-UNDEBUG", "-Iinclude"]
    sources = ["src/Panel.cpp", "src/Drive.cpp", "src/Remote.cpp", "src/Telemetry.cpp"]

    def run(*args):
        subprocess.run(args, cwd=root, check=True)

    def test(name, *extra, suffix=""):
        exe = build / (name + suffix + (".exe" if os.name == "nt" else ""))
        run(cxx, "-std=c++17", *common, *sources, f"test/host/{name}.cpp", *extra, "-o", exe)
        run(exe)

    test("mix_test")
    test("telemetry_test")
    test("remote_test")
    test("wired_test", "-Itest/host/wired")
    test("screen_test", "src/Screen.cpp")
    test("pages_test", "src/Screen.cpp")
    if not options.unit:
        if not (peer / "src/main.cpp").exists():
            parser.error(f"Missing {peer}. Use --unit for standalone tests.")
        includes = ["-I", peer / "include", "-I", peer / "test/host"]
        sensors = build / "robot_sensors.o"
        run(cc, "-std=c11", *common, *includes, "-c", peer / "src/robot_sensors.c", "-o", sensors)
        names = ("main", "ControlProtocol", "CommandFrame", "Motor", "MotionController",
                 "BinaryTelemetry", "SensorReadings")
        paired = [*includes, *(peer / "src" / (n + ".cpp") for n in names), sensors]
        test("peer_test", *paired)
        test("peer_test", "-DROV_LINK_TEST=1", *paired, suffix="_bench")


if __name__ == "__main__":
    main()
