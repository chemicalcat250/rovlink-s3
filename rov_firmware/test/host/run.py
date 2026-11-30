"""Run the command loop against simulated UARTs, PWM and sensor snapshots."""

import os
from pathlib import Path
import subprocess


def main():
    project = Path(__file__).resolve().parents[2]
    build = project / ".pio" / "host-tests"
    build.mkdir(parents=True, exist_ok=True)
    cc = os.environ.get("CC", "gcc")
    cxx = os.environ.get("CXX", "g++")
    executable = build / ("protocol_test.exe" if os.name == "nt" else "protocol_test")
    sensor_object = build / "robot_sensors.o"
    common = ["-Wall", "-Wextra", "-Iinclude"]
    source_names = ("BinaryTelemetry", "CommandFrame", "ControlProtocol", "Motor", "MotionController", "SensorReadings", "main")

    subprocess.run(
        [cc, "-std=c11", *common, "-c", "src/robot_sensors.c", "-o", str(sensor_object)],
        cwd=project,
        check=True,
    )
    subprocess.run(
        [
            cxx, "-std=c++11", *common, "-Itest/host",
            "test/host/protocol_test.cpp",
            *(f"src/{name}.cpp" for name in source_names),
            str(sensor_object), "-o", str(executable),
        ],
        cwd=project,
        check=True,
    )
    subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
