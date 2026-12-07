"""Compile real firmware C with simulated RTOS/registers; no hardware access."""
import os
from pathlib import Path
import shlex
import subprocess


def build_native(folder):
    root = Path(__file__).resolve().parents[3]
    cmsis = Path(os.environ.get("CMSIS_INCLUDE", str(root / "lib/hal/cmsis_6/CMSIS/RTOS2/Include")))
    exe = folder / ("firmware-tests.exe" if os.name == "nt" else "firmware-tests")
    command = shlex.split(os.environ.get("CC", "gcc"))
    subprocess.run(command + ["-std=c11", "-Wall", "-Wextra", "-Werror",
                   "-I" + str(root / "src"), "-I" + str(cmsis),
                   str(root / "tests/firmware/test_native.c"), "-lm", "-o", str(exe)], check=True)
    return exe


def verify_case(exe, name):
    subprocess.run([str(exe), name], check=True)
