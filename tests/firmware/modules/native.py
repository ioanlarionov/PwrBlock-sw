"""Compile real firmware C with simulated RTOS/registers; no hardware access."""
import os
from pathlib import Path
import shlex
import re
import subprocess


def build_native(folder, source="test_native.c"):
    root = Path(__file__).resolve().parents[3]
    cmsis = Path(os.environ.get("CMSIS_INCLUDE", str(root / "lib/hal/cmsis_6/CMSIS/RTOS2/Include")))
    exe = folder / ("firmware-tests.exe" if os.name == "nt" else "firmware-tests")
    command = shlex.split(os.environ.get("CC", "gcc"))
    if source == "test_monitor_native.c":
        # Compile the actual callback without unrelated SCPI/board dependencies.
        control = (root / "src/control/control.c").read_text()
        callback = re.search(r"^scpi_result_t SCPI_MeasureCurrentQ\([^\n]*\)\s*\{.*?^\}", control, re.M | re.S)
        assert callback, "Current callback source was not found"
        (folder / "current_callback.h").write_text(callback.group(0))
    subprocess.run(command + ["-std=c11", "-Wall", "-Wextra", "-Werror", "-I" + str(folder),
                   "-I" + str(root / "src"), "-I" + str(cmsis),
                   "-I" + str(root / "lib/scpi_parser/libscpi/inc"),
                   str(root / "tests/firmware" / source), "-lm", "-o", str(exe)], check=True)
    return exe


def verify_case(exe, name):
    subprocess.run([str(exe), name], check=True)
