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
    extra_sources = []
    if source == "test_scpi_native.c":
        # Use the product callbacks and command spellings with the actual parser.
        control = (root / "src/control/control.c").read_text()
        table = (root / "src/scpi/scpi_def.c").read_text()
        callbacks = ["SCPI_Output", "SCPI_OutputQ", "SCPI_SystemCapabilityQ"]
        parts = [re.search(r"^const char CAPABILITY\[\] = .*?;", control, re.M).group()]
        for callback in callbacks:
            parts.append(re.search(rf"^scpi_result_t {callback}\([^\n]*\)\s*\{{.*?^\}}",
                                   control, re.M | re.S).group())
        parts.append("static const scpi_command_t commands[] = {")
        for pattern, name in re.findall(r'\.pattern\s*=\s*"([^"]+)",\s*\.callback\s*=\s*(\w+)', table):
            if name in callbacks or name.startswith(("output_", "SCPI_StatusQuestionable")) or name == "SCPI_CoreRst":
                parts.append(f'{{.pattern="{pattern}", .callback={name}}},')
        parts.append("SCPI_CMD_LIST_END };")
        (folder / "output_callbacks.h").write_text("\n".join(parts))
        extra_sources = [str(p) for p in (root / "lib/scpi_parser/libscpi/src").glob("*.c")]
    if source == "test_monitor_native.c":
        # Compile the actual callback without unrelated SCPI/board dependencies.
        control = (root / "src/control/control.c").read_text()
        callback = re.search(r"^scpi_result_t SCPI_MeasureCurrentQ\([^\n]*\)\s*\{.*?^\}", control, re.M | re.S)
        assert callback, "Current callback source was not found"
        (folder / "current_callback.h").write_text(callback.group(0))
    subprocess.run(command + ["-std=c11", "-Wall", "-Wextra", "-Werror", "-I" + str(folder),
                   "-I" + str(root / "src"), "-I" + str(cmsis),
                   "-I" + str(root / "lib/scpi_parser/libscpi/inc"),
                   str(root / "tests/firmware" / source), *extra_sources, "-lm", "-o", str(exe)], check=True)
    return exe


def verify_case(exe, name):
    subprocess.run([str(exe), name], check=True)
