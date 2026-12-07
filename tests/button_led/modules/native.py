from pathlib import Path
import subprocess

def verify_native(tmp_path):
    root = Path(__file__).resolve().parents[3]
    exe = tmp_path / "button-led-test"
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I" + str(root / "src"),
                    str(root / "tests/button_led/test_native.c"), str(root / "src/indication/indication.c"),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
