"""Compile production C with a register model; never open hardware ports."""
import os
import shlex
import subprocess
from pathlib import Path

def build(folder):
    root=Path(__file__).resolve().parents[3]
    exe=folder / ("protection.exe" if os.name=="nt" else "protection")
    parser=root / "lib/scpi_parser/libscpi"
    sources=[str(p) for p in (parser/"src").glob("*.c")]
    subprocess.run(shlex.split(os.environ.get("CC","gcc"))+[
        "-std=c11","-Wall","-Wextra","-Werror", "-I"+str(root/"src"),
        "-I"+str(parser/"inc"), str(root/"tests/protections/native.c"),
        *sources, "-lm", "-o",str(exe)],check=True)
    return exe

def check(exe, scenario, value=0):
    subprocess.run([str(exe),scenario,str(value)],check=True)

def build_drivers(folder):
    root=Path(__file__).resolve().parents[3]
    exe=folder / ("drivers.exe" if os.name=="nt" else "drivers")
    subprocess.run(shlex.split(os.environ.get("CC","gcc"))+[
        "-std=c11","-Wall","-Wextra","-Werror", "-I"+str(root/"tests/protections/stubs"),
        "-I"+str(root/"src"),str(root/"tests/protections/drivers_native.c"),"-lm","-o",str(exe)],check=True)
    return exe
