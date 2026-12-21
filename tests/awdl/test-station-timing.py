"""Check per-station clock calibration and isolation across WCID reuse."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(dir=root / "build") as tmp:
    exe = Path(tmp) / "station-timing"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-I", str(root / "include"),
                    str(Path(__file__).with_name("station-timing.cpp")), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
