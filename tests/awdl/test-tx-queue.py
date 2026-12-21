"""Exercise the shared AWDL frame store and dual-station scheduling policy."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="mtk-awdl-tx-") as tmp:
    exe = Path(tmp) / "tx-queue"
    subprocess.run(["clang++", "-std=c++14", "-O1", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(root / "include"), str(Path(__file__).with_name("tx-queue.cpp")),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=30)
