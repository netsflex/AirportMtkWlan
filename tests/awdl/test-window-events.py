"""Check Tahoe window event layout, timing and paired completion."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
ui = (root / "AirportMtkWlan/MtkAwdlInterface.cpp").read_text()
begin = ui.index("void MtkAWDLInterface::postAwEnd(")
end = ui.index("void MtkAWDLInterface::announcementTimerFired(", begin)
shared = ui.index("bool MtkAWDLInterface::canShareHome(")
(root / "build").mkdir(exist_ok=True)
with tempfile.TemporaryDirectory(dir=root / "build", prefix="aw-start-") as tmp:
    out = Path(tmp)
    end_visit = ui.index("\n}\n", ui.index("bool MtkAWDLInterface::serviceVisitPlan(")) + 3
    visits = ui[ui.index("void MtkAWDLInterface::submitVisitPlan("):end_visit]
    (out / "callbacks.inc").write_text(ui[begin:end] + visits + ui[shared:ui.index("\n}\n", shared) + 3])
    exe = out / "window-events"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                    "-I", str(out), "-I", str(root / "include"), str(Path(__file__).with_name("window-events.cpp")),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
