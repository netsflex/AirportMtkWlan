"""Run the interface TX pump and radio change callback against a two-channel radio."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / "AirportMtkWlan/MtkAwdlInterface.cpp").read_text()
header = (root / "AirportMtkWlan/MtkAwdlInterface.hpp").read_text()
llw = (root / "AirportMtkWlan/MtkLLWInterface.cpp").read_text()
methods = ["void MtkAWDLInterface::publishHomeTx", "bool MtkAWDLInterface::canShareHome",
           "void MtkAWDLInterface::submitVisitPlan",
           "void MtkAWDLInterface::clearLLWTraffic",
           "const uint8_t *MtkAWDLInterface::queuedUnicastPeer",
           "void MtkAWDLInterface::radioChanged", "void MtkAWDLInterface::scheduleDataPump",
           "void MtkAWDLInterface::wakeForPeerReply",
           "void MtkAWDLInterface::serviceData"]
with tempfile.TemporaryDirectory(dir=root / "build") as tmp:
    out = Path(tmp)
    start = header.index("uint32_t dataRxFrames =", header.index("struct PeerObservation"))
    (out / "observation.inc").write_text(header[start:header.index("size_t lastActionLength", start)])
    start = header.index("bool hasDataRoom() const")
    (out / "capacity.inc").write_text(header[start:header.index("\n    }", start)+6])
    bodies = []
    for method in methods:
        start = source.index(method + "(")
        bodies.append(source[start:source.index("\n}\n", start) + 3])
    start = llw.index("UInt32 MtkLLWInterface::submit(")
    bodies.append(llw[start:llw.index("\n}\n", start) + 3])
    # Run the gated detach cleanup without the Skywalk child and its queues.
    start = llw.index("self->llwAudit.detached", llw.index("void MtkAWDLInterface::llwWorker("))
    end = llw.index("for (auto *q : child->queues)", start)
    bodies.append("void MtkAWDLInterface::detachLLW() { auto *self = this;\n" + llw[start:end] + "}")
    (out / "pump.inc").write_text("\n".join(bodies))
    exe = out / "peer-channel-tx"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-I", str(out), "-I", str(root / "include"),
                    str(Path(__file__).with_name("peer-channel-tx.cpp")), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
