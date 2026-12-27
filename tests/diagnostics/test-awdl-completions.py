"""Exercise the driver's scheduling snapshot with a counting IORegistry sink."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "AirportMtkWlan/MtkAwdlInterface.cpp").read_text()
start = src.index("void MtkAWDLInterface::updateCompletions(")
method = src[start:src.index("\n}", start) + 2]
source = r"""
#include <cassert>
#include <cstdio>
#include <cstring>
#include <HAL/MtkAwdlAnnouncement.hpp>
using UInt64 = uint64_t;
#define IOLog(...) ((void)0)
struct AirportItlwm {};
struct MtkAWDLInterface {
    MtkAwdl::AnnouncementCompletions lastCompletions;
    unsigned peerFirmwareBaseline = 0, writes = 0, visits = 0;
    const char *lastKey = "";
    void serviceVisitPlan(AirportItlwm *) {
        ++visits;
        assert(!lastCompletions.ch149Allowed && lastCompletions.serviceGeneration == 8);
    }
    template<class T> void setProperty(const char *key, T, unsigned = 0) {
        ++writes;
        lastKey = key;
    }
    void updateCompletions(AirportItlwm *, const MtkAwdl::AnnouncementCompletions &, bool initial = false);
};
""" + method + r"""
int main() {
    MtkAWDLInterface a;
    a.updateCompletions(nullptr, a.lastCompletions, true);
    assert(a.writes && !a.visits);
    a.writes = 0;
    auto c = a.lastCompletions;
    c.infraDataBusy = true;
    c.serviceGeneration = 7;
    c.residentPrimaryAckUS = 133;
    c.residentBulkAckUS = 137;
    c.peerLastDataAckUS = 139;
    c.second.lastAckUS = 141;
    c.second.inFlight = 2;
    a.updateCompletions(nullptr, c);
    const auto &last = a.lastCompletions;
    assert(last.infraDataBusy && last.serviceGeneration == 7);
    assert(last.residentPrimaryAckUS == 133 && last.residentBulkAckUS == 137);
    assert(last.peerLastDataAckUS == 139 && last.second.lastAckUS == 141 && last.second.inFlight == 2);
    assert(!a.writes && !a.visits);
    auto check = [&](const char *key) {
        a.updateCompletions(nullptr, c);
        assert(a.writes == 1 && !strcmp(a.lastKey, key));
        a.writes = 0;
        a.updateCompletions(nullptr, c);
        assert(!a.writes);
    };
    ++c.rxBaDiag.inOrder;
    check("MtkAwdlRxBaStats");
    ++c.secondAggTxSent;
    check("MtkAwdlSecondAggTxSent");
    ++c.peerTxStatus.samples;
    check("MtkAwdlPeerTxSamples");
    c.peerRxBaEnabled = false;
    check("MtkAwdlPeerRxBaEnabled");
    c.ch149Allowed = false;
    c.infraDataBusy = false;
    c.serviceGeneration++;
    a.updateCompletions(nullptr, c);
    a.updateCompletions(nullptr, c);
    assert(!last.infraDataBusy && a.visits == 1 && !a.writes);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "snapshot"
    subprocess.run(["clang++", "-std=c++14", "-Werror", "-Wall", "-Wextra",
                    "-fsanitize=address,undefined", "-I", str(root / "include"),
                    "-x", "c++", "-", "-o", str(exe)], input=source.encode(), check=True)
    subprocess.run([exe], check=True)
