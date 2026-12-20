"""Exercise the gated MT7922 shutdown path with busy workers and lost ownership."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()


def body(signature):
    start = src.index(signature)
    return src[start:src.index("\n}", start) + 2]


attach = body("bool\nmwx_attach(")
steps = ["mwx_pci_stop_master(", "mwx_dma_disable(", "mwx_dma_alloc(", "pci_intr_establish(",
         "setBusMasterEnable(true)", "sc_dma_started = true", "mwx_dma_enable("]
assert [attach.index(s) for s in steps] == sorted(attach.index(s) for s in steps)
for file in ("AirportMtkWlan/AirportItlwmV2.cpp", "SimpleMtkWlan/SimpleMtkWlan.cpp"):
    frontend = (root / file).read_text()
    assert "setBusMasterEnable(!MtkMwx::isMT7922Product(" in frontend
    assert "kIOPCICommandBusMaster" not in frontend
for signature in ("int\nmwx_pci_flr(", "static int\nmwx_pci_d3_cycle("):
    assert "mwx_pci_stop_master(sc)" in body(signature)

actual = "\n".join(body(s) for s in ("static bool\nmwx_pci_stop_master(",
                                      "static void\nmwx_halt_wifi(", "void\nMtkMwx::shutdownWiFi()"))
mock = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <string>
using UInt16 = uint16_t;
using IOReturn = int;
struct OSObject {};
enum { MT_CONN_ON_LPCTL, MT_WFDMA0_HOST_INT_ENA, MT_PCIE_MAC_INT_ENABLE,
       kIOPCIConfigCommand, PCIE_LPCR_HOST_OWN_SYNC = 4, MWX_HW_MT7922 = 22,
       kIOPCICommandBusMaster = 4, IFF_RUNNING = 1, kIOReturnSuccess = 0, kIOReturnBusy, kIOReturnCannotLock };
void MWX_DEV_LOG(void *, const char *, ...) {}
void MWX_LOG(const char *, ...) {}
void OSSynchronizeIO() {}
uint64_t elapsed;
bool inGate;
uint64_t mwx_now_us() { return elapsed; }
void IOSleep(unsigned ms) { assert(!inGate); elapsed += ms * 1000; }
std::string events;
struct Pci {
    UInt16 command = 2;
    void setBusMasterEnable(bool enable) { assert(!enable); events += 'B'; }
    UInt16 configRead16(int reg) { assert(reg == kIOPCIConfigCommand); events += 'C'; return command; }
} pci;
struct Gate {
    unsigned blocked = 0;
    template<class Action> int attemptAction(Action action, void *arg) {
        assert(!inGate);
        if (blocked) { --blocked; return kIOReturnCannotLock; }
        inGate = true;
        auto rv = action(nullptr, arg, nullptr, nullptr, nullptr);
        inGate = false;
        return rv;
    }
};
struct Queue { unsigned busy = 0; bool stopped = false; } systemQueue;
bool taskq_try_stop_with_system(Queue *q) {
    assert(inGate && !q->stopped && !systemQueue.stopped);
    if (q->busy || systemQueue.busy) {
        if (q->busy) --q->busy;
        if (systemQueue.busy) --systemQueue.busy;
        return false;
    }
    q->stopped = systemQueue.stopped = true;
    return true;
}
struct mwx_softc {
    Pci *sc_tag = &pci;
    Queue tasks, *sc_nswq = &tasks;
    unsigned sc_hwtype = MWX_HW_MT7922, sc_syspm_req = 0, sc_syspm_done = 0;
    bool sc_memh = true, sc_dma_started = true, sc_suspended = false, sc_bootstrapping = false;
    bool sc_detaching = false, sc_resetting = false, sc_stopping = false, sc_dma_resetting = false;
    struct { struct { unsigned if_flags = IFF_RUNNING; } ic_if; } sc_ic;
    unsigned lpctl = 0;
    bool dmaBusy = false, lost = false;
};
unsigned mwx_read(mwx_softc *s, int reg) {
    assert(reg == MT_CONN_ON_LPCTL && s->sc_memh && !s->sc_suspended);
    events += 'L';
    return s->lpctl;
}
void mwx_write(mwx_softc *s, int reg, unsigned v) {
    assert(!v && !s->lpctl && s->sc_dma_started && inGate);
    events += reg == MT_WFDMA0_HOST_INT_ENA ? 'I' : 'P';
}
int mwx_dma_disable(mwx_softc *s, int force) {
    assert(!force && inGate && s->sc_detaching && s->sc_dma_resetting);
    events += 'D';
    if (s->lost) s->lpctl = 4;
    return s->dmaBusy ? ETIMEDOUT : 0;
}
int mwx_wfsys_reset(mwx_softc *s) {
    assert(inGate && !s->lpctl && !s->dmaBusy);
    events += 'W';
    return 0;
}
struct MtkMwx {
    mwx_softc dev, *com = &dev;
    Gate gate;
    Gate *getMainCommandGate() { return &gate; }
    void shutdownWiFi();
};
"""
cases = r"""
int main() {
    for (int path = 0; path < 12; ++path) {
        events.clear(); elapsed = 0;
        systemQueue = {};
        MtkMwx hal;
        auto &s = hal.dev;
        const char *want = "";
        switch (path) {
        case 0:
            hal.gate.blocked = 2;
            s.tasks.busy = 3;
            systemQueue.busy = 2;
            want = "LIPDLWBC";
            break;
        case 1: s.sc_dma_started = false; break;
        case 2: s.sc_suspended = true; want = "BC"; break;
        case 3: s.lpctl = 4; want = "LBC"; break;
        case 4: s.lpctl = UINT32_MAX; want = "LBC"; break;
        case 5: s.dmaBusy = true; want = "LIPDBC"; break;
        case 6: s.lost = true; want = "LIPDLBC"; break;
        case 7: s.sc_hwtype = 21; break;
        case 8: hal.com = nullptr; break;
        case 9: s.tasks.busy = 500; break;
        case 10: s.sc_resetting = true; break;
        case 11: systemQueue.busy = 500; break;
        }
        hal.shutdownWiFi();
        assert(events == want && !inGate && elapsed <= 100000);
        if (path == 0) assert(elapsed == 5000 && !(s.sc_ic.ic_if.if_flags & IFF_RUNNING));
        if (path >= 9) assert(elapsed == 100000);
        assert(s.tasks.stopped == bool(*want) && systemQueue.stopped == bool(*want));
        if (path >= 9) {
            assert(!s.sc_detaching && !s.sc_dma_resetting && (s.sc_ic.ic_if.if_flags & IFF_RUNNING));
            s.tasks.busy = systemQueue.busy = 0;
            s.sc_resetting = false;
            hal.shutdownWiFi();
            assert(events == "LIPDLWBC" && s.tasks.stopped && systemQueue.stopped);
        }
        if (*want) {
            assert(!s.sc_dma_started && s.sc_suspended);
            hal.shutdownWiFi();
            assert(events == want);
        }
    }
    for (bool mapped : {false, true}) {
        mwx_softc early;
        early.sc_memh = mapped;
        early.sc_dma_started = false;
        events.clear();
        mwx_halt_wifi(&early);
        assert(events == "BC");
    }
    mwx_softc unsafe;
    unsafe.lpctl = 4;
    pci.command = 6;
    events.clear();
    mwx_halt_wifi(&unsafe);
    assert(unsafe.sc_dma_started && events == "LBCBC");
}
"""
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "wifi-shutdown"
    subprocess.run(["clang++", "-std=c++14", "-fsanitize=address,undefined",
                    "-Wall", "-Wextra", "-Werror", "-x", "c++", "-", "-o", str(exe)],
                   input=mock + actual + cases, text=True, check=True)
    subprocess.run([exe], check=True)
