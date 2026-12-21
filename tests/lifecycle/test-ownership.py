"""Exercise the HAL ownership handshake and its bounded PCIe recovery sequence."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()


def body(signature):
    start = src.index(signature)
    return src[start:src.index("\n}", start) + 2]


actual = "\n".join(body(f) for f in (
    "static int\nmwx_bootstrap_poll_reg(", "static int\nmwx_bootstrap_wfsys_reset(",
    "int\nmwx_ensure_drv_own(",
))

mock = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>

enum { MT_CONN_ON_LPCTL = 0x7c060010, MT_CONN_ON_MISC = 0x7c0600f0,
       PCIE_LPCR_HOST_OWN_SYNC = 4, PCIE_LPCR_HOST_CLR_OWN = 2,
       MT_TOP_MISC2_FW_N9_RDY = 3, MWX_MCU_INIT_RETRY_COUNT = 10 };
enum { MWX_HW_MT7921, MWX_HW_MT7922 };
struct IOPCIDevice {} pci;
struct mwx_softc {
    bool sc_bootstrapping = true;
    bool sc_ih = false, sc_dma_started = false, sc_detaching = false, sc_suspended = false;
    const char *sc_boot_rgu_stage = nullptr;
    int sc_boot_rgu_error = 0, rguResult = EIO;
    int sc_hwtype = MWX_HW_MT7922;
    IOPCIDevice *sc_tag = &pci;
    uint32_t lpctl = 0, misc = 0;
    uint32_t sc_boot_entry_lpctl = UINT32_MAX, sc_boot_entry_misc = UINT32_MAX;
    unsigned failures = 0, requests = 0, goneAt = 0;
    int flrError = 0, resetError = 0, handoffError = 0;
    std::string events;
};
uint64_t elapsed = 0;
uint64_t mwx_now_us() { return elapsed; }
void IOSleep(unsigned ms) { elapsed += ms * 1000; }
void MWX_DEV_LOG(mwx_softc *, const char *, ...) {}
uint32_t mwx_read(mwx_softc *s, uint32_t reg) {
    assert(reg == MT_CONN_ON_LPCTL || reg == MT_CONN_ON_MISC);
    return reg == MT_CONN_ON_LPCTL ? s->lpctl : s->misc;
}
int mwx_mcu_fw_pmctrl(mwx_softc *s) {
    s->events += "SET ";
    if (s->handoffError) return s->handoffError;
    s->lpctl = PCIE_LPCR_HOST_OWN_SYNC;
    return 0;
}
int mwx_mcu_drv_pmctrl(mwx_softc *s) {
    s->events += "CLR ";
    if (++s->requests == s->goneAt) return ENXIO;
    if (s->failures) {
        --s->failures;
        return EIO;
    }
    s->lpctl = 0;
    return 0;
}
int mwx_wfsys_reset(mwx_softc *s) {
    s->events += "WFSYS ";
    return s->resetError;
}
int mwx_bootstrap_rgu_reset(mwx_softc *s) {
    s->events += "RGU ";
    s->sc_boot_rgu_stage = s->rguResult ? "idle" : "ok";
    if (!s->rguResult) s->lpctl = 0;
    return s->rguResult;
}
int mwx_pci_flr(mwx_softc *s, IOPCIDevice *dev) {
    assert(dev == &pci);
    s->events += "FLR ";
    return s->flrError;
}
int mwx_pci_d3_cycle(mwx_softc *s, IOPCIDevice *dev) {
    assert(dev == &pci);
    s->events += "D3 ";
    return 0;
}
"""

# Drive the low-level CLR_OWN request with a virtual clock, independently of
# the fault-injection stub used by the recovery sequence.
requests = r"""
namespace request {
#define DEVNAME(sc) "test"
void printf(const char *, ...) {}
void delay(unsigned us) { elapsed += us; }
void mwx_write(mwx_softc *s, unsigned reg, unsigned value) {
    assert(reg == MT_CONN_ON_LPCTL && value == PCIE_LPCR_HOST_CLR_OWN);
    if (++s->requests == s->goneAt) s->lpctl = UINT32_MAX;
    else if (s->requests > s->failures) s->lpctl = 0;
}
int mwx_poll(mwx_softc *s, unsigned reg, unsigned expected, unsigned mask, int) {
    assert(!s->sc_bootstrapping || s->sc_hwtype != MWX_HW_MT7922);
    const unsigned value = mwx_read(s, reg);
    if (s->sc_bootstrapping && value == UINT32_MAX) return ENXIO;
    return (value & mask) == expected ? 0 : ETIMEDOUT;
}
""" + body("int\nmwx_mcu_drv_pmctrl(") + r"""
}
"""

cases = r"""
void check(mwx_softc &s, const char *events, int error = 0, const char *ctx = "attach") {
    assert(mwx_ensure_drv_own(&s, ctx) == error);
    assert(s.events == events);
    if (!error) assert(!(s.lpctl & PCIE_LPCR_HOST_OWN_SYNC));
}
int main() {
    // MT7922 needs a complete firmware image before handing over ownership.
    for (unsigned state : {0u, 1u, 2u, 3u, 0x101u, 0x103u}) {
        mwx_softc host;
        host.misc = state;
        check(host, (state & 3) == 3 ? "SET CLR " : "CLR ");
        mwx_softc fw;
        fw.misc = state;
        fw.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
        check(fw, "CLR ");
        assert(fw.sc_boot_entry_lpctl == PCIE_LPCR_HOST_OWN_SYNC && fw.sc_boot_entry_misc == state);
    }
    mwx_softc missing, inaccessible;
    missing.lpctl = UINT32_MAX;
    inaccessible.misc = UINT32_MAX;
    check(missing, "", ENXIO);
    check(inaccessible, "", ENXIO);
    mwx_softc dropped;
    dropped.misc = 3;
    dropped.handoffError = ENXIO;
    check(dropped, "SET ", ENXIO);

    mwx_softc legacy, resume;
    legacy.sc_hwtype = MWX_HW_MT7921;
    check(legacy, "SET CLR ");
    resume.sc_bootstrapping = false;
    resume.misc = 3;
    check(resume, "", 0, "resume");

    // A successful reset alone cannot authorize DMA. Each step must reclaim ownership.
    auto recovery = [](unsigned failed, const char *events, int error = 0) {
        mwx_softc s;
        s.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
        s.failures = failed;
        check(s, events, error);
        if (!error) {
            mwx_softc gone;
            gone.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
            gone.failures = failed;
            gone.goneAt = failed + 1;
            check(gone, events, ENXIO);
        }
    };
    recovery(0, "CLR ");
    recovery(1, "CLR WFSYS CLR ");
    recovery(2, "CLR WFSYS CLR RGU FLR CLR ");
    recovery(3, "CLR WFSYS CLR RGU FLR CLR WFSYS CLR ");
    recovery(4, "CLR WFSYS CLR RGU FLR CLR WFSYS CLR D3 WFSYS CLR ");
    recovery(5, "CLR WFSYS CLR RGU FLR CLR WFSYS CLR D3 WFSYS CLR ", EIO);
    for (int result : {0, ENXIO}) {
        mwx_softc s;
        s.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
        s.failures = 2;
        s.rguResult = result;
        check(s, "CLR WFSYS CLR RGU ", result);
        assert(s.sc_boot_rgu_error == result);
    }
    for (int skip = 0; skip < 8; ++skip) {
        mwx_softc s;
        s.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
        s.failures = 2;
        const char *ctx = "attach";
        switch (skip) {
        case 0: s.sc_hwtype = MWX_HW_MT7921; break;
        case 1: s.sc_bootstrapping = false; break;
        case 2: s.sc_ih = true; break;
        case 3: s.sc_dma_started = true; break;
        case 4: s.sc_detaching = true; break;
        case 5: s.sc_suspended = true; break;
        case 6: s.sc_boot_rgu_stage = "own"; break;
        case 7: ctx = "resume"; break;
        }
        check(s, "CLR WFSYS CLR FLR CLR ", 0, ctx);
    }
    mwx_softc noFlr;
    noFlr.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
    noFlr.flrError = ENODEV;
    noFlr.failures = 2;
    check(noFlr, "CLR WFSYS CLR RGU FLR D3 WFSYS CLR ");
    mwx_softc isolation;
    isolation.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
    isolation.flrError = ENXIO;
    isolation.failures = 2;
    check(isolation, "CLR WFSYS CLR RGU FLR ", ENXIO);

    mwx_softc resetGone;
    resetGone.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
    resetGone.failures = 1;
    resetGone.resetError = ENXIO;
    check(resetGone, "CLR WFSYS ", ENXIO);

    auto reset = [](uint32_t lpctl, unsigned failures, int error, const char *events) {
        mwx_softc s;
        s.lpctl = lpctl;
        s.failures = failures;
        assert(mwx_bootstrap_wfsys_reset(&s) == error);
        assert(s.events == events);
    };
    reset(0, 0, 0, "WFSYS ");
    reset(4, 0, 0, "WFSYS CLR ");
    reset(4, 1, EIO, "WFSYS CLR ");
    reset(UINT32_MAX, 0, ENXIO, "WFSYS ");

    for (unsigned failed : {0u, 1u, 2u, 10u}) {
        mwx_softc s;
        s.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
        s.failures = failed;
        elapsed = 0;
        assert(request::mwx_mcu_drv_pmctrl(&s) == (failed == 10 ? EIO : 0));
        assert(s.requests == (failed == 10 ? 10 : failed + 1));
        assert(elapsed == 3000 * s.requests + (failed ? 500000 + (failed - 1) * 50000 : 0));
    }
    mwx_softc lost;
    lost.goneAt = 1;
    elapsed = 0;
    assert(request::mwx_mcu_drv_pmctrl(&lost) == ENXIO && !elapsed && lost.requests == 1);
    assert(mwx_bootstrap_poll_reg(&lost, MT_CONN_ON_LPCTL, 4, 4, 10) == ENXIO && !elapsed);
    assert(!request::mwx_mcu_drv_pmctrl(&resume));
    assert(!request::mwx_mcu_drv_pmctrl(&legacy));
    for (bool boot : {false, true}) {
        mwx_softc s;
        s.sc_hwtype = MWX_HW_MT7921;
        s.sc_bootstrapping = boot;
        s.goneAt = 1;
        assert(request::mwx_mcu_drv_pmctrl(&s) == (boot ? ENXIO : 0));
        assert(s.requests == (boot ? 1 : 2));
        s.goneAt = s.requests = 0;
        s.lpctl = PCIE_LPCR_HOST_OWN_SYNC;
        s.failures = MWX_MCU_INIT_RETRY_COUNT;
        assert(request::mwx_mcu_drv_pmctrl(&s) == EIO);
        assert(s.requests == MWX_MCU_INIT_RETRY_COUNT);
    }
}
"""

with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "ownership"
    subprocess.run(["clang++", "-std=c++14", "-fsanitize=address,undefined",
                    "-Wall", "-Wextra", "-Werror", "-x", "c++", "-", "-o", str(exe)],
                   input=mock + actual + requests + cases, text=True, check=True)
    subprocess.run([exe], check=True)
