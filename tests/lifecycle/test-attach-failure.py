"""Exercise firmware failure propagation and controller rebinding on a second probe."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
driver = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()
service = (root / "include/HAL/MtkHalService.cpp").read_text()
airport = (root / "AirportMtkWlan/AirportItlwmV2.cpp").read_text()


def function(source, signature):
    start = source.index(signature)
    return source[start:source.index("\n}", start) + 2]


# Use the actual final attach checks and the callers that own failure cleanup.
attach = function(driver, "bool\nmwx_attach(struct device *parent")
checks = attach[attach.index("error = mwx_preinit(sc);"):]
hal = function(driver, "bool\nMtkMwx::attach(IOPCIDevice *device)")
finish = hal[hal.index('MWX_LOG("HAL attach pci_id='):]
start = airport.index("if (!fHalService->attach(pciNub))")
cleanup_start = airport.index("auto failStart = [&]")
cleanup = airport[cleanup_start:airport.index("\n    };", cleanup_start) + 7]
failure = airport[start:airport.index("attached = true;", start) + len("attached = true;")]
bindings = "\n".join(function(service, signature) for signature in (
    "bool MtkHalService::\ninitWithController(",
    "void MtkHalService::\nreleaseController()",
    "void MtkHalService::\nfree()",
))

source = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>

#define MWX_DEV_LOG(...) ((void)0)
#define MWX_LOG(...) ((void)0)
#define XYLog(...) ((void)0)
#define AIRPORT_WCL 1
#define IEEE80211_ADDR_EQ(a,b) (!memcmp(a,b,6))
#define IEEE80211_IS_MULTICAST(a) ((a)[0] & 1)
#define OSSafeReleaseNULL(p) do { if (p) (p)->release(); (p)=nullptr; } while (0)
unsigned char etheranyaddr[6] = {};
struct device {};
struct mwx_softc : device {
    bool sc_bootstrapping = false;
    bool sc_fw_loaded = false;
    unsigned sc_boot_attempts = 0, sc_boot_replies = 0;
    unsigned sc_mcu_timeouts = 0, sc_boot_last_timeout = 0;
    unsigned sc_boot_rom_waits = 0, sc_boot_rom_timeouts = 0;
    unsigned sc_boot_entry_lpctl = 0, sc_boot_entry_misc = 0;
    const char *sc_boot_rgu_stage = nullptr;
    int sc_boot_rgu_error = 0;
    unsigned char ic_myaddr[6] = {};
};
int preinitResult;
bool loaded;
unsigned char firstByte;
int mwx_preinit(mwx_softc *sc) {
    assert(sc->sc_bootstrapping);
    assert(sc->sc_boot_entry_lpctl == UINT32_MAX && sc->sc_boot_entry_misc == UINT32_MAX);
    sc->sc_boot_entry_lpctl = 4;
    sc->sc_boot_entry_misc = 0;
    sc->sc_boot_attempts = preinitResult == ETIMEDOUT ? 3 : 1;
    sc->sc_mcu_timeouts = preinitResult == ETIMEDOUT ? 3 : 0;
    sc->sc_boot_last_timeout = preinitResult == ETIMEDOUT ? 0x10 : 0;
    sc->sc_boot_replies = loaded ? 1 : 0;
    sc->sc_fw_loaded = loaded;
    sc->ic_myaddr[0] = firstByte;
    return preinitResult;
}
bool mwx_attach(device *, device *self, void *) {
    auto *sc = static_cast<mwx_softc *>(self);
    auto *ic = sc;
    int error;
""" + checks + r"""

bool queueOwned = false;
int allocations = 0, detaches = 0;
struct Ref {
    int refs = 1;
    void retain() { ++refs; }
    void release() { assert(!queueOwned && refs == 2); --refs; }
};
using IOEthernetController = Ref;
using IOWorkLoop = Ref;
using IOCommandGate = Ref;
int failLock = 0, lockAttempt = 0;
int *lck_attr_alloc_init() {
    if (++lockAttempt == failLock) return nullptr;
    ++allocations;
    return new int;
}
int *lck_grp_attr_alloc_init() { return lck_attr_alloc_init(); }
int *lck_grp_alloc_init(const char *, int *) { return lck_attr_alloc_init(); }
int *lck_mtx_alloc_init(int *, int *) { return lck_attr_alloc_init(); }
void lck_attr_free(int *p) { --allocations; delete p; }
void lck_grp_attr_free(int *p) { lck_attr_free(p); }
void lck_grp_free(int *p) { lck_attr_free(p); }
void lck_mtx_free(int *p, int *) { lck_attr_free(p); }
struct super {
    void free() {}
    void stop(void *) { assert(!queueOwned); }
};
struct MtkHalService : super {
    Ref *controller = nullptr, *mainWorkLoop = nullptr, *mainCommandGate = nullptr;
    int *inner_attr = nullptr, *inner_gp_attr = nullptr, *inner_gp = nullptr, *inner_lock = nullptr;
    bool initWithController(Ref *, Ref *, Ref *);
    void releaseController();
    void free();
};
""" + bindings + r"""

struct Pci {
    bool attached = false;
    void setProperty(const char *key, const char *status) {
        assert(queueOwned && !strcmp(key, "MtkWiFiBootstrap"));
        attached = strstr(status, "attached=1") != nullptr;
        assert(strstr(status, "entryLPCTL=0x4 entryMISC=0x0"));
        assert(strstr(status, "rgu=unused rguError=0 romWaits=0 romTimeouts=0"));
        if (preinitResult == ETIMEDOUT)
            assert(strstr(status, "attached=0 attempts=3 polledReplies=0 timeouts=3 lastTimeout=0x10"));
        if (attached)
            assert(strstr(status, "attempts=1 polledReplies=1 timeouts=0 lastTimeout=0x0"));
    }
};
struct Hal : MtkHalService {
    mwx_softc softc, *com = &softc;
    Pci nub;
    void *pci = nullptr;
    void detach(void *) {
        assert(queueOwned && controller && mainCommandGate && mainWorkLoop && !com->sc_bootstrapping);
        queueOwned = false;
        ++detaches;
    }
    bool attach(Pci *device) {
        assert(!queueOwned);
        device->attached = true;
        queueOwned = true;
        """ + finish + r"""
};
struct Interface {
    bool stopped = false, detached = false, released = false;
    void stopWCL() { assert(!stopped); stopped = true; }
    void detach(void *) { assert(!detached && !released); detached = true; }
    void release() { assert(!released && !queueOwned); released = true; }
};
using AirportItlwmSkywalkInterface = Interface;
struct IONetworkController : super {
    void detachInterface(Interface *iface, bool sync) {
        assert(sync);
        iface->detach(this);
    }
};
struct Airport : IONetworkController {
    Hal *fHalService;
    Pci *pciNub;
    void *provider = nullptr;
    explicit Airport(Hal *hal): fHalService(hal), pciNub(&hal->nub) {}
    Interface skywalk, bsd;
    Interface *fNetIf = nullptr, *bsdInterface = nullptr;
    bool timersStopped = false, interfaceDetached = false;
    void stopControllerTimers() { assert(!timersStopped); timersStopped = true; }
    void detachInterface(Interface *iface, bool sync) {
        assert(iface == &skywalk && skywalk.stopped && timersStopped && sync);
        if (bsdInterface) assert(bsd.detached && !bsd.released);
        interfaceDetached = true;
        iface->detach(this);
    }
    void releaseAll() { assert(!fHalService->controller && !allocations && timersStopped); }
    bool start(int stage = -1) {
        bool bound = true, attached = false;
        bool serviceAttached = false, interfaceAttached = false;
        """ + cleanup + r"""
        """ + failure + r"""
        if (stage < 0) return true;
        if (stage >= 1) fNetIf = &skywalk;
        serviceAttached = stage >= 2;
        interfaceAttached = stage >= 3;
        if (stage >= 4) bsdInterface = &bsd;
        return failStart();
    }
};
int main() {
    Hal hal;
    Ref loop;
    for (failLock = 1; failLock <= 4; ++failLock) {
        Ref controller, gate;
        lockAttempt = 0;
        assert(!hal.initWithController(&controller, &loop, &gate));
        assert(!allocations && !hal.controller);
        hal.releaseController();
        assert(controller.refs == 1 && gate.refs == 1 && loop.refs == 1);
    }
    failLock = 0;
    struct Case { int result; bool firmware; unsigned char address; };
    const Case cases[] = {{ETIMEDOUT, false, 0}, {EIO, true, 2}, {0, false, 2},
                          {0, true, 0}, {0, true, 1}, {0, true, 255}};
    for (const auto &c : cases) {
        Ref controller, gate;
        preinitResult = c.result;
        loaded = c.firmware;
        firstByte = c.address;
        int before = detaches;
        assert(hal.initWithController(&controller, &loop, &gate));
        assert(!Airport(&hal).start());
        assert(!hal.nub.attached);
        assert(detaches == before + 1 && !queueOwned);
        assert(controller.refs == 1 && gate.refs == 1 && loop.refs == 1 && !allocations);
    }
    Ref controller, gate;
    preinitResult = 0;
    loaded = true;
    firstByte = 2;
    for (int stage = 0; stage <= 4; ++stage) {
        int before = detaches;
        assert(hal.initWithController(&controller, &loop, &gate));
        assert(!hal.initWithController(&controller, &loop, &gate));
        Airport airport(&hal);
        assert(!airport.start(stage));
        assert(airport.skywalk.stopped == (stage >= 1));
        assert(airport.skywalk.released == (stage >= 1));
        assert(airport.skywalk.detached == (stage >= 2));
        assert(airport.interfaceDetached == (stage >= 3));
        assert(airport.bsd.detached == (stage >= 4) && airport.bsd.released == (stage >= 4));
        assert(!airport.bsdInterface && !airport.fNetIf);
        assert(detaches == before + 1 && !queueOwned);
        assert(controller.refs == 1 && gate.refs == 1 && loop.refs == 1 && !allocations);
    }
    assert(hal.initWithController(&controller, &loop, &gate));
    assert(Airport(&hal).start() && queueOwned && allocations == 4);
    assert(!hal.com->sc_bootstrapping && hal.nub.attached);
    hal.detach(nullptr);
    hal.releaseController();
    hal.free();
    assert(controller.refs == 1 && gate.refs == 1 && loop.refs == 1 && !allocations);
}
"""

with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "attach-failure"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-x", "c++", "-", "-o", str(exe)],
                   input=source, text=True, check=True)
    subprocess.run([str(exe)], check=True)
