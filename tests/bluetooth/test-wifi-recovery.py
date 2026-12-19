"""Exercise the PCI-side recovery policy and bus pulse with simulated USB evidence."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
controller = (root / "AirportMtkWlan/AirportItlwmV2.cpp").read_text()
hal = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()
start = hal.index("int\nMtkMwx::pulseBtSubsystem()")
pulse = hal[start:hal.index("\n}\n", start) + 3]

callbacks = controller[controller.index("void AirportItlwm::startBtRecovery()"):
                       controller.index("bool AirportItlwm::start(IOService *provider)")]
# The PCI driver must never reach into the host controller's register space.
assert "btPortResetAction" not in controller and "AppleUSBXHCIPCI" not in controller
assert controller.count("->pulseBtSubsystem()") == 1
stop = controller[controller.index("void AirportItlwm::stop("):]
assert stop.index("removeEventSource(btTimer)") < stop.index("fHalService->detach(pciNub)")

mock = r"""
#include <cassert>
#include <cerrno>
#include <initializer_list>
#include <cstring>
#include <HAL/MtkBtRecovery.hpp>

enum { MWX_HW_MT7921, MWX_HW_MT7922 };
struct Radio {
    bool sc_memh=true, sc_fw_loaded=true, sc_detaching=false, sc_suspended=false;
    bool sc_sys_suspended=false, sc_stopping=false, sc_resetting=false;
    bool sc_dma_resetting=false, sc_hard_reset=false, sc_is_mt7920=false;
    int sc_hwtype=MWX_HW_MT7922, sc_syspm_req=0, sc_syspm_done=0;
    uint32_t rst=0;
    unsigned writes=0, pulses=0;
};
struct Loop { bool gated=true; bool inGate() const { return gated; } };
struct MtkMwx {
    Radio radio;
    Radio *com=&radio;
    Loop loop;
    Loop *getMainWorkLoop() { return &loop; }
    int pulseBtSubsystem();
};
uint32_t mwx_read(Radio *r, uint32_t reg) { return reg == 0x70002610 ? r->rst : 0; }
void mwx_write(Radio *r, uint32_t reg, uint32_t val) {
    ++r->writes;
    if (reg == 0x70002610) {
        assert(val <= 1 && val != r->rst);
        r->rst = val;
        r->pulses += val;
    }
}
void IOSleep(int ms) { assert(ms == 20); }

constexpr int kIOReturnSuccess = 0;
const char *optOut;
bool PE_parse_boot_argn(const char *arg, void *, size_t) {
    return optOut && !strcmp(optOut,arg);
}
#define OSDynamicCast(type, obj) static_cast<type *>(obj)
#define OSSafeReleaseNULL(obj) do { (obj)=nullptr; } while(0)
struct OSObject { void release() {} };
struct OSData : OSObject {
    uint32_t location = 0;
    unsigned length = 4;
    unsigned getLength() const { return length; }
    const void *getBytesNoCopy() const { return &location; }
};
struct Pci {
    OSData *mapping = nullptr;
    OSObject *copyProperty(const char *key) {
        assert(!strcmp(key,"mtk-bt-usb-location"));
        return mapping;
    }
};
struct IOTimerEventSource {
    unsigned ms=0;
    static IOTimerEventSource *timerEventSource(OSObject *, void (*)(OSObject *, IOTimerEventSource *)) {
        static IOTimerEventSource timer;
        return &timer;
    }
    int setTimeoutMS(unsigned interval) { ms=interval; return 0; }
};
struct TimerLoop {
    int addEventSource(IOTimerEventSource *) { return 0; }
} timerLoop;
TimerLoop *_fWorkloop=&timerLoop;
MtkBtRecovery::Observation sample;
MtkBtRecovery::Observation observeBtPort(uint32_t location) {
    assert(location==0x01b00000);
    return sample;
}
struct AirportItlwm : OSObject {
    Pci pci;
    Pci *pciNub=&pci;
    MtkMwx hw;
    MtkMwx *fHalService=&hw;
    uint32_t btUsbLocation=0;
    IOTimerEventSource *btTimer=nullptr;
    MtkBtRecovery::Recovery btRecovery;
    bool inactive=false;
    bool isInactive() { return inactive; }
    void setProperty(const char *, const char *) {}
    void setProperty(const char *, uint64_t, unsigned) {}
    void startBtRecovery();
    static void btRecoveryFired(OSObject *, IOTimerEventSource *);
    void fire() {
        btTimer->ms=0;
        btRecoveryFired(this,btTimer);
    }
};
"""
cases = r"""
using namespace MtkBtRecovery;
using Action = Recovery::Action;
static Observation emptyPort(uint64_t id=1, uint32_t errors=1) {
    Observation o;
    o.port(id, errors, false);
    return o;
}

int main() {
    AirportItlwm wifi;
    wifi.startBtRecovery();
    assert(!wifi.btTimer);
    OSData data;
    wifi.pci.mapping=&data;
    wifi.startBtRecovery();
    assert(!wifi.btTimer);
    data.location=0x01b00000;
    data.length=3;
    wifi.startBtRecovery();
    assert(!wifi.btTimer);
    data.length=4;
    for (auto *arg : {"-mtkbtportresetoff","-mtknobtsubsysreset","-mtknolatesubsysreset"}) {
        optOut=arg;
        wifi.startBtRecovery();
        assert(!wifi.btTimer);
    }
    optOut=nullptr;
    wifi.startBtRecovery();
    assert(wifi.btTimer && wifi.btTimer->ms==15000);
    sample=emptyPort();
    wifi.fire();
    assert(!wifi.hw.radio.writes && wifi.btTimer->ms==1000);
    wifi.fire();
    assert(wifi.hw.radio.pulses==1 && wifi.btTimer->ms==3000);
    sample.device(true,true);
    wifi.fire();
    assert(!wifi.btTimer->ms && !strcmp(wifi.btRecovery.status, "usb-reappeared"));
    wifi.fire();
    assert(wifi.hw.radio.pulses==1);

    Recovery r;
    const auto empty = emptyPort();
    assert(r.observe(empty) == Action::Stop && !strcmp(r.status, "disabled"));
    for (unsigned i=0; i<10; ++i) {
        r.start();
        assert(r.observe(empty) == Action::Recheck);
        auto usb = empty;
        switch(i) {
        case 0: usb.device(true, MtkBtIds::isKnownMtkBtUsbId(0x0489,0xe0d8)); break;
        case 1: usb.device(false, MtkBtIds::isKnownMtkBtUsbId(0x13d3,0x3568)); break;
        case 2: usb.device(true, false); break;
        case 3: usb.port(2,1,false); break;
        case 4: usb = emptyPort(2); break;
        case 5: usb = emptyPort(1,2); break;
        case 6: usb.missingStats=true; break;
        case 7: usb.firmwareRecovery=true; break;
        case 8: usb = {}; break;
        case 9: usb = emptyPort(1,0); break;
        }
        assert(r.observe(usb) == Action::Stop);
        assert(r.observe(empty) == Action::Stop);
    }
    r.start();
    assert(r.observe(empty) == Action::Recheck);
    r.stop("sleep");
    assert(r.observe(empty) == Action::Stop);
    for (bool reappears : {false,true}) {
        r.start();
        assert(r.observe(empty) == Action::Recheck);
        assert(r.observe(empty) == Action::Pulse);
        auto next = empty;
        if (reappears) next.device(true,true);
        assert(r.observe(next) == Action::Stop);
        assert(!strcmp(r.status, reappears ? "usb-reappeared" : "usb-still-absent"));
        assert(r.observe(empty) == Action::Stop);
    }
    MtkMwx hal;
    auto &radio = hal.radio;
    for (bool *busy : {&radio.sc_detaching, &radio.sc_stopping, &radio.sc_suspended,
                       &radio.sc_sys_suspended, &radio.sc_resetting, &radio.sc_dma_resetting,
                       &radio.sc_hard_reset, &radio.sc_is_mt7920}) {
        *busy=true;
        assert(hal.pulseBtSubsystem() && !radio.writes);
        *busy=false;
    }
    hal.loop.gated=false;
    assert(hal.pulseBtSubsystem() && !radio.writes);
    hal.loop.gated=true;
    radio.sc_syspm_req++;
    assert(hal.pulseBtSubsystem() && !radio.writes);
    radio.sc_syspm_done++;
    radio.sc_fw_loaded=false;
    assert(hal.pulseBtSubsystem() && !radio.writes);
    radio.sc_fw_loaded=true;
    radio.rst=1;
    assert(hal.pulseBtSubsystem() && !radio.writes);
    radio.rst=0;
    assert(!hal.pulseBtSubsystem() && radio.pulses==1 && !radio.rst);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "wifi-recovery"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-I", str(root / "include"),
                    "-x", "c++", "-", "-o", str(exe)], text=True,
                   input=mock + pulse + callbacks + cases, check=True)
    subprocess.run([str(exe)], check=True)
