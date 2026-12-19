"""Exercise the PCI-side recovery policy and bus pulse with simulated USB evidence."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
controller = (root / "AirportMtkWlan/AirportItlwmV2.cpp").read_text()
hal = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()
start = hal.index("int\nMtkMwx::pulseBtSubsystem()")
pulse = hal[start:hal.index("\n}\n", start) + 3]

callbacks = controller[controller.index("namespace {\nuint32_t btNumber"):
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
#include <cstdio>
#include <map>
#include <string>
#include <vector>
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
#define OSDynamicCast(type, obj) dynamic_cast<type *>(obj)
#define OSSafeReleaseNULL(obj) do { if (obj) (obj)->release(); (obj)=nullptr; } while(0)
struct OSObject {
    int refs = 1;
    virtual ~OSObject() { assert(refs == 1); }
    void retain() { ++refs; }
    void release() { assert(refs > 1); --refs; }
};
struct OSData : OSObject {
    const void *bytes;
    unsigned length;
    OSData(const void *p, unsigned n):bytes(p),length(n) {}
    unsigned getLength() const { return length; }
    const void *getBytesNoCopy() const { return bytes; }
};
struct OSString : OSObject {
    const char *text;
    OSString(const char *s):text(s) {}
    const char *getCStringNoCopy() { return text; }
    unsigned getLength() { return strlen(text); }
    bool isEqualTo(const char *s) { return !strcmp(text,s); }
};
struct OSNumber : OSObject {
    uint64_t value;
    OSNumber(uint64_t n):value(n) {}
    uint32_t unsigned32BitValue() { return value; }
};
struct OSDictionary : OSObject {
    std::map<std::string,OSObject *> props;
    OSObject *getObject(const char *key) { return props.count(key) ? props.at(key) : nullptr; }
};
constexpr int gIOServicePlane=0;
struct IORegistryEntry : OSDictionary {
    IORegistryEntry *parent=nullptr, *child=nullptr;
    bool unique=true;
    uint64_t id=reinterpret_cast<uintptr_t>(this);
    uint64_t getRegistryEntryID() { return id; }
    OSObject *getProperty(const char *key) { return getObject(key); }
    OSObject *copyProperty(const char *key) {
        auto *v=getProperty(key);
        if (v) v->retain();
        return v;
    }
    IORegistryEntry *copyParentEntry(int) { if (parent) parent->retain(); return parent; }
    IORegistryEntry *copyChildEntry(int) { if (child) child->retain(); return child; }
    bool isParent(IORegistryEntry *p, int, bool only=false) {
        return p==parent && (!only || unique);
    }
};
struct Services : OSObject {
    std::vector<OSObject *> entries;
    bool valid=true;
    size_t i=0;
    OSObject *getNextObject() { return i<entries.size() ? entries[i++] : nullptr; }
    bool isValid() { return valid; }
} ports, devices;
struct IOService : IORegistryEntry {
    bool host=false, inactive=false;
    bool isInactive() { return inactive; }
    bool metaCast(const char *name) { return host && !strcmp(name,"AppleUSBHostController"); }
    static Services *serviceMatching(const char *name) {
        auto *s = !strcmp(name,"AppleUSBHostPort") ? &ports : &devices;
        s->retain();
        return s;
    }
    static Services *getMatchingServices(Services *s) {
        s->i=0;
        s->retain();
        return s;
    }
};
struct IOPCIDevice : IOService {};
struct IOTimerEventSource : OSObject {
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
struct AirportItlwm : OSObject {
    IOPCIDevice pci;
    IOPCIDevice *pciNub=&pci;
    MtkMwx hw;
    MtkMwx *fHalService=&hw;
    MtkBtRecovery::Target btTarget;
    IOTimerEventSource *btTimer=nullptr;
    MtkBtRecovery::Recovery btRecovery;
    bool inactive=false;
    bool isInactive() { return inactive; }
    std::string status;
    uint32_t location=0;
    void setProperty(const char *key, const char *s) {
        if (!strcmp(key,"MtkBtRecovery")) status=s;
    }
    void setProperty(const char *key, uint64_t n, unsigned) {
        if (!strcmp(key,"MtkBtUsbLocation")) location=n;
    }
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
    o.port = {10, id, 0x01b00000};
    o.failures = errors;
    return o;
}

int main() {
    constexpr char path[]="IOACPIPlane:/_SB/PCI0@0/BRG0@0/XH00@0";
    Target target;
    assert(target.configure(path,sizeof(path),11));
    assert(!target.configure(path,sizeof(path),0));
    assert(!target.configure(path,sizeof(path),256));
    assert(!target.configure(path,13,11));
    assert(!target.configure("IOACPIPlane:/A\0B",16,11));
    char boundary[257];
    memset(boundary,'A',sizeof(boundary));
    memcpy(boundary,path,sizeof(path)-1);
    assert(target.configure(boundary,255,11));
    assert(!target.configure(boundary,256,11));
    assert(!target.configure(boundary,257,11));
    assert(!target.configure("XH00",4,11));

    AirportItlwm wifi;
    wifi.startBtRecovery();
    assert(!wifi.btTimer && wifi.status=="disabled");
    uint32_t port=11;
    OSData number(&port,4), rawPath(path,sizeof(path));
    OSString wanted(path), other("IOACPIPlane:/_SB/PCI0@0/BRG1@0/XH00@0");
    auto &config=wifi.pci.props;
    config["mtk-bt-usb-location"]=&number;
    wifi.startBtRecovery();
    assert(!wifi.btTimer && wifi.status=="invalid-mapping");
    config.clear();
    config["mtk-bt-usb-controller"]=&wanted;
    wifi.startBtRecovery();
    assert(!wifi.btTimer);
    config["mtk-bt-usb-port"]=&number;
    number.length=3;
    wifi.startBtRecovery();
    assert(!wifi.btTimer);
    number.length=4;
    for (auto *arg : {"-mtkbtportresetoff","-mtknobtsubsysreset","-mtknolatesubsysreset"}) {
        optOut=arg;
        wifi.startBtRecovery();
        assert(!wifi.btTimer);
    }
    optOut=nullptr;

    // The old bus number may now belong to a second controller with
    // the same name, the same port number and unrelated USB failures.
    IOPCIDevice first, second;
    first.props["acpi-path"]=&wanted;
    second.props["acpi-path"]=&other;
    IOService host, neighbor, root, wrong, dongle;
    host.host=neighbor.host=true;
    host.parent=&first;
    neighbor.parent=&second;
    root.parent=&host;
    wrong.parent=&neighbor;
    OSNumber loc(0x00b00000), old(0x01b00000), zero(0), failures(3), vid(0x0489), pid(0xe0d8);
    OSDictionary stats, unrelated;
    stats.props["kPortStatAddressFailureCount"]=&zero;
    unrelated.props["kPortStatAddressFailureCount"]=&failures;
    root.props={{"port",&number},{"locationID",&loc},{"port-statistics",&stats}};
    wrong.props={{"port",&number},{"locationID",&old},{"port-statistics",&unrelated}};
    ports.entries={&wrong,&root};
    wifi.startBtRecovery();
    assert(wifi.btTimer && wifi.btTimer->ms==15000);
    wifi.fire();
    assert(wifi.status=="no-address-failure" && !wifi.hw.radio.writes && wifi.location==loc.value);
    stats.props["kPortStatAddressFailureCount"]=&failures;
    config["mtk-bt-usb-controller"]=&rawPath;
    wifi.startBtRecovery();
    wifi.fire();
    loc.value=0x02b00000;
    wifi.fire();
    assert(wifi.status=="port-changed" && !wifi.hw.radio.writes);
    loc.value=0x00b00000;

    auto rejected=[&](const char *reason) {
        wifi.startBtRecovery();
        wifi.fire();
        assert(!wifi.btTimer->ms && wifi.status==reason && !wifi.hw.radio.writes);
    };
    ports.entries={&wrong};
    rejected("port-unconfirmed");
    ports.entries.push_back(&root);
    loc.value=0xffffffff80b00000ULL;
    root.props["MtkBtFwResetOwner-80b00000"]=&failures;
    rejected("firmware-recovery");
    assert(wifi.location==0x80b00000);
    root.props.erase("MtkBtFwResetOwner-80b00000");
    loc.value=0x00b00000;
    second.props["acpi-path"]=&wanted;
    rejected("port-unconfirmed");
    second.props["acpi-path"]=&other;
    host.host=false;
    rejected("port-unconfirmed");
    host.host=true;
    host.unique=false;
    rejected("port-unconfirmed");
    host.unique=true;
    ports.valid=false;
    rejected("port-unconfirmed");
    ports.valid=true;
    root.props["MtkBtFwResetOwner-00b00000"]=&failures;
    rejected("firmware-recovery");
    root.props.erase("MtkBtFwResetOwner-00b00000");
    dongle.props={{"idVendor",&vid},{"idProduct",&pid},{"locationID",&old}};
    dongle.parent=&wrong;
    devices.entries={&dongle};
    rejected("other-bt-present");
    dongle.parent=&root;
    rejected("port-unconfirmed");
    dongle.props["locationID"]=&loc;
    rejected("usb-present");
    devices.entries.clear();
    root.child=&dongle;
    rejected("port-occupied");
    root.child=nullptr;
    wifi.startBtRecovery();
    wifi.fire();
    assert(!wifi.hw.radio.writes && wifi.btTimer->ms==1000);
    wifi.fire();
    assert(wifi.hw.radio.pulses==1 && wifi.btTimer->ms==3000);
    devices.entries={&dongle};
    wifi.fire();
    assert(!wifi.btTimer->ms && wifi.status=="usb-reappeared");
    wifi.fire();
    assert(wifi.hw.radio.pulses==1);

    Recovery r;
    const auto empty = emptyPort();
    assert(r.observe(empty) == Action::Stop && !strcmp(r.status, "disabled"));
    for (unsigned i=0; i<12; ++i) {
        r.start();
        assert(r.observe(empty) == Action::Recheck);
        auto usb = empty;
        switch(i) {
        case 0: usb.device(true, MtkBtIds::isKnownMtkBtUsbId(0x0489,0xe0d8)); break;
        case 1: usb.device(false, MtkBtIds::isKnownMtkBtUsbId(0x13d3,0x3568)); break;
        case 2: usb.device(true, false); break;
        case 3: usb.ambiguous=true; break;
        case 4: usb = emptyPort(2); break;
        case 5: usb = emptyPort(1,2); break;
        case 6: usb.missingStats=true; break;
        case 7: usb.firmwareRecovery=true; break;
        case 8: usb = {}; break;
        case 9: usb = emptyPort(1,0); break;
        case 10: usb.port.hostId++; break;
        case 11: usb.port.location=UINT32_MAX; break;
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
