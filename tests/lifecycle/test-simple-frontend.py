"""Exercise the SimpleMtkWlan watchdog, enable retries and partial startup unwind."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "SimpleMtkWlan/SimpleMtkWlan.cpp").read_text()


def method(signature):
    start = src.index(signature)
    return src[start:src.index("\n}", start) + 2]


# Omit PCI configuration, medium selection and saved network preferences.
start = method("bool SimpleMtkWlan::startImpl(")
cleanup = start[start.index("if (_fCommandGate"):start.index("pciNub = OSDynamicCast")]
attach = start[start.index("attached = fHalService->attach("):start.index("OSObject *wifiEntryObject")]
methods = "\n".join(method(signature) for signature in (
    "IOReturn SimpleMtkWlan::enable(", "IOReturn SimpleMtkWlan::disable(",
    "void SimpleMtkWlan::stopWatchdog(", "void SimpleMtkWlan::stop(",
    "void SimpleMtkWlan::releaseAll(",
))

source = r"""
#include <cassert>
#include <initializer_list>

#define XYLog(...) ((void)0)
#define OSMemberFunctionCast(...) nullptr
template<class T> void OSSafeReleaseNULL(T *&p) { delete p; p = nullptr; }
using IOReturn = int;
enum { kIOReturnSuccess, kIOReturnError, kIOReturnUnsupported, kIOReturnNotReady,
       kIONetworkLinkValid, kWatchDogTimerPeriod = 1000 };
enum Failure { None, SuperStart, Attach, Loop, Timer, RegisterTimer, Interface, MissingWatchdog } failure;
struct IOService {};
struct IONetworkInterface {
    bool detached = false;
    ~IONetworkInterface() { assert(detached); }
};
void mtk_dbg_publish() {}

struct IOWorkLoop;
struct Source {
    IOWorkLoop *loop = nullptr;
    bool enabled = false;
    IOWorkLoop *getWorkLoop() { return loop; }
    void enable() { assert(loop); enabled = true; }
    void disable() { enabled = false; }
    ~Source() { assert(!loop); }
};
struct IOTimerEventSource : Source {
    unsigned timeout = 0, arms = 0;
    static IOTimerEventSource *timerEventSource(void *, void *) {
        return failure == Timer ? nullptr : new IOTimerEventSource;
    }
    void setTimeoutMS(unsigned ms) { assert(loop); timeout = ms; ++arms; }
    void cancelTimeout() { timeout = 0; }
    ~IOTimerEventSource() { assert(!timeout && !enabled); }
};
struct IOWorkLoop {
    Source *source = nullptr;
    static IOWorkLoop *workLoop() { return failure == Loop ? nullptr : new IOWorkLoop; }
    int addEventSource(IOTimerEventSource *timer) {
        if (failure == RegisterTimer) return kIOReturnError;
        timer->loop = this;
        source = timer;
        return kIOReturnSuccess;
    }
    void removeEventSource(Source *s) {
        assert(source == s && s->loop == this);
        source = nullptr;
        s->loop = nullptr;
    }
    ~IOWorkLoop() { assert(!source); }
};
static IOWorkLoop *_fWorkloop;
static Source *_fCommandGate;
struct super {
    bool stopped = false;
    bool start(IOService *) {
        assert(!_fWorkloop && !_fCommandGate);
        _fWorkloop = new IOWorkLoop;
        return failure != SuperStart;
    }
    IOReturn enable(IONetworkInterface *) { return kIOReturnUnsupported; }
    IOReturn disable(IONetworkInterface *) { return kIOReturnUnsupported; }
    void stop(IOService *) { assert(!stopped); stopped = true; }
};
struct Hal {
    bool attached = false, running = false, released = false;
    int result = kIOReturnError;
    unsigned attempts = 0;
    bool attach(IOService *) { return attached = (failure != Attach); }
    int enable(IONetworkInterface *iface) {
        assert(iface && attached && _fCommandGate->enabled);
        ++attempts;
        running = result == kIOReturnSuccess;
        return result;
    }
    int disable(IONetworkInterface *) { running = false; return kIOReturnSuccess; }
    void detach(IOService *) {
        assert(attached && !running && _fCommandGate->loop == _fWorkloop);
        attached = false;
    }
    void releaseController() { assert(!attached && !released); released = true; }
    ~Hal() { assert(released); }
};
struct SimpleMtkWlan : super {
    IOService *pciNub = nullptr;
    Hal *fHalService = new Hal;
    IONetworkInterface *fNetIf = nullptr;
    IOWorkLoop *fWatchdogWorkLoop = nullptr;
    IOTimerEventSource *watchdogTimer = nullptr;
    bool attachInterface(IONetworkInterface **iface, bool publish) {
        assert(!publish && watchdogTimer && watchdogTimer->loop == fWatchdogWorkLoop);
        if (failure == Interface) return false;
        *iface = new IONetworkInterface;
        return true;
    }
    void detachInterface(IONetworkInterface *iface, bool sync) {
        assert(sync && iface == fNetIf && !watchdogTimer && fHalService->attached);
        iface->detached = true;
    }
    void setLinkStatus(int) { assert(fHalService && fHalService->attached); }
    void unregistPM() {}
    IOReturn enable(IONetworkInterface *);
    IOReturn disable(IONetworkInterface *);
    void stop(IOService *);
    void stopWatchdog();
    void releaseAll();
    bool start(IOService *provider) {
        """ + cleanup + r"""
        pciNub = provider;
        _fWorkloop->source = _fCommandGate = new Source;
        _fCommandGate->loop = _fWorkloop;
        """ + attach + r"""
        return true;
    }
};
""" + methods + r"""
int main() {
    IOService provider;
    for (auto stage : {Attach, Loop, Timer, RegisterTimer, Interface, MissingWatchdog, None}) {
        SimpleMtkWlan s;
        if (stage == None) {
            failure = SuperStart;
            assert(!s.start(&provider) && !_fWorkloop && !s.stopped);
        }
        failure = stage;
        const bool started = stage == None || stage == MissingWatchdog;
        assert(s.start(&provider) == started);
        if (started) {
            auto *timer = s.watchdogTimer;
            auto *hal = s.fHalService;
            assert(s.enable(s.fNetIf) == kIOReturnError);
            assert(hal->attempts == 1 && !timer->arms && !timer->enabled);
            hal->result = kIOReturnSuccess;
            assert(s.enable(s.fNetIf) == kIOReturnSuccess);
            assert(hal->running && timer->enabled && timer->timeout == kWatchDogTimerPeriod);
            assert(s.disable(s.fNetIf) == kIOReturnSuccess);
            assert(!hal->running && !timer->enabled && !timer->timeout);
            assert(s.enable(s.fNetIf) == kIOReturnSuccess && timer->arms == 2);
            if (stage == MissingWatchdog) {
                s.stopWatchdog();
                assert(s.enable(s.fNetIf) == kIOReturnNotReady && hal->attempts == 3);
            }
            s.stop(&provider);
        }
        assert(s.stopped && !s.watchdogTimer && !s.fWatchdogWorkLoop && !s.fNetIf);
        assert(!s.fHalService && !_fWorkloop && !_fCommandGate);
        assert(s.enable(nullptr) == kIOReturnNotReady && s.disable(nullptr) == kIOReturnSuccess);
    }
}
"""

with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "simple-frontend"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-x", "c++", "-", "-o", str(exe)],
                   input=source, text=True, check=True)
    subprocess.run([str(exe)], check=True)
