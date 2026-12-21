#!/usr/bin/env python3
"""Check USB firmware recovery against retained devices and replacement probes."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "bluetooth/AirportMtkBtFw/AirportMtkBtFw.cpp").read_text()
recovery = src[src.index("namespace {"):src.index("}  // namespace") + 1]
mock = r'''
#include <HAL/MtkBtIds.hpp>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#define IOLog(...) ((void)0)
#define XYLog(...) ((void)0)
#define OSDynamicCast(type,x) (x)
#define OSSafeReleaseNULL(x) do { if (x) (x)->release(); x=nullptr; } while (0)
constexpr int kIOReturnSuccess = 0, gIOServicePlane = 0;
bool disabled, noCall;
bool PE_parse_boot_argn(const char *arg, void *, size_t) {
    assert(!strcmp(arg,"-mtkbtfwresetoff"));
    return disabled;
}
using thread_call_t = void (*)(void *,void *);
int calls;
thread_call_t thread_call_allocate(thread_call_t call, void *) {
    if (noCall) return nullptr;
    ++calls;
    return call;
}
void thread_call_free(thread_call_t) { --calls; }
void *IOMalloc(size_t n) { return malloc(n); }
void IOFree(void *p,size_t) { free(p); }
struct Number {
    uint64_t value;
    uint32_t unsigned32BitValue() { return value; }
    uint64_t unsigned64BitValue() { return value; }
    void release() { delete this; }
};
struct Node {
    std::map<std::string,uint64_t> props;
    unsigned refs=1;
    void retain() { ++refs; }
    void release() { assert(refs > 1); --refs; }
    bool setProperty(const char *name,uint64_t value,unsigned=0) { props[name]=value; return true; }
    void removeProperty(const char *name) { props.erase(name); }
    Number *copyProperty(const char *name) {
        return props.count(name) ? new Number{props.at(name)} : nullptr;
    }
};
struct IOUSBHostDevice: Node {
    Node *port;
    bool gone=false, busy=false;
    int resets=0, error=0;
    IOUSBHostDevice(Node *p,uint32_t location):port(p) { props["locationID"]=location; }
    bool isInactive() { return gone; }
    bool isOpen() { return busy; }
    Node *copyParentEntry(int) { if(port) port->retain(); return port; }
    int reset() { assert(!gone && !busy); ++resets; return error; }
};
struct AirportMtkBtFw: Node {
    uint64_t getRegistryEntryID() { return reinterpret_cast<uintptr_t>(this); }
};
struct BtMtk {
    bool timeout=true;
    int resets=0;
    bool needsRecovery() { return timeout; }
    bool resetForRecovery() { ++resets; return true; }
};
'''
cases = r'''
int main() {
    AirportMtkBtFw owner, retry;
    Node port, second;
    IOUSBHostDevice dev(&port,1), next(&port,1), neighbor(&port,2), other(&second,1);
    IOUSBHostDevice unknown(&port,0), detached(nullptr,1);
    BtMtk bt;
    disabled=true;
    assert(!prepareRecovery(&owner,&dev,&bt));
    disabled=false;
    bt.timeout=false;
    assert(!prepareRecovery(&owner,&dev,&bt));
    bt.timeout=true;
    noCall=true;
    assert(!prepareRecovery(&owner,&dev,&bt));
    noCall=false;
    assert(!prepareRecovery(&owner,&unknown,&bt) && !prepareRecovery(&owner,&detached,&bt));
    IOUSBHostDevice high(&second, 0x80000000u);
    high.props["locationID"] = 0xffffffff80200000ULL;
    assert(recoveryTicket(&high, 1, Ticket::Claim));
    assert(second.props.count("MtkBtFwResetOwner-80200000"));
    recoveryTicket(&high, 1, Ticket::Clear);
    assert(!bt.resets && port.props.empty() && calls==0);
    auto *pending=prepareRecovery(&owner,&dev,&bt);
    assert(pending && bt.resets==1 && dev.refs==2 && owner.refs==2);
    dev.gone=true;
    pending->call(pending,nullptr);
    assert(!dev.resets && !next.resets && dev.refs==1 && owner.refs==1);
    // A replacement object cannot buy another attempt for the same port.
    assert(!prepareRecovery(&retry,&next,&bt) && bt.resets==1);
    auto *onOther=prepareRecovery(&owner,&other,&bt);
    auto *onNeighbor=prepareRecovery(&retry,&neighbor,&bt);
    assert(onOther && onNeighbor && bt.resets==3);
    other.busy=true;
    onOther->call(onOther,nullptr);
    neighbor.error=42;
    onNeighbor->call(onNeighbor,nullptr);
    assert(!other.resets && neighbor.resets==1 && neighbor.props["MtkBtFwResetResult"]==42);
    // A successful handoff reopens the budget and invalidates queued work.
    recoveryTicket(&next,retry.getRegistryEntryID(),Ticket::Clear);
    pending=prepareRecovery(&owner,&next,&bt);
    assert(pending);
    recoveryTicket(&next,retry.getRegistryEntryID(),Ticket::Clear);
    auto *fresh=prepareRecovery(&retry,&next,&bt);
    assert(fresh);
    pending->call(pending,nullptr);
    assert(!next.resets);
    fresh->call(fresh,nullptr);
    assert(next.resets==1 && !prepareRecovery(&owner,&next,&bt));
    assert(calls==0 && owner.refs==1 && retry.refs==1 && next.refs==1 && port.refs==1 && second.refs==1);
}
'''
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "recovery"
    subprocess.run(["clang++", "-std=c++14", "-I", str(root / "include"), "-fsanitize=address,undefined", "-x", "c++",
                    "-", "-o", str(exe)], input=mock+recovery+cases, text=True, check=True)
    subprocess.run([str(exe)], check=True)
print("PASS: firmware recovery eligibility, location budgets, stale callbacks and ownership")
