#!/usr/bin/env python3
"""Verify that diagnostics stay on the current MediaTek Bluetooth device."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "bluetooth/AirportMtkBtPatcher/AirportMtkBtPatcher.cpp").read_text()
assert "g_btPatchLogSvc" not in src
assert "auto *logDevice = btPatchLogTarget(dev)" in src
assert "isOutHciReq ? btPatchLogTarget(static_cast<IOService *>(that))" in src
assert "IOLockFree(g_btPatchLogLock)" in src
prod = src[src.index("static char       g_btPatchLog"):src.index("static CAirportMtkBtPatcher mtkBtPatcher;")]

mock = r"""
#include <HAL/MtkBtIds.hpp>
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#define IOLog(...) ((void)0)
#define OSDynamicCast(type,value) (value)
#define OSSafeReleaseNULL(x) do { if (x) (x)->release(); x=nullptr; } while (0)
struct IOLock { bool held=false; };
void IOLockLock(IOLock *l) { assert(!l->held); l->held=true; }
void IOLockUnlock(IOLock *l) { assert(l->held); l->held=false; }
struct OSNumber {
    uint32_t val;
    uint32_t unsigned32BitValue() { return val; }
    void release() { delete this; }
};
static unsigned live;
struct OSString {
    std::string text;
    unsigned refs=1;
    explicit OSString(const char *s):text(s) { ++live; }
    static OSString *withCString(const char *s) { return new OSString(s); }
    void release() { if (!--refs) { --live; delete this; } }
};
struct IOService {
    std::map<std::string,uint32_t> props;
    OSString *snapshot=nullptr;
    IOService(uint32_t vid, uint32_t pid):props{{"idVendor",vid},{"idProduct",pid}} {}
    ~IOService() { OSSafeReleaseNULL(snapshot); }
    OSNumber *copyProperty(const char *s) {
        return props.count(s) ? new OSNumber{props.at(s)} : nullptr;
    }
    OSString *getProperty(const char *key) {
        assert(!strcmp(key,"MtkBtPatcherLog"));
        return snapshot;
    }
    bool setProperty(const char *key, OSString *value) {
        assert(!strcmp(key,"MtkBtPatcherLog"));
        ++value->refs;
        OSSafeReleaseNULL(snapshot);
        snapshot=value;
        return true;
    }
};
"""
cases = r"""
int main() {
    IOLock lock;
    g_btPatchLogLock=&lock;
    assert(!btPatchLogTarget(nullptr));
    {
        IOService first(0x13d3,0x3568);
        btPatchLog(btPatchLogTarget(&first),"start\n");
        btPatchLog(btPatchLogTarget(&first),"end\n");
        assert(first.snapshot && first.snapshot->text=="start\nend\n");
    }
    {
        IOService other(0x046d,0xc52b), replacement(0x13d3,0x3568), generic(0x0e8d,0xffff);
        other.props["FirmwareLoaded"]=1;
        btPatchLog(btPatchLogTarget(&other),"unrelated\n");
        assert(!other.snapshot);
        btPatchLog(btPatchLogTarget(&replacement),"new\n");
        assert(replacement.snapshot && replacement.snapshot->text=="new\n");
        assert(!btPatchLogTarget(&generic));
        generic.props["bDeviceClass"]=0xe0;
        generic.props["bDeviceSubClass"]=1;
        assert(!btPatchLogTarget(&generic));
        generic.props["bDeviceProtocol"]=1;
        btPatchLog(btPatchLogTarget(&generic),"generic\n");
        assert(generic.snapshot && generic.snapshot->text=="generic\n");
        for (int i=0;i<1000;++i)
            btPatchLog(btPatchLogTarget(&replacement),"message %d\n",i);
        const auto &text=replacement.snapshot->text;
        assert(text.size()<sizeof(g_btPatchLog) && text.find("message 999\n")!=std::string::npos);
        assert(text.find("generic")==std::string::npos && generic.snapshot->text=="generic\n");
    }
    OSSafeReleaseNULL(g_btPatchSnapshot);
    assert(!lock.held && !live);
}
"""
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "patcher-log"
    subprocess.run(["clang++", "-std=c++14", "-fsanitize=address,undefined", "-Wall", "-Wextra",
                    "-Werror", "-I", str(root / "include"), "-x", "c++", "-", "-o", str(exe)], text=True,
                   input=mock + prod + cases, check=True)
    subprocess.run([exe], check=True)
