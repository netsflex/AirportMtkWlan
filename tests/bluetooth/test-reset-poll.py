#!/usr/bin/env python3
"""Exercise the USB register and reset paths against a simulated monotonic clock."""
from pathlib import Path
import subprocess
import tempfile

fw = Path(__file__).resolve().parents[2] / "bluetooth/AirportMtkBtFw"
usb = (fw / "USBDeviceController.cpp").read_text()
bt = (fw / "BtMtk.cpp").read_text()
header = (fw / "BtMtk.h").read_text()

mock = r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <initializer_list>
using u32 = uint32_t;
using IOReturn = int;
constexpr int kIOReturnSuccess=0, kIOReturnTimeout=-1, kIOReturnUnderrun=-2,
    kIOReturnOverrun=-3, kIOUSBTransactionTimeout=-4, kIOReturnNotResponding=-5;
constexpr unsigned kMillisecondScale=1000000, HCI_INIT_TIMEOUT=10000;
constexpr uint8_t kRequestDirectionIn=0x80, kRequestTypeVendor=0x40, kRequestRecipientDevice=0;
#define makeDeviceRequestbmRequestType(a,b,c) ((a)|(b)|(c))
#define XYLog(...) ((void)0)
#define BIT(n) (1u << (n))
#define OSSwapLittleToHostInt32(x) (x)
#define OSSwapHostToLittleInt32(x) (x)
uint64_t clockMs;
void clock_get_uptime(uint64_t *v) { *v=clockMs*kMillisecondScale; }
void clock_interval_to_deadline(u32 ms, int scale, uint64_t *out) { *out=(clockMs+ms)*scale; }
void absolutetime_to_nanoseconds(uint64_t value, uint64_t *out) { *out=value; }
void IOSleep(u32 ms) { clockMs+=ms; }
namespace StandardUSB {
struct DeviceRequest { uint8_t bmRequestType,bRequest; uint16_t wValue,wIndex,wLength; };
}
"""
mock += header[header.index("#define MTK_BT_MISC"):header.index("enum {")]
mock += r"""
struct Device {
    u32 chip=0x7922, bytes=4, polls=0, readyAt=1, cost=0, limit=0, after=0;
    int error=0;
    int deviceRequest(void *, StandardUSB::DeviceRequest &req, void *data, u32 &actual, u32 timeout) {
        const u32 reg=(u32(req.wValue)<<16) | req.wIndex;
        assert(req.wLength==4 && timeout);
        actual=bytes;
        u32 value=0;
        if (reg==MTK_BT_MISC) {
            assert(timeout<=100 && !(polls && clockMs>=limit));
            if (!polls) limit=clockMs+1000;
            assert(clockMs+timeout<=limit);
            if (++polls>=readyAt) value=MTK_BT_RST_DONE;
            clockMs+=cost<timeout ? cost : timeout;
            if (error) return error;
        } else {
            if (polls) ++after;
            if (reg==MTK_BT_READ_DEV_ID) value=chip;
        }
        if (req.bmRequestType & 0x80) memcpy(data, &value, actual<4 ? actual : 4);
        return 0;
    }
};
struct USBDeviceController {
    Device *m_pDevice;
    void *m_pClient=nullptr;
    int controlRequest(uint8_t,uint8_t,uint16_t,uint16_t,void *,uint16_t,u32);
};
struct BtMtk {
    USBDeviceController *m_pUSBDeviceController;
    u32 m_devId;
    bool m_transportTimeout=false;
    bool resetForRecovery();
    bool readDeviceId(u32,u32 *);
    bool regRead(u32,u32 *);
    bool uhwRegRead(u32,u32 *,u32=HCI_INIT_TIMEOUT);
    bool uhwRegWrite(u32,u32);
    bool waitForReset();
    bool subsystemReset(u32);
};
"""
prod = usb[usb.index("IOReturn USBDeviceController::\ncontrolRequest"):usb.index("IOReturn USBDeviceController::\nreadWMTEvent")]
prod += bt[bt.index("static bool btTransportTimeout"):bt.index("bool BtMtk::hciWmtSync")]
prod += bt[bt.index("bool BtMtk::resetForRecovery"):bt.index("bool BtMtk::setup79xxOnce")]
prod += bt[bt.index("bool BtMtk::readDeviceId"):bt.index("OSData *BtMtk::firmwareConvertion")]

cases = r"""
int main() {
    Device dev;
    USBDeviceController usb{&dev};
    BtMtk bt{&usb, dev.chip};
    for (u32 n=0; n<=5; ++n) {
        dev.bytes=n;
        u32 value=0;
        assert(bt.readDeviceId(MTK_BT_READ_DEV_ID,&value)==(n==4));
        assert(bt.uhwRegRead(MTK_BT_SUBSYS_RST,&value)==(n==4));
        assert(bt.uhwRegWrite(MTK_BT_SUBSYS_RST,0)==(n==4));
        assert(!bt.m_transportTimeout);
    }
    for (u32 chip : {0x7922u,0x7961u}) {
        for (int path=0;path<5;++path) {
            dev=Device{};
            bt.m_devId=chip;
            bt.m_transportTimeout=true;
            switch (path) {
            case 0: dev.chip=chip; dev.readyAt=3; break;
            case 1: dev.error=kIOReturnTimeout; dev.cost=100; break;
            case 2: dev.readyAt=51; break;
            case 3: dev.readyAt=51; dev.cost=89; break;
            case 4: dev.chip=0; break;
            }
            assert(bt.resetForRecovery()==(path==0));
            assert(!bt.resetForRecovery());
            assert(dev.polls && clockMs<=dev.limit);
            if (path==0) assert(dev.polls==3);
            if (path==1) assert(dev.polls==1 && !dev.after);
            if (path==2) assert(dev.polls==50 && !dev.after);
            if (path==3) assert(dev.polls<50 && !dev.after);
        }
    }
}
"""
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "reset"
    subprocess.run(["clang++", "-std=c++14", "-fsanitize=address,undefined", "-Wall", "-Wextra",
                    "-Werror", "-x", "c++", "-", "-o", str(exe)], text=True,
                   input=mock + prod + cases, check=True)
    subprocess.run([exe], check=True)
