"""Verify the RXD and Null PM wire formats against their reader."""
from pathlib import Path
import runpy
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
tool = runpy.run_path(str(root / "tools/awdl-tid6.py"))
source = r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdio>
#define __packed __attribute__((packed))
#define __aligned(x) __attribute__((aligned(x)))
#define IEEE80211_ADDR_LEN 6
#define IEEE80211_NWID_LEN 32
#define GENMASK(high, low) ((UINT32_MAX >> (31 - (high))) & (UINT32_MAX << (low)))
#undef le32toh
#define le32toh(x) (uint32_t(x))
#define MTK_AWDL_HAL 1
#include "if_mwxreg.h"
#include <HAL/MtkAwdlBa.hpp>
#include <HAL/MtkAwdlRxBaTrace.hpp>
#include "MtkMwxRxTrace.hpp"
#include "MtkMwxPmTrace.hpp"

int main() {
    MwxLLWIngress trace{};
    MtkAwdl::RxBaTrace ba{};
    const uint8_t sender[6] = {2,3,4,5,6,7}, local[6] = {2,5,4,3,2,1};
    uint32_t storage[64]{};
    auto p = reinterpret_cast<uint8_t *>(storage);
    storage[1] = 13 | MT_RXD1_NORMAL_GROUP_1 | MT_RXD1_NORMAL_GROUP_2 |
        MT_RXD1_NORMAL_GROUP_3 | MT_RXD1_NORMAL_GROUP_4 | MT_RXD1_NORMAL_GROUP_5;
    storage[2] = (7 << 16) | (1 << MT_RXD2_NORMAL_HDR_OFFSET_SHIFT);
    storage[3] = 149 << MT_RXD3_NORMAL_CH_NUM_SHIFT;
    auto f = p + 36 * 4 + 2;
    f[0] = 0x88;
    f[1] = 8;
    memcpy(f + 4, local, 6);
    memcpy(f + 10, sender, 6);
    memcpy(f + 16, MtkAwdl::awdlBssid, 6);
    ItlAWDL::write16(f + 22, 4095 << 4);
    f[24] = 7;
    MwxLLWIngress::Event e{};
    auto inspect = [&](size_t n) { return trace.inspect(e, p, n, sender, local); };
    for (unsigned len = 0; len < 172; ++len) assert(!inspect(len));
    assert(inspect(172));
    storage[2] |= MT_RXD2_NORMAL_HDR_TRANS;
    assert(!inspect(172));
    storage[2] &= ~MT_RXD2_NORMAL_HDR_TRANS;
    f[24] = 6;
    assert(!inspect(172));
    f[24] = 7;
    assert(!trace.inspect(e, p, 172, local, sender));
    for (unsigned i = 0; i < 1025; ++i) {
        MwxLLWIngress::Probe probe;
        assert(trace.inspect(probe.event, p, 172, sender, local));
        probe.begin(trace, ba, 500+i, 7, 2);
        if (!i) continue;  // fill error
        if (i == 1) probe.event.route = MwxLLWIngress::Split;
        else ++ba.data.station[1].received;
    }
    trace.data.timeUS = 2000;
    trace.data.version = 1;
    assert(fwrite(&trace.data, sizeof(trace.data), 1, stdout) == 1);

    MwxPmTrace pm{};
    assert(!pm.begin(4, 17, 1, 2000));
    pm.enabled = true;
    assert(!pm.begin(0, 17, 1, 2000) && !pm.data.outstanding);
    uint8_t tag[16];
    for (unsigned i = 0; i < 16; ++i) tag[i] = pm.begin(4+i, 17+i, 1, 2000+i);
    assert(!pm.begin(32, 99, 1, 2200));
    pm.finish(tag[0], 5, 2700, 0); // mismatched token
    assert(tag[0] && pm.data.outstanding == 16);
    for (unsigned i = 0; i < 16; ++i) pm.finish(tag[i], 4+i, 3000, 0);
    assert(!pm.data.outstanding && pm.data.abandoned == 16);
    auto a = pm.begin(4, 9, 1, 10000);
    pm.timeout(4, 45000);
    pm.dma(a, 4, 9, 47000);
    pm.lastIntrUS = 48900;
    pm.finish(a, 4, 49000, 0, 0, 6);
    assert(!a && pm.data.lateOK == 1);
    auto b = pm.begin(4, 10, 1, 50000);
    assert(b && !pm.data.live[b-1].timeoutUS);
    pm.data.version = 1;
    pm.data.timeUS = 50100;
    assert(fwrite(&pm.data, sizeof(pm.data), 1, stdout) == 1);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "trace"
    subprocess.run(["clang++", "-std=c++14", "-Werror", "-Wall", "-Wextra",
                    "-fsanitize=address,undefined", "-I", str(root / "include"),
                    "-I", str(root / "SimpleMtkWlan/hal_mwx"), "-x", "c++", "-", "-o", str(exe)],
                   input=source.encode(), check=True)
    data = subprocess.check_output([exe])
size = tool["TRACE_HEADER"].size + 1024 * tool["RXD"].size
decode = tool["decode_stage"]
previous = {}
stats, events = decode(data[:size], previous, True)
assert stats["fillError"] == stats["split"] == stats["overwritten"] == 1 and stats["secondary"] == 1023
assert len(events) == 1024 and events[0]["route"] == "split" and events[-1]["route"] == "secondary"
assert events[-1]["sn"] == 4095 and events[-1]["descriptorTid"] == 7 and events[-1]["rxWcid"] == 13
assert events[-1]["channel"] == 149 and events[-1]["flags"] == ["retry", "ampdu"]
assert not decode(data[:size], previous, True)[1]
stats, events = decode(data[size:], {}, True, True)
assert stats["outstanding"] == stats["overflow"] == stats["lateOK"] == 1
assert stats["pending"][0]["generation"] == 19 and stats["pending"][0]["msdu"] == 4
assert events[0]["kind"] == "pmReclaim" and events[-1]["kind"] == "pmFree"
assert events[-1]["count"] == 6 and events[-1]["timeoutUS"] == 45000 and events[-1]["doneUS"] == 49000
assert events[-1]["intrUS"] == 48900 and events[-1]["dmaUS"] == 47000
