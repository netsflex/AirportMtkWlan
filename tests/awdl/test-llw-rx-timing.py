"""Verify bounded storage, reconnect retention and IORegistry serialization."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
driver = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()
begin = driver.index("int llw = 0, timing = 0;")
config = driver[begin:driver.index("#endif", begin)]
body = r"""
#include <HAL/MtkLLWRxTiming.hpp>
#include <cassert>
#include <map>
#include <string>
#include <algorithm>

bool enabled(bool mt7922, bool llwArg, int timingArg) {
    constexpr int MWX_HW_MT7922 = 1;
    struct Mock {
        int sc_hwtype;
        MtkAwdl::LLWRxTiming sc_llw_timing;
        struct { bool enabled; } sc_tid7;
    } mock{int(mt7922), {}, {}};
    auto *sc = &mock;
    const auto PE_parse_boot_argn = [&](const std::string &key, int *out, size_t size) {
        assert(size == sizeof(int));
        if (key == "-mtkllw") return llwArg;
        assert(key == "amtk_llw_timing");
        if (timingArg == -1) return false;
        *out = timingArg;
        return true;
    };
    """ + config + r"""
    return sc->sc_llw_timing.enabled;
}

int main() {
    assert(!enabled(false, true, 1));
    assert(!enabled(true, false, 1));
    for (int arg : {-1, 0, 2}) assert(!enabled(true, true, arg));
    assert(enabled(true, true, 1));
    using Trace = MtkAwdl::LLWRxTiming;
    static_assert(sizeof(Trace) < 8192, "Keep timing storage bounded");
    Trace t{};
    const uint8_t a[] = {2,1,2,3,4,5}, b[] = {6,1,2,3,4,5};
    std::map<std::string,std::string> props;
    auto publish = [&](const char *key, const char *value) {
        props[key] = value;
        return true;
    };
    assert(!t.packet(1,a,1,7,false));
    t.event('Q',100,a,1,64,2);
    t.publish(publish, 10000000);
    assert(props.empty() && !t.events);
    t.enabled = true;
    assert(!t.packet(0,a,1,7,false));
    t.event('Q',100,a,4095,64,2);
    auto *p = t.packet(110,a,4095,7,false);
    p->readyUS = 111;
    p->enqueueUS = 115;
    t.event('A',120,a,4095,4095,2);
    t.event('G',150,a,0,4095,1);
    t.event('T',150150,a,4095,1,1);
    p = t.packet(150,a,0,7,false);
    p->readyUS = 150155;
    p->enqueueUS = 150158;
    p = t.packet(125,b,12,16,true);
    p->readyUS = 150159;
    assert(t.bursts == 1 && t.lastRxUS == 150);
    t.publish(publish, 150200);
    assert(props.empty());
    t.publish([](const char *,const char *) {return false;}, 1000200);
    t.publish(publish, 1000201);
    assert(props["MtkLLWRxFirst"] == "burst=1 n=3 110/1/7/4095/0/111/115 150/1/7/0/0/150155/150158 125/2/16/12/1/150159/0");
    assert(props["MtkLLWRxBA"] == "events=4 100/1/Q/4095/64/2 120/1/A/4095/4095/2 150/1/G/0/4095/1 150150/1/T/4095/1/1");
    t.publish([](const char *,const char *) -> bool {assert(false);}, 1000202);
    for (unsigned i=3;i<32;++i) assert(t.packet(150+i,a,i,7,false));
    assert(!t.packet(1000000,a,10,7,false));
    assert(!t.packet(1999999,a,11,7,false));
    t.publish(publish, 1999999);
    const auto pinned = props["MtkLLWRxFirst"];
    assert(std::count(pinned.begin(), pinned.end(), '/') == 32*6);
    for (unsigned n=2;n<=8;++n) assert(t.packet(1999999+(n-1)*1000000,a,5,7,false));
    for (unsigned i=4;i<90;++i) t.event('G',i+1000,b,i,0,1);
    t.publish(publish, 9999999);
    assert(props["MtkLLWRxFirst"] == pinned);
    assert(props["MtkLLWRxRecentA"].find("burst=8 n=1 ") == 0);
    assert(props["MtkLLWRxRecentB"].find("burst=7 n=1 ") == 0);
    const auto &ba = props["MtkLLWRxBA"];
    assert(ba.find("events=90 100/1/Q/") == 0 && ba.find(" 1073/") == std::string::npos);
    assert(ba.find(" 1074/") != std::string::npos && ba.find(" 1089/") != std::string::npos);
    assert(std::count(ba.begin(),ba.end(),'/') == 32*5);
    Trace large{};
    large.enabled = true;
    large.peerNumber = UINT32_MAX-1;
    for (unsigned i=0;i<32;++i) {
        auto *s=large.packet(UINT64_MAX-i,a,4095,16,true);
        s->readyUS=s->enqueueUS=UINT64_MAX;
    }
    large.publish(publish, UINT64_MAX);
    const auto &maxText = props["MtkLLWRxFirst"];
    assert(std::count(maxText.begin(),maxText.end(),'/')==32*6 && maxText.size()<sizeof(large.text)-1);
}
"""
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "timing"
    subprocess.run(["clang++", "-std=c++14", "-Werror", "-Wall", "-Wextra",
                    "-fsanitize=address,undefined", "-I", root / "include",
                    "-x", "c++", "-", "-o", exe], input=body, text=True, check=True)
    subprocess.run([exe], check=True)
