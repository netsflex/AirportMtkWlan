"""Run the MT7922 attach-only reset against a fault-injected PCI BAR."""
from pathlib import Path
import subprocess
import tempfile

hal = Path(__file__).resolve().parents[2] / "SimpleMtkWlan/hal_mwx"
src = (hal / "MtkMwx.cpp").read_text()
regs = (hal / "if_mwxreg.h").read_text().split("enum mt76_txq_id")[0]


def body(sig):
    start = src.index(sig)
    return src[start:src.index("\n}", start) + 2]


mock = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <string>
#define DEVNAME(sc) "test"
#define nitems(a) int(sizeof(a)/sizeof((a)[0]))
#define MWX_DEV_LOG(...) ((void)0)
#define panic(...) abort()
#define printf(...) ((void)0)
uint64_t elapsed;
uint64_t mwx_now_us() { return elapsed; }
void delay(unsigned us) { elapsed += us; }
void IOSleep(unsigned ms) { elapsed += ms * 1000; }
enum { MWX_HW_MT7922 = 22 };
constexpr uint32_t saved = 0x18451800, selected = 0x18457000, halt = 1u << 18;
enum Fault { Good, Isolation, WrongIP, LostIP, HaltIgnored, DmaTx, DmaRx, Inner, Outer,
    Drain, Gone, BadMap, Held, MissingAssert, LateAssert, Stuck, LostMap, Remapped, Restore,
    BadInfra, InitTimeout, LateInit, SetIgnored, OwnTimeout, MissingOwn, StuckHalt };
struct mwx_softc {
    Fault fault;
    const char *sc_boot_rgu_stage = nullptr;
    bool sc_bootstrapping = true;
    unsigned sc_hwtype = MWX_HW_MT7922;
    uint32_t ext = 0x200, selector = saved, control = 0x40, owner = 0;
    unsigned high = 0, low = 0, sets = 0, clears = 0;
    uint64_t assertedAt = 0;
    bool isolated = false, switched = false;
    explicit mwx_softc(Fault f): fault(f) {}
};
bool mwx_pci_stop_master(mwx_softc *s) { return s->isolated = s->fault != Isolation; }
uint32_t mt7921_map_reg_l1(mwx_softc *, uint32_t) { abort(); }
""" + body("uint32_t\nmwx_reg_addr(") + r"""
uint32_t mwx_read(mwx_softc *s, uint32_t reg) {
    assert(s->isolated);
    Fault f = s->fault;
    switch (mwx_reg_addr(s,reg)) {
    case 0xf1000:
        if (f == LostIP) return UINT32_MAX;
        return f == WrongIP || (s->low && f == BadInfra) ? 0 : 0x02060001;
    case 0xd42b8: return s->ext;
    case 0xd4208:
        assert(s->ext & halt);
        if (f == Gone) return UINT32_MAX;
        if (f == DmaTx || (f == Drain && elapsed < 4000)) return 2;
        return f == DmaRx ? 8 : 0;
    case 0x5044: return f == Inner;
    case 0xd7044: return f == Outer;
    case 0xfe24c:
        if (f == LostMap && s->high && !s->low) s->selector = saved;
        if (f == Remapped && s->high && !s->switched) {
            s->selector = saved;
            s->switched = true;
        }
        return s->selector;
    case 0x42600:
        assert(s->selector == selected);
        if (f == Held) return 1;
        if (f == LateAssert && s->high && elapsed == s->assertedAt) return 0x40;
        return s->control;
    case 0xf0140:
        assert(s->selector == saved && s->low);
        return (f == InitTimeout || (f == LateInit && elapsed < 12000)) ? 0 : 16;
    case 0xe0010: return f == MissingOwn ? UINT32_MAX : s->owner;
    default: abort();
    }
}
void mwx_write(mwx_softc *s, uint32_t reg, uint32_t value) {
    assert(s->isolated);
    switch (mwx_reg_addr(s,reg)) {
    case 0xd42b8:
        if (s->fault == HaltIgnored || (s->fault == StuckHalt && !(value & halt))) return;
        s->ext = value;
        break;
    case 0xfe24c:
        assert(value == saved || value == selected);
        if (s->fault == BadMap || (s->fault == Restore && value == saved)) return;
        s->selector = value;
        break;
    case 0x42600:
        assert(s->selector == selected && (s->ext & halt));
        assert((value & ~1u) == 0x40);
        if (value & 1) {
            assert(!s->high++);
            s->assertedAt = elapsed;
            if (s->fault == MissingAssert) return;
        } else {
            assert(s->high && !s->low++ && elapsed >= s->assertedAt+1000);
            s->ext |= 0x80; // The reset changed another EXT2 field.
            if (s->fault == Stuck) return;
        }
        s->control = value;
        break;
    case 0xe0010:
        assert(s->selector == saved && s->low && !(s->control & 1));
        if (value == 1) {
            assert(!s->sets++);
            if (s->fault != SetIgnored) s->owner = 4;
        } else {
            assert(value == 2 && s->sets);
            ++s->clears;
            if (s->fault != OwnTimeout) s->owner = 0;
        }
        break;
    default: abort();
    }
}
int mwx_poll(mwx_softc *, uint32_t, uint32_t, uint32_t, int) { abort(); }
"""

actual = "\n".join(body(sig) for sig in (
    "static int\nmwx_bootstrap_poll_reg(", "int\nmwx_mcu_drv_pmctrl(",
    "static int\nmwx_bootstrap_wait_hif_idle(", "static int\nmwx_bootstrap_rgu_toggle(",
    "static int\nmwx_bootstrap_rgu_pulse(", "static int\nmwx_bootstrap_rgu_reclaim(",
    "static int\nmwx_bootstrap_rgu_reset(",
))

cases = r"""
int main() {
    auto check = [](Fault f, int expect, const char *stage, bool pulse, bool inherited=false) {
        mwx_softc s(f);
        if (inherited) s.ext |= halt;
        elapsed = 0;
        assert(mwx_bootstrap_rgu_reset(&s) == expect);
        assert(std::string(s.sc_boot_rgu_stage) == stage);
        assert(s.high == unsigned(pulse) && s.low == unsigned(pulse && f != LostMap));
        if (f != Restore) assert(s.selector == saved);
        if (f != StuckHalt) assert(bool(s.ext & halt) == (inherited && expect != 0));
        if (s.low) assert(s.ext & 0x80);
        if (expect == 0) assert(s.sets && s.clears && !s.owner);
        else if (f != OwnTimeout && f != MissingOwn && f != StuckHalt) assert(!s.sets && !s.clears);
        if (f == OwnTimeout) assert(s.clears == MWX_MCU_INIT_RETRY_COUNT);
        if (f == MissingOwn) assert(!s.clears);
        assert(elapsed < 1200000);
    };
    for (auto f : {Good, Drain, LateAssert, LateInit, SetIgnored, Remapped}) check(f, 0, "ok", true);
    check(Good, 0, "ok", true, true);
    check(Isolation, ENXIO, "isolate", false);
    check(WrongIP, ENODEV, "version", false);
    check(LostIP, ENXIO, "version", false);
    check(HaltIgnored, EIO, "halt", false);
    for (auto f : {DmaTx, DmaRx, Inner, Outer}) check(f, EBUSY, "idle", false);
    check(DmaTx, EBUSY, "idle", false, true);
    check(Gone, ENXIO, "idle", false);
    check(BadMap, EIO, "map", false);
    check(Held, EBUSY, "assert", false);
    check(MissingAssert, EIO, "assert", true);
    check(Stuck, ENXIO, "release", true);
    check(LostMap, ENXIO, "release", true);
    check(Restore, ENXIO, "restore", true);
    check(BadInfra, ETIMEDOUT, "infra", true);
    check(InitTimeout, ETIMEDOUT, "init", true);
    check(OwnTimeout, EIO, "own", true);
    check(MissingOwn, ENXIO, "own", true);
    check(StuckHalt, ENXIO, "unhalt", true);
}
"""
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "rgu"
    subprocess.run(["clang++", "-std=c++14", "-fsanitize=address,undefined",
                    "-Wall", "-Wextra", "-Werror", "-x", "c++", "-", "-o", str(exe)],
                   input=regs + mock + actual + cases, text=True, check=True)
    subprocess.run([exe], check=True)
