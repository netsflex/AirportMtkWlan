"""Inject missed completions, stalled firmware and retries into the HAL bootstrap."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()


def body(signature):
    start = src.index(signature)
    return src[start:src.index("\n}", start) + 2]


attach = body("bool\nmwx_attach(")
steps = ["mwx_ensure_drv_own(", "mwx_bootstrap_wfsys_reset(", "mwx_dma_disable(",
         "mwx_dma_alloc(", "pci_intr_establish(", "mwx_dma_enable(", "mwx_preinit("]
assert [attach.index(s) for s in steps] == sorted(attach.index(s) for s in steps)
assert "mwx_dma_enable(" not in body("int\nmwx_dma_alloc(")
assert "mwx_read(sc, MT7921_HIF_REMAP_L1)" in body("static inline uint32_t\nmt7921_map_reg_l1(")

actual = "\n".join(body(f) for f in (
    "int\nmwx_poll(", "static bool\nmwx_dma_rx_pending(", "static void\nmwx_bootstrap_poll(",
    "int\nmwx_mcu_wait_resp_int(", "int\nmwx_mcu_wait_resp_msg(",
    "int\nmwx_dma_disable(", "int\nmwx_dma_reset(", "int\nmwx_init_hardware(",
    "static int\nmwx_preinit_hardware(",
))

mock = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <string>
#define MWX_DEV_LOG(...) ((void)0)
#define DPRINTF(...) ((void)0)
#define DEVNAME(sc) "test"
#define nitems(a) int(sizeof(a)/sizeof((a)[0]))
#define KASSERT(x) assert(x)
#define MSEC_TO_NSEC(ms) ((ms)*1000000ULL)
enum { MT_WFDMA0_GLO_CFG_TX_DMA_EN=1, MT_WFDMA0_GLO_CFG_RX_DMA_EN=4,
    MT_WFDMA0_GLO_CFG_TX_DMA_BUSY=2, MT_WFDMA0_GLO_CFG_RX_DMA_BUSY=8,
    MT_WFDMA0_GLO_CFG_CSR_DISP_BASE_PTR_CHAIN_EN=16, MT_WFDMA0_GLO_CFG_OMIT_TX_INFO=32,
    MT_WFDMA0_GLO_CFG_OMIT_RX_INFO=64, MT_WFDMA0_GLO_CFG_OMIT_RX_INFO_PFET2=128,
    MT_WFDMA0_CSR_TX_DMASHDL_ENABLE=1, MT_DMASHDL_DMASHDL_BYPASS=2,
    MT_WFDMA0_RST_DMASHDL_ALL_RST=4, MT_WFDMA0_RST_LOGIC_RST=8,
    MT_WFDMA0_GLO_CFG, MT_WFDMA0_HOST_INT_STA, MT_WFDMA0_HOST_INT_ENA,
    MT_WFDMA0_GLO_CFG_EXT0, MT_DMASHDL_SW_CONTROL, MT_WFDMA0_RST,
    MT_SWDEF_MODE, MT_SWDEF_NORMAL_MODE, MWX_WTBL_RESERVED,
    MT_DMA_DMA_IDX=12, RX0=0x100, RX4=0x200 };
struct mbuf {} packet;
struct mwx_queue {
    unsigned mq_regbase, mq_cons=0, mq_count=16;
    void *mq_desc=&packet, *mq_data=&packet;
};
using OSObject = void;
using IOReturn = int;
constexpr int kIOReturnSuccess=0;
bool gated, locked;
struct Loop {
    unsigned calls=0, failAt=0;
    template<class F> int runAction(F f, void *owner, void *p, void *q=nullptr) {
        assert(!gated && !locked);
        if (++calls==failAt) return -1;
        gated=true;
        int rv=f(owner,p,q,nullptr,nullptr);
        gated=false;
        return rv;
    }
} loop;
struct Handle { Loop *workloop=&loop; } handle;
using pci_intr_handle_t=Handle *;
struct mwx_softc {
    bool sc_bootstrapping=true, sc_dma_resetting=false, sc_detaching=false;
    bool sc_memh=true, sc_st=true, sc_suspended=false, sc_sys_suspended=false, sc_mcu_lock=true;
    unsigned sc_dma_reset_gen=0, sc_intr_mask=1, sc_boot_attempts=0, sc_boot_replies=0;
    unsigned sc_boot_last_timeout=0, sc_mcu_timeouts=0, sc_sta_added=0;
    Handle *sc_ih=&handle;
    struct { struct { unsigned wcid; } vif_mn; } sc_vif{};
    struct Slot { int mcu_done=0, mcu_error=0, mcu_state=1; unsigned mcu_cmd=16, mcu_int=0; mbuf *mcu_m=nullptr; } sc_mcu_wait[16];
    mwx_queue sc_rxfwdlq{RX0}, sc_rxmcuq{RX4};
    unsigned irq=0, cfg=5, rx0=0, rx4=0, rxSeq=1, calls=0, resets=0;
    bool ddone=true, message=false;
};
void IOLockLock(bool) { assert(!locked); locked=true; }
void IOLockUnlock(bool) { assert(locked); locked=false; }
void OSSynchronizeIO() {}
void m_freem(mbuf *) {}
void mwx_reset(mwx_softc *s) { ++s->resets; }
unsigned slept=0;
uint64_t mwx_now_us() { return slept*1000; }
void tsleep_nsec(void *,int,const char *,uint64_t ns) { assert(!locked); slept+=ns/1000000; }
unsigned mwx_read(mwx_softc *s, unsigned reg) {
    if (reg==MT_WFDMA0_GLO_CFG) return s->cfg;
    if (reg==MT_WFDMA0_HOST_INT_STA) return s->irq;
    if (reg==RX0+MT_DMA_DMA_IDX) return s->rx0;
    assert(reg==RX4+MT_DMA_DMA_IDX); return s->rx4;
}
void deliver(mwx_softc *s) {
    assert(gated && !locked);
    auto &w=s->sc_mcu_wait[s->rxSeq];
    w.mcu_done=1; w.mcu_int=2;
    if (s->message) w.mcu_m=&packet;
}
void mwx_intr(mwx_softc *s) { assert(s->irq==1); s->irq=0; deliver(s); }
void mwx_dma_rx_done(mwx_softc *s, mwx_queue *q) {
    assert(gated && !locked);
    if (!s->ddone) return;
    ++q->mq_cons; deliver(s);
}
std::string events;
unsigned busy, error, failFor, forced;
bool resetClearsBusy;
void mwx_clear(mwx_softc *,unsigned reg,unsigned) { if(reg==MT_WFDMA0_GLO_CFG) events+='D'; }
void mwx_set(mwx_softc *,unsigned reg,unsigned) {
    if (reg==MT_WFDMA0_RST) {
        ++forced;
        if (resetClearsBusy) busy=0;
    }
}
void mwx_write(mwx_softc *,unsigned,unsigned) {}
void mwx_barrier(mwx_softc *) {}
void delay(int) {}
unsigned mwx_reg_addr(mwx_softc *,unsigned reg) {return reg;}
unsigned bus_space_read_4(bool,bool,unsigned) {return busy;}
int mwx_wfsys_reset(mwx_softc *s) { assert(s->sc_dma_resetting); events+='W'; return 0; }
int mwx_bootstrap_wfsys_reset(mwx_softc *s) { assert(s->sc_bootstrapping); return mwx_wfsys_reset(s); }
int mwx_dma_reset_rings_locked(mwx_softc *s) {
    assert(gated && s->sc_dma_resetting);
    ++s->sc_dma_reset_gen; s->sc_dma_resetting=false; events+='R'; return 0;
}
int mt7921_mcu_init(mwx_softc *s) {
    assert(!s->sc_dma_resetting);
    events+='I'; return ++s->calls<=failFor ? error : 0;
}
int mt7921_mcu_set_eeprom(mwx_softc *) { return 0; }
void mwx_mac_init(mwx_softc *) {}
"""
cases = r"""
int main() {
    unsigned result=0;
    auto wait=[&](mwx_softc &s) {
        slept=0;
        return mwx_mcu_wait_resp_int(&s,16,1,&result,true,0);
    };
    mwx_softc normal;
    normal.sc_mcu_wait[1].mcu_done=1;
    assert(!wait(normal) && !slept && !loop.calls);
    for (int path=0; path<3; ++path) {
        mwx_softc s;
        if(path==0) s.irq=1;
        if(path==1) s.rx0=1;
        if(path==2) s.rx4=1;
        assert(!wait(s) && result==2 && s.sc_boot_replies==1 && slept==10);
        assert(!s.resets && !s.sc_mcu_timeouts);
    }
    mwx_softc msg;
    msg.rx4=1; msg.message=true;
    mbuf *out=nullptr;
    assert(!mwx_mcu_wait_resp_msg(&msg,16,1,&out) && out==&packet);
    for (int fault=0; fault<10; ++fault) {
        mwx_softc s;
        s.rx0=1;
        switch(fault) {
        case 0: s.rx0=0; break;
        case 1: s.rx0=16; break;
        case 2: s.rxSeq=2; break;
        case 3: s.ddone=false; break;
        case 4: s.cfg=UINT32_MAX; break;
        case 5: s.irq=UINT32_MAX; break;
        case 6: s.cfg=0; break;
        case 7: s.sc_dma_resetting=true; break;
        case 8: s.sc_suspended=true; break;
        case 9: s.sc_mcu_wait[1].mcu_cmd=17; break;
        }
        assert(wait(s)==ETIMEDOUT && slept==3000 && s.sc_boot_last_timeout==16);
        assert(!s.sc_boot_replies && !s.resets && s.sc_mcu_timeouts==1);
    }
    mwx_softc running;
    running.sc_bootstrapping=false; running.irq=1;
    assert(wait(running)==ETIMEDOUT && running.resets==1 && running.irq==1);
    error=ETIMEDOUT;
    for (failFor=0; failFor<=3; ++failFor) {
        mwx_softc s;
        events.clear();
        assert(mwx_preinit_hardware(&s)==(failFor==3 ? ETIMEDOUT : 0));
        assert(events==(failFor==0 ? "I" : failFor==1 ? "IWDRI" : "IWDRIWDRI"));
        assert(s.sc_boot_attempts==s.calls && s.sc_dma_reset_gen+1==s.calls);
    }
    mwx_softc invalid;
    error=EINVAL; events.clear();
    assert(mwx_preinit_hardware(&invalid)==EINVAL && events=="I");
    mwx_softc gone;
    error=ENXIO; events.clear();
    assert(mwx_preinit_hardware(&gone)==ENXIO && events=="I");
    mwx_softc blocked;
    error=ETIMEDOUT; busy=2; events.clear(); forced=0;
    assert(mwx_preinit_hardware(&blocked)==ETIMEDOUT && events=="IWD" && forced==1);
    resetClearsBusy=true;
    assert(!mwx_dma_disable(&blocked,1) && !busy && forced==2);
    busy=UINT32_MAX;
    assert(mwx_poll(&blocked,0,1,1,1)==ENXIO);
    assert(mwx_dma_disable(&blocked,1)==ENXIO && forced==2);
    busy=0; events.clear(); failFor=0;
    assert(!mwx_preinit_hardware(&running) && events=="DWRI");
    for (unsigned step : {1u, 2u}) {
        mwx_softc s;
        events.clear(); loop.failAt=loop.calls+step;
        assert(mwx_dma_reset(&s,1)==EIO && events==(step==1 ? "" : "WD"));
    }
}
"""
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "bootstrap"
    subprocess.run(["clang++", "-std=c++14", "-fsanitize=address,undefined",
                    "-Wall", "-Wextra", "-Werror", "-x", "c++", "-", "-o", str(exe)],
                   input=mock + actual + cases, text=True, check=True)
    subprocess.run([exe], check=True)
