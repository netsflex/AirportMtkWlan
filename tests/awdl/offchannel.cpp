#include <algorithm>
#include <functional>
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <vector>
#include <HAL/CountryLocale.hpp>
#include <HAL/MtkAwdlRxBaTrace.hpp>
#include "MtkMwxOffchannel.hpp"
#include "MtkMwxPmTrace.hpp"
#include <HAL/Awdl/AWDLPeerSchedule.hpp>
#include <cstdio>
using MwxOffchannel::Phase;
using std::min;
#define __packed __attribute__((packed))
#define __aligned(x) __attribute__((aligned(x)))
#define IEEE80211_ADDR_LEN 6
#define IEEE80211_NWID_LEN 32
#include "if_mwxreg.h"
#define MTK_NATIVE_AWDL 1
#define MTK_AWDL_HAL 1
#define AIRPORT_WCL 1
#define __IO80211_TARGET __MAC_26_0
#ifndef __MAC_26_0
#define __MAC_26_0 260000
#endif
enum { MWX_HW_MT7922 = 1, MWX_HW_MT7921 = 99, IEEE80211_M_STA = 2, IEEE80211_S_RUN = 3,
       IEEE80211_S_INIT = 0, IEEE80211_S_SCAN = 1, IFF_UP = 2,
       IFF_RUNNING = 1, LINK_STATE_UP = 1, IEEE80211_CHAN_5GHZ = 1,
       IEEE80211_CHAN_DFS = 2, IEEE80211_CHAN_PASSIVE = 4, MWX_FLAG_SCANNING = 1, MWX_FLAG_BGSCAN = 2 };
struct ieee80211_channel { int ic_freq, ic_flags; };
#define IEEE80211_CHAN_ANYC ((ieee80211_channel*)-1)
struct Node { ieee80211_channel *ni_chan; };
struct Queue {
    bool queue = true, active = false, pending = false;
    operator bool() const { return active; }
};
struct If { int if_flags = IFF_RUNNING, if_link_state = LINK_STATE_UP; Queue if_snd; };
struct Ic {
    int ic_state = IEEE80211_S_RUN, ic_opmode = IEEE80211_M_STA;
    If ic_if;
    bool ic_wcl_scan_requested = false;
    bool ic_wcl_scan_idle = false, ic_wcl_scan_active = false;
    bool ic_wcl_join_requested = false, ic_wcl_mac_reconfig = false;
    bool ic_mgtq = false;
    Node *ic_bss;
    ieee80211_channel ic_channels[256]{}, *ic_ibss_chan;
};
struct mwx_softc {
    MwxOffchannel::State sc_offchan{};
    MtkAwdl::RxBaTrace sc_tid6{};
    Ic sc_ic{};
    Node node{&sc_ic.ic_channels[157]};
    int sc_hwtype = MWX_HW_MT7922, sc_ns_state = IEEE80211_S_RUN, sc_flags = 0;
    char sc_alpha2[4] = {'0', '0', 0, 0};
    bool sc_awdl_dev_active = true, sc_awdl_peer_busy = false, sc_fw_loaded = true, sc_memh = true;
    bool sc_detaching = false, sc_suspended = false, sc_sys_suspended = false, sc_resetting = false;
    int sc_stopping = 0;
    uint64_t sc_awdl_peer_retry_us = 0, sc_offchan_late_until[16]{};
    bool sc_awdl_want_dev = true;
    bool sc_awdl_standalone_enabled = true, sc_awdl_standalone_busy = false;
    bool sc_dma_resetting = false;
    uint32_t sc_scan_gen = 0, sc_assoc_gen = 0, sc_awdl_standalone_gen = 0;
    uint64_t sc_awdl_standalone_retry_us = 0;
    uint8_t sc_awdl_standalone_chan = 0, sc_awdl_radio_primary = 0;
    struct { uint8_t code, center; } sc_awdl_radio_width{};
    int sc_nswq = 0, sc_offchan_task = 0;
    struct Station {
        unsigned generation, inFlight, dataInFlight;
        struct { unsigned inFlight; } ba;
        struct { struct { unsigned inFlight; } tx; } llw;
        bool active;
        struct { bool active; } rxBa[8];
        uint8_t mac[6], channel;
        bool matches(const uint8_t *addr, uint8_t ch) const {
            return active && channel == ch && !memcmp(mac, addr, 6);
        }
    } sc_awdl_peer{}, sc_awdl_second{};
    uint32_t sc_offchan_filter_bits = 0;
    uint16_t sc_offchan_late_mask = 0;
    struct { int mcu_done; } sc_mcu_wait[16]{};
    bool sc_offchan_pm_done = false, sc_offchan_ack = false, sc_offchan_tag_pm = false;
    bool sc_offchan_bgscan = false, sc_offchan_stop = false, sc_hard_reset = false;
    unsigned sc_offchan_pm_index = 0;
    MwxPmTrace sc_pm_trace{};
    struct { unsigned mt_nfree = 64 - MT_PACKET_ID_FIRST, mt_count = 64; } sc_txwi;
    struct { unsigned dataInFlight = 0, sharedInFlight = 0; } sc_awdl_completions;
    struct { uint8_t antenna_mask = 3, num_streams = 2; } sc_capa;
    uint8_t sc_awdl_max_bw = 80;
    void *sc_awdl_controller = this;
    uint8_t sc_awdl_mac[6] = {2,1,2,3,4,5};
    mwx_softc() {
        sc_ic.ic_bss = &node;
        for (unsigned ch : {44,149,157}) sc_ic.ic_channels[ch] = {int(5000 + 5*ch), IEEE80211_CHAN_5GHZ};
        sc_ic.ic_channels[6] = {2437,0};
        sc_offchan.syncEnabled = sc_offchan.enabled = true; sc_offchan.home = 157;
        sc_offchan.homeMs = 250; sc_offchan.dwellMs = 60;
        std::fill_n(sc_offchan.slots,16,149);
    }
};
static mwx_softc::Station &mwx_awdl_slot(mwx_softc *sc, bool second) {
    return second ? sc->sc_awdl_second : sc->sc_awdl_peer;
}
struct Command { int cmd, seq; uint8_t bytes[76]; };
struct Simulation {
    uint64_t now = 1000000, moveUS = 457;
    uint32_t savedFilter = UINT32_MAX, rf = savedFilter;
    bool retainPmSlot = false, expectOpen = false;
    std::vector<uint32_t> returnFilters;
    unsigned nulls[2]{}, resumes = 0, waits = 0;
    bool pmAck = true, noAck = false, preempt = false;
    std::vector<int> errors, timing, channels;
    std::vector<Command> commands;
    std::function<void(mwx_softc *, int)> duringTune;
};
static Simulation sim;
uint64_t mwx_now_us() { return sim.now; }
int ieee80211_mhz2ieee(int freq, int) { return freq < 5000 ? (freq - 2407)/5 : (freq - 5000)/5; }
int ieee80211_chan2ieee(Ic *, ieee80211_channel *c) { return ieee80211_mhz2ieee(c->ic_freq,0); }
void mwx_node_chan_width(Node *, uint8_t *w, uint8_t *c) { *w = CMD_CBW_80MHZ; *c = 155; }
int mwx_mcu_send_msg(mwx_softc *sc, int cmd, void *bytes, size_t size, int *seq) {
    assert(size == 76);
    *seq = int(sim.commands.size()) + 1;
    Command c{cmd,*seq,{}}; memcpy(c.bytes,bytes,size); sim.commands.push_back(c);
    if (sc->sc_offchan.phase == Phase::Leaving && cmd == MCU_EXT_CMD_CHANNEL_SWITCH)
        sim.returnFilters.push_back(sim.rf);
    sim.rf = 0;
    return 0;
}
int mwx_mcu_wait_resp_int(mwx_softc *, int, int seq, uint32_t *, bool reset, int ms) {
    assert(!reset && ms == 500);
    ++sim.waits;
    const int error = unsigned(seq) <= sim.errors.size() ? sim.errors[seq-1] : 0;
    sim.now += error == ETIMEDOUT ? 500000 : sim.moveUS;
    return error;
}
int mwx_awdl_send_command(mwx_softc *sc, int cmd, void *data, size_t n, const char *step) {
    assert(sc->sc_awdl_standalone_busy && !strcmp(step, "standalone-channel"));
    int seq;
    mwx_mcu_send_msg(sc, cmd, data, n, &seq);
    if (sim.duringTune) sim.duringTune(sc, seq);
    return unsigned(seq) <= sim.errors.size() ? sim.errors[seq-1] : 0;
}
static bool mwx_awdl_retry_pending(mwx_softc *sc) { return sim.now < sc->sc_awdl_peer_retry_us; }
static void task_add(int, int *task) { ++*task; }
int mwx_mcu_send_wait(mwx_softc *, int, void *, size_t) { assert(false); return 1; }
int mwx_send_null_pm(mwx_softc *sc, int pm) {
    assert(bool(pm) == sc->sc_offchan_tag_pm);
    if (pm) {
        sc->sc_offchan_pm_done = !sim.noAck;
        sc->sc_offchan_ack = sim.pmAck;
        if (sim.retainPmSlot) --sc->sc_txwi.mt_nfree;
    }
    else assert(sc->sc_offchan.phase == Phase::Home && sc->sc_ic.ic_if.if_snd);
    ++sim.nulls[pm];
    return 0;
}
void tsleep_nsec(void *ident, int, const char *wmesg, uint64_t ns) {
    if (!strcmp(wmesg, "mwxpeer")) {
        auto *busy = static_cast<bool *>(ident);
        sim.now += ns / 1000;
        *busy = false;
        return;
    }
    auto *v = static_cast<MwxOffchannel::State *>(ident);
    if (sim.preempt && v->phase == Phase::Away) { v->cancelled = true; sim.now += 100; }
    else sim.now += ns / 1000;
}
uint32_t mwx_read(mwx_softc *, int) { return sim.rf; }
void mwx_write(mwx_softc *, int, uint32_t rf) { sim.rf = rf; }
void mwx_set(mwx_softc *, int, uint32_t bits) { sim.rf |= bits; }
void mt7921_mac_set_timing(mwx_softc *, uint8_t ch) {
    constexpr auto bits = MT_WF_RFCR_DROP_OTHER_BSS | MT_WF_RFCR_DROP_A3_BSSID |
        MT_WF_RFCR_DROP_A3_MAC | MT_WF_RFCR_DROP_A2_BSSID | MT_WF_RFCR_DROP_MCAST | MT_WF_RFCR_DROP_BCAST |
        MT_WF_RFCR_DROP_MCAST_FILTERED;
    const auto visitBit = sim.expectOpen && ch == 149 ? MT_WF_RFCR_DROP_OTHER_UC : 0;
    assert(sim.rf == (sim.savedFilter & ~(bits | visitBit)));
    sim.timing.push_back(ch);
}
void ifq_set_oactive(Queue *q) { q->active = true; }
void ifq_clr_oactive(Queue *q) { q->active = false; }
bool ifq_is_oactive(Queue *q) { return q->active; }
bool ifq_empty(Queue *q) { return !q->pending; }
bool mq_empty(bool *pending) { return !*pending; }
void mwx_start(If *ifp) { assert(!ifp->if_snd); ++sim.resumes; }
void wakeup(void *) {}
void mwx_reset(mwx_softc *sc) { assert(sc->sc_hard_reset); sc->sc_resetting = true; }
static unsigned awayPeerServices;
static void mwx_offchan_service_awdl_peer(mwx_softc *) { ++awayPeerServices; }
void mtkAwdlChannelChanged(void *sc) {
    auto &s = *static_cast<mwx_softc *>(sc);
    assert(s.sc_ic.ic_if.if_snd == (s.sc_offchan.phase != Phase::Home));
    auto &v = s.sc_offchan;
    assert(v.windowChannel() == (v.phase == Phase::Entering || v.phase == Phase::Away ? v.away :
        v.phase == Phase::Home || v.phase == Phase::Leaving ? v.home : 0));
    sim.channels.push_back(v.physical());
}
void mwx_offchan_publish(mwx_softc *) {}
struct Mbuf { uint8_t bytes[96]{}; unsigned skip = 0; size_t len = 0; };
using mbuf_t = Mbuf *;
#define mtod(m,t) reinterpret_cast<t>((m)->bytes + (m)->skip)
#define IEEE80211_FC1_ORDER 0x80
size_t mbuf_len(mbuf_t m) { return m->len - m->skip; }
void m_adj(mbuf_t m, unsigned n) { m->skip += n; }
static unsigned delivered, discarded;
void m_freem(mbuf_t) { ++discarded; }
void mwx_awdl_rx_deliver(mwx_softc *, mbuf_t m, uint8_t channel) {
    auto *f = mtod(m, uint8_t *);
    assert(channel == 149 && f[0] == 8 && f[1] == 0 && f[10] == 2 && f[24] == 0xaa);
    ++delivered;
}
#include "radio.inc"
#include "accounting.inc"

static void sharedGrants() {
    constexpr uint64_t now = 1000000;
    MwxOffchannel::State v{};
    MtkAwdl::PeerTxGrant g{};
    const uint8_t first[6] = {2,1,1,1,1,1}, other[6] = {2,2,2,2,2,2};
    memcpy(g.owner, first, 6);
    memcpy(g.destination, other, 6);
    v.setOwner(first);
    v.enabled = v.syncEnabled = v.normalSwitch = true;
    v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
    v.dataChannel = g.dataChannel = 149;
    v.home = g.home = g.channel = 1;
    v.llwGeneration = g.binding = 5;
    g.rxUS = now - 1000;
    g.untilUS = now + 8000;
    assert(v.acceptsGrant(g, other, 1, now));
    assert(!v.acceptsGrant(g, first, 1, now));
    {
        auto h = v;
        auto owner = g;
        memcpy(owner.destination, first, 6);
        owner.ownerGeneration = 7;
        auto valid = [&] { return h.acceptsGrant(owner, first, 1, now, 7); };
        assert(!valid());
        h.peer = {now, now + 16 * MtkAwdl::visitPeriodUS, uint32_t(MtkAwdl::visitPeriodUS), 0xf0f0, 149};
        h.peer.purpose = MtkAwdl::VisitPeerWindow::Purpose::Joint;
        h.peer.replies = {h.peer.validUntilUS, 0, 0x0f0f, 1};
        memcpy(h.peer.address, first, 6);
        assert(!valid());
        h.guardServicePeers = true;
        memcpy(h.llwPeer, other, 6);
        memcpy(h.stations.primary, first, 6);
        h.stations.home = h.home;
        h.stations.channel = h.dataChannel;
        h.stations.generation = h.llwGeneration;
        h.stations.untilUS = now + 2000;
        assert(!valid());
        h.stations.untilUS = h.peer.validUntilUS;
        assert(valid());
        assert(!h.acceptsGrant(owner, first, 1, now, 8));
        assert(!h.acceptsGrant(owner, first, 1, owner.untilUS - 1500, 7));
        assert(!h.acceptsGrant(owner, other, 1, now, 7));
        h.homeSince = now;
        assert(!valid());
        h.homeSince = 0;
        h.ownerSinceUS = now;
        assert(!valid());
        h.ownerSinceUS = 0;
        h.drain.holdUntil = now + 3000;
        assert(!valid());
        h.drain.clear();
        h.phase = Phase::Leaving;
        assert(!valid());
        h.phase = Phase::Home;
        const auto boundary = now - 4 * MtkAwdl::visitPeriodUS + h.entryLead(149);
        const auto margin = MtkAwdl::visitTxMarginUS;
        h.peer.cyclePhaseUS = boundary + margin + owner.packetUS;
        assert(h.ownerAckCloseUS(now, 7) == now + owner.packetUS);
        assert(!valid());
        h.peer.cyclePhaseUS += 1000;
        assert(valid());
        owner.aheadUS = 2000;
        assert(!valid());
        owner.aheadUS = 0;
        h.drain.leadUS = 2000;
        assert(!valid());
        h.drain.clear();
        h.drain.leadUS = 0;
        h.enterTime.last = 31000;
        assert(!valid());
        h.enterTime.last = 0;
        assert(valid());
        // The slowest owner completion closes this tail only. Fast
        // completions cannot shrink its guard within the same dwell.
        auto &ack = h.ownerAck;
        ack.submit(7);
        ack.observe(7, now, 35000);
        ack.observe(7, now, 500);
        assert(!valid() && ack.guardUS(7) == 38000 && !h.drain.leadUS);
        assert(ack.guardUS(8) == margin);
        ack.observe(7, now + 1, 200);
        assert(ack.guardUS(7) == 33250);
        ack.observe(7, now + 2, UINT64_MAX);
        assert(ack.guardUS(7) == MtkAwdl::visitPeriodUS);
        h.peer.cyclePhaseUS = boundary + MtkAwdl::visitPeriodUS + owner.packetUS + 1;
        assert(valid());
        ack.submit(8);
        ack.observe(7, now + 3, 60000);
        ack.observe(8, now + 3, 500);
        assert(ack.guardUS(8) == margin);
        h.peer.cyclePhaseUS = now - 8 * MtkAwdl::visitPeriodUS + 1000;
        assert(!valid());
        h.peer.cyclePhaseUS = now;
        assert(valid());
        ++h.llwGeneration;
        assert(!valid());
    }
    assert(!v.acceptsGrant(g, other, 1, g.untilUS));
    g.rxUS = now - 40000;
    assert(!v.acceptsGrant(g, other, 1, now));
    g.rxUS = now;
    v.phase = Phase::Entering;
    assert(!v.acceptsGrant(g, other, 1, now));
    v.phase = Phase::Away;
    v.away = g.channel = 149;
    v.visitEnd = now + MtkAwdl::visitTxMarginUS + 10000;
    v.visitTxNotBefore = now + 1000;
    v.clearManagement();
    g.visit = v.managementVisit;
    auto allowed = [&] { return v.acceptsGrant(g, other, 149, now + 1000); };
    assert(!v.acceptsGrant(g, other, 149, now) && allowed());
    v.cancelled = true;
    assert(!allowed());
    v.cancelled = false;
    v.clearManagement();
    assert(!allowed());
    g.visit = v.managementVisit;
    ++v.llwGeneration;
    assert(!allowed());
    g.binding = v.llwGeneration;
    v.setOwner(other);
    assert(!allowed());
    v.setOwner(first);
    assert(allowed());
    g.untilUS = v.txUntil() + 1;
    assert(!allowed());
    g.untilUS = v.txUntil();
    assert(allowed());
    v.phase = Phase::Leaving;
    assert(!allowed());
}

static void visitAccounting() {
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    v.clearManagement();
    Txwi old{};
    for (auto phase : {Phase::Home, Phase::Away}) {
        v.phase = phase;
        v.away = 149;
        for (auto tag : {MwxAwdlTx::Sync, MwxAwdlTx::Service, MwxAwdlTx::VerifiedService,
                         MwxAwdlTx::BaAction, MwxAwdlTx::BaRequest, MwxAwdlTx::LlwAction, MwxAwdlTx::Data,
                         MwxAwdlTx::GroupData, MwxAwdlTx::SharedData, MwxAwdlTx::OwnerAck, MwxAwdlTx::UnicastMI, MwxAwdlTx::None}) {
            assign(&sc, &old, tag);
            assert(old.mt_awdl_visit == (old.mt_awdl_away ? v.managementVisit : 0));
            const bool shared = tag == MwxAwdlTx::SharedData || tag == MwxAwdlTx::OwnerAck;
            bool data = tag == MwxAwdlTx::Data || tag == MwxAwdlTx::GroupData || shared;
            assert(sc.sc_awdl_completions.sharedInFlight == unsigned(shared));
            assert(old.mt_awdl_owner_ack == (tag == MwxAwdlTx::OwnerAck));
            assert(v.ownerAck.inFlight == unsigned(tag == MwxAwdlTx::OwnerAck));
            if (shared) assert(old.mt_awdl == MwxAwdlTx::Data);
            assert(sc.sc_awdl_completions.dataInFlight == unsigned(data));
            assert(v.awayMgmtInFlight == unsigned(phase == Phase::Away && !data && tag != MwxAwdlTx::None));
            release(&sc, &old);
            assert(!old.mt_awdl_owner_ack && !old.mt_awdl_shared && !sc.sc_awdl_completions.sharedInFlight);
            assert(!v.ownerAck.inFlight);
            assert(!old.mt_awdl_visit && !v.awayMgmtInFlight && !sc.sc_awdl_completions.dataInFlight);
        }
    }
    // Management traffic holds a station reference. Fallback and group
    // data consume only the shared radio budget.
    for (bool second : {false,true}) {
        v.phase = Phase::Home;
        auto &station = mwx_awdl_slot(&sc,second);
        auto &other = mwx_awdl_slot(&sc,!second);
        station.generation = 5;
        other.generation = 6;
        Txwi management{}, fallback{}, group{}, data{}, concurrent{};
        assign(&sc,&management,MwxAwdlTx::UnicastMI);
        dedicate(&sc,&management,second);
        assign(&sc,&group,MwxAwdlTx::GroupData);
        assign(&sc,&fallback,MwxAwdlTx::Data);
        assign(&sc,&data,MwxAwdlTx::Data);
        dedicate(&sc,&data,second);
        assign(&sc,&concurrent,MwxAwdlTx::Data);
        dedicate(&sc,&concurrent,!second);
        assert(sc.sc_awdl_completions.dataInFlight == 4);
        assert(station.inFlight == 2 && station.dataInFlight == 1);
        assert(other.inFlight == 1 && other.dataInFlight == 1);
        release(&sc,&management);
        assert(station.inFlight == 1 && station.dataInFlight == 1);
        release(&sc,&data);
        release(&sc,&data);
        assert(sc.sc_awdl_completions.dataInFlight == 3);
        assert(!station.inFlight && !station.dataInFlight);
        assert(other.inFlight == 1 && other.dataInFlight == 1);
        release(&sc,&fallback);
        release(&sc,&group);
        release(&sc,&concurrent);
        assert(!sc.sc_awdl_completions.dataInFlight && !other.inFlight && !other.dataInFlight);
    }
    // TX-free can arrive after a visit or station replacement. Always
    // release the radio budget and only debit the original generation.
    for (bool second : {false,true}) {
        for (bool stale : {false,true}) {
            for (bool voice : {false,true}) {
                v.phase = Phase::Home;
                assign(&sc,&old,MwxAwdlTx::Data);
                old.mt_llw7 = voice;
                old.mt_awdl_aggregate = !voice;
                auto &station = mwx_awdl_slot(&sc,second);
                auto &other = mwx_awdl_slot(&sc,!second);
                station = {};
                station.generation = 5;
                dedicate(&sc,&old,second);
                assert(station.dataInFlight == 1 && station.inFlight == 1 && old.mt_awdl_generation == 5);
                station.generation = stale ? 6 : 5;
                other.generation = 5;
                station.llw.tx.inFlight = station.ba.inFlight = 1;
                other.dataInFlight = other.inFlight = other.llw.tx.inFlight = other.ba.inFlight = 1;
                v.phase = Phase::Away;
                release(&sc,&old);
                assert(!sc.sc_awdl_completions.dataInFlight);
                assert(!old.mt_llw7 && !old.mt_awdl_peer && !old.mt_awdl_second && !old.mt_awdl_aggregate);
                assert(station.inFlight == unsigned(stale) && station.dataInFlight == unsigned(stale));
                assert(station.llw.tx.inFlight == unsigned(stale || !voice));
                assert(station.ba.inFlight == unsigned(stale || voice));
                assert(other.inFlight == 1 && other.dataInFlight == 1 && other.llw.tx.inFlight == 1 && other.ba.inFlight == 1);
            }
        }
    }
    assign(&sc, &old, MwxAwdlTx::BaAction);
    v.clearManagement();
    Txwi current{};
    assign(&sc, &current, MwxAwdlTx::Sync);
    release(&sc, &old);
    assert(v.awayMgmtInFlight == 1);
    release(&sc, &current);
    assert(!v.awayMgmtInFlight);
}

static void schedule() {
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    MwxOffchannel::Visit visit{};
    auto due = [&] { return mwx_offchan_due(&sc, visit); };
    sim.now = 16 * 65536;
    v.homeSince = sim.now - 249999;
    assert(!due());
    --v.homeSince;
    v.slots[2] = 44;
    assert(due() && visit.channel == 149 && visit.dwellMs == 60);
    v.lastHomeData = sim.now - 499999;
    assert(!due()); --v.lastHomeData;
    assert(due());
    v.noteHomeActivity(sim.now - MwxOffchannel::State::homeBusyGraceUS + 1, false);
    assert(!due());
    v.homeBusyUntil = sim.now;
    assert(due());
    v.homeBusyUntil = 0;
    for (auto p : {&sc.sc_detaching,&sc.sc_suspended,&sc.sc_resetting,&sc.sc_ic.ic_wcl_scan_requested,&sc.sc_awdl_peer_busy}) {
        *p = true; assert(!due()); *p = false;
    }
    sc.sc_hwtype = 0; assert(!due()); sc.sc_hwtype = MWX_HW_MT7922;
    sc.sc_awdl_peer_retry_us = sim.now + 1; assert(!due()); sc.sc_awdl_peer_retry_us = 0;
    v.homeSince = sim.now - 250000;
    memset(v.slots, 0, sizeof(v.slots));
    v.slots[0] = 6; assert(!due());
    v.twoGHz = true; assert(due() && visit.channel == 6);
    v.slots[0] = 44; assert(due() && visit.channel == 44);
    sc.sc_ic.ic_channels[44].ic_flags |= IEEE80211_CHAN_PASSIVE; assert(!due());
    v.slots[0] = 0; assert(!due());
    v.slots[0] = 157; assert(!due());
}
static void crossBandDrain() {
    using namespace MwxOffchannel;
    constexpr uint64_t start = 18 * MtkAwdl::visitPeriodUS;
    constexpr uint64_t dueUS = start - 26000;
    auto setup = [](mwx_softc &sc) {
        sim = {};
        sim.now = dueUS - HomeDrain::maxLeadUS;
        sc.sc_ic.ic_channels[1] = {2412, 0};
        sc.node.ni_chan = &sc.sc_ic.ic_channels[1];
        auto &v = sc.sc_offchan;
        v.home = 1;
        v.normalSwitch = true;
        v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
        v.peer = {0, start + 2000000, 65536, 0xc4c4, 149, 0, 80};
    };
    Visit next{};
    mwx_softc sc;
    setup(sc);
    auto &v = sc.sc_offchan;
    auto &d = v.drain;
    auto due = [&] { return mwx_offchan_due(&sc, next); };
    // A fresh association does not give up airtime until there is
    // evidence of slow completions. A long tail is bounded at 10 ms.
    assert(!due() && !d.holdUntil && !d.leadUS);
    d.adjust(2000);
    assert(!d.leadUS);
    d.adjust(4000);
    assert(d.leadUS == 2000);
    d.adjust(0);
    assert(!d.leadUS);
    d.adjust(50000);
    assert(d.leadUS == HomeDrain::maxLeadUS);
    --sim.now;
    assert(!due() && !d.holding(sim.now));
    Txwi llw{}, shared{};
    assign(&sc, &llw, MwxAwdlTx::Data);
    llw.mt_llw_flags = LLWVisitTx::home;
    ++d.llwInFlight;
    assign(&sc, &shared, MwxAwdlTx::SharedData);
    ++sim.now;
    assert(!due() && d.holding(sim.now) && !d.waiting);
    assert(d.early == 1 && d.preBusy == 1);
    const auto limit = d.holdUntil;
    sim.now = dueUS;
    assert(!due() && d.waiting && d.pending == 1);
    // Both lanes drain at home. No PM frame or infrastructure queue
    // suspension is needed while firmware still owns the descriptors.
    sim.now += 4000;
    release(&sc, &shared);
    assert(!sc.sc_offchan_task && !due() && d.holdUntil == limit);
    sim.now += 3000;
    assert(v.physical() == 1 && !sc.sc_ic.ic_if.if_snd && !sim.nulls[1]);
    release(&sc, &llw);
    assert(sc.sc_offchan_task == 1 && !d.llwInFlight && d.holding(sim.now));
    assert(due() && next.txStartUS == start && d.drained == 1 && d.armed == 1);
    assert(d.leadUS == HomeDrain::maxLeadUS);
    MwxVisitRadio radio{&sc};
    sc.sc_tid6.enabled = true;
    v.visit(radio, {1, 0, 1}, next, {149, CMD_CBW_80MHZ, 155});
    assert(sc.sc_tid6.data.radioSerial == 4);
    auto &rf = sc.sc_tid6.data.radio;
    assert(rf[0].phase == uint8_t(Phase::Entering) && rf[0].home == 1 && rf[0].away == 149);
    assert(rf[1].phase == uint8_t(Phase::Away) && rf[1].enters == 1);
    assert(rf[2].phase == uint8_t(Phase::Leaving) && rf[3].phase == uint8_t(Phase::Home));
    assert(rf[0].timeUS < rf[1].timeUS && rf[1].timeUS < rf[2].timeUS && rf[2].timeUS < rf[3].timeUS);
    assert(v.enters == 1 && v.returns == 1 && !v.fails && !d.hardWait && !d.holdUntil);
    assert(sim.nulls[1] == 1 && sim.nulls[0] == 1 && !sc.sc_ic.ic_if.if_snd);

    // No completion: the timer eventually hands off to the final drain.
    // A real timeout must never issue PM=1 or move with data outstanding.
    mwx_softc stuck;
    setup(stuck);
    auto &s = stuck.sc_offchan;
    sim.now = dueUS;
    Txwi group{};
    assign(&stuck, &group, MwxAwdlTx::GroupData);
    assert(!mwx_offchan_due(&stuck, next));
    for (unsigned i = 1; i < 10; ++i) {
        sim.now = dueUS + i * 1000;
        assert(!mwx_offchan_due(&stuck, next) && s.drain.holding(sim.now));
    }
    sim.now = dueUS + HomeDrain::extraUS;
    assert(mwx_offchan_due(&stuck, next) && s.drain.expired == 1);
    assert(s.drain.leadUS == HomeDrain::maxLeadUS);
    MwxVisitRadio blocked{&stuck};
    stuck.sc_tid6.enabled = true;
    s.visit(blocked, {1, 0, 1}, next);
    assert(stuck.sc_tid6.data.radioSerial == 2);
    assert(stuck.sc_tid6.data.radio[0].phase == uint8_t(Phase::Entering));
    assert(stuck.sc_tid6.data.radio[1].phase == uint8_t(Phase::Home));
    assert(s.lastErr == EBUSY && s.drain.hardBusy == 1 && s.drain.busyOther == 1);
    assert(!s.drain.busyLlw && !s.drain.busyShared && !s.drain.holdUntil);
    assert(!s.ownerAck.busy);
    assert(!sim.nulls[1] && sim.commands.empty() && s.retryAfter == sim.now + 25000);
    release(&stuck, &group);
    assert(!stuck.sc_offchan_task && !mwx_offchan_due(&stuck, next) && !s.drain.holdUntil);
    sim.now = s.retryAfter - HomeDrain::maxLeadUS;
    assert(!mwx_offchan_due(&stuck, next) && s.drain.holding(sim.now));
    sim.now = s.retryAfter;
    assert(mwx_offchan_due(&stuck, next) && s.drain.leadUS == 8000);
    assert(mwx_offchan_due(&stuck, next) && s.drain.leadUS == 8000);
    s.visit(blocked, {1, 0, 1}, next, {149, CMD_CBW_80MHZ, 155});
    assert(s.enters == 1 && s.returns == 1 && s.fails == 1);
    assert(s.drain.leadUS == 8000 && !s.drain.holdUntil);
    {
        Txwi ack{};
        stuck.sc_awdl_peer.generation = 4;
        assign(&stuck, &ack, MwxAwdlTx::OwnerAck);
        assert(ack.mt_awdl_generation == 4 && !ack.mt_awdl_peer);
        assert(blocked.drain() == EBUSY);
        assert(s.drain.busyShared == 1 && s.ownerAck.busy == 1);
        assert(s.ownerAck.guardUS(4) == MtkAwdl::visitPeriodUS);
        release(&stuck, &ack);
        assert(!s.ownerAck.inFlight);
    }

    // A short remaining run cannot afford a soft wait. A delayed worker
    // cannot indefinitely extend the hold by re-evaluating the same plan.
    mwx_softc late;
    setup(late);
    sim.now = start + MtkAwdl::visitPeriodUS - 31000;
    late.sc_awdl_completions.dataInFlight = 1;
    assert(mwx_offchan_due(&late, next) && late.sc_offchan.drain.expired == 1);
    const auto until = late.sc_offchan.drain.holdUntil;
    assert(until && !late.sc_offchan.drain.holding(until));
    late.sc_offchan.peer.mask = 0xffff;
    sim.now = until;
    assert(mwx_offchan_due(&late, next) && !late.sc_offchan.drain.holding(sim.now));

    // A scan, peer change, PM backoff, disabled sync, or invalid window
    // immediately releases the gate. Discovery and other radios bypass it.
    mwx_softc changed;
    setup(changed);
    auto &c = changed.sc_offchan;
    c.drain.leadUS = HomeDrain::maxLeadUS;
    auto check = [&] { mwx_offchan_due(&changed, next); return c.drain.holding(sim.now); };
    assert(check());
    changed.sc_ic.ic_wcl_scan_requested = true;
    assert(!check());
    changed.sc_ic.ic_wcl_scan_requested = false;
    c.retryAfter = dueUS + 1;
    assert(!check());
    c.retryAfter = 0;
    c.homeSince = dueUS - 59999;
    assert(!check());
    --c.homeSince;
    assert(check());
    c.setOwner(changed.sc_awdl_mac);
    assert(!c.drain.holdUntil && check());
    c.syncEnabled = false;
    assert(!check());
    c.syncEnabled = true;
    c.paused = true;
    assert(!check());
    c.paused = false;
    c.normalSwitch = false;
    assert(!check());
    c.normalSwitch = true;
    c.sessionMode = MtkAwdl::SessionMode::Discovery;
    assert(!check());
    c.sessionMode = MtkAwdl::SessionMode::HomeSession;
    assert(!check());
    c.peer.supplemental = true;
    assert(!check()); // HomeSession defaults to a 100 ms home gap.
    c.minHomeGapMs = 60;
    assert(check());
    changed.sc_hwtype = MWX_HW_MT7921;
    assert(!check());
    changed.sc_hwtype = MWX_HW_MT7922;
    changed.sc_ic.ic_channels[149].ic_flags |= IEEE80211_CHAN_DFS;
    assert(!check());
    changed.sc_ic.ic_channels[149].ic_flags &= ~IEEE80211_CHAN_DFS;
    c.peer.validUntilUS = dueUS;
    assert(!check());
    c.peer.validUntilUS = dueUS + 100000;
    c.home = 157;
    changed.node.ni_chan = &changed.sc_ic.ic_channels[157];
    sim.now = start - MtkAwdl::visitLeadUS;
    assert(mwx_offchan_due(&changed, next) && !c.drain.holdUntil);
}
static void soloResidence() {
    using namespace MtkAwdl;
    constexpr auto cycle = 16 * visitPeriodUS;
    constexpr auto epoch = RtgClock::wrapUS - 2 * cycle + 777;
    for (unsigned gap = 0; gap < 16; ++gap) {
        sim = {};
        mwx_softc sc;
        auto &v = sc.sc_offchan;
        auto &station = sc.sc_awdl_peer;
        station.generation = 9;
        station.active = station.rxBa[6].active = true;
        station.mac[0] = 6;
        station.channel = 149;
        sc.sc_ic.ic_channels[1] = {2412, 0};
        sc.node.ni_chan = &sc.sc_ic.ic_channels[1];
        sc.sc_ic.ic_wcl_join_requested = true;
        v.home = 1;
        v.sessionMode = SessionMode::OffChannelSession;
        v.minHomeGapMs = serviceHomeGapMs;
        v.normalSwitch = true;
        v.dataChannel = 149;
        v.setOwner(station.mac, epoch);
        v.peer = {epoch % cycle, epoch + 10 * cycle, uint32_t(visitPeriodUS),
                  uint16_t(~(1u << gap)), 149, uint16_t(1u << gap), 80};
        memcpy(v.peer.address, station.mac, 6);
        const auto first = (gap + 1) & 15;
        const auto anchor = epoch + first * visitPeriodUS - 26000;
        v.peer.cadence = {epoch + 9 * cycle, 9, 26000, uint8_t(first), 1};
        MwxOffchannel::Visit req{};
        MwxVisitRadio radio{&sc};
        auto due = [&] { return mwx_offchan_due(&sc, req); };
        // Cross the AW counter wrap and vary both move times. Slow
        // returns must delay departure without moving the next edge.
        for (unsigned n = 0; n < 18; ++n) {
            const auto start = anchor + n * cycle / 3;
            const auto next = anchor + (n + 1) * cycle / 3;
            sim.now = std::max(start, v.homeSince + 60000) - 1;
            assert(!due());
            ++sim.now;
            assert(due() && req.cadenceGeneration == 9 && req.end == next - 69000);
            assert(req.txStartUS == (n % 3 == 0 ? start + 26000 : 0));
            const auto entered = sim.now;
            assert(entered >= v.homeSince + 60000 && entered <= start + 4000);
            sim.moveUS = n % 2 ? 6000 : 4000;
            v.visit(radio, {1,0,1}, req, {149,CMD_CBW_80MHZ,155});
            assert(sim.now == req.end + 2 * sim.moveUS && v.homeSince == sim.now);
            assert(v.phase == Phase::Home && !v.ownerAckCloseUS(sim.now, 9));
        }
        assert(v.cadenceVisits == 18 && v.returns == 18 && v.peerVisits == 18 && !v.fails);

        sim.now = anchor + 6 * cycle + 10000;
        assert(due());
        sc.sc_ic.ic_state = IEEE80211_S_SCAN;
        assert(!mwx_offchan_cadence_ready(&sc, sim.now) && !due());
        sc.sc_ic.ic_state = IEEE80211_S_RUN;
        for (auto *busy : {&sc.sc_ic.ic_if.if_snd.pending, &sc.sc_ic.ic_mgtq,
                           &sc.sc_ic.ic_wcl_scan_requested,
                           &sc.sc_ic.ic_wcl_mac_reconfig, &sc.sc_awdl_second.active,
                           &v.homeTuned, &v.dwellTuned, &sc.sc_offchan_bgscan}) {
            *busy = true;
            assert(!due() && !v.drain.holdUntil);
            *busy = false;
        }
        ++station.generation;
        assert(!due());
        --station.generation;
        station.rxBa[6].active = false;
        assert(!due());
        station.rxBa[6].active = true;
        assert(due());
        const auto end = req.end;
        v.latestReturn = sim.now + 435000;
        v.applyPlan(req);
        v.phase = Phase::Away;
        v.away = 149;
        v.awaySince = sim.now + 14000;
        v.peer.cyclePhaseUS += 2000;
        v.applyPlan(v.plan(v.awaySince + 50000));
        assert(v.visitEnd == end && v.txUntil() == end - visitTxMarginUS);
        assert(v.canTransmitData(v.txUntil() - 1) && !v.canTransmitData(v.txUntil()));
        v.phase = Phase::Home;
        v.away = 0;
        v.noteInfraData(120, sim.now);
        assert(!due() && !v.cadenceAllowed(sim.now + 99999));
        sim.now += 100000;
        assert(due());
        sim.noAck = true;
        v.visit(radio, {1,0,1}, req);
        assert(v.pmFail == 1 && v.retryAfter == sim.now + 80000 && v.returns == 18);
        // A failed PM handshake falls back to the ordinary retry path.
        v.peer.cadence = {};
        sim.now = v.retryAfter;
        assert(due() && !req.cadenceGeneration && req.end > end);
        v.noteInfraData(100, sim.now, true);
        assert(v.cadenceHoldUntil >= sim.now + cycle);
    }
}

static void jointResidence() {
    using namespace MtkAwdl;
    constexpr auto slot = visitPeriodUS;
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    sim = {};
    sim.moveUS = 5500;
    sc.sc_ic.ic_channels[1] = {2412, 0};
    sc.node.ni_chan = &sc.sc_ic.ic_channels[1];
    v.home = 1;
    v.sessionMode = SessionMode::OffChannelSession;
    v.minHomeGapMs = serviceHomeGapMs;
    v.normalSwitch = true;
    v.dataChannel = 149;
    const uint16_t mask = JointVisits::choose(0xfeff, 0x0f0f, 0x0f0f);
    // Keep both sides of the primary's gap and put the return margin
    // after each four-entry media run.
    assert((mask & 0x0280) == 0x0280 && (mask & 0x1f1f) == 0x1f1f);
    v.peer = {0, 96 * slot, uint32_t(slot), mask, 149, uint16_t(~mask), 80};
    v.peer.purpose = VisitPeerWindow::Purpose::Joint;
    MwxOffchannel::Visit request{};
    MwxVisitRadio radio{&sc};
    for (unsigned i = 16; i < 80; ++i) {
        const auto start = i * slot;
        if (!v.peer.present(149, start) || v.peer.present(149, start - 1)) continue;
        sim.now = start - v.entryLead(149);
        assert(sim.now >= v.homeSince + serviceHomeGapMs * 1000);
        sc.sc_ic.ic_wcl_scan_requested = true;
        assert(!mwx_offchan_due(&sc, request));
        sc.sc_ic.ic_wcl_scan_requested = false;
        assert(mwx_offchan_due(&sc, request) && request.txStartUS == start);
        const auto home = start + JointVisits::maxAway * slot;
        assert(request.end + v.returnMarginUS == home);
        v.visit(radio, {1,CMD_CBW_20MHZ,1}, request, {149,CMD_CBW_80MHZ,155});
        assert(v.phase == Phase::Home && v.physical() == 1 && sim.now <= home);
        assert(!mwx_offchan_due(&sc, request));
    }
    assert(v.enters == 8 && v.returns == 8 && v.peerVisits == 8 && !v.serviceVisits && !v.fails);
    sim.now = v.peer.validUntilUS;
    assert(!v.plan(sim.now).channel && !mwx_offchan_due(&sc, request));
    // Recent traffic must not extend a sparse joint run into reserved home time.
    v.phase = Phase::Away;
    v.peer.validUntilUS = sim.now + 16 * slot;
    v.peer.mask = 1;
    v.peer.awayMask = 0;
    v.away = v.lastAwayChannel = 149;
    v.lastAwayData = sim.now;
    assert(v.plan(sim.now).end == sim.now + slot - v.returnMarginUS);
    assert(!v.plan(sim.now + slot).channel);
}

static void homeResidence() {
    using Purpose = MtkAwdl::VisitPeerWindow::Purpose;
    constexpr auto slot = MtkAwdl::visitPeriodUS;
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    sim = {};
    sc.sc_ic.ic_channels[1] = {2412, 0};
    sc.node.ni_chan = &sc.sc_ic.ic_channels[1];
    v.home = 1;
    v.sessionMode = MtkAwdl::SessionMode::HomeSession;
    v.allowHomeData = v.suppressHomeBusyBlock = true;
    v.minHomeGapMs = 100;
    v.peer = {0, 64 * slot, uint32_t(slot), 0x0f0f, 149, 0, 80};
    v.peer.supplemental = true;
    v.peer.purpose = Purpose::Follow;
    MwxOffchannel::Visit visit{};
    auto due = [&] { return mwx_offchan_due(&sc, visit); };
    MwxVisitRadio radio{&sc};
    for (unsigned i = 16; i <= 40; i += 8) {
        sim.now = i * slot - v.entryLead(149);
        v.noteHomeActivity(sim.now);
        v.infraBusyUntil = sim.now + 1;
        assert(!due());
        v.infraBusyUntil = 0;
        sc.sc_ic.ic_wcl_scan_requested = true;
        assert(!due());
        sc.sc_ic.ic_wcl_scan_requested = false;
        assert(due() && visit.aligned && visit.dwellMs == 262);
        assert(visit.txStartUS == i * slot);
        assert(visit.end + v.returnMarginUS == (i + 4) * slot);
        v.visit(radio, {1,CMD_CBW_20MHZ,1}, visit);
        assert(sim.now < (i + 4) * slot && !due());
        assert(v.phase == Phase::Home && v.physical() == 1);
        sim.now = (i + 6) * slot;
        assert(!due());
    }
    assert(v.followVisits == 4 && v.returns == 4 && !v.browseVisits && !v.setupVisits);
    v.peer.purpose = Purpose::Browse;
    v.peer.mask = 3;
    sim.now = 48 * slot;
    assert(due() && visit.dwellMs == 131);
    v.visit(radio, {1,CMD_CBW_20MHZ,1}, visit);
    assert(v.browseVisits == 1 && v.serviceVisits == 5);
    v.peer.purpose = Purpose::Setup;
    v.peer.mask = 0x0300;
    sim.now = 56 * slot;
    v.infraBusyUntil = 60 * slot;
    assert(due() && visit.dwellMs == 131);
    v.visit(radio, {1,CMD_CBW_20MHZ,1}, visit);
    assert(v.setupVisits == 1 && v.serviceVisits == 6 && v.returns == 6);
}

static void supplementalVisit() {
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    sim = {};
    sim.now = 16 * MtkAwdl::visitPeriodUS;
    sc.sc_ic.ic_channels[1] = {2412, 0};
    sc.node.ni_chan = &sc.sc_ic.ic_channels[1];
    v.home = 1;
    v.sessionMode = MtkAwdl::SessionMode::HomeSession;
    v.allowHomeData = v.suppressHomeBusyBlock = true;
    v.minHomeGapMs = 60;
    v.noteHomeActivity(sim.now);
    MwxOffchannel::Visit visit{};
    auto due = [&] { return mwx_offchan_due(&sc, visit); };
    v.peer = {0, sim.now + 2000000, 65536, 0xc4c4, 149, 0, 80};
    sim.now += 2 * 65536 - 26000;
    assert(!due());
    v.peer.supplemental = true;
    assert(due() && visit.aligned && visit.channel == 149 && visit.homeMs == 60);
    assert(visit.dwellMs == 131 && visit.txStartUS == sim.now + 26000);
    assert(visit.end == visit.txStartUS + 65536);
    sc.sc_ic.ic_wcl_scan_requested = true;
    assert(!due());
    sc.sc_ic.ic_wcl_scan_requested = false;
    v.paused = true;
    assert(!due());
    v.paused = false;
    v.retryAfter = sim.now + 1;
    assert(!due());
    v.retryAfter = 0;
    v.homeSince = sim.now - 59999;
    assert(!due());
    --v.homeSince;
    assert(due());
    MwxVisitRadio radio{&sc};
    v.visit(radio, {1,CMD_CBW_20MHZ,1}, visit);
    assert(v.serviceVisits == 1 && v.peerVisits == 1 && !v.sweepVisits);
    assert(v.phase == Phase::Home && v.physical() == 1 && sim.resumes == 1);
    v.peer.validUntilUS = sim.now;
    assert(!due() && !v.plan(sim.now).channel);
    v.peer = {};
    assert(!due());
}

static void visit(mwx_softc &sc, uint8_t target, uint64_t remaining = 150000) {
    MwxVisitRadio radio{&sc};
    const auto resumes = sim.resumes;
    sc.sc_offchan.visit(radio,{157,CMD_CBW_80MHZ,155},{target,sim.now+remaining,60,250,false});
    assert(sc.sc_offchan.phase == Phase::Home && sim.resumes == resumes + 1 && !sc.sc_ic.ic_if.if_snd);
}
static void visitFilter() {
    for (bool open : {false, true}) {
        for (bool initiallySet : {false, true}) {
            for (int error : {0, ETIMEDOUT}) {
                sim = {};
                mwx_softc sc;
                sc.sc_offchan.openUnicast = open;
                if (!initiallySet) sim.savedFilter = sim.rf &= ~MT_WF_RFCR_DROP_OTHER_UC;
                sim.errors = {error, ETIMEDOUT, 0};
                sim.preempt = true;
                sim.expectOpen = open && !error;
                visit(sc,149);
                assert(sim.returnFilters.size() == 2);
                for (uint32_t rf : sim.returnFilters)
                    assert(bool(rf & MT_WF_RFCR_DROP_OTHER_UC) == initiallySet);
                assert(bool(sim.rf & MT_WF_RFCR_DROP_OTHER_UC) == initiallySet);
                assert(!(sc.sc_offchan_filter_bits & MT_WF_RFCR_DROP_OTHER_UC));
            }
        }
    }
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    v.away = 149;
    uint8_t frame[10]{};
    for (auto phase : {Phase::Entering, Phase::Away, Phase::Leaving, Phase::Home}) {
        v.phase = phase;
        memcpy(frame + 4, sc.sc_awdl_mac, 6);
        assert(!v.foreignReceiver(149, frame, sizeof(frame), sc.sc_awdl_mac));
        frame[9] ^= 1;
        assert(v.foreignReceiver(149, frame, sizeof(frame), sc.sc_awdl_mac) == (phase != Phase::Home));
        assert(!v.foreignReceiver(157, frame, sizeof(frame), sc.sc_awdl_mac));
        frame[4] |= 1;
        assert(!v.foreignReceiver(149, frame, sizeof(frame), sc.sc_awdl_mac));
    }
    sim = {};
}
static void adaptivePacing() {
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    constexpr uint64_t now = 2000000;
    auto p = v.plan(now);
    assert(p.channel == 149 && !p.active && p.dwellMs == 60 && p.homeMs == 250 && p.widthMhz == 80);
    v.discoveryBoost = true;
    v.lastSweepBoosted = true;
    p = v.plan(now);
    assert(p.active && p.dwellMs == 270 && p.homeMs == 420 && p.widthMhz == 80);
    v.dwellTuned = v.homeTuned = true;
    v.dwellMs = 35; v.homeMs = 410;
    p = v.plan(now);
    assert(p.dwellMs == 35 && p.homeMs == 410);
    v.slots[0] = 44;
    v.sweepVisits = 3;
    assert(v.plan(now).channel == 44 && v.plan(now).widthMhz == 80);
    v.urgentChannel = 149; v.urgentUntil = now + 1;
    assert(v.plan(now).channel == 149 && v.plan(now + 1).channel == 44);
    v.dwellTuned = v.homeTuned = false;
    v.discoveryBoost = true; v.lastSweepBoosted = true;
    // Urgent held unicast traffic uses a 100 ms home gap instead of the 420 ms discovery sweep gap.
    assert(v.plan(now).homeMs == 100 && v.plan(now + 1).homeMs == 420);
    v.dwellTuned = v.homeTuned = true;
    v.phase = Phase::Away; v.away = 149; v.awaySince = now;
    v.latestReturn = now + v.maxVisitUS - v.returnMarginUS;
    v.applyPlan(p);
    assert(v.visitEnd == now + 35000 && v.txUntil() == now + 20000);
    v.cancelled = true; assert(!v.txUntil());
    v.cancelled = false; v.phase = Phase::Leaving; assert(!v.txUntil());
}

// Run the production visit transaction. Count only time after the radio has
// arrived and before the return move starts. Include the initial home dwell.
static void sweepCoverage(bool boost) {
    constexpr uint64_t period = 65536, cycle = period * 16, start = cycle * 4;
    const uint64_t deadline = boost ? 1500000 : 4000000;
    uint64_t worst = 0;
    unsigned most = 0;
    for (unsigned phase = 0; phase < 32; ++phase) {
        mwx_softc sc;
        auto &v = sc.sc_offchan;
        const uint8_t lowPower[] = {157,0,149,0,0,0,0,0,6,0,149,0,0,0,0,0};
        memcpy(v.slots, lowPower, sizeof(lowPower));
        v.homeSince = start;
        v.discoveryBoost = boost;
        MwxVisitRadio radio{&sc};
        sim = {}; sim.now = start; sim.moveUS = 8700;
        uint64_t met = UINT64_MAX;
        const uint64_t peerEpoch = start - cycle + phase * period / 2;
        while (sim.now < start + deadline && met == UINT64_MAX) {
            MwxOffchannel::Visit p{};
            if (!mwx_offchan_due(&sc, p)) { sim.now += 2000; continue; }
            assert(!p.aligned && p.channel == 149);
            v.visit(radio, {157,CMD_CBW_80MHZ,155}, p);
            const uint64_t left = sim.now - v.returnTime.last;
            for (auto edge = peerEpoch; edge < left; edge += cycle) {
                for (unsigned idx : {0,9}) {
                    const auto from = edge + idx * period;
                    const auto to = from + (idx == 0 ? 3 : 2) * period;
                    const auto covered = std::max(v.awaySince, from) + 15000;
                    if (covered <= std::min(left,to)) met = std::min(met,covered);
                }
            }
        }
        assert(met <= start + deadline && v.enters == v.returns && !v.peerVisits);
        worst = std::max(worst, met - start);
        most = std::max(most, unsigned(v.sweepVisits));
    }
    if (boost) assert(most <= 2);
    printf("%s: 32/32 phases, worst %llu us, %u visits\n", boost ? "boost" : "background",
           static_cast<unsigned long long>(worst), most);
    sim = {};
}

static void activePeerRuns() {
    constexpr uint64_t period = 65536, start = 30 * period + 12345;
    struct Observation {
        uint32_t frames, channel;
        uint8_t address[6];
        uint64_t lastFrameUS, lastScheduleUS, lastDataRxUS;
        ItlAWDL::PeerSyncInfo sync;
    } peers[2]{};
    MtkAwdl::VisitTraffic ack{}, held{};
    for (unsigned i = 0; i < 2; ++i) {
        auto &p = peers[i];
        p.frames = 12; p.channel = 149; p.address[5] = uint8_t(1+i);
        p.lastFrameUS = p.lastScheduleUS = start + i*period;
        p.sync.awCounter = i ? 65532 : 12;
        p.sync.awPeriodTU = 16; p.sync.downCounterTU = 64;
        p.sync.channels[15] = p.sync.channels[0] = p.sync.channels[1] = 149;
        p.sync.channels[2] = 6;
    }
    auto select = [&](uint64_t t) { return MtkAwdl::activeVisitPeer(peers,157,false,ack,held,t); };
    const auto heard = peers[1].lastScheduleUS;
    assert(!select(heard).mask);
    held = {{0,0,0,0,0,2},149,heard};
    assert(select(heard).validUntilUS == heard + MtkAwdl::peerTxHoldUS);
    assert(select(heard + MtkAwdl::peerTxHoldUS - 1).channel == 149);
    assert(!select(heard + MtkAwdl::peerTxHoldUS).mask);
    held = {};
    ack.timeUS = heard; ack.address[5] = 2; ack.channel = 157;
    assert(!select(heard).mask);
    ack.channel = 149;
    mwx_softc sc;
    auto &v = sc.sc_offchan;
    v.peer = select(heard);
    assert(v.peer.channel == 149 && v.peer.mask == 0x8003);
    const auto end = heard + 3 * period; // slots 15, 0 and 1, spanning AW counter wrap.
    MwxOffchannel::Visit p{};
    assert(v.due(heard,p) && p.aligned && p.end == end && p.homeMs == 100);
    assert(v.due(end-30000,p) && !v.due(end-29999,p));
    assert(!v.due(end,p));
    const auto next = heard + 16*period;
    assert(v.peer.nextRun(end).enterUS == next - MtkAwdl::visitLeadUS);
    assert(!v.due(next-10001,p) && v.due(next-10000,p) && p.aligned);
    v.lastHomeData = next-20000;
    assert(!v.due(next-10000,p));
    v.lastHomeData = 0;
    v.homeSince = next-109999;
    assert(!v.due(next-10000,p) && v.due(next-9999,p));
    sim = {}; sim.now = next-9999; sim.moveUS = 8700;
    MwxVisitRadio radio{&sc};
    v.visit(radio,{157,CMD_CBW_80MHZ,155},p);
    assert(v.peerVisits == 1 && !v.sweepVisits && v.awaySince < next);
    assert(sim.now == next + 3*period + sim.moveUS);
    // Regression: entering early using a larger previous enterTime.last (16 ms -> 22 ms lead)
    // and completing faster (6 ms) must NOT self-cancel when plan() runs on Away arrival.
    {
        mwx_softc earlySc;
        auto &ev = earlySc.sc_offchan;
        ev.peer = select(heard);
        ev.enterTime.record(16000);  // Previous move took 16 ms -> lead = 22 ms.
        ev.homeSince = next - 200000;
        MwxOffchannel::Visit ep{};
        assert(ev.due(next - 22000, ep) && ep.aligned && ep.channel == 149);
        // Simulate fast move (6 ms): enterTime.last shrinks to 6 ms, arriving 16 ms early.
        ev.visitEntryLeadUS = ev.entryLead(149);
        ev.enterTime.record(6000);
        ev.phase = Phase::Away;
        ev.away = 149;
        const auto arrivalPlan = ev.plan(next - 16000);
        assert(arrivalPlan.channel == 149 && arrivalPlan.aligned);
    }
    peers[0].lastDataRxUS = heard + 1;
    assert(select(heard+1).cyclePhaseUS != v.peer.cyclePhaseUS);
    held = ack; held.timeUS = heard+1;
    assert(select(heard+1).cyclePhaseUS == v.peer.cyclePhaseUS);
    assert(!select(heard+1+MtkAwdl::visitPeerFreshUS).mask);
    assert(!v.plan(heard+1+MtkAwdl::visitPeerFreshUS).aligned && v.plan(heard+1+MtkAwdl::visitPeerFreshUS).channel == 149);
    peers[1].lastScheduleUS += 1000000;
    assert(!select(heard+1+MtkAwdl::visitPeerFreshUS).mask); // Sync alone cannot renew a data lock.
    // A peer advertising our home channel (157) with no away data (or active home data) must NOT
    // lock off-channel visits, whereas live unicast data arriving on 149 with no home data must
    // align to 149 so handshakes on the social channel are answered immediately.
    Observation sameMac[2]{};
    sameMac[0] = peers[1];
    sameMac[0].lastScheduleUS = heard;
    sameMac[0].lastDataRxUS = 0;
    sameMac[0].sync.channels[0] = 157;
    assert(!MtkAwdl::activeVisitPeer(sameMac, 157, false, ack, {}, heard).mask);
    sameMac[0].lastDataRxUS = heard;
    assert(MtkAwdl::activeVisitPeer(sameMac, 157, false, ack, {}, heard).channel == 149);
    sameMac[1] = sameMac[0];
    sameMac[1].channel = 157;
    sameMac[1].lastDataRxUS = heard + 1;
    assert(!MtkAwdl::activeVisitPeer(sameMac, 157, false, ack, {}, heard + 1).mask);
    // Dropping 157 from the peer's sync sequence re-enables off-channel visits once home
    // has been silent past sessionHomeStickyUS (5 s), even if an older home entry still exists.
    const uint64_t tCheck = heard + MtkAwdl::sessionHomeStickyUS;
    sameMac[0].sync.channels[0] = 149;
    sameMac[0].lastFrameUS = sameMac[0].lastScheduleUS = sameMac[0].lastDataRxUS = tCheck;
    sameMac[1] = sameMac[0];
    sameMac[1].channel = 157;
    sameMac[1].lastFrameUS = sameMac[1].lastScheduleUS = tCheck - MtkAwdl::sessionHomeStickyUS;
    sameMac[1].lastDataRxUS = 0;
    assert(MtkAwdl::activeVisitPeer(sameMac, 157, false, {}, {}, tCheck).channel == 149);
    // While home was heard within sessionHomeStickyUS with no live away data (e.g. temporary
    // Share-Sheet 149 burst), stay on home even if a TX is held.
    sameMac[0].lastDataRxUS = 0;
    sameMac[1].lastFrameUS = tCheck - 1000000;
    assert(!MtkAwdl::activeVisitPeer(sameMac, 157, false, {}, {{0,0,0,0,0,2},149,tCheck}, tCheck).mask);
    // Live unicast data arriving on 149 beats passive idle home Action stickiness.
    sameMac[0].lastDataRxUS = tCheck;
    assert(MtkAwdl::activeVisitPeer(sameMac, 157, false, {}, {}, tCheck).channel == 149);
    sameMac[1].lastFrameUS = tCheck - MtkAwdl::sessionHomeStickyUS;
    // Fresher home-channel data RX from the same peer suppresses off-channel locking.
    sameMac[1].lastDataRxUS = tCheck + 100000;
    assert(!MtkAwdl::activeVisitPeer(sameMac, 157, false, {}, {}, tCheck + 100000).mask);
    // Active traffic on away channel extends across unspecified (0) slots but yields at explicit other-channel slots.
    MwxOffchannel::State ext{};
    ext.enabled = ext.syncEnabled = true; ext.home = 157;
    ext.phase = Phase::Away; ext.away = 149;
    // Schedule: slot 0 = 149, slots 1..2 = 0 (extension-allowed), slot 3 = 6 (explicit away).
    peers[0].sync.awCounter = 0; peers[0].sync.downCounterTU = 64;
    memset(peers[0].sync.channels, 0, sizeof(peers[0].sync.channels));
    peers[0].sync.channels[0] = 149; peers[0].sync.channels[3] = 6;
    peers[0].lastScheduleUS = heard; peers[0].lastDataRxUS = heard;
    peers[1].lastScheduleUS = 0;
    ext.peer = MtkAwdl::activeVisitPeer(peers, 157, false, {}, {}, heard);
    assert(ext.peer.mask == 0x0001 && ext.peer.awayMask == 0x0008);
    // In slot 1 (0/extension) with no fresh data -> plan returns empty (don't linger when idle).
    const uint64_t slot1 = heard + period + 5000;
    assert(!ext.plan(slot1).channel);
    // With fresh away data (< 200 ms) -> stays on 149 across slots 1 and 2, stopping at slot 3 (ch 6).
    ext.lastAwayChannel = 149;
    ext.lastAwayData = slot1 - 10000;
    const auto extPlan = ext.plan(slot1);
    assert(extPlan.channel == 149 && extPlan.aligned && extPlan.end == heard + 3 * period);
    // At slot 3 (explicit ch 6 in awayMask) -> yields even with fresh away data.
    assert(!ext.plan(heard + 3 * period).channel);
    // Data-mode schedule (>=4 slots on 149): do NOT linger into peer's 0 (off-channel/sleep) slots.
    peers[0].sync.channels[0] = peers[0].sync.channels[1] = peers[0].sync.channels[2] = peers[0].sync.channels[3] = 149;
    peers[0].sync.channels[8] = 6;
    peers[0].sync.channels[9] = peers[0].sync.channels[10] = peers[0].sync.channels[11] = 149;
    ext.peer = MtkAwdl::activeVisitPeer(peers, 157, false, {}, {}, heard);
    assert(!ext.peer.sparse() && ext.peer.slotCount() == 7);
    const uint64_t slot4 = heard + 4 * period + 5000;
    ext.lastAwayData = slot4 - 10000;
    assert(!ext.plan(slot4).channel);
    // Early arrival on away channel (within entryLead before slot 9 starts) must NOT cancel the visit!
    const uint64_t slot9 = heard + 9 * period;
    ext.home = 1; // 2.4 GHz -> cross-band entryLead = 26000 us
    const auto earlyPlan = ext.plan(slot9 - 5000);
    assert(earlyPlan.channel == 149 && earlyPlan.aligned && earlyPlan.end == heard + 12 * period);
    assert(!ext.plan(slot9 - 30000).channel); // Too early (> entryLead) still yields.
    ext.home = 157;
    // Cross-band (2.4 GHz home -> 5 GHz 149) uses wider entry lead so we arrive before slot start.
    assert(MtkAwdl::visitEntryLead(0, 157, 149) == MtkAwdl::visitLeadUS);
    assert(MtkAwdl::visitEntryLead(0, 1, 149) == 26000);
    assert(MtkAwdl::visitEntryLead(20000, 1, 149) == 26000);
    assert(MtkAwdl::visitEntryLead(25000, 1, 149) == 31000);
    assert(MtkAwdl::visitEntryLead(80000, 1, 149) == 35000);
    // Away-channel announcement peer selection picks winning election master on away channel, ignoring home & self-loops.
    struct AnnObs {
        uint32_t frames, channel;
        uint8_t address[6];
        uint64_t lastScheduleUS, lastDataRxUS;
        struct {
            uint8_t master[6], peer[6];
            uint32_t metric, counter, hops;
            uint64_t heardUS;
            uint8_t tree[11][6];
            unsigned treeSize;
        } election;
    } ann[3]{};
    const uint8_t local[6] = {2, 9, 9, 9, 9, 9};
    // Peer 0: home channel (157) with huge metric -> must be ignored when visiting 149.
    ann[0].frames = 10; ann[0].channel = 157; ann[0].address[5] = 1; ann[0].lastScheduleUS = heard;
    ann[0].election.master[5] = 1; ann[0].election.peer[5] = 1; ann[0].election.metric = 999; ann[0].election.heardUS = heard;
    // Peer 1: ch 149, metric 200, hops 1.
    ann[1].frames = 10; ann[1].channel = 149; ann[1].address[5] = 2; ann[1].lastScheduleUS = heard;
    ann[1].election.master[5] = 2; ann[1].election.peer[5] = 2; ann[1].election.metric = 200; ann[1].election.counter = 1; ann[1].election.hops = 1; ann[1].election.heardUS = heard;
    // Peer 2: ch 149, metric 300, hops 0 -> winner.
    ann[2].frames = 10; ann[2].channel = 149; ann[2].address[5] = 3; ann[2].lastScheduleUS = heard;
    ann[2].election.master[5] = 3; ann[2].election.peer[5] = 3; ann[2].election.metric = 300; ann[2].election.counter = 1; ann[2].election.hops = 0; ann[2].election.heardUS = heard;
    assert(MtkAwdl::selectVisitAnnouncementPeer(ann, 149, local, {}, {}, heard + 1000, 2000000) == &ann[2]);
    // Self-loop on peer 2's tree -> falls back to peer 1.
    ann[2].election.treeSize = 1; memcpy(ann[2].election.tree[0], local, 6);
    assert(MtkAwdl::selectVisitAnnouncementPeer(ann, 149, local, {}, {}, heard + 1000, 2000000) == &ann[1]);
    sim = {};
}

static void command(unsigned n, int cmd, unsigned primary, unsigned center, unsigned width) {
    auto &c = sim.commands.at(n);
    bool path = cmd == MCU_EXT_CMD_SET_RX_PATH;
    assert(c.cmd == cmd && c.bytes[0] == primary && c.bytes[1] == center && c.bytes[2] == width);
    assert(c.bytes[3] == 2 && c.bytes[4] == (path ? 3 : 2) && c.bytes[5] == (path ? 0 : 9));
    assert(c.bytes[10] == (primary <= 14 ? 0 : 1) && c.bytes[17] == width && c.bytes[18] == center);
}
static void standalone() {
    auto idle = [](mwx_softc &sc) {
        sim = {};
        sc.sc_awdl_dev_active = sc.sc_awdl_want_dev = false;
        sc.sc_ic.ic_if.if_flags |= IFF_UP;
        sc.sc_ic.ic_if.if_link_state = 0;
        sc.sc_ic.ic_bss = nullptr;
        sc.sc_ns_state = sc.sc_ic.ic_state = IEEE80211_S_SCAN;
        sc.sc_ic.ic_wcl_scan_idle = sc.sc_ic.ic_wcl_scan_active = true;
        for (int ch : {36,40,44,48,149,153,157,161})
            sc.sc_ic.ic_channels[ch] = {5000+5*ch, IEEE80211_CHAN_5GHZ};
    };
    mwx_softc sc;
    idle(sc);
    auto &ic = sc.sc_ic;
    mwx_awdl_standalone_sync(&sc, false);
    mwx_awdl_standalone_tune(&sc);
    assert(!sc.sc_offchan_task && sim.commands.empty());
    // A previous active scan leaves its probe type set even when WCL is idle.
    mwx_awdl_standalone_sync(&sc, true);
    assert(sc.sc_offchan_task == 1 && !mwx_awdl_standalone_channel(&sc));
    mwx_awdl_standalone_tune(&sc);
    assert(mwx_awdl_standalone_channel(&sc) == 149 && sim.commands.size() == 2);
    assert(sim.commands[0].cmd == MCU_EXT_CMD_SET_RX_PATH && sim.commands[1].cmd == MCU_EXT_CMD_CHANNEL_SWITCH);
    for (auto &cmd : sim.commands)
        assert(cmd.bytes[0] == 149 && cmd.bytes[1] == 155 && cmd.bytes[2] == CMD_CBW_80MHZ &&
               cmd.bytes[5] == CH_SWITCH_NORMAL);
    assert(!sim.nulls[0] && !sim.nulls[1] && !ic.ic_ibss_chan && !mwx_offchan_ready(&sc));
    mwx_awdl_standalone_sync(&sc, true);
    mwx_awdl_standalone_tune(&sc);
    assert(sc.sc_offchan_task == 1 && sim.commands.size() == 2);
    ic.ic_wcl_scan_requested = true;
    assert(!mwx_awdl_standalone_channel(&sc));
    mwx_awdl_standalone_sync(&sc, true);
    assert(!sc.sc_awdl_standalone_chan && sim.rf == sim.savedFilter);
    ic.ic_wcl_scan_requested = false;
    for (auto flag : {MWX_FLAG_SCANNING, MWX_FLAG_BGSCAN}) {
        sc.sc_flags = flag;
        assert(!mwx_awdl_standalone_idle(&sc));
    }
    sc.sc_flags = 0;
    for (auto *block : {&ic.ic_wcl_join_requested, &ic.ic_wcl_mac_reconfig,
                        &sc.sc_suspended, &sc.sc_sys_suspended, &sc.sc_resetting, &sc.sc_dma_resetting,
                        &sc.sc_detaching, &sc.sc_offchan_bgscan, &sc.sc_hard_reset}) {
        *block = true;
        assert(!mwx_awdl_standalone_idle(&sc));
        *block = false;
    }
    ic.ic_wcl_scan_idle = false;
    assert(!mwx_awdl_standalone_idle(&sc));
    sc.sc_ns_state = IEEE80211_S_INIT;
    assert(!mwx_awdl_standalone_idle(&sc));
    ic.ic_state = IEEE80211_S_INIT;
    sc.sc_offchan.enabled = false;
    memcpy(sc.sc_alpha2,"JP",3);
    mwx_awdl_standalone_tune(&sc);
    assert(mwx_awdl_standalone_channel(&sc) == 44 && sc.sc_awdl_radio_width.center == 42);
    mwx_awdl_standalone_sync(&sc, false);
    assert(!sc.sc_awdl_standalone_chan && sim.rf == sim.savedFilter);
    ic.ic_channels[44].ic_flags |= IEEE80211_CHAN_PASSIVE;
    mwx_awdl_standalone_sync(&sc, true);
    mwx_awdl_standalone_tune(&sc);
    assert(mwx_awdl_standalone_channel(&sc) == 6 && sc.sc_awdl_radio_width.code == CMD_CBW_20MHZ);
    mwx_awdl_standalone_leave(&sc);
    sc.sc_awdl_standalone_enabled = false;
    assert(!mwx_awdl_standalone_idle(&sc));

    for (int step : {1,2}) {
        for (int event = 0; event < 7; ++event) {
            mwx_softc t;
            idle(t);
            sim.duringTune = [step,event](mwx_softc *s, int seq) {
                if (seq != step) return;
                switch (event) {
                    case 0: s->sc_ic.ic_wcl_scan_requested = true; break;
                    case 1: s->sc_ic.ic_wcl_join_requested = true; break;
                    case 2: ++s->sc_scan_gen; break;
                    case 3: ++s->sc_assoc_gen; break;
                    case 4: memcpy(s->sc_alpha2,"JP",3); break;
                    case 5: mwx_awdl_standalone_sync(s,false); mwx_awdl_standalone_sync(s,true); break;
                    case 6: s->sc_suspended = true; break;
                }
            };
            mwx_awdl_standalone_tune(&t);
            assert(sim.commands.size() == unsigned(step) && !t.sc_awdl_standalone_busy &&
                   !t.sc_awdl_standalone_chan && !t.sc_offchan_filter_bits && sim.timing.empty());
            assert(sim.rf == (t.sc_suspended ? 0 : sim.savedFilter));
        }
        mwx_softc failed;
        idle(failed);
        sim.errors.resize(step);
        sim.errors.back() = EIO;
        mwx_awdl_standalone_tune(&failed);
        mwx_awdl_standalone_sync(&failed,true);
        assert(!failed.sc_offchan_task && !failed.sc_awdl_standalone_chan && sim.rf == sim.savedFilter);
        sim.now += 500000;
        mwx_awdl_standalone_sync(&failed,true);
        assert(failed.sc_offchan_task == 1);
    }
    // An associated STA and a real visit must never schedule standalone commands.
    sim = {};
    mwx_softc linked;
    linked.sc_ic.ic_if.if_flags |= IFF_UP;
    for (auto phase : {Phase::Home,Phase::Entering,Phase::Away,Phase::Leaving}) {
        linked.sc_offchan.phase = phase;
        mwx_awdl_standalone_sync(&linked,true);
        mwx_awdl_standalone_tune(&linked);
        assert(!linked.sc_offchan_task && sim.commands.empty() && linked.sc_offchan.home == 157);
    }
}

int main() {
    sharedGrants();
    standalone();
    visitAccounting();
    schedule();
    crossBandDrain();
    supplementalVisit();
    soloResidence();
    jointResidence();
    homeResidence();
    adaptivePacing();
    sweepCoverage(true);
    sweepCoverage(false);
    activePeerRuns();
    visitFilter();
    mwx_softc rx; rx.sc_offchan.away = 149;
    rx.sc_offchan.phase = Phase::Away;
    for (uint8_t order : {0,0x80}) {
        Mbuf m; m.len = 90; auto *f = m.bytes;
        const uint8_t bssid[] = {0,0x25,0,0xff,0x94,0x73};
        memcpy(f+16,bssid,6); f[0] = 0x88; f[1] = order; f[10] = 2;
        auto *sub = f + 26 + (order ? 4 : 0); sub[0] = 0x33; sub[6] = 2; sub[14] = 0xaa;
        if (order) memcpy(sub, rx.sc_awdl_mac, 6);
        assert(!rx.sc_offchan.lastAwayData);
        assert(!mwx_offchan_split(&rx,&m,157));
        assert(mwx_offchan_split(&rx,&m,149));
    }
    assert(delivered == 2 && !discarded && rx.sc_offchan.rx == 2 && rx.sc_offchan.localDataRx == 1);
    Mbuf foreign; foreign.len = 90;
    foreign.bytes[0] = 0x88; foreign.bytes[17] = 0x25;
    foreign.bytes[19] = 0xff; foreign.bytes[20] = 0x94; foreign.bytes[21] = 0x73;
    foreign.bytes[26] = 4;
    assert(mwx_offchan_split(&rx, &foreign, 149) && discarded == 1 && delivered == 2);
    assert(rx.sc_offchan.lastAwayData == sim.now && rx.sc_offchan.lastAwayChannel == 149);
    for (uint8_t target : {149,44,6}) {
        sim = {}; mwx_softc sc;
        sc.sc_offchan.twoGHz = target == 6;
        visit(sc,target);
        assert(sim.channels == std::vector<int>({0,target,0,157}));
        assert(sim.timing == std::vector<int>({target,157}));
        assert(sim.nulls[0] == 1 && sim.nulls[1] == 1);
        unsigned i = 0;
        if (target == 6) command(i++,MCU_EXT_CMD_SET_RX_PATH,target,target,0);
        command(i++,MCU_EXT_CMD_CHANNEL_SWITCH,target,target,0);
        if (target == 6) command(i++,MCU_EXT_CMD_SET_RX_PATH,157,155,CMD_CBW_80MHZ);
        command(i++,MCU_EXT_CMD_CHANNEL_SWITCH,157,155,CMD_CBW_80MHZ);
        assert(i == sim.waits && sim.now == 1060000 + 457*i);
        assert(sc.sc_offchan.enterTime.last == i/2*457 && sc.sc_offchan.returnTime.minimum == i/2*457);
    }
    for (bool missing : {false,true}) {
        sim = {}; mwx_softc sc; sim.noAck = missing; sim.pmAck = false;
        sc.sc_offchan.homeSince = 12345;
        visit(sc,149);
        assert(sim.commands.empty() && sc.sc_offchan.pmFail == 1 && sim.nulls[0] == 1);
        assert(sim.now == (missing ? 1025000 : 1000000));
        assert(sc.sc_offchan.lastErr == unsigned(missing ? ETIMEDOUT : EIO));
        // Idle (non-active) Discovery PM1 failure backs off discoveryRetryAfter 250 ms -> 500 ms -> 1000 ms
        // without blocking subsequent aligned/urgent AirDrop visits (retryAfter stays 25 ms).
        assert(sc.sc_offchan.discoveryRetryAfter == sim.now + 250000);
        assert(sc.sc_offchan.retryAfter == sim.now + 25000);
        assert(sc.sc_offchan.homeSince == 12345);
        visit(sc,149);
        assert(sc.sc_offchan.discoveryRetryAfter == sim.now + 500000);
        visit(sc,149);
        assert(sc.sc_offchan.discoveryRetryAfter == sim.now + 1000000);
    }
    sim = {}; mwx_softc busy;
    busy.sc_awdl_completions.dataInFlight = 1; visit(busy,149);
    assert(sim.commands.empty() && !sim.nulls[1] && sim.now == 1005000);
    assert(busy.sc_offchan.lastErr == EBUSY && busy.sc_offchan.retryAfter == sim.now + 25000);
    sim = {}; mwx_softc returning;
    MwxVisitRadio drain{&returning};
    returning.sc_offchan.phase = Phase::Leaving;
    --returning.sc_txwi.mt_nfree;
    assert(drain.drain() == 0 && sim.now == 1000000);
    returning.sc_offchan.awayMgmtInFlight = 1;
    assert(drain.drain() == EBUSY && sim.now == 1010000);
    returning.sc_offchan.phase = Phase::Entering;
    assert(drain.drain() == 0);
    returning.sc_offchan.phase = Phase::Leaving;
    returning.sc_offchan.awayMgmtInFlight = 0;
    assert(drain.drain() == 0);

    sim = {}; mwx_softc leaked;
    --leaked.sc_txwi.mt_nfree;
    assert(leaked.sc_txwi.mt_nfree + MT_PACKET_ID_FIRST == leaked.sc_txwi.mt_count - 1);
    sim.savedFilter = sim.rf = UINT32_MAX & ~MT_WF_RFCR_DROP_OTHER_UC;
    visit(leaked,149); sim.now += 250000; visit(leaked,149);
    assert(leaked.sc_offchan.enters == 2 && leaked.sc_offchan.returns == 2 && !leaked.sc_offchan.fails);
    sim = {}; sim.retainPmSlot = true;
    bool sent;
    MwxVisitRadio pm{&leaked};
    assert(!pm.pm1(sent) && sent && sim.now == 1002000);
    leaked.sc_awdl_completions.dataInFlight = 1;
    assert(pm.pm1(sent) == ETIMEDOUT && sim.now == 1027000);
    sim = {}; mwx_softc failed; sim.errors = {ETIMEDOUT,0}; visit(failed,149);
    assert(failed.sc_offchan.enterTime.maximum == 500000 && failed.sc_offchan_late_mask == 2);
    assert(sim.commands.size() == 2 && sim.timing == std::vector<int>({149,157}) && sim.nulls[0]);
    assert(!failed.sc_offchan.paused && failed.sc_offchan.retryAfter == sim.now + 500000);
    for (int retry : {0,ETIMEDOUT}) {
        sim = {}; mwx_softc ret; sim.errors = {0,ETIMEDOUT,retry};
        MwxVisitRadio radio{&ret};
        auto &v = ret.sc_offchan;
        v.visit(radio, {157,CMD_CBW_80MHZ,155}, {149,sim.now+150000,60,250,false});
        assert(sim.commands.size() == 3 && ret.sc_offchan.paused && ret.sc_offchan.lastErr == ETIMEDOUT);
        assert(v.returns == unsigned(!retry) && sim.nulls[0] == unsigned(!retry));
        assert(sim.resumes == unsigned(!retry) && bool(ret.sc_ic.ic_if.if_snd) == bool(retry));
        assert(v.physical() == (retry ? 0 : 157) && sim.channels.back() == v.physical());
        assert(v.homeDataAllowed(157, 157) == !retry && !v.txUntil());
        assert(!v.inVisit() && ret.sc_hard_reset == bool(retry) && ret.sc_resetting == bool(retry));
        assert(v.phase == (retry ? Phase::Recovery : Phase::Home));
        assert(sim.timing == std::vector<int>({149,157,157}));
    }
    sim = {}; mwx_softc stopping; sim.errors = {0,ETIMEDOUT,ETIMEDOUT};
    stopping.sc_offchan_stop = true;
    MwxVisitRadio stopRadio{&stopping};
    stopping.sc_offchan.visit(stopRadio, {157,CMD_CBW_80MHZ,155}, {149,sim.now+150000,60,250,false});
    assert(stopping.sc_offchan.phase == Phase::Recovery && !stopping.sc_offchan.inVisit());
    assert(stopping.sc_hard_reset && !stopping.sc_resetting && !sim.nulls[0] && !sim.resumes);
    sim = {}; mwx_softc band; sim.errors = {ETIMEDOUT,0,0};
    visit(band,6);
    assert(sim.commands.size() == 3 && band.sc_offchan.returns == 1 && !band.sc_offchan.enters);
    command(0,MCU_EXT_CMD_SET_RX_PATH,6,6,0);
    command(1,MCU_EXT_CMD_SET_RX_PATH,157,155,CMD_CBW_80MHZ);
    command(2,MCU_EXT_CMD_CHANNEL_SWITCH,157,155,CMD_CBW_80MHZ);
    mwx_offchan_release_filter(&band);
    assert(sim.rf == UINT32_MAX && !band.sc_offchan_filter_bits);
    sim = {}; mwx_softc cancel; sim.preempt = true; visit(cancel,149);
    assert(sim.now == 1001014 && cancel.sc_offchan.returns == 1);
    sim = {}; mwx_softc shortRun; visit(shortRun,149,25000);
    assert(sim.now == 1025457);
    sim = {}; mwx_softc peerBusy;
    peerBusy.sc_awdl_peer_busy = true;
    const auto beforeServices = awayPeerServices;
    visit(peerBusy,149,25000);
    assert(awayPeerServices > beforeServices);
    assert(!peerBusy.sc_awdl_peer_busy && peerBusy.sc_offchan.returns == 1 && sim.now == 1026457);
    // Inline peer/BA MCU work sets sc_awdl_peer_busy during Phase::Away; allowPeerBusy keeps visits alive
    // while Home/Entering still wait for peer MCU commands to finish.
    sim = {}; mwx_softc awayBusy;
    awayBusy.sc_awdl_peer_busy = true;
    MwxOffchannel::Visit dummyVisit{};
    assert(!mwx_offchan_due(&awayBusy, dummyVisit));
    assert(!mwx_offchan_ready(&awayBusy));
    assert(mwx_offchan_ready(&awayBusy, true));
    awayBusy.sc_awdl_want_dev = false;
    assert(!mwx_offchan_ready(&awayBusy, true));

    // When normalSwitch is enabled, off-channel visits use CH_SWITCH_NORMAL (0)
    // instead of CH_SWITCH_SCAN_BYPASS_DPD (9) so firmware keeps normal BA state.
    sim = {}; mwx_softc normalSw;
    normalSw.sc_offchan.normalSwitch = true;
    visit(normalSw, 149);
    assert(sim.commands.size() == 2);
    assert(sim.commands[0].cmd == MCU_EXT_CMD_CHANNEL_SWITCH && sim.commands[0].bytes[5] == CH_SWITCH_NORMAL);
    assert(sim.commands[1].cmd == MCU_EXT_CMD_CHANNEL_SWITCH && sim.commands[1].bytes[5] == CH_SWITCH_NORMAL);

    // Off-channel 80 MHz / 40 MHz channel resolution with regulatory subchannel checks and fallback.
    {
        sim = {}; mwx_softc wide;
        for (unsigned ch : {36, 40, 44, 48, 149, 153, 157, 161})
            wide.sc_ic.ic_channels[ch] = {int(5000 + 5 * ch), IEEE80211_CHAN_5GHZ};
        // Without normalSwitch -> forced 20 MHz for off-channel, but standalone (requireNormalSwitch=false) still resolves 80 MHz!
        wide.sc_offchan.normalSwitch = false;
        auto ch = mwx_offchan_resolve_channel(&wide, 149, 80);
        assert(ch.primary == 149 && ch.width == CMD_CBW_20MHZ && ch.center == 149);
        auto standaloneCh = mwx_offchan_resolve_channel(&wide, 149, 80, false);
        assert(standaloneCh.primary == 149 && standaloneCh.width == CMD_CBW_80MHZ && standaloneCh.center == 155);
        // With normalSwitch -> 149/80 (center 155) and 44/80 (center 42).
        wide.sc_offchan.normalSwitch = true;
        ch = mwx_offchan_resolve_channel(&wide, 149, 80);
        assert(ch.primary == 149 && ch.width == CMD_CBW_80MHZ && ch.center == 155);
        auto ch44 = mwx_offchan_resolve_channel(&wide, 44, 80);
        assert(ch44.primary == 44 && ch44.width == CMD_CBW_80MHZ && ch44.center == 42);
        // sc_awdl_max_bw=40 clamps 149/80 -> 149/40 (center 151) and 44/80 -> 44/40 (center 46).
        wide.sc_awdl_max_bw = 40;
        ch = mwx_offchan_resolve_channel(&wide, 149, 80);
        assert(ch.primary == 149 && ch.width == CMD_CBW_40MHZ && ch.center == 151);
        ch44 = mwx_offchan_resolve_channel(&wide, 44, 80);
        assert(ch44.primary == 44 && ch44.width == CMD_CBW_40MHZ && ch44.center == 46);
        wide.sc_awdl_max_bw = 80;
        // Missing/passive subchannel 161 drops 149/80 -> 149/40; passive 153 drops 149/40 -> 149/20.
        wide.sc_ic.ic_channels[161].ic_flags |= IEEE80211_CHAN_PASSIVE;
        ch = mwx_offchan_resolve_channel(&wide, 149, 80);
        assert(ch.primary == 149 && ch.width == CMD_CBW_40MHZ && ch.center == 151);
        wide.sc_ic.ic_channels[153].ic_flags |= IEEE80211_CHAN_DFS;
        ch = mwx_offchan_resolve_channel(&wide, 149, 80);
        assert(ch.primary == 149 && ch.width == CMD_CBW_20MHZ && ch.center == 149);
        wide.sc_ic.ic_channels[161].ic_flags = IEEE80211_CHAN_5GHZ;
        wide.sc_ic.ic_channels[153].ic_flags = IEEE80211_CHAN_5GHZ;

        // Executing a visit with resolved 149/80 visitOverride sends CMD_CBW_80MHZ center 155 + CH_SWITCH_NORMAL,
        // and resets awayWidth/awayCenter cleanly after returning home.
        MwxVisitRadio radio{&wide};
        const auto resolved = mwx_offchan_resolve_channel(&wide, 149, 80);
        wide.sc_offchan.visit(radio, {157, CMD_CBW_80MHZ, 155},
                              {149, sim.now + 150000, 60, 250, false, false, 80}, resolved);
        assert(sim.commands.size() == 2);
        assert(sim.commands[0].cmd == MCU_EXT_CMD_CHANNEL_SWITCH &&
               sim.commands[0].bytes[0] == 149 && sim.commands[0].bytes[1] == 155 &&
               sim.commands[0].bytes[2] == CMD_CBW_80MHZ && sim.commands[0].bytes[5] == CH_SWITCH_NORMAL);
        assert(wide.sc_offchan.awayWidth == CMD_CBW_20MHZ && wide.sc_offchan.awayCenter == 0);
    }

    // OffChannelSession uses 60 ms min home gap and is NOT blocked by stray home RX/busy grace.
    {
        sim = {}; mwx_softc sess;
        auto &v = sess.sc_offchan;
        v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
        constexpr uint64_t period = 65536;
        const uint64_t t = 20 * period;
        v.peer = {0, t + 2000000, uint32_t(period), 0x3e3f, 149, 0xc1c0, 80};
        v.homeSince = t - 60000;
        v.lastHomeData = t - 5000;
        v.homeBusyUntil = t + 500000;
        MwxOffchannel::Visit p{};
        assert(v.due(t, p) && p.aligned && p.channel == 149 && p.widthMhz == 80 && p.homeMs == 60);
        v.homeSince = t - 59999;
        assert(!v.due(t, p));
    }

    // Away-channel MIF timing: align to peer AW start, hold sync across 3 s Idle gaps,
    // allow immediate RX-triggered reply mid-AW, and use coprime blind sweep (never 65536 us lock).
    {
        ItlAWDL::PeerSyncInfo sync{};
        sync.awCounter = 0;
        sync.downCounterTU = 64;
        sync.awPeriodTU = 16;
        sync.presenceMode = 4;
        // Idle 149x5 schedule (slots 0,1,2 and 9,10 = 149, slot 8 = 6).
        sync.channels[0] = sync.channels[1] = sync.channels[2] = 149;
        sync.channels[8] = 6;
        sync.channels[9] = sync.channels[10] = 149;
        ItlAWDL::PeerSchedule sched{};
        sched.assumeZero = true;
        const uint64_t t0 = 10000000ULL;
        sched.note(sync, t0, 149);
        // Mid-AW doze phase (+10 ms into AW 0): defer to exact start of AW 1 (+16.384 ms).
        const auto midAw = MtkAwdl::evaluateAwayMifTiming(&sched, t0 + 10000, true, false);
        assert(!midAw.sendNow && midAw.aligned && midAw.deferUS == 6384);
        // At AW 1 start (+16.384 ms): send immediately and schedule next aligned MIF at AW 3 (+32.768 ms).
        const auto atAw = MtkAwdl::evaluateAwayMifTiming(&sched, t0 + 16384, true, false);
        assert(atAw.sendNow && atAw.aligned && !atAw.rxReply && atAw.deferUS == 32768);
        // RX-triggered reply mid-AW (+10 ms): sends immediately without deferring!
        const auto rxReply = MtkAwdl::evaluateAwayMifTiming(&sched, t0 + 10000, true, true);
        assert(rxReply.sendNow && rxReply.aligned && rxReply.rxReply);
        // 3.0 s later (Idle peer cadence > 2 s kPeerScheduleStaleUS, < 6 s awayScheduleFreshUS):
        // still aligned instead of dropping back to blind search!
        const uint64_t t3s = t0 + 3 * 16 * 65536ULL + 10000; // slot 0 again, 3.14 s later, mid-AW
        const auto holdover = MtkAwdl::evaluateAwayMifTiming(&sched, t3s, true, false);
        assert(!holdover.sendNow && holdover.aligned && holdover.deferUS == 6384);
        // Blind search (no peer schedule): coprime 21 ms cadence sweeps all 4 AW quarters in 4 steps.
        const auto blind = MtkAwdl::evaluateAwayMifTiming(nullptr, t0, true, false);
        assert(blind.sendNow && !blind.aligned && blind.deferUS == MtkAwdl::awayBlindMifPeriodUS);
        assert(blind.deferUS % 16384 != 0);
        unsigned quarters = 0;
        for (unsigned step = 0; step < 4; ++step)
            quarters |= 1u << (((step * blind.deferUS) % 16384) / 4096);
        assert(quarters == 0x0f);
    }

    // Sparse Low-Power home peer TX gate (e.g. 15 Pro Max 44/80x1, 149/80x2, 6/20x1):
    // holds SYN-ACK / ASK 200 OK across non-home/doze slots using cross-channel clock sync
    // without waiting for 8 unbroken home samples, while passing immediately on awake slots
    // or recent (<150 ms) home activity.
    {
        ItlAWDL::PeerSyncInfo sync{};
        sync.awCounter = 0;
        sync.downCounterTU = 64;
        sync.awPeriodTU = 16;
        sync.presenceMode = 4;
        sync.channels[0] = 44;
        sync.channels[2] = 149;
        sync.channels[8] = 6;
        sync.channels[10] = 149;
        ItlAWDL::PeerSchedule sched{};
        sched.assumeZero = true;
        const uint64_t t0 = 20000000ULL;
        const uint64_t eaw = 65536ULL;
        assert(sched.note(sync, t0, 44, ItlAWDL::kPeerCrossChannelStaleUS) ==
               ItlAWDL::PeerSchedule::Update::Initial);
        assert(sched.sparseHomeSchedule());
        // Cross-channel sync 3.14 s later stays phase-continuous (no Gap reset).
        sync.awCounter = 192; // +3 full 16-EAW cycles (+48 EAWs)
        const uint64_t t3 = t0 + 48 * eaw;
        assert(sched.note(sync, t3, 44, ItlAWDL::kPeerCrossChannelStaleUS) ==
               ItlAWDL::PeerSchedule::Update::Stable);
        // In slot 1 ('0' doze slot), 3.6 s after ASK (no recent home activity), evidenceReliable=false:
        // must pause with ceiling covering the full ~1.05 s cycle until next slot 0 (ch 44).
        const uint64_t slot1 = t3 + eaw + 10000;
        const auto inDoze = ItlAWDL::evaluateHomeDataPause(
            sched, false, true, false, slot1, 6000, 1000);
        assert(inDoze.pause && inDoze.sparse && inDoze.limitUS > ItlAWDL::kPeerPauseCeilingUS &&
               inDoze.limitUS <= ItlAWDL::kPeerSparsePauseCeilingUS);
        // Right after receiving SYN (<150 ms home activity): send immediately (0 ms delay).
        const auto liveReply = ItlAWDL::evaluateHomeDataPause(
            sched, false, true, true, slot1, 6000, 1000);
        assert(!liveReply.pause && !liveReply.sparse);
        // Inside slot 0 (ch 44 awake window): release immediately for SYN-ACK / ASK 200 OK.
        const uint64_t slot0 = t3 + 16 * eaw + 5000;
        const auto inAwake = ItlAWDL::evaluateHomeDataPause(
            sched, false, true, false, slot0, 6000, 1000);
        assert(!inAwake.pause && inAwake.sparse);
        // A peer with frequent home-channel slots bypasses the sparse gate.
        sync.channels[1] = sync.channels[3] = sync.channels[4] = sync.channels[5] = 44;
        sched.note(sync, t3 + 16 * eaw, 44, ItlAWDL::kPeerCrossChannelStaleUS);
        assert(!sched.sparseHomeSchedule());
    }

    // Mid-sweep Away handshake protection: when an unaligned Discovery sweep on ch 149
    // receives a live unicast SYN (< 50 ms ago) from a sparse peer whose stale idle schedule
    // puts the current slot in awayMask, hold briefly (~80 ms) instead of cancelling immediately.
    {
        MwxOffchannel::State sweep{};
        sweep.enabled = sweep.syncEnabled = true;
        sweep.home = 44;
        sweep.phase = Phase::Away;
        sweep.away = 149;
        sweep.alignedVisit = false;
        struct SweepPeer {
            uint8_t address[6]{};
            uint32_t channel{}, frames{};
            uint64_t lastFrameUS{}, lastScheduleUS{}, lastDataRxUS{};
            ItlAWDL::PeerSyncInfo sync{};
        } p[1]{};
        p[0].frames = 1;
        p[0].channel = 149;
        p[0].address[5] = 7;
        p[0].sync.awPeriodTU = 16;
        p[0].sync.awCounter = 0;
        p[0].sync.downCounterTU = 64;
        p[0].sync.channels[0] = 149;
        p[0].sync.channels[3] = 6; // explicit awayMask slot
        const uint64_t t0 = 30000000ULL;
        const uint64_t eaw = 65536ULL;
        p[0].lastScheduleUS = t0;
        p[0].lastDataRxUS = t0 + 3 * eaw + 5000;
        const uint64_t synNow = t0 + 3 * eaw + 5000;
        sweep.peer = MtkAwdl::activeVisitPeer(p, 44, false, {}, {}, synNow);
        assert(sweep.peer.sparse() && (sweep.peer.awayMask & (1u << 3)));
        sweep.lastAwayChannel = 149;
        sweep.lastAwayData = synNow;
        const auto hold = sweep.plan(synNow + 2000);
        assert(hold.channel == 149 && hold.end == synNow + 80000);
        // Once the visit is already peer-aligned or >50 ms after RX, explicit awayMask yields.
        sweep.alignedVisit = true;
        assert(!sweep.plan(synNow + 2000).channel);
    }

    // Country-code regulatory gating for ETSI (DE/GB/EU) and Japan (JP):
    // ch 149 must be rejected by mwx_offchan_allowed and MwxOffchannel::State::plan,
    // while ch 44/80 (center 42) remains allowed and becomes the primary 5 GHz social channel.
    {
        mwx_softc regSc{};
        for (unsigned ch : {36, 40, 44, 48, 149, 153, 157, 161})
            regSc.sc_ic.ic_channels[ch] = {int(5000 + 5 * ch), IEEE80211_CHAN_5GHZ};
        regSc.sc_ic.ic_channels[6] = {2437, 0};
        regSc.sc_offchan.normalSwitch = true;

        memcpy(regSc.sc_alpha2, "CN", 3);
        assert(mwx_offchan_allowed(&regSc, 149));
        assert(mwx_offchan_allowed(&regSc, 44));
        assert(mwx_offchan_allowed(&regSc, 6));

        for (const char *cc : {"JP", "DE", "GB", "EU"}) {
            memcpy(regSc.sc_alpha2, cc, 3);
            assert(!mwx_offchan_allowed(&regSc, 149));
            assert(mwx_offchan_allowed(&regSc, 44));
            assert(mwx_offchan_allowed(&regSc, 6));
            const auto ch44 = mwx_offchan_resolve_channel(&regSc, 44, 80);
            assert(ch44.primary == 44 && ch44.width == CMD_CBW_80MHZ && ch44.center == 42);
        }

        // State::plan with disallowCh149=true ignores 149 slots/urgent/lastAway/peer and picks 44/80.
        MwxOffchannel::State eu{};
        eu.enabled = eu.syncEnabled = true;
        eu.disallowCh149 = true;
        eu.home = 36;
        eu.homeMs = 250;
        eu.dwellMs = 60;
        for (unsigned i = 0; i < 16; ++i) eu.slots[i] = (i & 1) ? 149 : 44;
        eu.urgentChannel = 149;
        eu.urgentUntil = 2000000;
        eu.lastAwayChannel = 149;
        eu.lastAwayData = 1000000;
        eu.peer.channel = 149;
        eu.peer.mask = 0xffff;
        eu.peer.periodUS = 65536;
        eu.peer.validUntilUS = 2000000;
        assert(!eu.accepts(149));
        assert(eu.accepts(44));
        assert(!eu.peerAligned(1000000));
        const auto plan = eu.plan(1000000);
        assert(plan.channel == 44 && plan.widthMhz == 80);
    }

    // Infrastructure Wi-Fi (en1) x AWDL coexistence & PM1 failure backoff:
    // - Light background en1 traffic (< 64 KB / 100 ms) never triggers infraBusy.
    // - Sustained bulk en1 traffic (>= 64 KB / 100 ms, e.g. Same-LAN AirDrop over en1 or Steam download):
    //   * Idle Discovery (boost=0): backs off to 50 ms every 2500 ms (~2% airtime; passive peers still found).
    //   * Boosted Discovery (boost=1, no urgent/data): moderates to 120 ms every 1000 ms (~10% airtime).
    //   * Urgent TX, live away data, and peerAligned OffChannelSession remain unthrottled.
    //   * PM1 timeout under infraBusy backs off 1000 ms (idle) or 80->160->320->640 ms (active/aligned),
    //     and resets consecutivePmFails to 0 on the next successful visit.
    {
        MwxOffchannel::State coex{};
        coex.enabled = coex.syncEnabled = true;
        coex.home = 44;
        coex.homeMs = 250;
        coex.dwellMs = 60;
        std::fill_n(coex.slots, 16, 149);
        uint64_t t = 10000000ULL;

        // Light background traffic (40 KB in 100 ms): infraBusy stays false, normal 250 ms/60 ms cadence.
        for (int i = 0; i < 40; ++i) coex.noteInfraData(1024, t + uint64_t(i) * 1000);
        assert(!coex.infraBusy(t + 50000));
        const auto idlePlan = coex.plan(t + 50000);
        assert(idlePlan.channel == 149 && idlePlan.dwellMs == 60 && idlePlan.homeMs == 250);

        // Sustained bulk traffic (>= 64 KB within 100 ms): infraBusy engages immediately.
        t += 200000;
        for (int i = 0; i < 50; ++i) coex.noteInfraData(1400, t + uint64_t(i) * 500);
        assert(coex.infraBusy(t + 30000));
        const auto busyIdle = coex.plan(t + 30000);
        assert(busyIdle.channel == 149 && busyIdle.dwellMs == 50 && busyIdle.homeMs == 2500 && !busyIdle.active);

        // Boosted Discovery (e.g. Finder AirDrop open or BLE wakeup) during Steam/en1 transfer:
        // 120 ms dwell every 1000 ms (~10% airtime) instead of 270 ms every 100 ms.
        coex.discoveryBoost = true;
        const auto busyBoost = coex.plan(t + 30000);
        assert(busyBoost.channel == 149 && busyBoost.dwellMs == 120 && busyBoost.homeMs == 1000 && busyBoost.active);

        // Explicit urgent TX or live away data bypasses infraBusy completely for instant handshake.
        coex.urgentChannel = 149;
        coex.urgentUntil = t + 800000;
        const auto busyUrgent = coex.plan(t + 30000);
        assert(busyUrgent.channel == 149 && busyUrgent.dwellMs == 270 && busyUrgent.homeMs == 100);
        coex.urgentChannel = 0;
        coex.lastAwayChannel = 149;
        coex.lastAwayData = t + 20000;
        const auto busyAwayData = coex.plan(t + 30000);
        assert(busyAwayData.channel == 149 && busyAwayData.dwellMs == 270 && busyAwayData.homeMs == 100);
        coex.lastAwayChannel = 0;
        coex.lastAwayData = 0;

        // Active peerAligned OffChannelSession bypasses infraBusy (keeps 60 ms home gap).
        coex.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
        coex.minHomeGapMs = 60;
        coex.peer.channel = 149;
        coex.peer.mask = 0xffff;
        coex.peer.periodUS = 65536;
        coex.peer.validUntilUS = t + 5000000;
        coex.peer.widthMhz = 80;
        const auto busyAligned = coex.plan(t + 30000);
        assert(busyAligned.channel == 149 && busyAligned.aligned && busyAligned.homeMs == 60);
        coex.peer = {};
        coex.sessionMode = MtkAwdl::SessionMode::Discovery;

        // 2 s after bulk en1 traffic ends, infraBusy expires and normal cadence resumes.
        coex.discoveryBoost = false;
        const uint64_t afterGrace = coex.infraBusyUntil + 1;
        assert(!coex.infraBusy(afterGrace));
        const auto recovered = coex.plan(afterGrace);
        assert(recovered.channel == 149 && recovered.dwellMs == 60 && recovered.homeMs == 250);

        // PM1 timeout backoff under infraBusy (1000 ms idle) and activeVisit (80 -> 160 ms),
        // resetting consecutivePmFails on success.
        sim = {}; mwx_softc pmSc{};
        sim.noAck = true; sim.pmAck = false;
        pmSc.sc_offchan.noteInfraData(70000, sim.now);
        assert(pmSc.sc_offchan.infraBusy(sim.now));
        visit(pmSc, 149);
        assert(pmSc.sc_offchan.pmFail == 1 && pmSc.sc_offchan.discoveryRetryAfter == sim.now + 1000000 &&
               pmSc.sc_offchan.retryAfter == sim.now + 25000);
        // Verify Discovery 1 s PM1 backoff blocks another Discovery sweep but allows an aligned visit.
        pmSc.sc_offchan.homeSince = 0;
        pmSc.sc_offchan.syncEnabled = true;
        pmSc.sc_offchan.home = 157;
        pmSc.sc_offchan.slots[0] = 149;
        MwxOffchannel::Visit blockedDisc{};
        assert(!pmSc.sc_offchan.due(sim.now + 300000, blockedDisc));
        pmSc.sc_offchan.peer = {0, sim.now + 2000000, 65536, 0xffff, 149, 0, 80, {}};
        MwxOffchannel::Visit allowedAligned{};
        assert(pmSc.sc_offchan.due(sim.now + 300000, allowedAligned) && allowedAligned.aligned &&
               allowedAligned.channel == 149);
        sim = {}; mwx_softc activePm{};
        sim.noAck = true; sim.pmAck = false;
        MwxVisitRadio rActive{&activePm};
        activePm.sc_offchan.visit(rActive, {157, 0, 157}, {149, UINT64_MAX, 120, 1000, true, false, 80});
        assert(activePm.sc_offchan.retryAfter == sim.now + 80000);
        activePm.sc_offchan.visit(rActive, {157, 0, 157}, {149, UINT64_MAX, 120, 1000, true, false, 80});
        assert(activePm.sc_offchan.retryAfter == sim.now + 160000);
        sim.noAck = false; sim.pmAck = true;
        activePm.sc_offchan.visit(rActive, {157, 0, 157}, {149, UINT64_MAX, 60, 250, false, false, 80});
        assert(activePm.sc_offchan.consecutivePmFails == 0);
    }

    // Unified SessionPlan owner matching & OffChannelSession dataChannel precedence over stale lastAwayData.
    {
        sim = {}; mwx_softc sc{};
        auto &v = sc.sc_offchan;
        v.home = 6;
        v.twoGHz = true;
        v.slots[0] = 149; v.slots[2] = 44;
        v.lastAwayChannel = 44;
        v.lastAwayData = sim.now - 100000;
        v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
        v.dataChannel = 149;
        const auto p149 = v.plan(sim.now);
        assert(p149.channel == 149 && p149.active);

        const uint8_t owner[6] = {0x22, 0x20, 0xff, 0xcd, 0xe0, 0xfa};
        const uint8_t bystander[6] = {0x3e, 0xb3, 0xc9, 0x3c, 0x8f, 0x0b};
        memcpy(v.ownerMac, owner, 6);
        v.hasOwner = true;
        assert(v.matchesOwner(owner) && !v.matchesOwner(bystander));
        v.hasOwner = false;
        assert(!v.matchesOwner(owner));

        // Discovery with suppressHomeBusyBlock (e.g. sparse secondary-social ch 44 trickle)
        // is NOT secretly blocked by HAL's 3 s homeBusyUntil.
        v.sessionMode = MtkAwdl::SessionMode::Discovery;
        v.dataChannel = 0;
        v.lastAwayData = 0;
        v.homeSince = sim.now - 300000;
        v.noteHomeActivity(sim.now - 10000);
        MwxOffchannel::Visit blocked{};
        assert(!v.due(sim.now, blocked));
        v.suppressHomeBusyBlock = true;
        assert(v.due(sim.now, blocked) && blocked.channel == 149);
    }

    // 2.4 GHz cross-band off-channel fixes:
    // 1) Phase::Entering tolerates minor peer phase jitter without self-cancelling pm1/move.
    // 2) Cancelled pm1 does not increment pmFail/fails yet still restores pm0.
    // 3) 2.4 GHz home gets 35 ms pm1 budget (5 GHz remains 25 ms).
    // 4) Early arrival sets visitTxNotBefore to slotStart - 1 ms, skips hold when already inside
    //    a contiguous mask run, and clears immediately on noteAwayPeerRx().
    {
        constexpr uint64_t period = 65536;
        const uint64_t cycle = period * 16;
        const uint64_t base = cycle * 10;
        const uint64_t slot9 = base + 9 * period;

        mwx_softc sc{};
        auto &v = sc.sc_offchan;
        v.home = 6;
        v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
        v.peer = {0, base + 4 * cycle, uint32_t(period), 0x3e00, 149, 0xc1ff, 80}; // slots 9..13
        v.homeSince = slot9 - 200000;

        // Already inside contiguous run (slot 9 -> slot 10 both in mask): slotStartUS must be 0.
        const auto insideRun = v.peer.nextRun(slot9 + 50000, 26000);
        assert(insideRun.enterUS == slot9 + 50000 && insideRun.slotStartUS == 0);

        // Entering 26 ms before slot 9: slotStartUS == slot9.
        MwxOffchannel::Visit req{};
        assert(v.due(slot9 - 26000, req) && req.aligned && req.channel == 149 && req.txStartUS == slot9);

        // During Phase::Entering, +4 ms peer phase jitter must NOT cancel the visit,
        // while a dropped slot (>65 ms away) still cancels cleanly.
        v.phase = Phase::Entering;
        v.away = 149;
        v.visitEntryLeadUS = 26000;
        v.peer.cyclePhaseUS = 4000; // shifted forward by 4 ms
        const auto jitterPlan = v.plan(slot9 - 25000);
        assert(jitterPlan.channel == 149 && jitterPlan.aligned);
        v.peer.mask = 0x0001; // slot 9 gone; next slot is slot 0 (>400 ms away)
        assert(!v.plan(slot9 - 25000).channel);

        // 2.4 GHz pm1 timeout budget is 35 ms (vs 25 ms on 5 GHz).
        sim = {}; sim.now = 5000000; sim.noAck = true; sim.pmAck = false;
        mwx_softc pm2g{};
        pm2g.sc_offchan.home = 6;
        pm2g.sc_pm_trace.enabled = true;
        pm2g.sc_offchan_pm_index = 9;
        const auto pmTag = pm2g.sc_pm_trace.begin(9, 2, 6, sim.now);
        bool sent = false;
        MwxVisitRadio r2g{&pm2g};
        assert(r2g.pm1(sent) == ETIMEDOUT && sent && sim.now == 5035000);
        assert(pmTag && !pm2g.sc_offchan_pm_index && pm2g.sc_pm_trace.data.timedOut == 1);
        assert(pm2g.sc_pm_trace.data.live[pmTag - 1].timeoutUS == sim.now);

        // Cancelled pm1 must NOT increment pmFail or fails, and must still send pm0.
        struct CancelPmRadio {
            uint64_t t = 1000000;
            MwxOffchannel::State *state;
            unsigned pm0s = 0;
            uint64_t now() const { return t; }
            void sleepUntil(uint64_t end) { t = end; }
            void servicePeer() {}
            void waitPeerIdle() {}
            int drain() { return 0; }
            int pm1(bool &sentOut) { sentOut = true; state->cancelled = true; return EIO; }
            void pm0() { ++pm0s; }
            uint32_t filter() const { return 0; }
            int move(MwxOffchannel::Channel, bool) { assert(false); return 0; }
            void closeVisitRx() {}
            void restore(uint32_t, uint8_t, bool = false) {}
            void changed() {}
            void resume() {}
        };
        MwxOffchannel::State cState{};
        cState.enabled = cState.syncEnabled = true;
        cState.home = 6;
        cState.consecutivePmFails = 2;
        CancelPmRadio cRadio{1000000, &cState, 0};
        cState.visit(cRadio, {6, 0, 6}, {149, 1300000, 300, 60, true, true, 80, 1026000});
        assert(cState.pmFail == 0 && cState.fails == 0 && cState.lastErr == 0 &&
               cState.consecutivePmFails == 2 && cRadio.pm0s == 1);

        // Early arrival sets visitTxNotBefore = slotStart - 1 ms, clears immediately on noteAwayPeerRx,
        // and is zeroed on return.
        struct EarlyTxRadio {
            uint64_t t;
            MwxOffchannel::State *state;
            uint64_t observedNotBefore = 0;
            bool wokeEarly = false;
            uint64_t now() const { return t; }
            void sleepUntil(uint64_t end) {
                if (state->phase == Phase::Away && state->txNotBefore()) {
                    const uint8_t other[6] = {4};
                    const auto open = state->txNotBefore();
                    assert(!state->canTransmitData(t));
                    assert(!state->noteAwayPeerRx(149, other));
                    state->noteAwayData(149, other, t);
                    assert(!state->lastAwayData && state->visitEnd == end && state->txNotBefore() == open);
                    const auto close = state->txUntil();
                    assert(!state->canTransmitData(close));
                    assert(state->canTransmitData(open) == (close != 0));
                    wokeEarly = state->noteAwayPeerRx(149, state->ownerMac);
                    assert(wokeEarly == (close != 0) && state->canTransmitData(t) == wokeEarly);
                    assert(!state->noteAwayPeerRx(149, state->ownerMac));
                }
                t = end;
            }
            void servicePeer() {}
            void waitPeerIdle() {}
            int drain() { return 0; }
            int pm1(bool &sentOut) { sentOut = true; t += 2000; return 0; }
            void pm0() {}
            uint32_t filter() const { return 0; }
            int move(MwxOffchannel::Channel, bool) { t += 11000; return 0; }
            void closeVisitRx() {}
            void restore(uint32_t, uint8_t, bool = false) {}
            void changed() {
                if (state->phase == Phase::Away)
                    observedNotBefore = state->txNotBefore();
            }
            void resume() {}
        };
        MwxOffchannel::State eState{};
        eState.enabled = eState.syncEnabled = true;
        eState.home = 6;
        eState.hasOwner = true;
        eState.ownerMac[0] = 2;
        EarlyTxRadio eRadio{slot9 - 26000, &eState, 0, false};
        eState.visit(eRadio, {6, 0, 6}, {149, slot9 + 5 * period, 350, 60, true, true, 80, slot9});
        // Arrived at slot9 - 13000 (2 ms pm1 + 11 ms move), so txNotBefore == slot9 - 1000.
        assert(eRadio.observedNotBefore == slot9 - 1000 && eRadio.wokeEarly);
        assert(eState.txNotBefore() == 0);
        EarlyTxRadio clipped{slot9 - 26000, &eState, 0, false};
        eState.visit(clipped, {6, 0, 6}, {149, slot9 + 9000, 350, 60, true, true, 80, slot9});
        assert(clipped.observedNotBefore == slot9 - 1000 && !clipped.wokeEarly);

        const uint8_t first[6] = {2}, second[6] = {4};
        MwxOffchannel::State handoff{};
        handoff.phase = Phase::Away;
        handoff.away = 149;
        handoff.awaySince = slot9 - 13000;
        handoff.latestReturn = slot9 + 100000;
        handoff.noteAwayData(149, first, handoff.awaySince);
        handoff.setOwner(first);
        assert(handoff.lastAwayData == handoff.awaySince);
        handoff.applyPlan({149, slot9 + 80000, 100, 60, true, true, 80, slot9});
        assert(handoff.noteAwayPeerRx(149, first));
        handoff.setOwner(first);
        assert(handoff.canTransmitData(handoff.awaySince));
        handoff.setOwner(second);
        assert(!handoff.lastAwayData && !handoff.canTransmitData(handoff.awaySince));
        assert(!handoff.noteAwayPeerRx(149, first));
        handoff.applyPlan({149, slot9 + 14000, 100, 60, true, true, 80, slot9});
        assert(!handoff.txUntil() && !handoff.noteAwayPeerRx(149, second));
        handoff.applyPlan({149, slot9 + 80000, 100, 60, true, true, 80, slot9 + 2000});
        assert(!handoff.canTransmitData(slot9) && handoff.canTransmitData(slot9 + 1000));
        handoff.setOwner(nullptr);
        handoff.noteAwayData(149, first, slot9);
        handoff.setOwner(second);
        assert(!handoff.lastAwayData && !handoff.lastAwayChannel);
    }
}
