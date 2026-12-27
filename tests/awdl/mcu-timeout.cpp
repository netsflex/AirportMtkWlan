#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#define le16toh(x) uint16_t(x)
#define le32toh(x) uint32_t(x)
#define __packed __attribute__((packed))
#define __aligned(x) __attribute__((aligned(x)))
#define IEEE80211_ADDR_LEN 6
#define IEEE80211_NWID_LEN 32
#define GENMASK(high, low) ((UINT32_MAX >> (31 - (high))) & (UINT32_MAX << (low)))
#define htole16(x) uint16_t(x)
#define htole32(x) uint32_t(x)
#include "if_mwxreg.h"
#include "MtkMwxAwdlPeer.hpp"
#include "MtkMwxOffchannel.hpp"
#include <HAL/MtkAwdlAnnouncement.hpp>
#include <HAL/MtkAwdlRxBaTrace.hpp>
using MwxOffchannel::Phase;

using IOReturn = int;
using OSObject = void;
using mbuf_t = void *;
constexpr int kIOReturnSuccess = 0, IFF_RUNNING = 1, MWX_FLAG_SCANNING = 1, MWX_FLAG_BGSCAN = 2;
struct Loop {
    template<typename F> void runAction(F f, void *owner, void *arg, void *options = nullptr) {
        f(owner, arg, options, nullptr, nullptr);
    }
};
struct InterruptHandle { Loop *workloop; };
using pci_intr_handle_t = InterruptHandle *;
struct Controller {
    uint32_t count = 0;
    std::string step;
    void setProperty(const char *key, uint32_t value, unsigned) {
        assert(!strcmp(key,"MtkAwdlMcuTimeouts")); count = value;
    }
    void setProperty(const char *key, const char *value) {
        assert(!strcmp(key,"MtkAwdlMcuLastTimeoutStep")); step = value;
    }
};
struct IOLock {};
static void IOLockLock(IOLock *) {}
static void IOLockUnlock(IOLock *) {}
struct mwx_node { uint16_t wcid; };
struct mwx_softc {
    MtkAwdl::RxBaTrace sc_tid6{}, sc_tid7{};
    IOLock *sc_mcu_lock = nullptr;
    struct Wait { int mcu_done; mbuf_t mcu_m; uint32_t mcu_int; uint32_t mcu_cmd; int mcu_error; uint8_t mcu_state; } sc_mcu_wait[16]{};
    unsigned sc_mcu_timeouts = 0, sc_awdl_mcu_timeouts = 0;
    bool sc_bootstrapping = false;
    unsigned sc_boot_last_timeout = 0;
    uint16_t sc_offchan_late_mask = 0;
    uint64_t sc_offchan_late_until[16]{};
    uint8_t sc_awdl_late_seq = 0;
    uint32_t sc_mcu_seq = 0;
    Controller *sc_awdl_controller;
    uint64_t sc_awdl_peer_retry_us = 0;
    bool sc_awdl_waiting_retry = false;
    bool sc_fw_loaded = true, sc_memh = true, sc_awdl_want_dev = true, sc_awdl_dev_active = true;
    bool sc_suspended = false, sc_detaching = false, sc_resetting = false, sc_hard_reset = false;
    int sc_stopping = 0;
    bool sc_awdl_peer_quarantined = false, sc_awdl_peer_busy = false;
    unsigned sc_ns_state = 4, sc_flags = 0;
    uint8_t sc_awdl_mac[6]{};
    int sc_nswq = 0, sc_awdl_peer_task = 0, sc_awdl_ba_task = 0;
    bool sc_awdl_tx_amsdu = false;
    MwxOffchannel::State sc_offchan{};
    struct {
        MtkAwdl::BaRequest request;
        uint8_t mac[6];
        uint8_t channel;
        bool valid;
    } sc_awdl_pending_rx_ba[MwxAwdlPeer::rxBaTids]{}, sc_awdl_second_pending_rx_ba[MwxAwdlPeer::rxBaTids]{};
    struct ieee80211_node { uint8_t ni_macaddr[6]{}; };
    struct { unsigned ic_state = 4, ic_caps = 0; ieee80211_node *ic_bss = nullptr; struct { uint16_t tx_mcs_80 = 0xfffa; } ic_he_mcs_nss_supp; struct { unsigned if_flags = IFF_RUNNING; } ic_if; } sc_ic;
    struct { uint8_t num_streams = 2, antenna_mask = 3; } sc_capa;
    struct {
        uint8_t wmm_idx = 0, idx = 0, omac_idx = 0;
        struct { ieee80211_node ni; uint16_t wcid = MWX_WTBL_RESERVED; } vif_mn;
    } sc_vif;
    MwxAwdlPeer::StationConfig sc_awdl_station_config{};
    MwxAwdlPeer::HeLink sc_awdl_he{};
    pci_intr_handle_t sc_ih;
    MwxAwdlPeer::Slot sc_awdl_peer{}, sc_awdl_second{};
    bool sc_awdl_dual = false;
    bool sc_awdl_concurrent = false;
    MwxAwdlPeer::StationRequest sc_awdl_station_request{};
    uint16_t sc_awdl_llw_sample_wcid = 0;
    uint64_t sc_awdl_second_retry_us = 0, sc_awdl_second_idle_us = 0;
    MwxAwdlPeer::Failure sc_awdl_peer_last_failure{};
    MtkAwdl::RxReorder<MtkAwdl::ReorderEntry<mbuf_t>> sc_awdl_reorder[MwxAwdlPeer::rxBaTids]{};
    MtkAwdl::RxReorder<MtkAwdl::ReorderEntry<mbuf_t>> sc_awdl_second_reorder[MwxAwdlPeer::rxBaTids]{};
    MwxAwdlPeer::ChannelWidth sc_awdl_width{CMD_CBW_80MHZ,155};
    uint8_t sc_awdl_peer_requested[6] = {2,1,2,3,4,5};
    uint8_t sc_awdl_peer_requested_channel = 157, sc_awdl_tx_channel = 157;
    uint8_t sc_awdl_standalone_chan = 0;
    MtkAwdl::AnnouncementCompletions sc_awdl_completions{};
    bool sc_awdl_peer_wtbl_prera_valid = false;
    uint32_t sc_awdl_peer_wtbl_prera[16]{};
    bool sc_offchan_bgscan = false;
};
static constexpr unsigned IEEE80211_C_HE = 0x200000;
static constexpr unsigned IEEE80211_S_RUN = 4;
static unsigned delbaSent = 0;
static int mwx_awdl_ba_send(mwx_softc *, mwx_softc::ieee80211_node *, const uint8_t *, size_t, uint8_t = 0) {
    ++delbaSent;
    return 0;
}
static unsigned sent, failAt, rejectAt, resets, changeOwnerAt, changeBindingAt, changePrimaryAt;
static unsigned updateBaAt;
static std::vector<std::vector<uint8_t>> requests;
static uint64_t now;
static uint64_t mwx_now_us() { return now; }
static uint32_t mwx_read(mwx_softc *, uint32_t) { return 0; }
static void mwx_write(mwx_softc *, uint32_t, uint32_t) {}
static void mwx_reset(mwx_softc *) { ++resets; }
static void mwx_bootstrap_poll(mwx_softc *, uint32_t, int, int) { assert(false); }
static unsigned sleptMs;
static void tsleep_nsec(void *, int, const char *, uint64_t ns) {
    // Simulate an early wake during a custom deadline.
    if (ns > 100000000) ns = 100000000;
    sleptMs += unsigned(ns / 1000000);
    now += ns / 1000;
}
static void m_freem(mbuf_t) {}
static void mwx_awdl_rx_free_chain(mbuf_t) {}
static void mwx_awdl_amsdu_drop_tid(mwx_softc *, uint8_t, bool) {}
static void mwx_awdl_rx_deliver(mwx_softc *, mbuf_t, uint8_t, uint64_t = 0, bool * = nullptr) {}
static int mt7921_mcu_awdl_dev_update(mwx_softc *sc, const uint8_t *, int enable) {
    assert(!enable && !sc->sc_awdl_peer.bssMayExist && !sc->sc_awdl_second.staMayExist);
    return 0;
}
static void mwx_offchan_release_filter(mwx_softc *) {}
static void IOLog(const char *, ...) {}
static void mwx_awdl_peer_unlock(mwx_softc *sc) { sc->sc_awdl_peer_busy = false; }
static void mwx_awdl_peer_error(mwx_softc *, MwxAwdlPeer::Failure e) { assert(e.code == ETIMEDOUT); }
static uint8_t mwx_mcu_next_seq(mwx_softc *);
static int mwx_mcu_send_msg(mwx_softc *sc, uint32_t, void *payload, size_t len, int *seq) {
    ++sent;
    if (changeOwnerAt == sent) {
        const uint8_t other[6] = {6,5,4,3,2,1};
        sc->sc_offchan.setOwner(other);
    }
    if (changeBindingAt == sent) ++sc->sc_offchan.llwGeneration;
    if (changePrimaryAt == sent) ++sc->sc_awdl_peer.generation;
    if (updateBaAt == sent) {
        // A new ADDBA reaches the installed WCID during the HE update.
        assert(sc->sc_awdl_peer.active);
        auto &rx = sc->sc_awdl_peer.rxBa[6];
        rx.pendingRequest = {12, 6, 219, 64, true, false};
        rx.pending = true;
    }
    *seq = mwx_mcu_next_seq(sc);
    const auto *p = static_cast<uint8_t *>(payload);
    requests.emplace_back(p, p+len);
    sc->sc_mcu_wait[*seq] = {sent != failAt, nullptr, sent == rejectAt ? 0xc00000bbU : 0, 0, 0, 1};
    return 0;
}
#define KASSERT(x) assert(x)
#define IEEE80211_ADDR_EQ(a,b) (!memcmp((a), (b), 6))
#define nitems(x) int(sizeof(x) / sizeof(x[0]))
#define DEVNAME(sc) "test"
#define MSEC_TO_NSEC(x) (uint64_t(x) * 1000000)
#define MTK_NATIVE_AWDL 1
#define MTK_AWDL_HAL 1
#define AIRPORT_WCL 1
#define __IO80211_TARGET __MAC_26_0
static uint32_t mwx_awdl_send_command(mwx_softc *, uint32_t, void *, size_t, const char *, bool * = nullptr);
struct mbuf { std::vector<uint8_t> bytes; };
#define mtod(m,t) reinterpret_cast<t>((m)->bytes.data())
static size_t mbuf_len(mbuf *m) { return m->bytes.size(); }
static size_t mbuf_pkthdr_len(mbuf *m) { return m->bytes.size(); }
static void task_add(int, int *pending) { ++*pending; }
static void wakeup(void *) {}
int mwx_mcu_wait_resp_int(mwx_softc *, uint32_t, int, uint32_t *, bool, unsigned = 0);
#include "mcu.inc"

static void testHeTransactions() {
    using namespace MwxAwdlPeer;
    Loop loop; InterruptHandle ih{&loop};
    for (unsigned reject : {0u,1u,3u,4u,7u}) {
        mwx_softc sc{}; Controller ctl;
        sc.sc_ih = &ih; sc.sc_awdl_controller = &ctl;
        sc.sc_ic.ic_caps = IEEE80211_C_HE;
        auto &he = sc.sc_awdl_he;
        he.enabled = true;
        he.observedChannel = 157;
        memcpy(he.observedMac, sc.sc_awdl_peer_requested, 6);
        he.caps.rxMcs = 0xfffa;
        he.caps.mac[0] = IEEE80211_HE_MAC_CAP0_HTC_HE;
        he.caps.phy[0] = 0xfe; he.caps.phy[1] = IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD;
        he.caps.phy[7] = 0xff;
        failAt = sent = 0; rejectAt = reject; requests.clear();
        if (!reject) {
            auto &early = sc.sc_awdl_pending_rx_ba[6];
            early = {{11, 6, 144, 64, true, false}, {}, 157, true};
            memcpy(early.mac, he.observedMac, 6);
            updateBaAt = 7;
        }
        mwx_awdl_peer_task(&sc);
        if (!reject) {
            updateBaAt = 0;
            const auto &rx = sc.sc_awdl_peer.rxBa[6];
            assert(rx.pending && rx.pendingRequest.token == 12 && rx.pendingRequest.ssn == 219);
            assert(!sc.sc_awdl_pending_rx_ba[6].valid);
        }
        assert(sc.sc_awdl_peer.active && !sc.sc_hard_reset && !resets && !ctl.count);
        assert(he.active == !reject && he.ready == (!reject || reject == 7));
        assert(he.fixedMcs == (reject ? 0 : 11));
        assert(he.seen(sc.sc_awdl_peer.mac,157));
        uint8_t legacy[staRequestMax];
        auto len = buildStationRequest(legacy,he.observedMac,157,true,StationUpdate::Associate,sc.sc_awdl_width);
        if (reject) {
            assert(he.fallback(he.observedMac,157));
            assert(requests.back().size() == len && !memcmp(requests.back().data(),legacy,len));
            if (reject != 7) {
                auto basic = makeBssRequest(he.observedMac,157,0,true);
                assert(requests[reject].size() == sizeof(basic));
                assert(!memcmp(requests[reject].data(),&basic,sizeof(basic)));
            }
            continue;
        }
        assert(requests.size() == 7);
        assert(requests[5].size() == len && !memcmp(requests[5].data(),legacy,len));
        auto basic = makeBssRequest(he.observedMac,157,0,true,true);
        assert(basic.basic.phymode == 0xb1 && !memcmp(requests[0].data(),&basic,sizeof(basic)));
        auto basic24 = makeBssRequest(he.observedMac,6,0,true,true);
        assert(basic24.basic.phymode == 0x4e);
        const uint8_t bss[] = {1,0,0,0, UNI_BSS_INFO_HE_BASIC,0,16,0, 0xff,3,4,0, 0xfa,0xff,0xff,0xff,0xff,0xff,0,0};
        const uint8_t color[] = {1,0,0,0, UNI_BSS_INFO_BSS_COLOR,0,8,0,0,0,0,0};
        assert(requests[2] == std::vector<uint8_t>(bss,bss+sizeof(bss)));
        assert(requests[3] == std::vector<uint8_t>(color,color+sizeof(color)));
        const auto &sta = requests.back();
        assert(sta.size() == len + sizeof(sta_rec_he) + sizeof(sta_rec_he_v2));
        unsigned heRecords = 0;
        for (size_t pos = sizeof(sta_req_hdr); pos < sta.size();) {
            const uint8_t *p = sta.data()+pos;
            const auto tag = ItlAWDL::read16(p), size = ItlAWDL::read16(p+2);
            assert(size >= 4 && size <= sta.size()-pos);
            if (tag == STA_REC_PHY) assert(p[offsetof(sta_rec_phy,phy_type)] & PHY_TYPE_BIT_HE);
            if (tag == STA_REC_HE) {
                sta_rec_he v; assert(size == sizeof(v)); memcpy(&v,p,size);
                assert(v.he_cap & STA_REC_HE_CAP_LDPC); assert(v.he_cap & STA_REC_HE_CAP_HTC);
                assert(v.max_nss_mcs[0] == 0xfffa && v.max_nss_mcs[1] == 0xffff && v.max_nss_mcs[2] == 0xffff);
                assert(v.pkt_ext == 2); ++heRecords;
            }
            if (tag == STA_REC_HE_V2) {
                sta_rec_he_v2 v; assert(size == sizeof(v)); memcpy(&v,p,size);
                assert(v.he_mac_cap[0] == he.caps.mac[0] && v.he_phy_cap[0] == 0x44 && v.he_phy_cap[7] == 0x3f);
                assert(v.max_nss_mcs[0] == 0xfffa && v.max_nss_mcs[1] == 0xffff && v.max_nss_mcs[2] == 0xffff);
                assert(v.pkt_ext == 2); ++heRecords;
            }
            pos += size;
        }
        assert(heRecords == 2);
        for (uint8_t code : {CMD_CBW_20MHZ,CMD_CBW_40MHZ,CMD_CBW_80MHZ}) {
            HeStation records{}; uint8_t top = 0;
            assert(mwx_awdl_he_station(he.caps,157,{code,157},2,0xfff5,records,top));
            assert(top == 9 && records.opmode == (code | 16) && records.v2.he_phy_cap[0] == (code ? 0x44 : 0x40));
            assert(mwx_awdl_he_station(he.caps,157,{code,157},1,0xfffa,records,top));
            assert(top == 0 && records.v1.max_nss_mcs[0] == 0xfffe && records.opmode == code);
            assert(fixedDataRate((1<<10) | (8<<6) | 11,{code,157}) == (0x060b1804u | code));
        }
        he.caps.phy[0] = 0;
        HeStation narrow{}; uint8_t top = 11;
        assert(mwx_awdl_he_station(he.caps,157,{CMD_CBW_80MHZ,155},2,0xfffa,narrow,top));
        assert(top == 0 && narrow.opmode == 16);
        // A late HE advertisement upgrades an already active WCID without touching BA.
        he.active = false;
        sc.sc_awdl_peer.ba.state = MtkAwdl::PeerBaState::Active;
        sc.sc_awdl_peer_requested_channel = 157;
        failAt = sent+1;
        mwx_awdl_peer_task(&sc);
        assert(sent == failAt && ctl.step == "sta-he" && mwx_awdl_retry_pending(&sc) && !he.fallback(sc.sc_awdl_peer.mac,157));
        assert(!resets && sc.sc_awdl_peer.active && sc.sc_awdl_peer.ba.active() && !he.active);
    }
    rejectAt = failAt = sent = 0;
}

static void testLateHeAdvertisement() {
    using namespace MwxAwdlPeer;
    Loop loop; InterruptHandle ih{&loop}; Controller ctl;
    mwx_softc sc{}; sc.sc_ih = &ih; sc.sc_awdl_controller = &ctl;
    auto &he = sc.sc_awdl_he;
    he.configure(true,true); sc.sc_ic.ic_caps = IEEE80211_C_HE;
    failAt = rejectAt = sent = 0;
    mwx_awdl_peer_task(&sc);
    auto &slot = sc.sc_awdl_peer;
    assert(sent == 6 && slot.active && he.ready && !he.active);
    slot.ba.state = MtkAwdl::PeerBaState::Active;
    mbuf m{}; m.bytes.resize(70);
    uint8_t *p = m.bytes.data(); p[0] = 0xd0; memcpy(p+10,slot.mac,6);
    const uint8_t bssid[] = {0,0x25,0,0xff,0x94,0x73}, sig[] = {0x7f,0,0x17,0xf2,8,0x10};
    memcpy(p+16,bssid,6); memcpy(p+24,sig,6);
    p[40] = 4; p[41] = 27;
    m.bytes.insert(m.bytes.end(),{17,24,0,255,22,35});
    m.bytes.resize(97); m.bytes[93] = 0xfa; m.bytes[94] = 0xff;
    m.bytes[82] = 4; m.bytes[83] = 0x20;
    mwx_awdl_observe_he(&sc,&m,149); assert(!sc.sc_awdl_peer_task);
    m.bytes[10] ^= 4;
    mwx_awdl_observe_he(&sc,&m,157); assert(!sc.sc_awdl_peer_task);
    m.bytes[10] ^= 4;
    mwx_awdl_observe_he(&sc,&m,157); assert(sc.sc_awdl_peer_task == 1 && he.seen(slot.mac,157));
    mwx_awdl_peer_task(&sc);
    assert(sent == 7 && he.active && he.fixedMcs == 11 && slot.active && slot.ba.active());
    mwx_awdl_observe_he(&sc,&m,157); assert(sc.sc_awdl_peer_task == 1);
}

static void testBssHeTimeout() {
    for (unsigned failure : {1u,3u,4u}) {
        Loop loop; InterruptHandle ih{&loop}; Controller ctl;
        mwx_softc sc{}; sc.sc_ih = &ih; sc.sc_awdl_controller = &ctl;
        auto &he = sc.sc_awdl_he;
        sc.sc_ic.ic_caps = IEEE80211_C_HE; he.configure(true,true);
        sent = rejectAt = 0; now = 100; failAt = failure;
        mwx_awdl_peer_task(&sc);
        assert(sent == failure && !resets && ctl.count == 1 && he.enabled && !he.ready);
        sc.sc_awdl_peer_requested_channel = 157;
        mwx_awdl_peer_task(&sc); assert(sent == failure);
        now += awdlPeerRetryUS;
        mwx_awdl_peer_task(&sc);
        assert(sc.sc_awdl_peer.active && !he.ready && !he.active && !he.fallbackChannel && !resets);
    }
}

static void testOffchannelPeerInstallAndPendingRxBa() {
    using namespace MwxAwdlPeer;
    Loop loop; InterruptHandle ih{&loop};
    mwx_softc sc{}; Controller ctl;
    sc.sc_ih = &ih; sc.sc_awdl_controller = &ctl;
    sc.sc_awdl_tx_channel = 157;
    sc.sc_awdl_width = {CMD_CBW_80MHZ, 155};
    sc.sc_offchan.phase = Phase::Away;
    sc.sc_offchan.away = 149;
    now = 10000;
    sc.sc_offchan.visitEnd = now + 80000;
    sc.sc_awdl_peer_requested_channel = 149;
    auto &bulk = sc.sc_awdl_pending_rx_ba[0];
    bulk = {{7, 0, 42, 64, true, false}, {}, 149, true};
    memcpy(bulk.mac, sc.sc_awdl_peer_requested, 6);
    failAt = rejectAt = sent = 0; requests.clear();
    mwx_awdl_peer_task(&sc);
    assert(sc.sc_awdl_peer.active && sc.sc_awdl_peer.channel == 149);
    assert(sc.sc_awdl_peer.width.code == CMD_CBW_20MHZ && sc.sc_awdl_peer.width.mhz() == 20);
    assert(sc.sc_awdl_completions.peerBw == 20);
    assert(!bulk.valid);
    assert(sc.sc_awdl_peer.rxBa[0].pending && sc.sc_awdl_peer.rxBa[0].pendingRequest.ssn == 42);
    assert(sc.sc_awdl_ba_task == 0 && !resets && !ctl.count);

    // Same peer first installed at 80 MHz on home 157 with HE requested and active TX BA narrows in-place
    // to 20 MHz on away 149 without tearing down WCID 14, emitting HE commands, or dropping TX BA.
    mwx_softc dual{}; dual.sc_ih = &ih; dual.sc_awdl_controller = &ctl;
    dual.sc_ic.ic_caps = IEEE80211_C_HE; dual.sc_awdl_he.configure(true, true);
    dual.sc_awdl_tx_channel = 157;
    dual.sc_awdl_width = {CMD_CBW_80MHZ, 155};
    dual.sc_offchan.enabled = true;
    dual.sc_offchan.phase = Phase::Home;
    dual.sc_awdl_peer_requested_channel = 157;
    for (uint8_t tid : {0, 6, 7}) {
        auto &req = dual.sc_awdl_pending_rx_ba[tid];
        req = {{9, tid, uint16_t(70 + tid), 64, true, false}, {}, 157, true};
        memcpy(req.mac, dual.sc_awdl_peer_requested, 6);
        if (tid == 6) req.mac[1] ^= 1;
    }
    sent = 0; requests.clear();
    mwx_awdl_peer_task(&dual);
    assert(dual.sc_awdl_peer.active && dual.sc_awdl_peer.width.code == CMD_CBW_80MHZ && dual.sc_awdl_he.requested);
    assert(dual.sc_awdl_ba_task == 1 && !dual.sc_awdl_peer.rxBa[6].pending);
    for (uint8_t tid : {0, 7}) {
        auto &rx = dual.sc_awdl_peer.rxBa[tid];
        assert(rx.pending && rx.pendingRequest.ssn == 70 + tid);
        rx.pending = false;
    }
    for (const auto &req : dual.sc_awdl_pending_rx_ba) assert(!req.valid);
    dual.sc_awdl_peer.ba.state = MtkAwdl::PeerBaState::Active;
    dual.sc_offchan.phase = Phase::Away;
    dual.sc_offchan.away = 149;
    dual.sc_offchan.visitEnd = now + 80000;
    dual.sc_awdl_peer_requested_channel = 149;
    const unsigned beforeNarrow = sent;
    mwx_awdl_peer_task(&dual);
    assert(sent == beforeNarrow + 2);  // Only rlm + sta-associate, no teardown or HE commands!
    assert(!dual.sc_awdl_he.requested && !dual.sc_awdl_he.ready && !dual.sc_awdl_he.active);
    assert(dual.sc_awdl_peer.active && dual.sc_awdl_peer.channel == 149 &&
           dual.sc_awdl_peer.width.code == CMD_CBW_20MHZ && dual.sc_awdl_peer.ba.active());
    assert(dual.sc_awdl_peer.usableOnChannel(dual.sc_awdl_peer.mac, 149, true));
    assert(dual.sc_awdl_peer.usableOnChannel(dual.sc_awdl_peer.mac, 157, true));
}

static void testStalePeerRequest() {
    Loop loop; InterruptHandle ih{&loop}; Controller ctl;
    mwx_softc sc{};
    sc.sc_ih=&ih;
    sc.sc_awdl_controller=&ctl;
    sc.sc_offchan.guardServicePeers=sc.sc_offchan.syncEnabled=true;
    const uint8_t other[6] = {6,5,4,3,2,1};
    sent=failAt=rejectAt=0;
    now=10000000;
    auto &peer = sc.sc_awdl_peer;
    peer.channel=157;
    peer.active=peer.staMayExist=peer.bssMayExist=true;
    memcpy(peer.mac,other,6);
    peer.rxBa[7].active=true;
    auto &pending=sc.sc_awdl_pending_rx_ba[0];
    pending.valid=true;
    pending.channel=157;
    memcpy(pending.mac,sc.sc_awdl_peer_requested,6);
    sc.sc_awdl_pending_rx_ba[7] = pending;
    sc.sc_awdl_pending_rx_ba[7].request.tid = 7;
    const auto delba=delbaSent;
    // The original peer became owner after the replacement request.
    sc.sc_offchan.setOwner(other);
    mwx_awdl_peer_task(&sc);
    assert(!pending.valid && !sent && delbaSent==delba && peer.matchesPeer(other));
    assert(!sc.sc_awdl_pending_rx_ba[7].valid);
    // The original peer resumed receiving while the request was waiting.
    sc.sc_offchan.setOwner(sc.sc_awdl_peer_requested);
    sc.sc_awdl_peer_requested_channel=157;
    peer.lastDataRxUS=now-1;
    mwx_awdl_peer_task(&sc);
    assert(!sent && delbaSent==delba && peer.rxBa[7].active && !sc.sc_awdl_completions.peerWcidEvicts);
    now+=MwxAwdlPeer::Slot::stickyGraceUS;
    sc.sc_awdl_peer_requested_channel=157;
    mwx_awdl_peer_task(&sc);
    assert(sent && peer.matchesPeer(sc.sc_awdl_peer_requested) && sc.sc_awdl_completions.peerWcidEvicts==1);

    // Losing ownership during firmware setup cannot publish a stale WCID.
    for (unsigned step : {1u,2u,3u,4u}) {
        mwx_softc next{};
        next.sc_ih=&ih;
        next.sc_awdl_controller=&ctl;
        next.sc_offchan.guardServicePeers=next.sc_offchan.syncEnabled=true;
        sent=0;
        changeOwnerAt=step;
        mwx_awdl_peer_task(&next);
        assert(sent>=step && !next.sc_awdl_peer.active && !next.sc_awdl_peer_busy);
        assert(!next.sc_awdl_peer.bssMayExist && !next.sc_awdl_peer.staMayExist);
    }
    changeOwnerAt=0;
}

namespace {
constexpr uint8_t secondMac[] = {10, 4, 3, 2, 1, 0};
constexpr uint8_t thirdMac[] = {14, 1, 2, 3, 4, 5};

struct DualFixture {
    Loop loop;
    InterruptHandle ih{&loop};
    Controller ctl;
    mwx_softc sc{};

    DualFixture(bool llwFirst = false) {
        sent = failAt = rejectAt = changeOwnerAt = changeBindingAt = changePrimaryAt = 0;
        now = 10000000;
        sc.sc_ih = &ih;
        sc.sc_awdl_controller = &ctl;
        sc.sc_awdl_station_config = MwxAwdlPeer::defaultStationConfig();
        sc.sc_awdl_dual = true;
        auto &v = sc.sc_offchan;
        v.syncEnabled = v.guardServicePeers = v.enabled = true;
        v.sessionMode = MtkAwdl::SessionMode::HomeSession;
        v.setOwner(sc.sc_awdl_peer_requested);
        mwx_awdl_peer_task(&sc);
        assert(sc.sc_awdl_peer.active && sc.sc_awdl_peer.bssMayExist && sent == 4);
        sc.sc_awdl_peer.ba.state = MtkAwdl::PeerBaState::Active;
        sc.sc_awdl_peer.lastDataRxUS = now;
        memcpy(v.llwPeer, llwFirst ? sc.sc_awdl_peer.mac : secondMac, 6);
        v.llwGeneration = 17;
        if (llwFirst) v.setOwner(secondMac);
        sent = 0;
        requests.clear();
    }

    void queue() {
        mwx_awdl_request_peer(&sc, secondMac, 157);
        assert(sc.sc_awdl_peer_requested_channel == 157);
        assert(sc.sc_awdl_station_request.secondary);
        assert(sc.sc_awdl_station_request.primaryGeneration == sc.sc_awdl_peer.generation);
        assert(sc.sc_awdl_station_request.llwGeneration == sc.sc_offchan.llwGeneration);
    }

    void install() {
        queue();
        const uint8_t tid = sc.sc_offchan.llwGeneration ? 7 : 6;
        auto &pending = sc.sc_awdl_second_pending_rx_ba[tid];
        pending = {{9, tid, 42, 64, true, false}, {}, 157, true};
        memcpy(pending.mac, secondMac, 6);
        auto &bulk = sc.sc_awdl_second_pending_rx_ba[0];
        bulk = pending;
        bulk.request.tid = 0;
        bulk.request.ssn = 100;
        mwx_awdl_peer_task(&sc);
        assert(!bulk.valid && sc.sc_awdl_second.rxBa[0].pending);
        assert(sc.sc_awdl_second.rxBa[0].pendingRequest.ssn == 100);
        sc.sc_awdl_second.rxBa[0].pending = false;
        assert(!sc.sc_awdl_peer_busy && !pending.valid && sc.sc_awdl_ba_task == 1);
        assert(sc.sc_awdl_second.rxBa[tid].pending && sc.sc_awdl_second.rxBa[tid].pendingRequest.ssn == 42);
        assert(!sc.sc_awdl_peer.rxBa[tid].pending && sc.sc_awdl_peer.ba.active());
        assert(mwx_awdl_use_second(&sc, secondMac, 157) && !mwx_awdl_use_second(&sc, secondMac, 149));
        assert(sc.sc_awdl_completions.secondAdds == 1 && !sc.sc_awdl_completions.peerWcidEvicts);
        assert(sc.sc_awdl_completions.ordinaryAdds == unsigned(!sc.sc_offchan.llwGeneration));
        assert(sent == 2 && requests[0][1] == MwxAwdlPeer::secondWcid &&
               requests[1][1] == MwxAwdlPeer::secondWcid);
        assert(!sc.sc_awdl_station_request.secondary);
        sc.sc_awdl_second.rxBa[tid].pending = false;
        sent = 0;
        requests.clear();
    }
};

struct ConcurrentFixture : DualFixture {
    ConcurrentFixture() {
        sc.sc_awdl_concurrent = true;
        auto &v = sc.sc_offchan;
        v.guardServicePeers = false;
        v.llwGeneration = 0;
        memcpy(v.homePair.primary, sc.sc_awdl_peer.mac, 6);
        memcpy(v.homePair.candidate, secondMac, 6);
        v.homePair.generation = sc.sc_awdl_peer.generation;
        v.homePair.channel = v.dataChannel = v.home = 157;
        v.homePair.confirmedUS = now;
        v.allowHomeData = true;
    }
};

static void testStationAccounting() {
    ConcurrentFixture f;
    f.install();
    auto &sc = f.sc;
    auto &first = sc.sc_awdl_peer;
    auto &second = sc.sc_awdl_second;
    first.inFlight = 8;
    first.dataInFlight = 7;
    second.inFlight = 33;
    second.dataInFlight = 31;
    sc.sc_awdl_completions.dataInFlight = 40;
    const auto both = snapshot(&sc, 157);
    assert(both.primary().active && both.primary().inFlight == 7);
    assert(both.second.active && both.second.inFlight == 31);
    assert(both.primary().generation == first.generation && both.second.generation == second.generation);
    assert(both.dataInFlight == 40);
    // Radio debt follows TXWIs, including stations ineligible on the current channel.
    const auto unavailable = snapshot(&sc, 0);
    assert(!unavailable.primary().active && !unavailable.primary().inFlight && !unavailable.primary().generation);
    assert(!unavailable.second.active && !unavailable.second.inFlight && !unavailable.second.generation);
    assert(unavailable.dataInFlight == 40);
    second.reset();
    assert(!second.inFlight && !second.dataInFlight && !second.active);
    f.queue();
    mwx_awdl_peer_task(&sc);
    const auto next = snapshot(&sc, 157);
    assert(next.second.active && next.second.generation != both.second.generation);
    assert(!next.second.inFlight && next.primary().inFlight == 7 && next.dataInFlight == 40);

    mwx_awdl_reset_stations(&sc);
    assert(!first.active && !second.active && !first.inFlight && !second.inFlight);
    assert(first.generation == next.primary().generation && second.generation == next.second.generation);
    assert(!sc.sc_offchan.homePair.generation && sc.sc_awdl_completions.dataInFlight == 40);
}

static void testConcurrentAdmission() {
    auto blocked = [](auto invalidate) {
        ConcurrentFixture f;
        auto &sc = f.sc;
        invalidate(sc, sc.sc_offchan);
        mwx_awdl_request_peer(&sc, secondMac, 157);
        assert(!sc.sc_awdl_peer_requested_channel && !sc.sc_awdl_station_request.secondary);
        assert(!sent && sc.sc_awdl_peer.ba.active());
    };
    blocked([](auto &sc, auto &) { sc.sc_awdl_concurrent = false; });
    blocked([](auto &sc, auto &) { sc.sc_awdl_dual = false; });
    blocked([](auto &sc, auto &) { sc.sc_flags = MWX_FLAG_SCANNING; });
    blocked([](auto &sc, auto &) { sc.sc_offchan_bgscan = true; });
    blocked([](auto &, auto &v) { v.enabled = false; });
    blocked([](auto &, auto &v) { v.syncEnabled = false; });
    blocked([](auto &, auto &v) { v.allowHomeData = false; });
    blocked([](auto &, auto &v) { v.dataChannel = 149; });
    blocked([](auto &, auto &v) { v.phase = Phase::Entering; });
    blocked([](auto &, auto &v) { v.sessionMode = MtkAwdl::SessionMode::Discovery; });
    blocked([](auto &, auto &v) { v.sessionMode = MtkAwdl::SessionMode::OffChannelSession; });
    blocked([](auto &, auto &v) { v.setOwner(thirdMac); });
    blocked([](auto &, auto &v) { v.setOwner(nullptr); });
    blocked([](auto &, auto &v) { v.homePair.primary[1] ^= 1; });
    blocked([](auto &, auto &v) { v.homePair.candidate[1] ^= 1; });
    blocked([](auto &, auto &v) { v.homePair.channel = 149; });
    blocked([](auto &, auto &v) { v.homePair.confirmedUS -= MtkAwdl::sessionHomeYieldUS; });
    blocked([](auto &, auto &v) { ++v.homePair.confirmedUS; });
    blocked([](auto &sc, auto &) {
        sc.sc_awdl_peer.lastDataRxUS = 0;
        sc.sc_awdl_peer.awayAck = {149, now};
        sc.sc_awdl_peer.lastDataAckUS = now;
    });
    blocked([](auto &sc, auto &) { sc.sc_awdl_peer.generation = 0; });
    blocked([](auto &sc, auto &) { ++sc.sc_awdl_peer.generation; });
    for (bool secondaryOwner : {false, true}) {
        ConcurrentFixture f;
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        if (secondaryOwner) {
            v.setOwner(secondMac);
            v.sessionMode = MtkAwdl::SessionMode::HomeOnly;
            sc.sc_awdl_peer.lastDataRxUS = 0;
            sc.sc_awdl_peer.homeAck = {157, now};
        }
        f.install();
        const auto generation = sc.sc_awdl_second.generation;
        sc.sc_awdl_second.ba.state = MtkAwdl::PeerBaState::Active;
        // A different confirmed pair cannot replace an installed station.
        memcpy(v.homePair.candidate, thirdMac, 6);
        v.setOwner(sc.sc_awdl_peer.mac);
        mwx_awdl_request_peer(&sc, thirdMac, 157);
        assert(!sc.sc_awdl_peer_requested_channel && !sc.sc_awdl_station_request.secondary);
        // LLW may subsequently bind to either station without tearing down TID 0.
        v.guardServicePeers = true;
        v.llwGeneration = 1;
        memcpy(v.llwPeer, secondaryOwner ? sc.sc_awdl_peer.mac : secondMac, 6);
        if (secondaryOwner) v.setOwner(secondMac);
        mwx_awdl_request_peer(&sc, secondMac, 157);
        assert(!mwx_awdl_second_idle(&sc, now));
        assert(!sc.sc_awdl_peer_requested_channel && !sent && sc.sc_awdl_peer.ba.active());
        assert(sc.sc_awdl_second.ba.active() && sc.sc_awdl_second.generation == generation);
    }
}

static void testConcurrentCancellation() {
    // A worker can consume the task while another MCU transaction owns
    // the gate. The next eligible packet must be able to schedule it again.
    ConcurrentFixture retry;
    retry.queue();
    auto &blocked = retry.sc;
    auto &early = blocked.sc_awdl_second_pending_rx_ba[6];
    early = {{3, 6, 27, 64, true, false}, {}, 157, true};
    memcpy(early.mac, secondMac, 6);
    blocked.sc_awdl_peer_task = 0;
    blocked.sc_awdl_peer_busy = true;
    mwx_awdl_peer_task(&blocked);
    blocked.sc_awdl_peer_busy = false;
    retry.queue();
    assert(blocked.sc_awdl_peer_task == 1);
    mwx_awdl_peer_task(&blocked);
    assert(blocked.sc_awdl_second.matches(secondMac, 157) && blocked.sc_awdl_peer.ba.active());
    assert(!early.valid && blocked.sc_awdl_second.rxBa[6].pendingRequest.ssn == 27);

    // A replacement binding to the same address must retire old requests.
    DualFixture rebound;
    rebound.queue();
    auto &pending = rebound.sc.sc_awdl_second_pending_rx_ba[7];
    pending.valid = true;
    ++rebound.sc.sc_offchan.llwGeneration;
    rebound.queue();
    assert(!pending.valid);

    ConcurrentFixture stale;
    stale.queue();
    now += MtkAwdl::sessionHomeYieldUS;
    mwx_awdl_peer_task(&stale.sc);
    assert(!sent && !stale.sc.sc_awdl_station_request.secondary && stale.sc.sc_awdl_peer.ba.active());
    // An ordinary primary replacement must be rechecked even without UMI registrations.
    ConcurrentFixture resumed;
    auto &active = resumed.sc;
    active.sc_offchan.setOwner(secondMac);
    now += MwxAwdlPeer::Slot::stickyGraceUS;
    mwx_awdl_request_peer(&active, secondMac, 157);
    assert(active.sc_awdl_peer_requested_channel == 157 && !active.sc_awdl_station_request.secondary);
    active.sc_awdl_peer.lastDataRxUS = now;
    const auto delba = delbaSent;
    mwx_awdl_peer_task(&active);
    assert(!sent && delbaSent == delba && active.sc_awdl_peer.ba.active());
    for (unsigned step : {1u, 2u}) {
        for (auto *change : {&changeBindingAt, &changePrimaryAt, &changeOwnerAt}) {
            ConcurrentFixture f;
            auto &sc = f.sc;
            // Even an LLW binding to this exact MAC is a new transaction.
            if (change == &changeBindingAt) sc.sc_offchan.guardServicePeers = true;
            f.queue();
            sc.sc_awdl_second_pending_rx_ba[6].valid = true;
            *change = step;
            mwx_awdl_peer_task(&sc);
            *change = 0;
            assert(sent == step + 1 && !sc.sc_awdl_second.staMayExist);
            assert(!sc.sc_awdl_second_pending_rx_ba[6].valid && !sc.sc_awdl_station_request.secondary);
            assert(sc.sc_awdl_peer.ba.active() && sc.sc_awdl_peer.bssMayExist);
            assert(!sc.sc_awdl_peer_busy && !sc.sc_awdl_completions.secondAdds);
            for (const auto &wire : requests) assert(wire[1] == MwxAwdlPeer::secondWcid);
        }
    }
}

static void testConcurrentRecovery() {
    using namespace MwxAwdlPeer;
    ConcurrentFixture f;
    auto &sc = f.sc;
    f.queue();
    rejectAt = 1;
    mwx_awdl_peer_task(&sc);
    rejectAt = 0;
    assert(!sc.sc_awdl_second.staMayExist && sc.sc_awdl_peer.ba.active());
    assert(sc.sc_awdl_second_retry_us > now && !sc.sc_awdl_station_request.secondary);
    mwx_awdl_request_peer(&sc, secondMac, 157);
    assert(!sc.sc_awdl_peer_requested_channel && !sc.sc_awdl_completions.peerWcidEvicts);
    now = sc.sc_awdl_second_retry_us;
    sc.sc_offchan.homePair.confirmedUS = sc.sc_awdl_peer.lastDataRxUS = now;
    sent = 0;
    requests.clear();
    f.install();
    const auto oldPair = sc.sc_offchan.homePair;
    sc.sc_offchan.homePair = {};
    sc.sc_awdl_second.lastDataRxUS = now;
    assert(!mwx_awdl_second_idle(&sc, now));
    now += Slot::stickyGraceUS;
    assert(!mwx_awdl_second_idle(&sc, now));
    now += Slot::stickyGraceUS;
    mwx_awdl_peer_task(&sc);
    assert(sent == 1 && requests[0][1] == secondWcid);
    assert(!sc.sc_awdl_second.staMayExist && sc.sc_awdl_peer.ba.active());

    // Once the first peer has gone idle, ordinary single-station replacement
    // must still work even if a stale pair is refreshed by the caller.
    sc.sc_offchan.homePair = oldPair;
    sc.sc_offchan.homePair.confirmedUS = now;
    sc.sc_offchan.setOwner(secondMac);
    mwx_awdl_request_peer(&sc, secondMac, 157);
    assert(sc.sc_awdl_peer_requested_channel == 157 && !sc.sc_awdl_station_request.secondary);
    mwx_awdl_peer_task(&sc);
    assert(sc.sc_awdl_peer.matches(secondMac, 157) && !sc.sc_awdl_second.active);
}

struct VisitFixture : DualFixture {
    VisitFixture(bool parked = true) {
        auto &v = sc.sc_offchan;
        auto &a = sc.sc_awdl_peer;
        v.home = sc.sc_awdl_tx_channel = 1;
        sc.sc_awdl_width = {CMD_CBW_20MHZ, 1};
        v.phase = Phase::Away;
        v.normalSwitch = true;
        v.away = v.llwVisit.channel = 149;
        v.awayWidth = CMD_CBW_80MHZ;
        v.awayCenter = 155;
        v.visitEnd = now + 65000;
        v.clearManagement();
        v.llwVisit.validUntilUS = now + 5000000;
        v.llwVisit.mask = 0xffff;
        v.llwVisit.periodUS = MtkAwdl::visitPeriodUS;
        v.llwVisit.widthMhz = 80;
        memcpy(v.llwVisit.address, secondMac, 6);
        v.sessionMode = parked ? MtkAwdl::SessionMode::HomeSession : MtkAwdl::SessionMode::OffChannelSession;
        a.channel = parked ? v.home : v.away;
        a.width = parked ? sc.sc_awdl_width : MwxAwdlPeer::ChannelWidth{v.awayWidth, v.awayCenter};
    }

    void queue() {
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(sc.sc_awdl_station_request.secondary && sc.sc_awdl_peer_requested_channel == 149);
        assert(sc.sc_awdl_station_request.visit == sc.sc_offchan.managementVisit);
    }
};

static void testPendingCompanion() {
    using namespace MtkAwdl;
    for (bool bind : {false, true}) {
        VisitFixture f;
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        auto &p = sc.sc_awdl_peer;
        sc.sc_awdl_concurrent = true;
        p.rxBa[6].active = true;
        p.lastDataRxUS = now - visitOwnerStickyUS;
        const auto generation = p.generation;
        const auto deletes = delbaSent;
        v.llwGeneration = 0;
        v.sessionMode = SessionMode::OffChannelSession;
        v.setOwner(secondMac, now);
        now += visitOwnerStickyUS - 1;
        v.setOwner(secondMac, now);
        v.visitEnd = now + 65000;
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(!sc.sc_awdl_peer_requested_channel);
        if (!bind) {
            // Repeated visits without a binding cannot pin the old station.
            ++now;
            mwx_awdl_request_peer(&sc, secondMac, 149);
            assert(sc.sc_awdl_peer_requested_channel == 149 && !sc.sc_awdl_station_request.secondary);
            continue;
        }
        v.setOwner(p.mac, now);
        v.sessionMode = SessionMode::HomeSession;
        v.stations.home = v.stations.channel = v.dataChannel = 1;
        v.stations.generation = v.llwGeneration = 18;
        v.stations.untilUS = now + visitOwnerStickyUS;
        memcpy(v.stations.primary, p.mac, 6);
        f.queue();
        mwx_awdl_peer_task(&sc);
        assert(p.generation == generation && p.rxBa[6].active && delbaSent == deletes);
        assert(sc.sc_awdl_second.matches(secondMac, 149));
    }
}

static void testCrossBandResidency() {
    using namespace MtkAwdl;
    for (bool paired : {false, true}) {
        VisitFixture f(false);
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        auto &p = sc.sc_awdl_peer;
        auto &b = sc.sc_awdl_second;
        sc.sc_awdl_concurrent = true;
        p.noteDataRx(149, now);
        p.rxBa[6].active = true;
        if (paired) {
            f.queue();
            mwx_awdl_peer_task(&sc);
            assert(b.matches(secondMac, 149));
            b.rxBa[7].active = true;
        } else {
            memcpy(v.llwPeer, p.mac, 6);
            p.rxBa[7].active = true;
        }
        auto &camera = paired ? b : p;
        const auto primary = p.generation, media = camera.generation;
        const auto commands = sent, deletes = delbaSent;
        for (unsigned i = 0; i < 100; ++i) {
            now += 393216;
            v.phase = Phase::Home;
            v.sessionMode = SessionMode::HomeSession;
            v.setOwner(camera.mac);
            camera.noteDataRx(1, now);
            mwx_awdl_request_peer(&sc, camera.mac, 1);
            assert(!sc.sc_awdl_peer_requested_channel);
            v.setOwner(p.mac);
            mwx_awdl_request_peer(&sc, p.mac, 1);
            assert(!sc.sc_awdl_peer_requested_channel);
            mwx_awdl_peer_task(&sc);
            const auto view = snapshot(&sc, 1);
            assert(!view.peerWcidActive && !view.second.active && !view.splitBinding);
            assert(view.resident14.generation == primary && view.resident14.channel == 149);
            assert(view.resident14.rxMask == (paired ? 0x40 : 0xc0));
            if (paired) assert(view.resident13.generation == media && view.resident13.rxMask == 0x80);
            now += 655360;
            v.phase = Phase::Away;
            v.sessionMode = SessionMode::OffChannelSession;
            v.visitEnd = v.llwVisit.validUntilUS = now + 80000;
            v.clearManagement();
            p.noteDataRx(149, now);
            camera.noteDataRx(149, now);
            mwx_awdl_request_peer(&sc, p.mac, 149);
            assert(!sc.sc_awdl_peer_requested_channel && p.generation == primary && p.ba.active());
            assert(camera.generation == media && camera.rxBa[7].active);
            assert(sent == commands && delbaSent == deletes);
        }
    }

    // Alternate-band traffic cannot indefinitely retain an abandoned profile.
    VisitFixture f(false);
    auto &sc = f.sc;
    auto &v = sc.sc_offchan;
    auto &p = sc.sc_awdl_peer;
    sc.sc_awdl_concurrent = true;
    v.phase = Phase::Home;
    v.sessionMode = SessionMode::HomeSession;
    p.awayAck = {149, now};
    const auto generation = p.generation;
    now += visitOwnerStickyUS - 1;
    p.noteDataRx(1, now);
    mwx_awdl_request_peer(&sc, p.mac, 1);
    assert(!sc.sc_awdl_peer_requested_channel);
    ++now;
    mwx_awdl_request_peer(&sc, p.mac, 1);
    assert(sc.sc_awdl_station_request.profileMove() && sc.sc_awdl_peer_requested_channel == 1);
    p.noteDataRx(149, now);
    mwx_awdl_peer_task(&sc);
    assert(!sent && p.generation == generation && p.ba.active());
    now += visitOwnerStickyUS;
    mwx_awdl_request_peer(&sc, p.mac, 1);
    mwx_awdl_peer_task(&sc);
    assert(sent && p.channel == 1 && p.generation != generation && p.active);

    // A home aggregate survives short excursions. A queued move may
    // proceed only inside the same visit and for the same generation.
    auto &ack = sc.sc_awdl_completions.aggregateAck;
    memcpy(ack.address, p.mac, 6);
    ack.timeUS = now;
    ack.channel = 1;
    v.phase = Phase::Away;
    v.sessionMode = SessionMode::OffChannelSession;
    v.visitEnd = now + 80000;
    // The global completion may still describe a previous station generation.
    p.homeAck = {1, now};
    assert(!mwx_awdl_keep_profile(&sc, p.mac, 149, now));
    p.homeAggregateAck = {1, now};
    mwx_awdl_request_peer(&sc, p.mac, 149);
    assert(!sc.sc_awdl_peer_requested_channel);
    now += visitOwnerStickyUS;
    v.visitEnd = now + 80000;
    mwx_awdl_request_peer(&sc, p.mac, 149);
    assert(sc.sc_awdl_station_request.profileMove());
    const auto before = sent;
    v.clearManagement();
    mwx_awdl_peer_task(&sc);
    assert(sent == before && p.channel == 1);
    mwx_awdl_request_peer(&sc, p.mac, 149);
    assert(sc.sc_awdl_station_request.profileMove());
    ++p.generation;
    mwx_awdl_peer_task(&sc);
    assert(sent == before && p.channel == 1);
    mwx_awdl_request_peer(&sc, p.mac, 149);
    mwx_awdl_peer_task(&sc);
    assert(sent > before && p.channel == 149 && p.active);
    assert(!p.homeAggregateAck.timeUS);
}

static void testResidentPair() {
    using namespace MtkAwdl;
    for (bool parked : {true, false}) {
        VisitFixture f(parked);
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        auto &a = sc.sc_awdl_peer;
        auto &b = sc.sc_awdl_second;
        sc.sc_awdl_concurrent = true;
        f.queue();
        mwx_awdl_peer_task(&sc);
        a.rxBa[6].active = b.rxBa[7].active = true;
        const auto primary = a.generation, media = b.generation;
        const auto commands = sent, deletes = delbaSent;
        // Expire the primary's radio assignment, keep the media binding,
        // then resume on the opposite band without granting a new visit.
        now += sessionHomeGraceUS + 1000000;
        v.phase = parked ? Phase::Away : Phase::Home;
        v.sessionMode = parked ? SessionMode::OffChannelSession : SessionMode::HomeSession;
        v.dataChannel = parked ? 149 : 1;
        v.stations = {};
        v.visitEnd = now + 65000;
        v.llwVisit.validUntilUS = now + 5000000;
        v.residency.binding = v.llwGeneration;
        v.residency.untilUS = now + 5000000;
        memcpy(v.residency.mac, b.mac, 6);
        const auto ch = v.dataChannel;
        assert(!v.assigned(now) && mwx_awdl_resident_pair(&sc, now));
        mwx_awdl_note_transfer(&sc, a.mac, ch, bulkPacketBytes, 6, now);
        mwx_awdl_note_transfer(&sc, b.mac, ch, bulkPacketBytes, 0, now);
        mwx_awdl_note_transfer(&sc, a.mac, ch, bulkPacketBytes - 1, 0, now);
        assert(!a.transfer.timeUS);
        mwx_awdl_request_peer(&sc, a.mac, ch);
        assert(!sc.sc_awdl_peer_requested_channel && mwx_awdl_parked_rx_ba(&sc, a.mac, ch));
        assert(!snapshot(&sc, ch).peerWcidActive && !v.assigned(now));
        // A migration queued before the companion became usable is
        // revalidated even if the primary generation did not change.
        const auto until = v.residency.untilUS;
        v.residency.untilUS = now;
        mwx_awdl_request_peer(&sc, a.mac, ch);
        assert(sc.sc_awdl_peer_requested_channel == ch);
        v.residency.untilUS = until;
        mwx_awdl_peer_task(&sc);
        assert(a.generation == primary && b.generation == media && a.rxBa[6].active && b.rxBa[7].active);
        assert(commands == sent && deletes == delbaSent);
        ++v.llwGeneration;
        assert(!mwx_awdl_keep_profile(&sc, a.mac, ch, now));
        --v.llwGeneration;
        sc.sc_awdl_concurrent = false;
        assert(!mwx_awdl_keep_profile(&sc, a.mac, ch, now));
        sc.sc_awdl_concurrent = true;
        // Missing schedule information does not free the stations or
        // authorize any new traffic for the installed companion.
        const auto window = v.llwVisit;
        v.llwGeneration = 0;
        v.llwVisit = {};
        assert(mwx_awdl_keep_profile(&sc, a.mac, ch, now));
        const auto view = snapshot(&sc, ch);
        assert(view.residentBinding == b.visitGeneration && !view.splitBinding && !view.second.active);
        assert(!mwx_awdl_use_second(&sc, b.mac, 149) && !mwx_awdl_bound_second(&sc, b.mac));
        v.phase = Phase::Home;
        assert(!mwx_awdl_second_idle(&sc, now));
        assert(!sc.sc_awdl_second_idle_us);
        ++v.residency.mac[5];
        assert(!snapshot(&sc, 1).residentBinding);
        --v.residency.mac[5];
        v.llwGeneration = v.residency.binding;
        v.llwVisit = window;
        v.phase = parked ? Phase::Away : Phase::Home;
        // A transfer can request aggregation. Its evidence cannot carry
        // over to the next secondary or outlive the migration request.
        mwx_awdl_note_transfer(&sc, a.mac, ch, bulkPacketBytes, 0, now);
        assert(!mwx_awdl_keep_profile(&sc, a.mac, ch, now));
        ++b.generation;
        assert(mwx_awdl_keep_profile(&sc, a.mac, ch, now));
        --b.generation;
        now += visitOwnerStickyUS;
        v.visitEnd = now + 65000;
        assert(mwx_awdl_keep_profile(&sc, a.mac, ch, now));
        mwx_awdl_note_transfer(&sc, a.mac, ch, bulkPacketBytes, 0, now);
        mwx_awdl_request_peer(&sc, a.mac, ch);
        assert(sc.sc_awdl_peer_requested_channel == ch);
        mwx_awdl_peer_task(&sc);
        assert(a.active && a.channel == ch && a.generation != primary && !b.staMayExist);
        assert(!a.transfer.timeUS && b.retiredRx7.binding == v.llwGeneration);
        // Only the original binding may recover the retired agreement.
        // Neither installation inherits an active reorder window.
        v.phase = Phase::Away;
        if (!parked) ++v.llwGeneration;
        v.residency.binding = v.llwGeneration;
        f.queue();
        mwx_awdl_peer_task(&sc);
        assert(b.active && b.generation != media && !b.rxBa[7].active);
        assert(b.retiredRx7.binding == (parked ? v.llwGeneration : 0));
    }
}

static void testCrossBandHandoff() {
    auto reserve = [](mwx_softc &sc) {
        sc.sc_awdl_concurrent = true;
        auto &v = sc.sc_offchan;
        memcpy(v.llwPeer, sc.sc_awdl_peer.mac, 6);
        memcpy(v.llwVisit.address, v.llwPeer, 6);
        v.setOwner(secondMac);
        v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
        v.allowHomeData = false;
        auto &s = v.stations;
        s.channel = v.dataChannel = 149;
        s.home = 1;
        memcpy(s.primary, secondMac, 6);
        s.generation = v.llwGeneration;
        s.untilUS = now + MtkAwdl::visitOwnerStickyUS;
        s.replyUntilUS = now + 20000;
        assert(v.assigned(now));
    };
    for (bool parked : {true, false}) {
        VisitFixture f(parked);
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        auto &a = sc.sc_awdl_peer;
        auto &b = sc.sc_awdl_second;
        reserve(sc);
        const auto initial = a.generation;
        auto queue = [&] { mwx_awdl_request_peer(&sc, secondMac, 149); };
        a.inFlight = 1;
        queue();
        assert(!sc.sc_awdl_peer_requested_channel);
        a.inFlight = 0;
        a.rxBa[7].pending = true;
        queue();
        assert(!sc.sc_awdl_peer_requested_channel);
        a.rxBa[7].pending = false;
        a.llw.tx.state = MtkAwdl::PeerBaState::Requested;
        queue();
        assert(!sc.sc_awdl_peer_requested_channel);
        a.llw.tx = {};
        queue();
        assert(sc.sc_awdl_peer_requested_channel == 149 && !sc.sc_awdl_station_request.secondary);
        mwx_awdl_peer_task(&sc);
        assert(a.matches(secondMac, 149) && a.generation != initial && a.bssMayExist);
        assert(sc.sc_awdl_completions.peerWcidEvicts == 1);
        if (!parked) assert(sent == 3); // STA remove, create, associate, no BSS change.
        a.ba.state = MtkAwdl::PeerBaState::Active;
        mwx_awdl_request_peer(&sc, v.llwPeer, 149);
        assert(sc.sc_awdl_station_request.secondary);
        mwx_awdl_peer_task(&sc);
        assert(b.matches(v.llwPeer, 149) && b.visitGeneration == v.llwGeneration);
        b.rxBa[7].active = true;
        const auto first = a.generation, second = b.generation;
        const auto commands = sent;
        for (unsigned i = 0; i < 10; ++i) {
            v.phase = Phase::Home;
            const auto view = snapshot(&sc, 1);
            assert(view.splitBinding == v.llwGeneration && view.splitPrimary == first &&
                view.splitSecond == second && !view.second.active);
            assert(v.companionReply(v.llwPeer, 1, now));
            assert(!v.companionReply(secondMac, 1, now) && !v.companionReply(v.llwPeer, 6, now));
            assert(!v.companionReply(v.llwPeer, 1, v.stations.replyUntilUS));
            mwx_awdl_request_peer(&sc, secondMac, 1);
            mwx_awdl_request_peer(&sc, v.llwPeer, 1);
            assert(!sc.sc_awdl_peer_requested_channel && !mwx_awdl_second_idle(&sc, now));
            v.phase = Phase::Away;
            v.clearManagement();
            assert(!v.companionReply(v.llwPeer, 1, now));
            queue();
            mwx_awdl_request_peer(&sc, v.llwPeer, 149);
            assert(!sc.sc_awdl_peer_requested_channel && mwx_awdl_use_second(&sc, v.llwPeer, 149));
            assert(a.generation == first && a.ba.active() && b.generation == second && b.rxBa[7].active);
        }
        assert(sent == commands);
    }
    // A short aggregate cannot veto the handoff indefinitely. A real payload
    // completing between the request and its worker must still prevent DELBA.
    {
        VisitFixture f(false);
        auto &sc = f.sc;
        reserve(sc);
        auto &slot = sc.sc_awdl_peer;
        auto &ack = sc.sc_awdl_completions.aggregateAck;
        memcpy(ack.address, slot.mac, 6);
        ack.channel = slot.channel;
        ack.timeUS = now;
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(!sc.sc_awdl_peer_requested_channel);
        sc.sc_offchan.stations.interactive = true;
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(sc.sc_awdl_peer_requested_channel == 149);
        const auto prior = delbaSent;
        slot.lastBulkAckUS = now;
        mwx_awdl_peer_task(&sc);
        assert(!sent && prior == delbaSent && slot.matches(sc.sc_offchan.llwPeer, 149));
    }
    // A stale request must not send DELBA or mutate either hardware table.
    for (unsigned i = 0; i < 6; ++i) {
        VisitFixture f;
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        reserve(sc);
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(sc.sc_awdl_peer_requested_channel == 149);
        const auto prior = delbaSent;
        if (!i) ++v.llwGeneration;
        if (i == 1) v.clearManagement();
        if (i == 2) v.stations.untilUS = now;
        if (i == 3) ++sc.sc_awdl_peer.generation;
        if (i == 4) sc.sc_awdl_peer.inFlight = 1;
        if (i == 5) v.syncEnabled = false;
        mwx_awdl_peer_task(&sc);
        assert(!sent && prior == delbaSent && sc.sc_awdl_peer.matches(v.llwPeer, 1));
    }
    // Rebinding while the gate is open invalidates an in-progress add.
    for (unsigned step : {1u, 2u, 3u}) {
        VisitFixture f(false);
        auto &sc = f.sc;
        reserve(sc);
        mwx_awdl_request_peer(&sc, secondMac, 149);
        changeBindingAt = step;
        mwx_awdl_peer_task(&sc);
        assert(!sc.sc_awdl_peer.active && !sc.sc_awdl_peer.staMayExist);
        assert(!sc.sc_awdl_second.staMayExist && !sc.sc_awdl_peer_busy);
    }
}

static void testVisitStation() {
    for (bool parked : {true, false}) {
        VisitFixture f(parked);
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        auto &a = sc.sc_awdl_peer;
        auto &b = sc.sc_awdl_second;
        const auto initial = a.generation;
        const auto channel = a.channel;
        const auto end = v.visitEnd;
        const auto prior = delbaSent;
        v.llwVisit.mask = 0;
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(!sc.sc_awdl_peer_requested_channel);
        v.llwVisit.mask = 0xffff;
        v.visitEnd = now + MtkAwdl::visitTxMarginUS + 9999;
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(!sc.sc_awdl_peer_requested_channel);
        v.visitEnd = end;
        f.queue();
        auto &pending = sc.sc_awdl_second_pending_rx_ba[7];
        pending = {{9, 7, 42, 64, true, false}, {}, 149, true};
        memcpy(pending.mac, secondMac, 6);
        mwx_awdl_peer_task(&sc);
        assert(sent == 2 && b.active && b.visitGeneration == v.llwGeneration && !b.bssMayExist);
        for (const auto &wire : requests) assert(wire[1] == MwxAwdlPeer::secondWcid);
        assert(!pending.valid && b.rxBa[7].pending && !a.rxBa[7].pending);
        assert(b.channel == 149 && b.width.mhz() == 80 && b.width.center == 155);
        assert(mwx_awdl_use_second(&sc, secondMac, 149));
        auto view = snapshot(&sc, 149).second;
        assert(view.active && view.visitGeneration == v.llwGeneration && view.channel == 149);
        v.awayCenter = 151;
        assert(!mwx_awdl_second_on_channel(&sc, secondMac, 149));
        v.awayCenter = 155;
        v.visitTxNotBefore = now + 1;
        assert(!mwx_awdl_use_second(&sc, secondMac, 149));
        v.visitTxNotBefore = 0;
        v.phase = Phase::Home;
        assert(!snapshot(&sc, 1).second.active && !mwx_awdl_use_second(&sc, secondMac, 149));
        assert(!mwx_awdl_second_idle(&sc, now));
        v.phase = Phase::Away;
        v.clearManagement();
        mwx_awdl_request_peer(&sc, secondMac, 149);
        assert(!sc.sc_awdl_peer_requested_channel && mwx_awdl_use_second(&sc, secondMac, 149));
        v.cancelled = true;
        assert(!mwx_awdl_use_second(&sc, secondMac, 149));
        v.cancelled = false;
        ++v.llwGeneration;
        assert(!mwx_awdl_second_on_channel(&sc, secondMac, 149));
        assert(a.generation == initial && a.channel == channel && a.ba.active() && a.bssMayExist);
        assert(v.visitEnd == end && delbaSent == prior && sent == 2);
    }
    // Work queued in one visit cannot run after returning home, in a new
    // visit or after rebinding during either of the station commands.
    for (unsigned step : {0u, 1u, 2u, 3u}) {
        VisitFixture f;
        f.queue();
        auto &sc = f.sc;
        if (!step) sc.sc_offchan.clearManagement();
        else if (step == 3) sc.sc_offchan.phase = Phase::Home;
        else changeBindingAt = step;
        mwx_awdl_peer_task(&sc);
        assert(!sc.sc_awdl_second.active && !sc.sc_awdl_second.staMayExist);
        assert(sc.sc_awdl_peer.ba.active() && sc.sc_awdl_peer.channel == 1);
        assert(sent == (step == 1 || step == 2 ? step + 1 : 0));
        for (const auto &wire : requests) assert(wire[1] == MwxAwdlPeer::secondWcid);
    }
}

static void testDualAdmission() {
    DualFixture f;
    auto &sc = f.sc;
    auto &v = sc.sc_offchan;
    auto blocked = [&] {
        mwx_awdl_request_peer(&sc, secondMac, 157);
        assert(!sc.sc_awdl_peer_requested_channel && !sc.sc_awdl_station_request.secondary);
    };
    sc.sc_awdl_dual = false;
    blocked();
    sc.sc_awdl_dual = true;
    sc.sc_awdl_station_config.apRole = false;
    blocked();
    sc.sc_awdl_station_config.apRole = true;
    sc.sc_awdl_station_config.raFixed = 1;
    blocked();
    sc.sc_awdl_station_config.raFixed = 0;
    v.llwGeneration = 0;
    blocked();
    v.llwGeneration = 18;
    v.allowHomeData = true;
    v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
    blocked();
    v.sessionMode = MtkAwdl::SessionMode::HomeOnly;
    f.queue();
    ++v.llwGeneration;
    mwx_awdl_peer_task(&sc);
    assert(!sc.sc_awdl_second.active && !sent && sc.sc_awdl_peer.ba.active());
    f.install();

    // Disabling visits clears the visit scheduler's session mode. The
    // interface still supplies the verified home-channel LLW binding.
    DualFixture home;
    auto &local = home.sc.sc_offchan;
    local.enabled = false;
    local.sessionMode = MtkAwdl::SessionMode::Discovery;
    home.install();
}

static void testDualStations() {
    using namespace MwxAwdlPeer;
    for (bool llwFirst : {true, false}) {
        DualFixture f(llwFirst);
        auto &sc = f.sc;
        f.install();
        MwxAwdlPeerFirmware fw{&sc};
        fw.second = true;
        auto &seven = sc.sc_awdl_second.llw.tx;
        seven.request(129, now);
        seven.window = 32;
        seven.firmwareMayExist = true;
        assert(!fw.programBa(seven, true, 157) && seven.activate(0));
        auto &rx = sc.sc_awdl_second.rxBa[7];
        rx.tid = 7;
        rx.window = 32;
        rx.active = rx.firmwareMayExist = true;
        assert(!fw.programRxBa(rx, secondMac, true, 157));
        assert(sent == 4);
        for (const auto &wire : requests)
            assert(wire[1] == secondWcid);
        assert(requests[1][sizeof(sta_req_hdr) + offsetof(sta_rec_ba, tid)] == 7);
        assert(sc.sc_awdl_peer.ba.active() && !sc.sc_awdl_peer.rxBa[7].active);
        requests.clear();
        sent = 0;

        // A third peer cannot evict either live station. After the grace
        // period, replace only the station that is not bound to LLW.
        sc.sc_awdl_second.lastDataRxUS = now;
        sc.sc_offchan.setOwner(thirdMac);
        mwx_awdl_request_peer(&sc, thirdMac, 157);
        assert(!sc.sc_awdl_peer_requested_channel);
        now += Slot::stickyGraceUS;
        const auto generation = sc.sc_awdl_second.generation;
        mwx_awdl_request_peer(&sc, thirdMac, 157);
        mwx_awdl_peer_task(&sc);
        if (llwFirst) {
            assert(sc.sc_awdl_peer.matches(sc.sc_offchan.llwPeer, 157) && sc.sc_awdl_peer.ba.active());
            assert(sc.sc_awdl_second.matches(thirdMac, 157) && sc.sc_awdl_second.generation != generation);
            assert(sc.sc_awdl_completions.secondRemoves == 1 && sent == 7);
            for (const auto &wire : requests) assert(wire[1] == secondWcid);
            continue;
        }
        assert(sc.sc_awdl_peer.matches(thirdMac, 157) && sent == 3);
        for (const auto &wire : requests) assert(wire[1] == wcid);
        assert(sc.sc_awdl_second.generation == generation && sc.sc_awdl_second.matches(secondMac, 157));
        assert(rx.active && seven.active() && sc.sc_awdl_completions.secondRemoves == 0);
    }
}

static void testDualRetune() {
    using namespace MwxAwdlPeer;
    for (bool visit : {true, false}) {
        DualFixture f;
        auto &sc = f.sc;
        auto &v = sc.sc_offchan;
        f.install();
        if (visit) {
            v.phase = Phase::Away;
            v.sessionMode = MtkAwdl::SessionMode::OffChannelSession;
            v.away = 149;
            v.visitEnd = now + 80000;
        } else {
            sc.sc_awdl_width = {CMD_CBW_40MHZ, 159};
        }
        assert(!mwx_awdl_use_second(&sc, secondMac, 157));
        const auto channel = visit ? 149 : 157;
        mwx_awdl_request_peer(&sc, sc.sc_awdl_peer.mac, channel);
        mwx_awdl_peer_task(&sc);
        assert(!sc.sc_awdl_second.staMayExist && sc.sc_awdl_completions.secondRemoves == 1);
        assert(sc.sc_awdl_peer.ba.active() && sc.sc_awdl_peer.channel == channel);
        assert(sc.sc_awdl_peer.width.mhz() == (visit ? 20 : 40));
        // Secondary deletion must precede the RLM and primary associate updates.
        assert(sent == 3 && requests[0][1] == secondWcid && requests[2][1] == wcid);
        assert(requests[0][sizeof(sta_req_hdr) + offsetof(sta_rec_basic, conn_state)] == CONN_STATE_DISCONNECT);
        assert(requests[1].size() == sizeof(RlmRequest) && requests[1][4] == UNI_BSS_INFO_RLM);
    }
}

static void testDualCancellation() {
    for (unsigned step : {1u, 2u}) {
        for (bool ownerChange : {true, false}) {
            DualFixture f(ownerChange);
            auto &sc = f.sc;
            f.queue();
            if (ownerChange) changeOwnerAt = step;
            else changeBindingAt = step;
            mwx_awdl_peer_task(&sc);
            assert(sent == step + 1 && !sc.sc_awdl_second.active && !sc.sc_awdl_second.staMayExist);
            assert(sc.sc_awdl_peer.ba.active() && !sc.sc_awdl_peer_busy && !sc.sc_awdl_completions.secondAdds);
            for (const auto &wire : requests) assert(wire[1] == MwxAwdlPeer::secondWcid);
        }
    }
    changeOwnerAt = changeBindingAt = 0;
}

static void testDualFailure() {
    for (unsigned step : {1u, 2u}) {
        DualFixture f;
        auto &sc = f.sc;
        f.queue();
        failAt = step;
        mwx_awdl_peer_task(&sc);
        assert(!sc.sc_awdl_second.active && sc.sc_awdl_second.staMayExist && sent == step);
        assert(sc.sc_awdl_peer.active && sc.sc_awdl_peer.ba.active() && !sc.sc_awdl_peer_busy);
        assert(sc.sc_awdl_completions.secondErrors == 1 && mwx_awdl_retry_pending(&sc));
        mwx_awdl_request_peer(&sc, secondMac, 157);
        assert(!sc.sc_awdl_peer_requested_channel);
        now += awdlPeerRetryUS;
        f.queue();
        mwx_awdl_peer_task(&sc);
        assert(sent == step + 3 && sc.sc_awdl_second.active && sc.sc_awdl_peer.ba.active());
        assert(sc.sc_awdl_completions.secondAdds == 1 && sc.sc_awdl_completions.secondRemoves == 1);
        for (const auto &wire : requests) assert(wire[1] == MwxAwdlPeer::secondWcid);
    }
    // A failed secondary delete must block a retune of the shared BSS.
    DualFixture f;
    auto &sc = f.sc;
    f.install();
    sc.sc_awdl_width = {CMD_CBW_40MHZ, 159};
    failAt = 1;
    mwx_awdl_request_peer(&sc, sc.sc_awdl_peer.mac, 157);
    mwx_awdl_peer_task(&sc);
    assert(sent == 1 && sc.sc_awdl_second.staMayExist && !sc.sc_awdl_second.active);
    assert(sc.sc_awdl_peer.active && sc.sc_awdl_peer.width.mhz() == 80 && sc.sc_awdl_peer.ba.active());
    failAt = 0;
}

static void testDualRetirement() {
    DualFixture f(true);
    auto &sc = f.sc;
    f.install();
    assert(!mwx_awdl_second_idle(&sc, now));
    sc.sc_offchan.llwGeneration = 0;
    sc.sc_awdl_second.lastDataRxUS = now;
    assert(!mwx_awdl_second_idle(&sc, now));
    now += 4000000;
    assert(!mwx_awdl_second_idle(&sc, now));
    now += 4000000;
    assert(mwx_awdl_second_idle(&sc, now));
    sc.sc_awdl_second.inFlight = 1;
    mwx_awdl_peer_task(&sc);
    assert(sc.sc_awdl_second.active && !sent);
    sc.sc_awdl_second.inFlight = 0;
    assert(!mwx_awdl_second_idle(&sc, now));
    now += 4000000;
    mwx_awdl_peer_task(&sc);
    assert(!sc.sc_awdl_second.staMayExist && sc.sc_awdl_peer.ba.active());
    assert(sent == 1 && requests[0][1] == MwxAwdlPeer::secondWcid);
    mwx_awdl_request_peer(&sc, secondMac, 157);
    assert(sc.sc_awdl_peer_requested_channel == 157 && !sc.sc_awdl_station_request.secondary);
    mwx_awdl_peer_task(&sc);
    assert(sc.sc_awdl_peer.matches(secondMac, 157));
}

static void testDualIdlePendingBa() {
    constexpr auto grace = MwxAwdlPeer::Slot::stickyGraceUS;
    for (bool reply : {false, true}) {
        DualFixture f(true);
        auto &sc = f.sc;
        f.install();
        auto &v = sc.sc_offchan;
        auto &rx = sc.sc_awdl_second.rxBa[7];
        rx.pending = !reply;
        rx.active = rx.responsePending = reply;
        v.llwGeneration = 0;
        // A serviceable agreement and recent traffic both protect the slot.
        assert(!mwx_awdl_second_idle(&sc, now));
        now += grace;
        assert(!mwx_awdl_second_idle(&sc, now));
        v.sessionMode = MtkAwdl::SessionMode::Discovery;
        assert(!mwx_awdl_second_idle(&sc, now));
        now += grace;
        sc.sc_awdl_second.lastDataRxUS = now;
        assert(!mwx_awdl_second_idle(&sc, now));
        now += grace;
        assert(!mwx_awdl_second_idle(&sc, now));
        now += grace - 1;
        assert(!mwx_awdl_second_idle(&sc, now));
        ++now;
        assert(mwx_awdl_second_idle(&sc, now));
        // Recheck the binding if it returns before the queued work runs.
        v.llwGeneration = 18;
        mwx_awdl_peer_task(&sc);
        assert(sc.sc_awdl_second.active && !sent);
        v.llwGeneration = 0;
        assert(!mwx_awdl_second_idle(&sc, now));
        now += grace;
        mwx_awdl_peer_task(&sc);
        assert(!sc.sc_awdl_second.staMayExist && !rx.pending && !rx.responsePending);
        assert(sc.sc_awdl_peer.ba.active() && sent == 1);
    }
}

static void testDualFallback() {
    DualFixture f(true);
    auto &sc = f.sc;
    f.queue();
    rejectAt = 1;
    mwx_awdl_peer_task(&sc);
    assert(!sc.sc_awdl_second.staMayExist && sc.sc_awdl_second_retry_us > now);
    assert(sc.sc_awdl_peer.ba.active() && sc.sc_awdl_completions.secondErrors == 1);
    now += MwxAwdlPeer::Slot::stickyGraceUS;
    mwx_awdl_request_peer(&sc, secondMac, 157);
    assert(sc.sc_awdl_peer_requested_channel == 157 && !sc.sc_awdl_station_request.secondary);
    mwx_awdl_peer_task(&sc);
    assert(sc.sc_awdl_peer.matches(secondMac, 157) && !sc.sc_awdl_second.active);
    rejectAt = 0;

    // At the deadline the owner can retry the secondary without evicting LLW.
    DualFixture retry(true);
    auto &next = retry.sc;
    retry.queue();
    rejectAt = 1;
    mwx_awdl_peer_task(&next);
    assert(sent == 2 && !next.sc_awdl_second.staMayExist);
    rejectAt = 0;
    now += awdlPeerRetryUS;
    retry.queue();
    mwx_awdl_peer_task(&next);
    assert(next.sc_awdl_second.matches(secondMac, 157) && next.sc_awdl_peer.ba.active());
    assert(next.sc_awdl_peer.matchesPeer(next.sc_offchan.llwPeer));
    assert(!next.sc_awdl_completions.peerWcidEvicts && sent == 4);
}

static void testDualDeleteBackoff() {
    for (bool shutdown : {false, true}) {
        DualFixture f;
        auto &sc = f.sc;
        f.install();
        sc.sc_awdl_width = {CMD_CBW_40MHZ, 159};
        auto retune = [&]() {
            mwx_awdl_request_peer(&sc, sc.sc_awdl_peer.mac, 157);
            mwx_awdl_peer_task(&sc);
        };
        rejectAt = 1;
        retune();
        assert(sent == 1 && sc.sc_awdl_second.staMayExist && !mwx_awdl_retry_pending(&sc));
        rejectAt = 0;
        now += awdlPeerRetryUS - 1;
        retune();
        assert(sent == 1 && sc.sc_awdl_second.staMayExist && !sc.sc_awdl_peer_busy);
        assert(sc.sc_awdl_peer.ba.active() && sc.sc_awdl_peer.width.mhz() == 80);
        if (shutdown) {
            assert(!mwx_awdl_peer_shutdown(&sc, true, true, 1));
            assert(!sc.sc_awdl_dev_active && !sc.sc_awdl_peer.bssMayExist);
        } else {
            ++now;
            retune();
            assert(sc.sc_awdl_peer.ba.active() && sc.sc_awdl_peer.width.mhz() == 40);
        }
        assert(!sc.sc_awdl_second.staMayExist && sent == 4);
        assert(requests[1][1] == MwxAwdlPeer::secondWcid);
    }
}

static void testDualShutdown() {
    DualFixture f;
    auto &sc = f.sc;
    f.install();
    failAt = 1;
    assert(mwx_awdl_peer_shutdown(&sc, true, true, 1) == ETIMEDOUT);
    assert(!sc.sc_awdl_peer.active && !sc.sc_awdl_second.active && sc.sc_awdl_dev_active);
    assert(sc.sc_awdl_second.staMayExist && sc.sc_awdl_peer.staMayExist && sc.sc_awdl_peer.bssMayExist);
    assert(mwx_awdl_peer_shutdown(&sc, true, true, 1) == EAGAIN && sent == 1);
    now += awdlPeerRetryUS;
    assert(!mwx_awdl_peer_shutdown(&sc, true, true, 1) && sent == 4);
    assert(requests[1][1] == MwxAwdlPeer::secondWcid && requests[2][1] == MwxAwdlPeer::wcid);
    assert(requests[3].size() == sizeof(MwxAwdlPeer::BssRequest) && !sc.sc_awdl_dev_active);
    assert(!sc.sc_awdl_peer_busy && !sc.sc_awdl_peer.staMayExist);
    failAt = 0;
}
}

int main() {
    testStationAccounting();
    testConcurrentAdmission();
    testConcurrentCancellation();
    testConcurrentRecovery();
    testDualAdmission();
    testPendingCompanion();
    testCrossBandResidency();
    testResidentPair();
    testCrossBandHandoff();
    testVisitStation();
    testDualStations();
    testDualRetune();
    testDualCancellation();
    testDualFailure();
    testDualShutdown();
    testDualRetirement();
    testDualIdlePendingBa();
    testDualFallback();
    testDualDeleteBackoff();
    testStalePeerRequest();
    testOffchannelPeerInstallAndPendingRxBa();
    testBssHeTimeout();
    testHeTransactions();
    testLateHeAdvertisement();
    Loop loop; InterruptHandle ih{&loop};
    const char *steps[] = {"bss-add", "bss-rlm", "sta-create", "sta-associate"};
    for (unsigned fail = 1; fail <= 4; ++fail) {
        mwx_softc sc{}; Controller ctl;
        sc.sc_awdl_controller = &ctl; sc.sc_ih = &ih;
        sent = 0; failAt = fail; now = 1000;
        mwx_awdl_peer_task(&sc);
        assert(sent == fail && ctl.count == 1 && ctl.step == steps[fail-1]);
        assert(!resets && sc.sc_awdl_dev_active && sc.sc_awdl_peer.bssMayExist && !sc.sc_awdl_peer.active);
        assert(!sc.sc_awdl_peer_busy && sc.sc_awdl_late_seq && sc.sc_mcu_wait[sc.sc_awdl_late_seq].mcu_done == -1);
        unsigned used = 0;
        for (unsigned j = 0; j < 28; ++j)
            used |= 1u << mwx_mcu_next_seq(&sc);
        assert(used == (0xfffeu & ~(1u << sc.sc_awdl_late_seq)));
        sc.sc_awdl_peer_requested_channel = 157;
        now += awdlPeerRetryUS-1; mwx_awdl_peer_task(&sc); assert(sent == fail);
        ++now; mwx_awdl_peer_task(&sc); assert(sc.sc_awdl_peer.active && ctl.count == 1);
        MwxAwdlPeerFirmware fw{&sc};
        auto &peer = sc.sc_awdl_peer;
        peer.ba.request(1,now); peer.ba.window = 64;
        auto &seven = peer.llw.tx;
        seven.nextSequence = 4095;
        seven.request(129,now);
        seven.window = 32;
        seven.firmwareMayExist = true;
        requests.clear();
        assert(fw.programBa(seven,true,157)==0 && requests.size()==2);
        assert(fw.clearBa(seven)==0 && requests.size()==4);
        for (unsigned i=0;i<2;++i) {
            const auto wt = MwxAwdlPeer::makeWtblBa(4095,32,i==0,7);
            const auto sta = MwxAwdlPeer::makeStaBa(4095,32,i==0,7);
            assert(requests[2*i].size()==sizeof(wt) && !memcmp(requests[2*i].data(),&wt,sizeof(wt)));
            assert(requests[2*i+1].size()==sizeof(sta) && !memcmp(requests[2*i+1].data(),&sta,sizeof(sta)));
        }
        assert(peer.ba.accepted() && peer.ba.window==64 && peer.ba.token==1);
        seven = {};
        failAt = sent+1;
        assert(fw.programBa(peer.ba,true) == ETIMEDOUT && sent == failAt && ctl.step == "tx-ba-wtbl-add");
        now += awdlPeerRetryUS; failAt = sent+2;
        assert(fw.programRxBa(peer.rxBa[0],peer.mac,true) == ETIMEDOUT && sent == failAt && ctl.step == "rx-ba-sta-add");
        now += awdlPeerRetryUS; failAt = sent+1;
        assert(peer.remove(fw).code == ETIMEDOUT && sent == failAt && ctl.step == "sta-remove");
        assert(ctl.count == 4 && sc.sc_awdl_dev_active && !resets);
        sc.sc_mcu_wait[1] = {};
        sleptMs = 0;
        assert(mwx_mcu_wait_resp_int(&sc,1,1,nullptr,false,500) == ETIMEDOUT && sleptMs == 500 && resets == 0);
        assert(sc.sc_mcu_wait[1].mcu_state == 3 && sc.sc_mcu_wait[1].mcu_done == -1);
        sc.sc_mcu_wait[1] = {};
        assert(mwx_mcu_wait_resp_int(&sc,1,1,nullptr,true) == ETIMEDOUT && resets == 1);
        resets = 0;
        // Verify active sync/async/timed-out slots are never reused until retired.
        mwx_softc seqSc{};
        seqSc.sc_mcu_wait[2].mcu_state = 1;
        seqSc.sc_mcu_wait[3].mcu_state = 2;
        seqSc.sc_mcu_wait[4].mcu_state = 3;
        unsigned seqMask = 0;
        for (int k = 0; k < 30; ++k)
            seqMask |= 1u << mwx_mcu_next_seq(&seqSc);
        assert((seqMask & ((1u << 2) | (1u << 3) | (1u << 4))) == 0);
        // Verify reset retirement propagates ECONNRESET cleanly and frees the slot.
        seqSc.sc_mcu_wait[5] = {1, nullptr, 0, 0, ECONNRESET, 1};
        assert(mwx_mcu_wait_resp_int(&seqSc, 1, 5, nullptr, false) == ECONNRESET);
        assert(seqSc.sc_mcu_wait[5].mcu_state == 0 && seqSc.sc_mcu_wait[5].mcu_done == 0);
    }
}
