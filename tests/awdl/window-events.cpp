#include <arpa/inet.h>
#include <cassert>
#include <cstring>
#include <vector>
#include <HAL/Awdl/AWDLVisitPlan.hpp>
#include <HAL/Awdl/AWDLPeerSchedule.hpp>
#include <HAL/MtkAwdlServicePeers.hpp>
#include <HAL/MtkAwdlUnicastMI.hpp>
#include "../../SimpleMtkWlan/hal_mwx/MtkMwxOffchannel.hpp"
#include <cstdint>

using IOReturn = int;
enum { kIOReturnSuccess, kIOReturnNotReady, kIOReturnBadArgument };
enum { APPLE80211_VERSION = 1, APPLE80211_M_AWDL_AVAILABILITY_WINDOW_START = 41, APPLE80211_M_AWDL_AVAILABILITY_WINDOW_EXTENSIONS_END = 43,
       APPLE80211_C_FLAG_2GHZ = 8, APPLE80211_C_FLAG_5GHZ = 16, APPLE80211_C_FLAG_20MHZ = 2,
       APPLE80211_C_FLAG_40MHZ = 4, APPLE80211_C_FLAG_80MHZ = 0x400 };
struct apple80211_channel { uint32_t version, channel, flags; };
struct apple80211_awdl_election_params { uint8_t top_master[6]; };
struct apple80211_awdl_sync_state { uint8_t address[6]; };
struct apple80211_awdl_sync_enabled { bool enabled; };
static unsigned locks;
static void IOLockLock(void *) { assert(!locks++); }
static void IOLockUnlock(void *) { assert(locks-- == 1); }

struct OSObject {
    virtual ~OSObject() = default;
    unsigned references = 1;
    void retain() { ++references; }
    void release() { assert(references > 1); --references; }
};
static uint64_t fakeNow;
static uint64_t clockUS() { return fakeNow; }
static bool IOLockTryLock(void *) {
    if (locks) return false;
    ++locks; return true;
}
using IOService = OSObject;
struct AirportItlwm : IOService {
    uint64_t servicedAt{};
    MtkAwdl::VisitIntent intent{};
    bool sync = false;
    void serviceAwdlSlots(const uint8_t *slots, const MtkAwdl::VisitIntent *plan = nullptr) {
        assert(!locks);
        servicedAt = clockUS();
        sync = slots != nullptr;
        intent = plan ? *plan : MtkAwdl::VisitIntent{};
    }
};
#define OSDynamicCast(t,o) dynamic_cast<t *>(o)
using IOOptionBits = unsigned;
struct IO80211AWDLProtocol : OSObject {
    unsigned terminations = 0;
    bool didTerminate(IOService *, IOOptionBits options, bool *defer) {
        assert(!*defer && options == 7);
        ++terminations;
        return true;
    }
};
struct Loop {
    IOReturn runAction(IOReturn (*fn)(OSObject *,void *,void *,void *,void *),OSObject *owner,void *arg) {
        return fn(owner,arg,nullptr,nullptr,nullptr);
    }
    bool gated = true, irq = false;
    bool inGate() const { return gated; }
    bool onThread() const { return irq; }
};
struct IOTimerEventSource {
    unsigned arms = 0, delay = 0;
    IOReturn result = kIOReturnSuccess;
    IOReturn setTimeoutUS(unsigned us) { delay = us; ++arms; return result; }
};
struct MtkAWDLInterface : IO80211AWDLProtocol {
    bool peerControlEnabled = false;
    struct { bool enabled = false; } homeTx;
    struct { bool dirty = false; } crossTx;
    uint64_t requestedMac = 2;
    bool canShareHome(const uint8_t *, uint64_t, bool) const;
    MtkAwdl::ServicePeers servicePeers;
    MtkAwdl::UnicastMI unicastMI;
    bool inactive = false;
    bool isInactive() const { return inactive; }
    IOTimerEventSource timer, *awWindowTimer = &timer;
    void postAwEnd();
    bool masterIndicationHasAirDropPtr = true;
    bool masterIndicationHasAirDrop = false;
    void submitVisitPlan(AirportItlwm *, const uint8_t *, bool, uint64_t);
    bool serviceVisitPlan(AirportItlwm *);
    uint64_t nextPeerVisitUS = 0;
    MtkAwdl::VisitTraffic heldVisit{};
    MtkAwdl::AnnouncementCompletions lastCompletions = [] {
        MtkAwdl::AnnouncementCompletions counts{};
        counts.visitsAvailable = counts.offchan = true;
        counts.radioBw = 80;
        return counts;
    }();
    struct { uint8_t bytes[6], heldForChannel; uint64_t queuedUS; } dataFrames[1]{};
    struct { unsigned head = 0, count = 0; } txQueue;
    struct PeerObs {
        uint32_t frames, channel;
        uint8_t address[6];
        uint64_t lastFrameUS, lastDataRxUS, lastScheduleUS;
        uint64_t lastInteractiveUS = 0, lastBulkRxUS = 0, lastSoloBulkRxUS = 0;
        uint32_t drx1s = 0;
        ItlAWDL::PeerSyncInfo sync;
        uint32_t recentDataRx1s(uint64_t) const { return drx1s; }
    } observedPeers[2]{};
    bool infraAllowed = true;
    MtkAwdl::SessionPolicy currentSessionPolicy{};
    MtkAwdl::SessionPlan currentSessionPlan{};
    MtkAwdl::AwayProbeTracker awayProbe{};
    MtkAwdl::MacRadioProfile buildRadioProfile() const {
        MtkAwdl::MacRadioProfile r{};
        r.homeChannel = infraChannel;
        r.homeWidthMhz = lastCompletions.radioBw >= 40 ? lastCompletions.radioBw : 20;
        r.homeAllowed = infraAllowed;
        r.offchanEnabled = lastCompletions.offchan;
        r.allow2GVisits = lastCompletions.offchan2g;
        r.ch149Allowed = lastCompletions.ch149Allowed;
        r.ch44Allowed = lastCompletions.ch44Allowed;
        r.ch6Allowed = lastCompletions.ch6Allowed;
        return r;
    }
    void updateSessionState(const MtkAwdl::MacRadioProfile &, const MtkAwdl::SessionPlan &, uint64_t) {}
    void publishAwayProbeState() {}
    void noteHomePreempt(uint8_t, const uint8_t *, uint64_t, uint8_t, uint64_t) {}
    const uint8_t *queuedUnicastPeer() const { return nullptr; }
    uint8_t timingPeer[6]{};
    bool autoTimingAllowed() const { return true; }
    void bindTimingPeer(const uint8_t *mac, uint64_t) { memcpy(timingPeer, mac, sizeof(timingPeer)); }
    bool windowStopping = false, visiting = false;
    IOService *endProvider = nullptr;
    IOOptionBits endOptions = 0;
    bool didTerminate(IOService *, IOOptionBits, bool *);
    uint32_t syncDisableGeneration = 0, observedDisableGeneration = 0;
    uint64_t lastWindowSampleUS = 0;
    uint64_t openAwEndUS = 0, lastAwPostUS = 0, infraElapsedUS = 0;
    unsigned awEndPosted = 0;
    std::vector<unsigned> ids;
    uint8_t endPayload[40]{};
    uint8_t payload[36] = {};
    void postMessage(unsigned id, const void *bytes, size_t size, bool native) {
        assert(!locks && workLoop->inGate() && !workLoop->onThread() && native);
        assert((id == 41 && size == 36) || (id == 43 && size == 40));
        ids.push_back(id);
        memcpy(id == 41 ? payload : endPayload, bytes, size);
    }
    struct Config {
        apple80211_awdl_sync_state sync = {{2,1,2,3,4,5}};
        struct Election {
            apple80211_awdl_election_params value = {{2,6,7,8,9,10}};
            void read(apple80211_awdl_election_params *p) { assert(locks); *p = value; }
        } electionParams;
        void readSyncState(apple80211_awdl_sync_state *p) { assert(locks); *p = sync; }
        bool enabled = true;
        void readSyncEnabled(apple80211_awdl_sync_enabled *p) { assert(locks); p->enabled = enabled; }
    } configuration;
    Loop loop, *workLoop = &loop;
    void *configurationLock = this;
    bool hardwareMacActive = false, nativeStarted = true;
    uint8_t infraChannel = 0, activeChannel = 149, transitionChannel = 0;
    uint8_t visitSlots[16]{}, urgentChannel = 0;
    uint64_t urgentUntil = 0;
    AirportItlwm controller;
    IOService *getProvider() { return &controller; }
    uint64_t appliedHardwareMac = 2, lastAwStartUS = 0;
    unsigned awStartPosted = 0;
    unsigned rtgStarts = 0, rtgAwayPlanned = 0, rtgAwayMatched = 0, rtgAwayReported = 0;
    void setProperty(const char *, unsigned, unsigned) {}
    static void dispatchAwWindow(OSObject *, IOTimerEventSource *);
};
#include "callbacks.inc"

static void visitIntent() {
    MtkAWDLInterface i;
    i.infraChannel = 157;
    i.visitSlots[2] = 149;
    fakeNow = 1200000;
    for (unsigned n = 0; n < 2; ++n) {
        auto &p = i.observedPeers[n];
        p.address[5] = uint8_t(n + 1);
        p.channel = 149; p.frames = 1; p.lastScheduleUS = fakeNow;
        p.sync.awPeriodTU = 16; p.sync.downCounterTU = 64;
        p.sync.channels[n] = 149;
    }
    auto submit = [&]() { return i.serviceVisitPlan(&i.controller); };
    assert(submit() && i.controller.sync && i.controller.intent.discoveryBoost && !i.controller.intent.peer.mask);
    i.masterIndicationHasAirDropPtr = false;
    i.urgentChannel = i.dataFrames[0].heldForChannel = 149;
    i.dataFrames[0].bytes[5] = 2;
    i.txQueue.count = 1; i.dataFrames[0].queuedUS = fakeNow;
    i.urgentUntil = fakeNow + MtkAwdl::peerTxHoldUS;
    assert(submit() && !i.controller.intent.discoveryBoost && i.controller.intent.peer.mask == 2);
    assert(i.nextPeerVisitUS == fakeNow + 65536 - MtkAwdl::visitLeadUS);
    i.txQueue.count = 0; i.urgentChannel = 0; ++fakeNow;
    assert(submit() && i.controller.intent.peer.mask == 2);
    fakeNow = i.urgentUntil;
    assert(submit() && !i.controller.intent.peer.mask);
    i.lastCompletions.awayAck = {{0,0,0,0,0,2},149,fakeNow};
    assert(submit() && i.controller.intent.peer.mask == 2);
    assert(i.controller.intent.hasOwner && i.controller.intent.ownerMac[5] == 2);
    assert(i.timingPeer[5] == 2);
    assert(!i.controller.intent.guardServicePeers);
    i.peerControlEnabled = true;
    assert(submit() && !i.controller.intent.guardServicePeers);
    const uint8_t camera[6] = {2,1,2,3,4,5};
    i.servicePeers.bind(camera,true);
    assert(submit() && i.controller.intent.guardServicePeers);
    assert(i.controller.intent.ownerMac[5] == 2 && i.timingPeer[5] == 2);
    assert(!i.controller.intent.llwGeneration);
    i.servicePeers.reset();
    assert(submit() && !i.controller.intent.guardServicePeers);
    // Secondary social ch 44 sparse Low-Power trickle (S44-04: 149x4, 44x1, 6x1) with drx1s=0
    // must NOT lock HomeSession(visits=0) and must set suppressHomeBusyBlock in Discovery.
    {
        MtkAWDLInterface s44;
        s44.infraChannel = 44;
        s44.activeChannel = 44;
        s44.visitSlots[2] = 149;
        fakeNow = 5000000;
        auto &p = s44.observedPeers[0];
        p.address[5] = 0xfa;
        p.channel = 44; p.frames = 10;
        p.lastFrameUS = p.lastScheduleUS = fakeNow;
        p.lastDataRxUS = fakeNow - 100000; // <500ms immediate trickle, drx1s=0
        p.sync.awPeriodTU = 16; p.sync.downCounterTU = 64;
        p.sync.channels[0] = 44; p.sync.opClasses[0] = 128;
        p.sync.channels[2] = p.sync.channels[3] = p.sync.channels[10] = p.sync.channels[11] = 149;
        p.sync.opClasses[2] = p.sync.opClasses[3] = p.sync.opClasses[10] = p.sync.opClasses[11] = 128;
        p.sync.channels[8] = 6; p.sync.opClasses[8] = 81;
        assert(s44.serviceVisitPlan(&s44.controller));
        assert(s44.controller.intent.sessionMode == MtkAwdl::SessionMode::Discovery);
        assert(s44.controller.intent.suppressHomeBusyBlock);
        assert(!s44.controller.intent.hasOwner);
    }
    // Real submitVisitPlan() Probe-Then-Commit integration on non-social 5 GHz ch 157/80:
    // 1. Peer streaming on 157 (drx1s=40) enters Data Mode (149/80x11 + 157/80x4 + 6/20x1):
    //    must immediately enter Probing -> OffChannelSession(149/80, allowHomeData=true, visits=1),
    //    NOT deadlock in HomeSession(157, visits=0).
    // 2. If 149 stays completely silent across >=2 visits & 1.8 s, must fall back cleanly to
    //    HomeFallback -> HomeSession(157/80, visits=0).
    {
        MtkAWDLInterface p157;
        p157.infraChannel = p157.activeChannel = 157;
        p157.infraAllowed = true;
        p157.lastCompletions.radioBw = 80;
        p157.visitSlots[2] = p157.visitSlots[10] = 149;
        fakeNow = 50000000ULL;
        auto &p = p157.observedPeers[0];
        const uint8_t peerMac[6] = {0x7a, 0x18, 0x30, 0xa0, 0xa5, 0xcc};
        memcpy(p.address, peerMac, 6);
        p.channel = 157; p.frames = 120;
        p.lastFrameUS = p.lastScheduleUS = p.lastDataRxUS = fakeNow;
        p.drx1s = 40;
        p.sync.awPeriodTU = 16; p.sync.downCounterTU = 64;
        for (int s : {0, 1, 2, 3, 4, 5, 9, 10, 11, 12, 13}) {
            p.sync.channels[s] = 149; p.sync.opClasses[s] = 128;
        }
        for (int s : {6, 7, 14, 15}) {
            p.sync.channels[s] = 157; p.sync.opClasses[s] = 128;
        }
        p.sync.channels[8] = 6; p.sync.opClasses[8] = 81;

        assert(p157.serviceVisitPlan(&p157.controller));
        assert(p157.awayProbe.status == MtkAwdl::AwayProbeStatus::Probing);
        assert(p157.controller.intent.sessionMode == MtkAwdl::SessionMode::OffChannelSession);
        assert(p157.controller.intent.dataChannel == 149 && p157.controller.intent.dataWidthMhz == 80);
        assert(p157.controller.intent.allowHomeData && p157.controller.intent.peer.channel == 149);
        assert(p157.controller.intent.hasOwner && !memcmp(p157.controller.intent.ownerMac, peerMac, 6));

        // Simulate 2 quiet visits to 149 over 1.85 s while 157 keeps streaming -> HomeFallback -> HomeSession(157).
        p157.visiting = true; p157.activeChannel = 149;
        p157.awayProbe.noteRadioState(true, 149);
        p157.visiting = false; p157.activeChannel = 157;
        p157.awayProbe.noteRadioState(false, 157);
        p157.visiting = true; p157.activeChannel = 149;
        p157.awayProbe.noteRadioState(true, 149);
        p157.visiting = false; p157.activeChannel = 157;
        p157.awayProbe.noteRadioState(false, 157);
        fakeNow += MtkAwdl::awayProbeMinWindowUS + 50000ULL;
        p.lastFrameUS = p.lastScheduleUS = p.lastDataRxUS = fakeNow;
        assert(p157.serviceVisitPlan(&p157.controller));
        assert(p157.awayProbe.status == MtkAwdl::AwayProbeStatus::HomeFallback);
        assert(p157.controller.intent.sessionMode == MtkAwdl::SessionMode::HomeSession);
        assert(p157.controller.intent.dataChannel == 157 && !p157.controller.intent.peer.mask);
        assert(!p157.currentSessionPlan.allowAwayVisits);
    }
    // TLV 35 AirDrop availability or active discovery/data channel sequence (>=4 social slots) also boosts discovery.
    i.masterIndicationHasAirDrop = true;
    assert(submit() && i.controller.intent.discoveryBoost);
    i.masterIndicationHasAirDrop = false;
    assert(submit() && !i.controller.intent.discoveryBoost);
    i.visitSlots[0] = i.visitSlots[1] = i.visitSlots[9] = 149; // 4 total social slots (0,1,2,9)
    assert(submit() && i.controller.intent.discoveryBoost);
    i.visitSlots[0] = i.visitSlots[1] = i.visitSlots[9] = 0;
    assert(submit() && !i.controller.intent.discoveryBoost);
    i.configuration.enabled = false;
    assert(!submit() && !i.controller.sync && !i.nextPeerVisitUS && !i.heldVisit.timeUS);
}

static void mixedClock(unsigned shift, uint64_t phase) {
    using namespace MtkAwdl;
    MtkAWDLInterface i;
    i.infraChannel = i.activeChannel = 1;
    i.hardwareMacActive = i.peerControlEnabled = true;
    i.lastCompletions.radioBw = 20;
    auto &p = i.observedPeers[0];
    p.address[0] = 2;
    p.address[5] = 17;
    p.frames = 1;
    p.channel = 1;
    p.sync.awPeriodTU = 16;
    memset(i.visitSlots, 1, 16);
    i.visitSlots[2] = i.visitSlots[10] = 149;
    memcpy(p.sync.channels, i.visitSlots, 16);
    memset(p.sync.opClasses, 128, 16);
    i.servicePeers.bind(p.address, true);
    const auto period = visitPeriodUS;
    const uint64_t first = (1026 + shift) * period + phase;
    auto tick = [&](uint64_t t) { fakeNow = t; i.dispatchAwWindow(&i, &i.timer); };
    unsigned planned = 0;
    for (unsigned n = 0; n < 124; ++n) {
        // Start halfway through the preceding entry, crossing AW 65535.
        const auto start = first + n * period;
        const auto aw = uint16_t(0xffc8 + n * 4);
        fakeNow = start - period / 2;
        p.sync.downCounterTU = 32;
        p.sync.awCounter = uint16_t(aw - 2);
        p.lastFrameUS = p.lastScheduleUS = fakeNow;
        i.servicePeers.noteMedia(p.address, fakeNow);
        assert(i.serviceVisitPlan(&i.controller));
        const auto &intent = i.controller.intent;
        assert(intent.peer.mask == 0x0404 && i.servicePeers.rtg.active(fakeNow));
        const unsigned slot = (aw / 4) & 15;
        const auto target = i.visitSlots[slot];
        assert(i.currentSessionPlan.tlv18.channels[slot] == target);
        MwxOffchannel::State radio{};
        radio.home = 1;
        radio.syncEnabled = radio.enabled = true;
        radio.peer = intent.peer;
        radio.sessionMode = intent.sessionMode;
        MwxOffchannel::Visit visit{};
        const bool due = radio.due(start - radio.entryLead(149), visit);
        assert(due == (target == 149));
        if (due) {
            ++planned;
            assert(visit.channel == 149 && visit.txStartUS == start && visit.end == start + period);
        }
        tick(start - visitLeadUS);
        assert(i.timer.delay == visitLeadUS);
        i.activeChannel = due ? visit.channel : 1;
        tick(start);
        uint32_t reported;
        memcpy(&reported, i.payload, sizeof(reported));
        assert(reported == aw && i.payload[28] == target);
        assert(i.lastAwStartUS == start && i.awStartPosted == n + 1 && i.awEndPosted == n);
    }
    assert(planned == 16 && i.rtgStarts == 124 && i.rtgAwayMatched == planned &&
           i.rtgAwayPlanned == planned && i.rtgAwayReported == planned);
    // A missed radio move must remain visible to the native stack.
    i.activeChannel = 1;
    tick(first + 128 * period);
    assert(i.payload[28] == 1 && i.rtgAwayMatched == planned && i.rtgAwayPlanned == planned + 1);
    i.servicePeers.retireBinding();
    assert(!i.servicePeers.rtg.active(fakeNow));
    tick(fakeNow + 100);
    assert(i.awStartPosted == i.awEndPosted + 1);
    i.configuration.enabled = false;
    tick(fakeNow + period);
    assert(i.awStartPosted == i.awEndPosted);
}

static void soloClock(uint8_t social) {
    using namespace MtkAwdl;
    MtkAWDLInterface i;
    i.infraChannel = 1;
    i.activeChannel = social;
    i.hardwareMacActive = i.peerControlEnabled = i.homeTx.enabled = true;
    auto &co = i.lastCompletions;
    co.radioBw = 20;
    co.offchanNormalSwitch = co.dualWcid = co.concurrentWcid = co.peerApRole = true;
    co.resident14.generation = 9;
    co.resident14.rxMask = 0x40;
    co.resident14.channel = social;
    const uint64_t base = RtgClock::wrapUS - 8 * visitPeriodUS + 777;
    fakeNow = base;
    auto &p = i.observedPeers[0];
    p.address[0] = co.residentPrimaryMac[0] = 6;
    p.channel = social;
    p.frames = 1;
    p.drx1s = sessionSustainedDataRx1s;
    p.lastInteractiveUS = p.lastScheduleUS = p.lastDataRxUS = p.lastFrameUS = base;
    p.sync.awPeriodTU = 16;
    p.sync.awCounter = 0xffe0;
    p.sync.downCounterTU = 64;
    for (unsigned j = 0; j < 16; ++j) {
        p.sync.channels[j] = i.visitSlots[j] = (j & 4) ? 1 : social;
        p.sync.opClasses[j] = (j & 4) ? 81 : 128;
    }
    const auto &intent = i.controller.intent;
    assert(i.serviceVisitPlan(&i.controller) && !intent.peer.replies.mask);
    assert(i.serviceVisitPlan(&i.controller) && intent.peer.replies.mask == 0xf0f0);
    MwxOffchannel::State radio{};
    radio.home = 1;
    radio.enabled = radio.syncEnabled = radio.normalSwitch = true;
    radio.sessionMode = intent.sessionMode;
    radio.dataChannel = intent.dataChannel;
    radio.setOwner(intent.ownerMac, base);
    radio.peer = intent.peer;
    assert(!radio.homeDataAllowed(1,1) && !radio.ownerAckCloseUS(base,9));
    const auto end = base + 4 * visitPeriodUS;
    assert(radio.plan(base).end + radio.returnMarginUS == end);
    // Both sides use the same AW epoch, including the 16-bit wrap.
    for (unsigned n = 0; n < 16; ++n) {
        fakeNow = base + n * visitPeriodUS;
        i.activeChannel = (n & 4) ? 1 : social;
        i.dispatchAwWindow(&i, &i.timer);
        uint32_t reported;
        memcpy(&reported, i.payload, sizeof(reported));
        assert(reported == uint16_t(0xffe0 + 4*n) && i.payload[28] == i.activeChannel);
        assert(radio.peer.present(social, fakeNow) == !(n & 4));
        const auto until = i.servicePeers.ownerReplyEnd(i.currentSessionPlan, i.observedPeers, 1, fakeNow);
        assert(until == ((n & 4) ? base + ((n & 8) + 8) * visitPeriodUS : 0));
    }
    const auto now = end + 1000;
    PeerTxGrant g{};
    memcpy(g.owner, p.address, 6);
    memcpy(g.destination, p.address, 6);
    g.home = g.channel = 1;
    g.dataChannel = social;
    g.ownerGeneration = 9;
    g.rxUS = now - 1;
    g.untilUS = now + 8000;
    auto accepts = [&] { return radio.acceptsGrant(g, p.address, 1, now, 9); };
    assert(accepts() && !radio.assigned(now));
    assert(!radio.acceptsGrant(g, p.address, 1, now, 10));
    radio.peer.replies.mask &= ~(1u << 12);
    assert(!accepts());
    radio.peer = intent.peer;
    radio.peer.replies.untilUS = g.untilUS - 1;
    assert(!accepts());
    radio.peer = intent.peer;
    ++radio.peer.replies.generation;
    assert(!accepts());
    radio.peer = intent.peer;
    radio.llwGeneration = 1;
    assert(!accepts());
    // A companion takes over the calendar without inheriting solo grants.
    auto &b = i.observedPeers[1];
    b = p;
    b.address[0] = 10;
    b.lastInteractiveUS = b.lastDataRxUS = b.drx1s = 0;
    i.servicePeers.bind(b.address, true);
    assert(!i.servicePeers.ownerRepliesActive(co, fakeNow));
    assert(i.serviceVisitPlan(&i.controller) && i.servicePeers.joint.active(fakeNow));
    assert(intent.llwGeneration && !intent.peer.replies.generation);
    auto &sp = i.servicePeers;
    const auto binding = intent.llwGeneration;
    co.serviceGeneration = binding;
    sp.traffic(b.address, "RemoteCamera", 12, true);
    sp.noteDelivery(b.address, social, fakeNow);
    auto replan = [&](uint64_t t) {
        fakeNow = t;
        p.lastInteractiveUS = p.lastScheduleUS = p.lastDataRxUS = p.lastFrameUS = t;
        b.lastScheduleUS = b.lastFrameUS = t;
        assert(i.serviceVisitPlan(&i.controller));
        assert(sp.binding.generation == binding && sp.active == 1);
        assert(intent.guardServicePeers && !i.currentSessionPlan.allowHomeData);
    };
    const auto expires = sp.mediaUntilUS;
    replan(expires - 1);
    assert(sp.joint.active(fakeNow) && sp.ownerRepliesActive(co, fakeNow));
    assert(!sp.bind(b.address, true));
    replan(expires);
    assert(!intent.llwGeneration && !intent.residency.binding && !intent.stations.channel);
    assert(!sp.joint.active(fakeNow) && sp.replies.generation == 9);
    assert(sp.replies.mask == 0xf0f0 && !memcmp(i.currentSessionPlan.tlv18.channels, i.visitSlots, 16));
    // The last completion can still describe the previous joint plan.
    assert(!sp.ownerRepliesActive(co, fakeNow));
    co.serviceGeneration = 0;
    assert(sp.ownerRepliesActive(co, fakeNow));
    radio.peer = intent.peer;
    radio.llwGeneration = intent.llwGeneration;
    radio.guardServicePeers = intent.guardServicePeers;
    assert(radio.ownerAckCloseUS(fakeNow + 4 * visitPeriodUS + 1000, 9));
    auto disabled = sp;
    assert(disabled.bind(b.address, false) && disabled.active == 1);
    assert(!disabled.mediaWindow.mask && disabled.ownerRepliesActive(co, fakeNow));
    assert(disabled.rtg.epochUS == sp.rtg.epochUS);

    // A request for another station only borrows its own opportunity.
    const uint8_t body[] = {1, 0, 0};
    auto request = [&](const uint8_t *mac) {
        assert(i.unicastMI.capture(mac, body, sizeof(body), body, sizeof(body), fakeNow)
               == UnicastMI::Result::Accepted);
        replan(fakeNow);
    };
    request(p.address);
    assert(!sp.replies.mask && sp.mediaUntilUS == expires);
    i.unicastMI.reset();
    replan(fakeNow);
    assert(sp.ownerRepliesActive(co, fakeNow));
    // A matching request must restore the pair in the very first plan.
    request(b.address);
    assert(sp.starting && sp.joint.active(fakeNow) && intent.llwGeneration == binding);
    assert(!sp.replies.generation && !sp.ownerRepliesActive(co, fakeNow));
    i.unicastMI.reset();
    replan(sp.mediaUntilUS);
    assert(sp.ownerRepliesActive(co, fakeNow));
    assert(sp.routesMedia(b.address, fakeNow));
    sp.noteMedia(b.address, fakeNow);
    assert(!sp.ownerRepliesActive(co, fakeNow));
    replan(fakeNow);
    assert(sp.joint.active(fakeNow) && intent.llwGeneration == binding && !sp.starting);
    assert(i.servicePeers.retireBinding());
    assert(!i.servicePeers.replies.mask && !i.servicePeers.rtg.active(fakeNow));
}

static void jointClock(unsigned shift, uint8_t social) {
    using namespace MtkAwdl;
    MtkAWDLInterface i;
    i.infraChannel = i.activeChannel = 1;
    i.hardwareMacActive = i.peerControlEnabled = true;
    auto &co = i.lastCompletions;
    co.radioBw = 20;
    co.offchanNormalSwitch = co.dualWcid = co.concurrentWcid = co.peerApRole = true;
    auto &owner = i.observedPeers[0];
    auto &phone = i.observedPeers[1];
    owner.address[0] = 6;
    owner.channel = social;
    owner.frames = 1;
    owner.drx1s = sessionSustainedDataRx1s;
    owner.sync.awPeriodTU = 16;
    owner.sync.downCounterTU = 64;
    memset(owner.sync.channels, social, 16);
    memset(owner.sync.opClasses, 128, 16);
    owner.sync.channels[8] = 6;
    phone = owner;
    phone.address[0] = 10;
    phone.drx1s = 0;
    for (unsigned j = 0; j < 16; ++j)
        i.visitSlots[j] = phone.sync.channels[j] = (j & 4) ? 1 : social;
    auto &sp = i.servicePeers;
    sp.bind(phone.address, true);
    const uint64_t base = RtgClock::wrapUS - 8 * visitPeriodUS + 777;
    const auto &intent = i.controller.intent;
    const auto &v = intent.peer;
    auto tick = [&](uint64_t t) { fakeNow = t; i.dispatchAwWindow(&i, &i.timer); };
    uint16_t selected = 0;
    for (unsigned n = 0; n < 32; ++n) {
        const auto start = base + n * visitPeriodUS;
        const uint16_t aw = uint16_t(0xffe0 + n * 4);
        const auto slot = (aw / 4) & 15;
        fakeNow = start - visitPeriodUS;
        owner.sync.awCounter = uint16_t(aw - 4);
        phone.sync.awCounter = uint16_t(owner.sync.awCounter + 4 * shift);
        owner.lastScheduleUS = owner.lastFrameUS = owner.lastDataRxUS = fakeNow;
        phone.lastScheduleUS = phone.lastFrameUS = fakeNow;
        sp.noteMedia(phone.address, fakeNow);
        assert(i.serviceVisitPlan(&i.controller));
        assert(v.purpose == VisitPeerWindow::Purpose::Joint && !v.supplemental);
        assert(intent.stations.matches(owner.address, social) && sp.joint.active(fakeNow));
        assert(sp.joint.primary == 0xfeff && sp.joint.native == 0x0f0f);
        assert(sp.joint.media == RtgClock::project(0x0f0f, intent.llwVisit.cyclePhaseUS, sp.rtg.epochUS));
        assert((v.mask & sp.joint.media) == sp.joint.media && v.slotCount() == 12);
        if (!n) selected = v.mask;
        assert(v.mask == selected && i.currentSessionPlan.serviceMask == selected);
        assert(!memcmp(i.currentSessionPlan.tlv18.channels, v.channels, 16));
        const bool away = (selected & (1u << slot)) != 0;
        const auto ch = away ? social : 1;
        assert(v.present(social, start) == away && v.channels[slot] == ch);
        assert(i.currentSessionPlan.tlv18.widthsMhz[slot] == (away ? 80 : 20));
        assert(sp.dataWindow.present(social, start) == (slot != 8));
        assert(intent.llwVisit.present(social, start) == !((slot + shift) & 4));
        MwxOffchannel::State radio{};
        radio.home = 1;
        radio.enabled = radio.syncEnabled = true;
        radio.peer = v;
        radio.sessionMode = intent.sessionMode;
        radio.minHomeGapMs = intent.minHomeGapMs;
        MwxOffchannel::Visit request{};
        const auto lead = radio.entryLead(social);
        assert(radio.due(start - lead, request) == away);
        if (away && !v.present(social, start - 1)) {
            assert(request.txStartUS == start);
            assert(request.end + radio.returnMarginUS == start + 6 * visitPeriodUS);
        }
        tick(start - visitLeadUS);
        i.activeChannel = ch;
        tick(start);
        assert(i.payload[28] == ch && i.lastAwStartUS == start);
        uint32_t reported;
        memcpy(&reported, i.payload, sizeof(reported));
        assert(reported == aw);
    }
    const auto &stats = sp.jointStats;
    assert(stats.starts == 32 && stats.planned == 24 && stats.matched == 24 && stats.home == 8);
    assert(stats.primary == 30 && stats.media == 16 && stats.mediaHit == 16);
    assert(i.rtgAwayPlanned == 16 && i.rtgAwayReported == 24);
    // Missing a real move must not turn a planned channel into a hit.
    unsigned n = 32;
    while (!(selected & (1u << ((8 + n) & 15)))) ++n;
    i.activeChannel = 1;
    tick(base + n * visitPeriodUS);
    assert(stats.planned == 25 && stats.matched == 24 && i.payload[28] == 1);
    co.concurrentWcid = false;
    assert(i.serviceVisitPlan(&i.controller) && !sp.joint.active(fakeNow));
    assert(v.purpose != VisitPeerWindow::Purpose::Joint && !sp.dataWindow.mask);
    co.concurrentWcid = true;
    phone.sync.awPeriodTU = 32;
    assert(i.serviceVisitPlan(&i.controller) && !sp.joint.active(fakeNow));
    phone.sync.awPeriodTU = 16;
    assert(i.serviceVisitPlan(&i.controller) && sp.joint.active(fakeNow));
    sp.retireBinding();
    assert(!sp.joint.active(fakeNow) && !sp.rtg.active(fakeNow));
}

int main() {
    visitIntent();
    for (auto ch : {44,149}) soloClock(ch);
    for (unsigned shift = 0; shift < 16; ++shift)
        for (auto ch : {44,149}) jointClock(shift, ch);
    for (unsigned shift = 0; shift < 16; ++shift)
        for (auto phase : {0, 1000, 31234, 65535}) mixedClock(shift, phase);
    MtkAWDLInterface i;
    const uint64_t first = 16383ULL * 65536;
    auto tick = [&](uint64_t t) { fakeNow = t; i.dispatchAwWindow(&i, &i.timer); };
    tick(first); assert(i.ids.empty());
    i.hardwareMacActive = true;
    IOLockLock(&i); tick(first); IOLockUnlock(&i);
    assert(i.timer.delay == 1000 && i.ids.empty());
    tick(first);
    const uint8_t expected[36] = {0xfc,0xff,0,0, 2,0,0,0, 2,1,2,3,4,5, 2,6,7,8,9,10,
        0x3f,0xff,0,0, 1,0,0,0, 149,0,0,0, 0x12,0,0,0};
    assert(i.awStartPosted == 1 && !memcmp(i.payload,expected,36));
    tick(first+45000); assert(i.ids.size() == 1);
    i.activeChannel = 6;
    i.configuration.sync = {}; i.configuration.electionParams.value = {};
    i.infraElapsedUS = 102400;
    tick(first+65536);
    assert(i.ids == (std::vector<unsigned>{41,43,41}));
    uint8_t expectedEnd[40] = {0,0,0,0, 0x40,0,0,0, 0,0,0,0, 1};
    assert(!memcmp(expectedEnd,i.endPayload,40));
    assert(i.payload[0] == 0 && i.payload[1] == 0 && i.payload[28] == 6 && i.payload[32] == 10 &&
           !memcmp(i.payload+8,&i.appliedHardwareMac,6) && !memcmp(i.payload+14,&i.appliedHardwareMac,6));
    i.configuration.enabled = false;
    ++i.syncDisableGeneration;
    tick(first+70000); assert(i.awEndPosted == 2 && !i.openAwEndUS);
    i.configuration.enabled = true;
    tick(first+131072+20000); assert(i.payload[0] == 4);
    tick(first+196608); assert(i.awStartPosted == 3 && i.timer.delay == 9760);
    tick(first+196608+9760); assert(i.awStartPosted == 4 && i.payload[0] == 8);
    // The lead tick queues the next visit without posting an extra window event.
    const auto next = first + 4 * 65536;
    tick(next - 10000);
    assert(i.controller.servicedAt == next - 10000 && i.timer.delay == 10000 && i.awStartPosted == 4);
    i.visiting = true;
    i.activeChannel = 0;
    i.transitionChannel = 149;
    tick(next);
    assert(i.lastAwPostUS == next && i.awStartPosted == 5 && i.payload[28] == 149);
    i.transitionChannel = 157;
    tick(next + 65536);
    assert(i.lastAwPostUS == next + 65536 && i.awStartPosted == 6 && i.payload[28] == 157);
    assert(i.payload[0] == 16 && i.timer.delay == 65536 - 10000);
    i.loop.irq = true;
    IOService provider; bool defer = false;
    assert(i.didTerminate(&provider,7,&defer) && defer && i.openAwEndUS && !i.terminations);
    i.loop.irq = false; tick(next + 65537);
    assert(!i.openAwEndUS && i.ids.back()==43 && i.terminations==1 && i.awStartPosted==i.awEndPosted);
    assert(i.references == 1 && provider.references == 1);
}
