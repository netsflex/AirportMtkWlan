#include <algorithm>
#include <cassert>
#include <vector>
#include <HAL/MtkAwdlAnnouncement.hpp>
#include <HAL/MtkLLWTxAudit.hpp>
#include <HAL/MtkAwdlServicePeers.hpp>
#include <HAL/Awdl/AWDLPeerSchedule.hpp>
#include <HAL/Awdl/AWDLVisitPlan.hpp>

using std::min;
enum { kIOReturnSuccess, kIOReturnBusy, kIOReturnNotReady, kIOReturnBadArgument };
static uint64_t nowUS = 20000000;
static const uint8_t dst[] = {2,2,3,4,5,6};

struct AirportItlwm {
    MtkAwdl::VisitIntent intent{};
    void serviceAwdlSlots(const uint8_t *, const MtkAwdl::VisitIntent *plan = nullptr) {
        intent = plan ? *plan : MtkAwdl::VisitIntent{};
    }
    MtkAwdl::AnnouncementCompletions counts{};
    uint8_t physical = 157;
    unsigned submitUS = 0, flushes = 0;
    int result = kIOReturnSuccess;
    bool allowAwayQos = false;
    std::vector<uint8_t> sent, lastFrame;
    std::vector<MtkAwdl::TxKind> kinds;
    bool readAwdlAnnouncementCompletions(MtkAwdl::AnnouncementCompletions &out) { out = counts; return true; }
    int transmitAwdlAnnouncement(const uint8_t *frame, size_t length, MtkAwdl::TxKind kind, uint8_t channel, bool) {
        if (physical == 149 && !allowAwayQos) assert(frame[0] == 0x08 && (kind == MtkAwdl::TxKind::Data || kind == MtkAwdl::TxKind::GroupData));
        if (physical == 149 && allowAwayQos) assert(frame[0] == 0x88);
        assert(channel == physical);
        if (result != kIOReturnSuccess) return result;
        lastFrame.assign(frame, frame + length);
        sent.push_back(channel);
        kinds.push_back(kind);
        nowUS += submitUS;
        return kIOReturnSuccess;
    }
    void flushAwdlData() { ++flushes; }
};

struct MtkAWDLInterface {
    static uint64_t clockUS() { return nowUS; }
    uint64_t nextPeerVisitUS{};
    MtkAwdl::AnnouncementCompletions lastCompletions{};
    MtkAwdl::SessionPolicy currentSessionPolicy{};
    void updateSessionState(const MtkAwdl::MacRadioProfile &, const MtkAwdl::SessionPlan &, uint64_t) {}
    void noteHomePreempt(int, const uint8_t *, uint64_t, int, uint64_t) {}
    void publishAwayProbeState() {}
    void submitVisitPlan(AirportItlwm *, const uint8_t *, bool, uint64_t);
    struct Observation {
        uint8_t address[6], channel;
        unsigned frames;
        uint64_t lastFrameUS, lastScheduleUS, lastDataRxUS;
        ItlAWDL::PeerSyncInfo sync;
        #include "observation.inc"
    };
    Observation observedPeers[8]{};
    struct Packet {
        bool lowLatency;
        uint16_t length;
        uint8_t bytes[120], heldForChannel;
        uint64_t queuedUS;
        uint32_t serviceGeneration;
    };
    enum { dataCapacity = 32, dataDoneCapacity = 4, kDataResumeLateUS = 4000 };
    Packet storage[dataCapacity]{}, *dataFrames = storage;
    unsigned dataHead{}, dataQueued{}, dataDoneCount{}, dataAckQueued{}, offchanTxHeld{}, offchanTxFlushed{};
    unsigned dataTxQueued{}, dataEct1Cleared{}, dataRejected{}, visitRequests{}, sparseHomePauses{};
    uint8_t activeChannel = 157, infraChannel = 157, urgentChannel{}, timingPeer[6]{};
    bool infraAllowed = true;
    MtkAwdl::SessionPlan currentSessionPlan{};
    MtkAwdl::AwayProbeTracker awayProbe{};
    MtkAwdl::VisitTraffic heldVisit{};
    uint64_t urgentUntil{}, nextNdpSyncUS = 1, requestedMac = 4;
    uint32_t offchanMdnsToggle = 0;
    uint16_t announcementSequence{};
    uint16_t llwSequence{}, llwSecondSequence{};
    unsigned llwSecondTid7{};
    unsigned llwQueued{}, llwRadio{}, llwApple{}, llwTid7{}, llwSkipped{};
    bool llwMixed = false;
    MtkAwdl::LLWTxAudit llwAudit;
    MtkAwdl::LLWFlows llwFlows{};
    MtkAwdl::ServicePeers servicePeers;
    unsigned llwSharedTx{}, llwRetired{};
    void detachLLW();
    void resetLLWRxHandoff() {}
    bool peerControlEnabled = true, hardwareMacActive = true;
    uint64_t appliedHardwareMac = 4;
    bool canShareHome(const uint8_t *, uint64_t, bool) const;
    uint8_t announcementFrame[2048]{};
    bool visiting{}, dataPumpPending{}, txQueueBackpressured{}, ipv6Enabled = true;
    ItlAWDL::PeerWindowEvidence windowEvidence{};
    ItlAWDL::PeerSchedule peerSchedule{};
    ItlAWDL::PeerPauseState dataPause{};
    ItlAWDL::PeerDataProbe dataProbe{};
    MtkAwdl::RecentDataPeers dataActivity{};
    struct Timer { unsigned delay{}; void setTimeoutUS(unsigned us) { delay = us; } };
    Timer pump, announcement, *dataPump = &pump, *announcementTimer = &announcement;
    const uint8_t *queuedUnicastPeer() const;
    bool isInactive() const { return false; }
    bool autoTimingAllowed() const { return true; }
    void bindTimingPeer(const uint8_t *mac, uint64_t) { memcpy(timingPeer, mac, 6); }
    MtkAwdl::MacRadioProfile buildRadioProfile() const {
        MtkAwdl::MacRadioProfile r{};
        r.homeChannel = infraChannel;
        r.homeWidthMhz = infraChannel >= 36 ? 80 : 20;
        r.homeAllowed = infraAllowed;
        r.offchanEnabled = true;
        return r;
    }
    void setProperty(const char *, unsigned, unsigned) {}
    void refreshChannel(AirportItlwm *c) { activeChannel = c->physical; visiting = activeChannel != infraChannel; }
    void serviceVisitPlan(AirportItlwm *) { ++visitRequests; }
    void serviceData(AirportItlwm *, uint64_t);
    void scheduleDataPump(bool = false);
    void radioChanged(AirportItlwm *);
    void hear(unsigned i, uint8_t ch, uint64_t at) {
        observedPeers[i] = {{},ch,1,at,0,0,{}};
        memcpy(observedPeers[i].address, dst, 6);
    }
    void enqueue() {
        auto &p = dataFrames[(dataHead + dataQueued++) % dataCapacity];
        p = {}; p.length = 58; p.queuedUS = nowUS;
        memcpy(p.bytes, dst, 6); memcpy(p.bytes + 6, &requestedMac, 6);
        p.bytes[12] = 0x86; p.bytes[13] = 0xdd;
        auto ip = p.bytes + 14;
        ip[0] = 0x60; ip[5] = 4; ip[6] = 58; ip[7] = 64;
        ip[8] = ip[24] = 0xfe; ip[9] = ip[25] = 0x80; ip[40] = 128;
    }
};
using UInt32 = uint32_t;
struct OSObject {};
struct IOSkywalkTxSubmissionQueue {};
struct IOSkywalkPacket {
    uint8_t bytes[120]{};
    unsigned getDataLength() const { return sizeof(bytes); }
    unsigned getPacketBufferCount() const { return 1; }
    void *getDataVirtualAddress() { return bytes; }
};
using ItlSkywalkPacketView = IOSkywalkPacket;
static unsigned itlPacketGetDataOffset(IOSkywalkPacket *) { return 0; }
struct ItlSkywalkPoolView {
    unsigned returned = 0;
    void deallocatePacket(IOSkywalkPacket *) { ++returned; }
};
struct MtkLLWInterface : OSObject {
    MtkAWDLInterface *parent = nullptr;
    ItlSkywalkPoolView buffers, *pool = &buffers;
    MtkLLWInterface *loop = this;
    bool inGate() const { return true; }
    MtkAwdl::LLWRejects rejects{};
    unsigned tx{}, txDrop{}, dropped{};
    void count(unsigned &counter, const char *) { ++counter; }
    static UInt32 submit(OSObject *, IOSkywalkTxSubmissionQueue *, IOSkywalkPacket *const *, UInt32, void *);
};
#include "pump.inc"

static void concurrentHomePeers(uint8_t channel, unsigned burst, bool cameraWcid, bool dual = false) {
    const uint8_t other[6] = {6,6,6,6,6,6};
    uint8_t slots[16];
    memset(slots, channel, sizeof(slots));
    AirportItlwm radio;
    MtkAWDLInterface s;
    MtkLLWInterface llw;
    llw.parent = &s;
    s.activeChannel = s.infraChannel = radio.physical = channel;
    radio.allowAwayQos = cameraWcid || dual;
    auto &co = s.lastCompletions;
    co.peerWcidActive = true;
    co.peerChannel = channel;
    co.peerLastDataAckUS = nowUS - 500;
    co.peerBaRxActiveTidMask = 0x81;
    memcpy(co.peerMac, dst, 6);
    s.hear(0,channel,nowUS);
    s.hear(1,channel,nowUS);
    memcpy(s.observedPeers[1].address, other, 6);
    for (auto &p : s.observedPeers) {
        p.lastScheduleUS = nowUS;
        memset(p.sync.channels, channel, 16);
    }
    for (unsigned i=0; i<8; ++i) s.observedPeers[0].noteDataRx(nowUS-80000+i*1000);
    s.submitVisitPlan(&radio,slots,false,nowUS);
    assert(s.currentSessionPlan.matchesOwner(dst));
    assert(!radio.intent.llwGeneration);
    s.servicePeers.bind(dst,true);
    if (dual) {
        co.dualWcid = co.second.active = true;
        co.second.channel = channel;
        co.second.bw = co.peerBw = 80;
        co.second.rxMask = 0x81;
        memcpy(co.second.mac, cameraWcid ? other : dst, 6);
        if (!cameraWcid) {
            memcpy(co.peerMac, other, 6);
            co.peerBaState = MtkAwdl::PeerBaState::Failed;
            co.peerBaRxActiveTidMask = 0;
            co.llwBa.fallback = true;
        }
    }
    IOSkywalkPacket packet, *ptr = &packet;
    auto *eth = packet.bytes;
    memcpy(eth,dst,6);
    eth[12]=0x86; eth[13]=0xdd; eth[14]=0x60; eth[19]=eth[59]=66;
    eth[20]=17; eth[21]=64; eth[22]=eth[38]=0xfd; eth[54]=10; eth[56]=11;
    auto submit = [&] { assert(llw.submit(&llw,nullptr,&ptr,1,nullptr)==1); };
    // Include a packet already enqueued when the other peer becomes owner.
    submit();
    unsigned shared = 0;
    for (unsigned i=0; i<600; ++i) {
        if (!(i%50)) {
            for (unsigned j=0; j<burst; ++j) s.observedPeers[1].noteDataRx(nowUS);
        }
        s.servicePeers.noteDelivery(dst,channel,nowUS);
        s.submitVisitPlan(&radio,slots,false,nowUS);
        assert(radio.intent.llwGeneration == s.servicePeers.binding.generation);
        assert(!memcmp(radio.intent.llwPeer, dst, 6));
        if (s.currentSessionPlan.matchesOwner(other)) {
            ++shared;
            assert(!memcmp(s.timingPeer,other,6));
            if (!cameraWcid) memcpy(co.peerMac,other,6);
        }
        if (i) submit();
        co.peerLastDataAckUS = nowUS;
        if (dual) co.second.lastAckUS = nowUS;
        radio.counts = co;
        s.serviceData(&radio,nowUS);
        assert(!s.dataQueued && radio.sent.size()==i+1);
        assert(!memcmp(radio.lastFrame.data()+4,dst,6));
        if (cameraWcid || dual || !shared) assert(radio.lastFrame[24]==7);
        else assert(radio.lastFrame[0]==0x08);
        nowUS+=20000;
    }
    assert(shared && s.llwSharedTx==shared && !s.llwSkipped && !llw.txDrop);
    assert(s.llwSecondTid7 == (dual && !cameraWcid ? 600u : 0u));
    assert(s.llwTid7 == (dual || cameraWcid ? 600u : 600u - shared));
    assert(llw.buffers.returned==600 && !s.visitRequests);
    assert(s.currentSessionPlan.matchesOwner(other) && !memcmp(s.timingPeer,other,6));
    // Sharing ends if the radio leaves home between submission and dispatch.
    submit();
    s.visiting=true;
    s.serviceData(&radio,nowUS);
    assert(!s.dataQueued && s.llwAudit.owner==1 && radio.sent.size()==600);
    s.visiting=false;
    // Retiring and re-enabling the same MAC must not revive a queued frame.
    submit();
    s.servicePeers.bind(dst,false);
    s.servicePeers.bind(dst,true);
    s.currentSessionPlan = {};
    s.serviceData(&radio,nowUS);
    assert(s.llwRetired==1 && !s.dataQueued && radio.sent.size()==600);
    s.currentSessionPlan.hasOwner=true;
    memcpy(s.currentSessionPlan.ownerMac,other,6);
    s.currentSessionPlan.policy.mode=MtkAwdl::SessionMode::OffChannelSession;
    s.servicePeers.noteDelivery(dst,channel,nowUS);
    submit();
    assert(llw.rejects.owner==1 && !s.dataQueued);

    // Companion removal must leave independent AWDL registrations and the
    // remaining packet order intact, even across the end of the ring.
    auto &peers = s.servicePeers;
    peers.traffic(dst,"audio",5,true);
    peers.traffic(other,"input",5,true);
    peers.noteDelivery(other,channel,nowUS);
    const auto oldBinding = peers.generation(dst);
    const auto control = peers.generation(other);
    s.dataHead = s.dataCapacity - 2;
    s.enqueue();
    s.enqueue();
    s.dataFrames[s.dataHead + 1].lowLatency = true;
    ++s.llwQueued;
    s.enqueue();
    memcpy(s.dataFrames[0].bytes,other,6);
    s.detachLLW();
    assert(!s.llwQueued && s.dataQueued == 2 && s.llwAudit.detached == 1);
    assert(!memcmp(s.dataFrames[s.dataHead].bytes,dst,6));
    assert(!memcmp(s.dataFrames[s.dataHead + 1].bytes,other,6));
    assert(!peers.binding.generation && peers.active == 2);
    assert(peers.generation(dst) && peers.generation(dst) != oldBinding && !peers.find(dst)->rxUS);
    assert(peers.generation(other) == control && peers.find(other)->rxUS == nowUS);
    assert(!peers.retireBinding() && peers.active == 2);
    s.submitVisitPlan(&radio,slots,false,nowUS);
    assert(!radio.intent.llwGeneration && radio.intent.guardServicePeers);
    peers.traffic(dst,"audio",5,false);
    peers.traffic(other,"input",5,false);
    s.submitVisitPlan(&radio,slots,false,nowUS);
    assert(!radio.intent.guardServicePeers);
}

static void ordinaryHomePeers(uint8_t channel, bool primaryOwner) {
    const uint8_t other[6] = {6,6,6,6,6,6};
    uint8_t slots[16];
    memset(slots, channel, sizeof(slots));
    AirportItlwm radio;
    MtkAWDLInterface s;
    auto &co = s.lastCompletions;
    co.concurrentWcid = co.dualWcid = co.peerWcidActive = true;
    co.peerGeneration = 3;
    s.activeChannel = s.infraChannel = co.peerChannel = channel;
    memcpy(co.peerMac, other, 6);
    s.hear(0,channel,nowUS);
    s.hear(1,channel,nowUS);
    auto &first = s.observedPeers[0];
    auto &second = s.observedPeers[1];
    memcpy(first.address,other,6);
    auto submit = [&]() {
        s.submitVisitPlan(&radio,slots,false,nowUS);
        return radio.intent.homePair.matches(other,co.peerGeneration,dst,channel,nowUS);
    };
    auto burst = [](MtkAWDLInterface::Observation &p, unsigned n, uint64_t age) {
        for (unsigned j = n; j; --j) p.noteDataRx(nowUS - age - j);
    };
    burst(first,primaryOwner ? 12 : 4,2000);
    s.enqueue();
    assert(!submit()); // Discovery and queued replies do not establish a second path.
    burst(second,3,1500);
    assert(!submit());
    burst(second,primaryOwner ? 1 : 9,1000);
    assert(submit() && !radio.intent.guardServicePeers && !radio.intent.llwGeneration);
    assert(!memcmp(s.timingPeer,primaryOwner ? other : dst,6));
    assert(radio.intent.homePair.confirmedUS == first.lastDataRxUS);
    assert(!radio.intent.homePair.matches(other,co.peerGeneration,dst,channel,
                                          first.lastDataRxUS+MtkAwdl::sessionHomeYieldUS));
    assert(!radio.intent.homePair.matches(other,co.peerGeneration+1,dst,channel,nowUS));
    s.appliedHardwareMac ^= 4;
    assert(!submit());
    s.appliedHardwareMac = s.requestedMac;
    s.peerControlEnabled = false;
    assert(!submit());
    s.peerControlEnabled = true;
    co.concurrentWcid = false;
    assert(!submit());
    co.concurrentWcid = true;
    s.visiting = true;
    assert(!submit());
    s.visiting = false;
    s.urgentChannel = 44;
    s.urgentUntil = nowUS+10000;
    assert(!submit());
    s.urgentChannel = 0;
    s.servicePeers.bind(dst,true);
    assert(!submit() && radio.intent.llwGeneration);
    s.servicePeers.retireBinding();
    assert(submit());
    s.hear(2,channel,nowUS);
    s.observedPeers[2].address[1] = 9;
    burst(s.observedPeers[2],4,800);
    assert(!submit()); // Never guess between two competing candidates.
    s.observedPeers[2] = {};
    first.lastDataRxUS = 0;
    assert(!submit());
    co.peerLastDataAckUS = nowUS-1;
    assert(submit());
    co.peerChannel = 44;
    assert(!submit());
    co.peerChannel = channel;
    second.channel = 44;
    assert(!submit());
}

static void independentStations() {
    const uint8_t other[6] = {6,6,6,6,6,6};
    AirportItlwm radio;
    MtkAWDLInterface s;
    auto &co = radio.counts;
    co.dualWcid = co.peerWcidActive = co.second.active = true;
    co.second.channel = co.peerChannel = 157;
    co.second.bw = co.peerBw = 80;
    co.second.rxMask = co.peerBaRxActiveTidMask = 0x81;
    co.second.lastAckUS = co.peerLastDataAckUS = nowUS;
    memcpy(co.peerMac, other, 6);
    memcpy(co.second.mac, dst, 6);
    s.currentSessionPlan = MtkAwdl::buildSessionPlan(s.buildRadioProfile(),true,false,0,false);
    s.llwSequence = 4095;
    s.llwSecondSequence = 30;
    auto send = [&](const uint8_t *peer, int sequence) {
        s.enqueue();
        auto &p = s.dataFrames[s.dataHead];
        p.length = 62;
        p.lowLatency = true;
        ++s.llwQueued;
        memcpy(p.bytes, peer, 6);
        p.bytes[19] = p.bytes[59] = 8;
        p.bytes[20] = 17;
        p.bytes[22] = p.bytes[38] = 0xfd;
        p.bytes[54] = 10; p.bytes[56] = 11;
        s.dataActivity.note(peer,nowUS);
        s.serviceData(&radio,nowUS);
        assert(!s.dataQueued && !s.llwQueued && !s.llwSkipped);
        const auto *frame = radio.lastFrame.data();
        assert(!memcmp(frame+4,peer,6));
        if (sequence < 0) assert(frame[0] == 0x08);
        else assert(frame[0] == 0x88 && frame[24] == 7 &&
                    (ItlAWDL::read16(frame+22) >> 4) == sequence);
    };
    send(dst,30);
    send(other,4095);
    co.second.llwFallback = true;
    send(dst,-1);
    send(other,0);
    co.second.llwFallback = false;
    co.second.rxMask = 0;
    send(dst,-1);
    co.second.rxMask = 1;
    co.second.channel = 149;
    send(dst,-1);
    co.second.channel = 157;
    co.second.bw = 20;
    send(dst,-1);
    co.second.bw = 80;
    co.dualWcid = false;
    send(dst,-1);
    co.dualWcid = true;
    co.second.active = false;
    send(dst,-1);
    co.second.active = true;
    s.currentSessionPlan.policy.mode = MtkAwdl::SessionMode::OffChannelSession;
    send(dst,-1);
    send(other,1);
    s.currentSessionPlan.policy.mode = MtkAwdl::SessionMode::HomeSession;
    send(dst,31);
    assert(s.llwSecondTid7 == 2 && s.llwTid7 == 5);

    // Either WCID can own the radio schedule. The other station must
    // supply both halves of its own BA request window on this channel.
    for (bool timingSecond : {false, true}) {
        const auto *owner = timingSecond ? dst : other;
        const auto *target = timingSecond ? other : dst;
        auto &ack = timingSecond ? co.peerLastDataAckUS : co.second.lastAckUS;
        s.currentSessionPlan.hasOwner = true;
        memcpy(s.currentSessionPlan.ownerMac, owner, 6);
        s.bindTimingPeer(owner, nowUS);
        s.dataProbe.lastRxUS = nowUS;
        s.hear(0, 157, nowUS);
        memcpy(s.observedPeers[0].address, owner, 6);
        s.observedPeers[0].noteDataRx(nowUS);
        s.hear(1, 157, nowUS);
        auto &evidence = s.observedPeers[1];
        memcpy(evidence.address, target, 6);
        auto check = [&](bool eligible) {
            s.enqueue();
            memcpy(s.dataFrames[s.dataHead].bytes, target, 6);
            s.dataActivity.note(target, nowUS);
            s.serviceData(&radio, nowUS);
            assert(!s.dataQueued && radio.kinds.back() ==
                (eligible ? MtkAwdl::TxKind::DataBaEligible : MtkAwdl::TxKind::Data));
            assert(!memcmp(s.timingPeer, owner, 6) && s.currentSessionPlan.matchesOwner(owner));
        };
        co.concurrentWcid = true;
        check(false); // An Action frame and the owner's RX cannot authorize the target.
        evidence.noteDataRx(nowUS);
        check(true);
        co.concurrentWcid = false;
        check(false);
        co.concurrentWcid = true;
        evidence.channel = 149;
        check(false);
        evidence.channel = 157;
        evidence.lastDataRxUS = nowUS - 20001;
        check(false);
        evidence.lastDataRxUS = nowUS;
        ack = nowUS - 20001;
        check(false);
        ack = nowUS - 20000;
        check(true);
        ack = nowUS;
        s.currentSessionPlan.policy.mode = MtkAwdl::SessionMode::OffChannelSession;
        check(false);
        s.currentSessionPlan.policy.mode = MtkAwdl::SessionMode::HomeSession;
        co.second.active = false;
        check(false);
        co.second.active = true;
        s.servicePeers.bind(target, true);
        s.servicePeers.noteDelivery(target, 157, nowUS);
        send(target, timingSecond ? 2 : 32);
        assert(radio.kinds.back() == MtkAwdl::TxKind::Data);
        s.servicePeers.retireBinding();

        // A mixed batch can outlast the cached observation. It must not
        // lend that observation to the timing peer or extend its deadline.
        s.dataProbe.lastRxUS = 0;
        s.dataActivity.note(owner, nowUS);
        for (const auto *mac : {target, owner, target}) {
            s.enqueue();
            memcpy(s.dataFrames[(s.dataHead + s.dataQueued - 1) % s.dataCapacity].bytes, mac, 6);
        }
        const auto start = radio.kinds.size();
        radio.submitUS = 10001;
        s.serviceData(&radio, nowUS);
        assert(!s.dataQueued && radio.kinds.size() == start + 3);
        assert(radio.kinds[start] == MtkAwdl::TxKind::DataBaEligible);
        assert(radio.kinds[start + 1] == MtkAwdl::TxKind::Data);
        assert(radio.kinds[start + 2] == MtkAwdl::TxKind::Data);
        radio.submitUS = 0;
        co.second.lastAckUS = co.peerLastDataAckUS = nowUS;
    }

    // At 80 MHz the second station's BA window is 2 * 4. A larger
    // agreement on the timing peer must not let this packet bypass it.
    s.currentSessionPlan.hasOwner = true;
    memcpy(s.currentSessionPlan.ownerMac, other, 6);
    s.bindTimingPeer(other,nowUS);
    co.second.ba = co.peerBaState = MtkAwdl::PeerBaState::Active;
    co.peerBaWinSize = 64;
    co.peerBaAmsdu = true;
    co.second.window = 4;
    co.dataInFlight = 8;
    s.enqueue();
    s.serviceData(&radio,nowUS);
    assert(s.dataQueued == 1);
    co.dataInFlight = 7;
    s.serviceData(&radio,nowUS);
    assert(!s.dataQueued && radio.lastFrame[24] == 0);
    assert(!memcmp(s.timingPeer,other,6));

    // At fixed rates only the destination's HT/VHT rate permits aggregation.
    // The timing peer can be at the opposite end of the rate ladder.
    co.peerFixedBa = true;
    co.second.window = 64;
    co.dataInFlight = 16;
    co.txRateIdx = 11;
    s.enqueue();
    s.serviceData(&radio,nowUS);
    assert(s.dataQueued == 1);
    co.dataInFlight = 7;
    s.serviceData(&radio,nowUS);
    assert(!s.dataQueued);
    co.dataInFlight = 16;
    co.txRateIdx = 0;
    co.second.rateIdx = 11;
    s.enqueue();
    s.serviceData(&radio,nowUS);
    assert(!s.dataQueued);

    // Outside BA, the faster secondary can still use the 16-packet limit.
    co.second.ba = MtkAwdl::PeerBaState::Idle;
    s.enqueue();
    s.serviceData(&radio,nowUS);
    assert(s.dataQueued == 1);
    co.dataInFlight = 15;
    s.serviceData(&radio,nowUS);
    assert(!s.dataQueued);
    co.peerFixedBa = false;

    // A cached secondary must never be selected on an away visit.
    co.second.channel = radio.physical = 149;
    co.dataInFlight = 0;
    co.visitTxUntil = nowUS + 100000;
    s.currentSessionPlan.hasOwner = false;
    s.radioChanged(&radio);
    assert(s.visiting);
    send(dst,-1);
}

int main() {
    for (auto ch : {149,157}) {
        ordinaryHomePeers(ch,true);
        ordinaryHomePeers(ch,false);
        concurrentHomePeers(ch,1,true);
        concurrentHomePeers(ch,9,true);
        concurrentHomePeers(ch,9,false);
        concurrentHomePeers(ch,9,true,true);
        concurrentHomePeers(ch,9,false,true);
    }
    nowUS=20000000;
    independentStations();
    for (bool mixed : {false,true}) {
        AirportItlwm camera;
        MtkAWDLInterface stream;
        stream.llwMixed = mixed;
        camera.counts.peerWcidActive = true;
        camera.counts.peerChannel = 157;
        camera.counts.peerBaRxActiveTidMask = 1;
        memcpy(camera.counts.peerMac,dst,6);
        for (int i=0;i<12;++i) {
            camera.counts.peerLastDataAckUS = nowUS;
            stream.hear(0,157,nowUS);
            stream.bindTimingPeer(dst,nowUS);
            stream.enqueue();
            auto &p = stream.dataFrames[stream.dataHead];
            p.lowLatency = true;
            ++stream.llwQueued;
            p.length = 120;
            p.bytes[19] = p.bytes[59] = 66;
            p.bytes[20] = 17;
            p.bytes[22] = p.bytes[38] = 0xfd;
            p.bytes[54] = 10; p.bytes[56] = 11;
            stream.serviceData(&camera,nowUS);
            const auto &frame = camera.lastFrame;
            const bool apple = mixed && i >= 3 && i < 6;
            assert(camera.sent.size() == size_t(i + 1));
            assert(frame.size() == (apple ? 148u : 140u));
            assert(frame[0] == 0x88 && frame[24] == 7 && !memcmp(frame.data() + 4, dst, 6));
            assert(frame[32] == (apple ? 8 : 0x86));
            nowUS += 1000000;
        }
        assert(stream.llwApple==(mixed ? 3u : 0u) && stream.llwTid7==12);
        nowUS = 20000000;
    }
    {
        AirportItlwm camera;
        MtkAWDLInterface stream;
        stream.hear(0, 157, nowUS);
        stream.bindTimingPeer(dst, nowUS);
        stream.enqueue();
        stream.dataFrames[0].lowLatency = true;
        ++stream.llwQueued;
        stream.serviceData(&camera, nowUS);
        assert(camera.kinds.size() == 1 && camera.kinds[0] == MtkAwdl::TxKind::Data);
        assert(MtkAwdl::isLLWControl(stream.announcementFrame, 76));
        assert(stream.announcementSequence == 1 && !stream.llwQueued);
        camera.counts.peerWcidActive = true;
        camera.counts.peerChannel = 157;
        camera.counts.peerLastDataAckUS = nowUS;
        camera.counts.peerBaRxActiveTidMask = 1;
        memcpy(camera.counts.peerMac, dst, 6);
        stream.llwSequence = 4095;
        auto media = [&] {
            stream.enqueue();
            auto &p = stream.dataFrames[stream.dataHead];
            p.length = 62;
            p.lowLatency = true;
            ++stream.llwQueued;
            p.bytes[19] = 8; p.bytes[20] = 17;
            p.bytes[22] = p.bytes[38] = 0xfd;
            p.bytes[54] = 10; p.bytes[56] = 11; p.bytes[59] = 8;
        };
        for (int seq : {4095, 0}) {
            media();
            stream.serviceData(&camera, nowUS);
            auto f = stream.announcementFrame;
            assert(f[0] == 0x88 && f[24] == 7 && (ItlAWDL::read16(f+22) >> 4) == seq);
            assert(MtkAwdl::isLLWControl(f, 82) && camera.kinds.back() == MtkAwdl::TxKind::Data);
            assert(stream.announcementSequence == 1 && !stream.llwQueued);
        }
        media();
        stream.dataFrames[stream.dataHead].queuedUS -= 100000;
        stream.enqueue();
        stream.serviceData(&camera, nowUS);
        assert(!stream.dataQueued && !stream.llwQueued && camera.sent.size() == 4);
        assert(stream.announcementFrame[0] == 0x88 && stream.announcementFrame[24] == 0);
        assert(stream.announcementSequence == 2 && !MtkAwdl::isLLWData(stream.announcementFrame,86));
        media();
        assert(stream.llwAudit.stale==1 && stream.llwAudit.maxSkipUS==100000);
        for (int result : {kIOReturnBusy,kIOReturnNotReady,kIOReturnBadArgument}) {
            camera.result=result;
            stream.serviceData(&camera,nowUS);
        }
        assert(stream.llwAudit.busy==1 && stream.llwAudit.notReady==1);
        assert(stream.llwAudit.hal==1 && stream.llwSkipped==2 && !stream.llwQueued);
        camera.result=kIOReturnSuccess;
        media();
        stream.currentSessionPlan.hasOwner = true;
        stream.currentSessionPlan.ownerMac[0] = 8;
        stream.serviceData(&camera, nowUS);
        assert(!stream.dataQueued && !stream.llwQueued && camera.sent.size() == 4);
        assert(stream.llwAudit.owner==1 && stream.llwSkipped==3);
        media();
        stream.dataFrames[stream.dataHead].queuedUS -= 100000;
        stream.enqueue();
        stream.serviceData(&camera,nowUS);
        assert(stream.llwAudit.both==1 && stream.llwSkipped==4);
    }
    AirportItlwm radio;
    radio.counts.visitTxUntil = UINT64_MAX;
    radio.counts.visitsAvailable = true;
    MtkAWDLInterface iface;
    auto pump = [&] { iface.dataPumpPending = false; iface.serviceData(&radio, nowUS); };
    auto move = [&](uint8_t ch) { radio.physical = ch; iface.radioChanged(&radio); };
    iface.hear(0, 149, nowUS);
    iface.hear(1, 157, nowUS - 15000000);
    iface.enqueue(); pump(); pump();
    assert(iface.dataQueued == 1 && radio.sent.empty() && iface.visitRequests == 1);
    assert(iface.offchanTxHeld == 1 && iface.urgentChannel == 149);
    move(0); assert(!iface.dataPumpPending);
    iface.dataProbe.lastTxUS = nowUS;
    move(149); assert(iface.dataPumpPending && iface.pump.delay == 1);
    pump();
    assert(!iface.dataQueued && radio.sent.back() == 149 && iface.offchanTxFlushed == 1);
    nowUS += ItlAWDL::PeerDataProbe::intervalUS;
    iface.hear(1, 157, nowUS);
    move(157); iface.enqueue(); pump();
    assert(!iface.dataQueued && radio.sent.back() == 157 && iface.offchanTxHeld == 1);
    iface.hear(0, 149, nowUS - 15000000);
    move(149); iface.enqueue(); pump();
    assert(iface.dataQueued == 1 && iface.offchanTxHeld == 2 && !iface.urgentChannel);
    move(157); assert(iface.dataPumpPending); pump();
    assert(!iface.dataQueued && radio.sent.back() == 157 && iface.offchanTxFlushed == 2);
    iface.hear(0, 149, nowUS);
    iface.hear(1, 157, nowUS - 15000000);
    iface.enqueue(); pump(); nowUS += 799999; pump();
    assert(iface.dataQueued == 1);
    ++nowUS; pump(); assert(!iface.dataQueued && radio.sent.back() == 157);
    iface.enqueue(); pump(); assert(iface.dataQueued == 1);
    radio.counts.visitsAvailable = false; nowUS += 20000; pump();
    assert(!iface.dataQueued && iface.offchanTxFlushed == 2);
    // Freshly queued away traffic can fill the non-aggregated window without a probe tick.
    radio.counts.visitsAvailable = true;
    radio.counts.peerWcidActive = true;
    radio.counts.peerBaState = MtkAwdl::PeerBaState::Active;
    radio.counts.peerBw = 80;
    memcpy(radio.counts.peerMac, dst, 6);
    move(149);
    for (int rate : {0, 6, 10}) {
        const unsigned limit = rate >= 6 ? 16 : 8;
        radio.counts.txRateIdx = rate;
        radio.counts.dataInFlight = 0;
        iface.dataProbe.lastTxUS = nowUS;
        const auto before = radio.sent.size();
        for (unsigned i = 0; i <= limit; ++i) iface.enqueue();
        pump();
        assert(radio.sent.size() == before + limit && iface.dataQueued == 1);
        radio.counts.dataInFlight = limit;
        pump(); assert(iface.dataQueued == 1);
        --radio.counts.dataInFlight;
        pump(); assert(!iface.dataQueued);
    }
    // The first submission crosses the cutoff. Keep its successor queued across the return.
    radio.counts.dataInFlight = 0;
    radio.submitUS = 1;
    radio.counts.visitTxUntil = nowUS + 1;
    const auto sent = radio.sent.size();
    const auto flushes = radio.flushes;
    iface.enqueue(); iface.enqueue(); pump();
    assert(nowUS == radio.counts.visitTxUntil && radio.sent.size() == sent + 1);
    assert(iface.dataQueued == 1 && radio.flushes == flushes + 1);
    pump(); ++nowUS; pump(); move(0); pump(); move(157); pump();
    assert(iface.dataQueued == 1 && radio.sent.size() == sent + 1);
    move(149); radio.counts.visitTxUntil = nowUS + 100000; pump();
    assert(!iface.dataQueued && radio.sent.size() == sent + 2 && radio.sent.back() == 149);
    iface.hear(0, 6, nowUS);
    assert(!MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 157, false, nowUS));
    assert(MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 157, true, nowUS) == 6);
    // Fresh home-channel evidence wins over a temporary away visit on 149.
    iface.hear(0, 149, nowUS);
    iface.hear(1, 157, nowUS - 500000);
    assert(MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 149, false, nowUS) == 157);
    // Once home evidence ages past sessionHomeStickyUS (5 s), away channel takes over.
    iface.hear(1, 157, nowUS - MtkAwdl::sessionHomeStickyUS);
    assert(MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 149, false, nowUS) == 149);
    // Even without recent home frames, a peer whose fresh 149 schedule advertises home 157 routes to 157.
    iface.observedPeers[0].lastScheduleUS = nowUS;
    iface.observedPeers[0].sync.channels[0] = 157;
    assert(MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 149, false, nowUS) == 157);
    // On a DFS/disallowed home channel (homeAllowed=false), the same peer routes to social 149.
    assert(MtkAwdl::peerTxChannel(iface.observedPeers, dst, 157, 149, false, nowUS, false) == 149);
    iface.observedPeers[0].lastScheduleUS = 0;
    iface.observedPeers[0].sync = {};
    iface.hear(1, 157, nowUS - 15000000);

    // Off-channel WCID 14 installed on channel 149 uses QoS + BA window (48, or 16 near visitTxUntil).
    radio.allowAwayQos = true;
    radio.submitUS = 0;
    radio.counts.peerWcidActive = true;
    radio.counts.peerChannel = 149;
    radio.counts.peerBw = 20;
    radio.counts.peerBaWinSize = 64;
    radio.counts.peerBaState = MtkAwdl::PeerBaState::Idle;
    radio.counts.peerLastDataAckUS = nowUS;
    radio.counts.visitTxUntil = nowUS + 80000;
    iface.hear(0, 149, nowUS);
    move(149);
    radio.kinds.clear();
    iface.enqueue();
    pump();
    assert(!iface.dataQueued && radio.kinds.size() == 1 &&
           radio.kinds.back() == MtkAwdl::TxKind::DataBaEligible);

    radio.counts.peerBaState = MtkAwdl::PeerBaState::Active;
    radio.counts.dataInFlight = 0;
    const auto beforeBa = radio.sent.size();
    for (unsigned i = 0; i < 50; ++i) iface.enqueue();
    pump();
    assert(radio.sent.size() == beforeBa + 48 && iface.dataQueued == 2);
    // Taper in-flight limit to 16 in the final 10 ms before visitTxUntil.
    iface.dataQueued = 0;
    radio.counts.visitTxUntil = nowUS + 8000;
    const auto beforeTaper = radio.sent.size();
    for (unsigned i = 0; i < 20; ++i) iface.enqueue();
    pump();
    assert(radio.sent.size() == beforeTaper + 16 && iface.dataQueued == 4);

    // On 2.4 GHz home (ch 1), IPv6 multicast (33:33:...) must be held for observed 5 GHz social
    // peer (ch 149) with urgentChannel=149 so mDNS/NDP resolves instead of failing with NWError -65553.
    iface.dataQueued = 0;
    iface.urgentChannel = 0;
    iface.urgentUntil = 0;
    iface.infraChannel = 1;
    radio.physical = 1;
    iface.refreshChannel(&radio);
    radio.allowAwayQos = false;
    radio.counts.peerWcidActive = false;
    radio.counts.dataInFlight = 0;
    radio.counts.visitTxUntil = nowUS + 80000;
    iface.hear(0, 149, nowUS);
    iface.observedPeers[1] = {};
    {
        auto &m = iface.dataFrames[(iface.dataHead + iface.dataQueued++) % MtkAWDLInterface::dataCapacity];
        m = {}; m.length = 58; m.queuedUS = nowUS;
        m.bytes[0] = 0x33; m.bytes[1] = 0x33; m.bytes[2] = 0x00; m.bytes[3] = 0x00; m.bytes[4] = 0x00; m.bytes[5] = 0xfb;
        memcpy(m.bytes + 6, &iface.requestedMac, 6);
        m.bytes[12] = 0x86; m.bytes[13] = 0xdd;
        auto ip = m.bytes + 14;
        ip[0] = 0x60; ip[5] = 4; ip[6] = 58; ip[7] = 255;
        ip[8] = 0xfe; ip[9] = 0x80; ip[24] = 0xff; ip[25] = 0x02; ip[40] = 128;
    }
    const auto visBeforeMcast = iface.visitRequests;
    const auto sentBeforeMcast = radio.sent.size();
    pump();
    assert(iface.dataQueued == 1 && radio.sent.size() == sentBeforeMcast);
    assert(iface.urgentChannel == 149 && iface.visitRequests == visBeforeMcast + 1);
    // When radio enters 149, multicast flushes cleanly on 149.
    move(149);
    pump();
    assert(!iface.dataQueued && radio.sent.size() == sentBeforeMcast + 1 &&
           radio.sent.back() == 149 && radio.kinds.back() == MtkAwdl::TxKind::GroupData);

    // On non-social 5 GHz home (157) in Discovery:
    // 1) mDNS multicast alternates between home (157, odd) and social 149 (even) so both same-AP and cross-AP peers see us.
    // 2) Solicited-Node NS (33:33:ff:XX:YY:ZZ) immediately refreshes stale peer into dataActivity + nextNdpSyncUS=0.
    iface.infraChannel = 157;
    radio.physical = 157;
    iface.refreshChannel(&radio);
    iface.currentSessionPlan = {};
    iface.offchanMdnsToggle = 0;
    iface.urgentChannel = 0;
    iface.urgentUntil = 0;
    iface.dataQueued = 0;
    auto pushMcast = [&](uint8_t b2, uint8_t b3, uint8_t b4, uint8_t b5) {
        auto &m = iface.dataFrames[(iface.dataHead + iface.dataQueued++) % MtkAWDLInterface::dataCapacity];
        m = {}; m.length = 58; m.queuedUS = nowUS;
        m.bytes[0] = 0x33; m.bytes[1] = 0x33; m.bytes[2] = b2; m.bytes[3] = b3; m.bytes[4] = b4; m.bytes[5] = b5;
        memcpy(m.bytes + 6, &iface.requestedMac, 6);
        m.bytes[12] = 0x86; m.bytes[13] = 0xdd;
        auto ip = m.bytes + 14;
        ip[0] = 0x60; ip[5] = 4; ip[6] = 58; ip[7] = 255;
        ip[8] = 0xfe; ip[9] = 0x80; ip[24] = 0xff; ip[25] = 0x02; ip[40] = 128;
    };
    nowUS += ItlAWDL::PeerDataProbe::intervalUS;
    const auto sentBefore5gMdns = radio.sent.size();
    pushMcast(0x00, 0x00, 0x00, 0xfb);
    pump(); // 1st mDNS (odd) -> sent immediately on 157
    assert(!iface.dataQueued && radio.sent.size() == sentBefore5gMdns + 1 && radio.sent.back() == 157);
    pushMcast(0x00, 0x00, 0x00, 0xfb);
    pump(); // 2nd mDNS (even) -> held for 149 with urgentChannel=149
    assert(iface.dataQueued == 1 && iface.urgentChannel == 149);
    move(149); pump();
    assert(!iface.dataQueued && radio.sent.back() == 149);
    // Solicited-Node NS matching stale peer dst (last 3 bytes 4,5,6) immediately revives NDP sync!
    move(157);
    iface.hear(0, 149, nowUS - 200000000ULL); // stale (200s old)
    iface.dataActivity = {};
    iface.nextNdpSyncUS = 999999;
    pushMcast(0xff, dst[3], dst[4], dst[5]);
    pump();
    assert(iface.nextNdpSyncUS == 0 && iface.dataActivity.recent(dst, nowUS));

    // Flushing a held unicast packet on ch 149 keeps heldVisit alive for a 300 ms handoff bridge
    // so serviceVisitPlan() does not flap AWAY -> DISC -> AWAY in the ~4 ms before TX_FREE awayAck.
    iface.dataQueued = 0;
    iface.urgentChannel = 0;
    iface.urgentUntil = 0;
    iface.heldVisit = {};
    iface.observedPeers[0] = {};
    iface.observedPeers[1] = {};
    radio.allowAwayQos = false;
    radio.counts.peerWcidActive = false;
    radio.counts.dataInFlight = 0;
    radio.counts.visitTxUntil = UINT64_MAX;
    move(157);
    iface.hear(0, 149, nowUS);
    iface.observedPeers[0].lastScheduleUS = nowUS;
    iface.observedPeers[0].sync.awPeriodTU = 16;
    iface.observedPeers[0].sync.channels[2] = 149;
    iface.observedPeers[0].sync.opClasses[2] = 128;
    iface.enqueue();
    pump();
    assert(iface.dataQueued == 1 && iface.urgentChannel == 149);
    memcpy(iface.heldVisit.address, dst, 6);
    iface.heldVisit.channel = 149;
    iface.heldVisit.timeUS = nowUS;
    nowUS += 50000;
    move(149);
    pump();
    assert(!iface.dataQueued && radio.sent.back() == 149);
    // 4 ms after flush (before awayAck arrives): activeVisitPeer must still stay on 149.
    const auto bridgeStart = nowUS;
    assert(iface.heldVisit.matches(dst, 149));
    auto bridgedPeer = MtkAwdl::activeVisitPeer(
        iface.observedPeers, iface.buildRadioProfile(), MtkAwdl::VisitTraffic{},
        iface.heldVisit, bridgeStart + 4000);
    assert(bridgedPeer.mask != 0 && bridgedPeer.channel == 149);
    // 299 ms after flush: still bridged; 300 ms after flush without ACK: cleanly expired.
    bridgedPeer = MtkAwdl::activeVisitPeer(
        iface.observedPeers, iface.buildRadioProfile(), MtkAwdl::VisitTraffic{},
        iface.heldVisit, bridgeStart + 299999);
    assert(bridgedPeer.mask != 0 && bridgedPeer.channel == 149);
    bridgedPeer = MtkAwdl::activeVisitPeer(
        iface.observedPeers, iface.buildRadioProfile(), MtkAwdl::VisitTraffic{},
        iface.heldVisit, bridgeStart + 300000);
    assert(bridgedPeer.mask == 0);
    // If the peer moves back to home (157) while bridged, unholding on home clears heldVisit immediately.
    nowUS = bridgeStart + 10000;
    move(157);
    iface.hear(1, 157, nowUS);
    iface.enqueue();
    pump();
    assert(!iface.dataQueued && radio.sent.back() == 157 && iface.heldVisit.timeUS == 0);

    // Non-owner home packet must NOT spin-block in serviceData() when timingPeer is locked to another owner.
    const uint8_t otherOwner[6] = {0x02, 9, 9, 9, 9, 9};
    iface.currentSessionPlan = MtkAwdl::buildSessionPlan(
        iface.buildRadioProfile(), true, false, 0, false, 80, nullptr, otherOwner);
    assert(iface.currentSessionPlan.hasOwner);
    memcpy(iface.timingPeer, otherOwner, 6);
    iface.dataActivity.note(dst, nowUS);
    iface.enqueue();
    pump();
    assert(!iface.dataQueued && radio.sent.back() == 157);
    assert(memcmp(iface.timingPeer, otherOwner, 6) == 0);

    // Early away-channel arrival (visitTxNotBefore > now) holds TX without dropping frames,
    // schedules dataPump for the remaining wait, releases on boundary or early peer RX,
    // and channelChanged resets any pending long wait back to 1 us.
    iface.currentSessionPlan = {};
    iface.dataQueued = 0;
    iface.observedPeers[0] = {};
    iface.observedPeers[1] = {};
    iface.hear(0, 149, nowUS);
    radio.allowAwayQos = true;
    radio.counts.peerWcidActive = true;
    radio.counts.peerChannel = 149;
    radio.counts.peerBaState = MtkAwdl::PeerBaState::Active;
    radio.counts.peerBaWinSize = 64;
    radio.counts.peerBw = 80;
    memcpy(radio.counts.peerMac, dst, 6);
    radio.counts.dataInFlight = 0;
    radio.counts.visitTxUntil = nowUS + 200000;
    radio.counts.visitTxNotBefore = nowUS + 12000;
    move(149);
    const auto sentBeforeEarlyHold = radio.sent.size();
    iface.enqueue();
    pump();
    assert(iface.dataQueued == 1 && radio.sent.size() == sentBeforeEarlyHold);
    assert(iface.dataPumpPending && iface.pump.delay == 12000);
    nowUS += 11999;
    pump();
    assert(iface.dataQueued == 1 && radio.sent.size() == sentBeforeEarlyHold);
    assert(iface.dataPumpPending && iface.pump.delay == 100);
    ++nowUS;
    pump();
    assert(!iface.dataQueued && radio.sent.size() == sentBeforeEarlyHold + 1 && radio.sent.back() == 149);
    // Early peer RX clears visitTxNotBefore and releases queued TX immediately.
    radio.counts.visitTxNotBefore = nowUS + 12000;
    iface.enqueue();
    pump();
    assert(iface.dataQueued == 1 && iface.dataPumpPending && iface.pump.delay == 12000);
    // Returning home while dataPumpPending holds a 12 ms delay resets timer to 1 us.
    move(157);
    assert(iface.dataPumpPending && iface.pump.delay == 1);
    move(149);
    radio.counts.visitTxNotBefore = 0;
    pump();
    assert(!iface.dataQueued && radio.sent.back() == 149);
}
