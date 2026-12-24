#include <algorithm>
#include <cassert>
#include <vector>
#include <HAL/MtkAwdlAnnouncement.hpp>
#include <HAL/MtkAwdlTxScheduler.hpp>
#include <HAL/MtkLLWTxAudit.hpp>
#include <HAL/MtkAwdlServicePeers.hpp>
#include <HAL/MtkAwdlUnicastMI.hpp>
#include <HAL/Awdl/AWDLPeerSchedule.hpp>
#include <HAL/Awdl/AWDLVisitPlan.hpp>

using std::min;
enum { kIOReturnSuccess, kIOReturnBusy, kIOReturnNotReady, kIOReturnBadArgument, kIOReturnIOError };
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
    uint8_t busyDst = 0;
    bool busyOrdinaryOnly = false;
    unsigned busyCalls = 0;
    std::vector<uint8_t> sent, lastFrame, tids;
    std::vector<MtkAwdl::TxKind> kinds;
    bool readAwdlAnnouncementCompletions(MtkAwdl::AnnouncementCompletions &out) { out = counts; return true; }
    int transmitAwdlAnnouncement(const uint8_t *frame, size_t length, MtkAwdl::TxKind kind, uint8_t channel, bool ring,
                                 const MtkAwdl::PeerTxGrant *grant = nullptr) {
        if (grant) {
            assert(frame[0] == 8 && kind == MtkAwdl::TxKind::Data && channel == grant->channel);
            assert(!memcmp(frame + 4, grant->destination, 6) && nowUS < grant->untilUS);
            assert(grant->visit == counts.visitId && grant->binding == counts.serviceGeneration);
            if (grant->ownerGeneration) {
                assert(grant->ownerGeneration == counts.resident14.generation && ring);
                assert(!memcmp(grant->destination, counts.residentPrimaryMac, 6));
                assert(MtkAwdl::isOwnerTcpAck(frame, length) && !MtkAwdl::isLLWData(frame, length));
            }
            if (length >= 100 && frame[46] == 6) assert(ring);
        }
        if (physical == 149 && !allowAwayQos) assert(frame[0] == 0x08 && (kind == MtkAwdl::TxKind::Data || kind == MtkAwdl::TxKind::GroupData));
        if (physical == 149 && allowAwayQos && !grant) assert(frame[0] == 0x88);
        assert(channel == physical);
        if (busyDst && frame[4] == busyDst && (!busyOrdinaryOnly || frame[24] != 7)) {
            ++busyCalls;
            return kIOReturnBusy;
        }
        if (result != kIOReturnSuccess) return result;
        tids.push_back(frame[0] == 0x88 ? frame[24] : 0xff);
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
        MtkAwdl::TxLinks links;
        bool lowLatency;
        uint16_t length;
        uint8_t bytes[120], heldForChannel;
        uint64_t queuedUS;
        uint32_t serviceGeneration;
    };
    enum { dataCapacity = 64, llwCapacity = 32, dataDoneCapacity = 4, kDataResumeLateUS = 4000 };
    Packet storage[dataCapacity + llwCapacity]{}, *dataFrames = storage;
    using DataQueue = MtkAwdl::TxQueue<dataCapacity + llwCapacity>;
    DataQueue txQueue;
    MtkAwdl::HomeTxScheduler homeTx;
    MtkAwdl::CrossBandStats crossTx;
    #include "capacity.inc"
    unsigned dataDoneCount{}, dataAckQueued{}, offchanTxHeld{}, offchanTxFlushed{};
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
    MtkAwdl::UnicastMI unicastMI;
    unsigned llwSharedTx{}, llwRetired{}, llwAwayTx{};
    void detachLLW();
    void clearLLWTraffic();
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
    char soloStatus[512]{};
    void setProperty(const char *key, const char *value) {
        if (!strcmp(key, "MtkAwdlSoloWindow"))
            snprintf(soloStatus, sizeof(soloStatus), "%s", value);
    }
    void publishHomeTx(const MtkAwdl::AnnouncementCompletions &);
    void refreshChannel(AirportItlwm *c) { activeChannel = c->physical; visiting = activeChannel != infraChannel; }
    void serviceVisitPlan(AirportItlwm *) { ++visitRequests; }
    void serviceData(AirportItlwm *, uint64_t);
    void scheduleDataPump(bool = false);
    void wakeForPeerReply(const uint8_t *, uint32_t);
    void radioChanged(AirportItlwm *);
    void hear(unsigned i, uint8_t ch, uint64_t at) {
        observedPeers[i] = {{},ch,1,at,0,0,{}};
        memcpy(observedPeers[i].address, dst, 6);
    }
    Packet &allocate() {
        auto *p = txQueue.append(dataFrames);
        assert(p);
        auto links = p->links;
        *p = {};
        p->links = links;
        return *p;
    }
    void enqueue() {
        auto &p = allocate();
        p.length = 58; p.queuedUS = nowUS;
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

static void prepareMedia(IOSkywalkPacket &packet) {
    auto *eth = packet.bytes;
    memcpy(eth, dst, 6);
    eth[12] = 0x86; eth[13] = 0xdd; eth[14] = 0x60; eth[19] = eth[59] = 66;
    eth[20] = 17; eth[21] = 64; eth[22] = eth[38] = 0xfd; eth[54] = 10; eth[56] = 11;
}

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
    prepareMedia(packet);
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
        assert(!s.txQueue.count && radio.sent.size()==i+1);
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
    assert(!s.txQueue.count && s.llwAudit.owner==1 && radio.sent.size()==600);
    s.visiting=false;
    // Retiring and re-enabling the same MAC must not revive a queued frame.
    submit();
    s.servicePeers.bind(dst,false);
    s.servicePeers.bind(dst,true);
    s.currentSessionPlan = {};
    s.serviceData(&radio,nowUS);
    assert(s.llwRetired==1 && !s.txQueue.count && radio.sent.size()==600);
    s.currentSessionPlan.hasOwner=true;
    memcpy(s.currentSessionPlan.ownerMac,other,6);
    s.currentSessionPlan.policy.mode=MtkAwdl::SessionMode::OffChannelSession;
    s.servicePeers.noteDelivery(dst,channel,nowUS);
    submit();
    assert(llw.rejects.owner==1 && !s.txQueue.count);

    // Companion removal must leave independent AWDL registrations and the
    // remaining packet order intact when storage is reused.
    auto &peers = s.servicePeers;
    peers.traffic(dst,"audio",5,true);
    peers.traffic(other,"input",5,true);
    peers.noteDelivery(other,channel,nowUS);
    const auto oldBinding = peers.generation(dst);
    const auto control = peers.generation(other);
    s.enqueue();
    s.enqueue();
    s.dataFrames[s.txQueue.tail].lowLatency = true;
    ++s.llwQueued;
    s.enqueue();
    memcpy(s.dataFrames[s.txQueue.tail].bytes,other,6);
    s.detachLLW();
    assert(!s.llwQueued && s.txQueue.count == 2 && s.llwAudit.detached == 1);
    assert(!memcmp(s.dataFrames[s.txQueue.head].bytes,dst,6));
    assert(!memcmp(s.dataFrames[s.txQueue.tail].bytes,other,6));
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
        auto &p = s.dataFrames[s.txQueue.head];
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
        assert(!s.txQueue.count && !s.llwQueued && !s.llwSkipped);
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
            memcpy(s.dataFrames[s.txQueue.head].bytes, target, 6);
            s.dataActivity.note(target, nowUS);
            s.serviceData(&radio, nowUS);
            assert(!s.txQueue.count && radio.kinds.back() ==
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
            memcpy(s.dataFrames[s.txQueue.tail].bytes, mac, 6);
        }
        const auto start = radio.kinds.size();
        radio.submitUS = 10001;
        s.serviceData(&radio, nowUS);
        assert(!s.txQueue.count && radio.kinds.size() == start + 3);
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
    assert(s.txQueue.count == 1);
    co.dataInFlight = 7;
    s.serviceData(&radio,nowUS);
    assert(!s.txQueue.count && radio.lastFrame[24] == 0);
    assert(!memcmp(s.timingPeer,other,6));

    // At fixed rates only the destination's HT/VHT rate permits aggregation.
    // The timing peer can be at the opposite end of the rate ladder.
    co.peerFixedBa = true;
    co.second.window = 64;
    co.dataInFlight = 16;
    co.txRateIdx = 11;
    s.enqueue();
    s.serviceData(&radio,nowUS);
    assert(s.txQueue.count == 1);
    co.dataInFlight = 7;
    s.serviceData(&radio,nowUS);
    assert(!s.txQueue.count);
    co.dataInFlight = 16;
    co.txRateIdx = 0;
    co.second.rateIdx = 11;
    s.enqueue();
    s.serviceData(&radio,nowUS);
    assert(!s.txQueue.count);

    // Outside BA, the faster secondary can still use the 16-packet limit.
    co.second.ba = MtkAwdl::PeerBaState::Idle;
    s.enqueue();
    s.serviceData(&radio,nowUS);
    assert(s.txQueue.count == 1);
    co.dataInFlight = 15;
    s.serviceData(&radio,nowUS);
    assert(!s.txQueue.count);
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

static void scheduledHomePeers() {
    const uint8_t other[] = {6,6,6,6,6,6};
    MtkAWDLInterface s;
    AirportItlwm radio;
    auto &co = radio.counts;
    s.homeTx.enabled = true;
    co.concurrentWcid = co.dualWcid = co.peerWcidActive = co.second.active = true;
    co.peerChannel = co.second.channel = 157;
    co.peerBw = co.second.bw = 80;
    co.peerBaState = co.second.ba = MtkAwdl::PeerBaState::Active;
    co.peerBaWinSize = co.second.window = 64;
    co.txRateIdx = co.second.rateIdx = 11;
    co.peerGeneration = co.second.generation = 1;
    memcpy(co.peerMac, dst, 6);
    memcpy(co.second.mac, other, 6);
    s.currentSessionPlan = MtkAwdl::buildSessionPlan(s.buildRadioProfile(),true,false,0,false);
    s.currentSessionPlan.hasOwner = true;
    memcpy(s.currentSessionPlan.ownerMac, dst, 6);
    s.bindTimingPeer(dst,nowUS);
    const auto queue = [&](const uint8_t *peer) {
        s.enqueue();
        memcpy(s.dataFrames[s.txQueue.tail].bytes, peer, 6);
    };
    const auto pump = [&] {
        co.peerLastDataAckUS = co.second.lastAckUS = nowUS;
        s.serviceData(&radio, nowUS);
    };
    const auto warm = [&](unsigned i, unsigned awaySlot) {
        auto &clock = s.homeTx.clocks[i];
        ItlAWDL::PeerSyncInfo sync{};
        sync.awPeriodTU = 16;
        memset(sync.channels, 157, 16);
        sync.channels[awaySlot] = 6;
        for (unsigned tu = 1; tu <= 10; ++tu) {
            sync.downCounterTU = 64 - tu;
            assert(clock.note(clock.mac, sync, nowUS - 65536 + tu * 1024, 157));
        }
        assert(clock.evidence.reliable());
    };

    // A BA handshake can stall one station. Retry neither its frame nor
    // its debit until a later pump, and still ring the other doorbell.
    co.visitsAvailable = true;
    radio.busyDst = dst[0];
    queue(dst); queue(other);
    pump();
    assert(s.homeTx.active && s.txQueue.count == 1 && radio.sent.size() == 1);
    assert(radio.lastFrame[4] == other[0] && s.homeTx.stats[1].bypass == 1);
    assert(radio.busyCalls == 1 && radio.flushes == 1 && s.homeTx.stats[0].busy == 1);
    radio.busyDst = 0;
    pump();
    assert(!s.txQueue.count && radio.lastFrame[4] == dst[0]);

    // Unknown clocks have independent four-frame probe limits. Only
    // the sender of a fresh RX can refill before the two-ms deadline.
    co.peerLastDataAckUS = co.second.lastAckUS = 0;
    for (unsigned i = 0; i < 5; ++i) { queue(dst); queue(other); }
    s.serviceData(&radio, nowUS);
    assert(s.txQueue.peers[0].ordinary.depth == 1 && s.txQueue.peers[1].ordinary.depth == 1);
    nowUS += 1000;
    assert(s.homeTx.clocks[0].noteRx(dst, nowUS, 157));
    s.serviceData(&radio, nowUS);
    assert(s.txQueue.count == 1 && radio.lastFrame[4] == dst[0]);
    nowUS += 999;
    s.serviceData(&radio, nowUS);
    assert(s.txQueue.count == 1);
    ++nowUS;
    s.serviceData(&radio, nowUS);
    assert(!s.txQueue.count && radio.lastFrame[4] == other[0]);

    // The global radio owner remains pinned while its own peer leaves.
    warm(0, 1); warm(1, 2);
    nowUS += 2000;
    queue(dst); queue(other);
    pump();
    assert(s.txQueue.count == 1 && s.homeTx.clocks[0].pause.paused);
    assert(s.homeTx.allPaused(s.txQueue));
    assert(radio.lastFrame[4] == other[0] && !memcmp(s.timingPeer, dst, 6));
    nowUS += 65536;
    queue(other);
    pump();
    assert(s.txQueue.count == 1 && s.homeTx.clocks[1].pause.paused);
    assert(!s.homeTx.clocks[0].pause.paused && radio.lastFrame[4] == dst[0]);
    ++co.second.generation;
    s.publishHomeTx(co);
    pump();
    assert(!s.txQueue.count && radio.lastFrame[4] == other[0]);
    assert(!s.homeTx.clocks[1].pause.paused && !s.homeTx.clocks[1].evidence.samples);
    assert(s.homeTx.clocks[0].evidence.reliable());

    // An empty peer cannot spend its pause timeout while only the
    // other station is transmitting. A later away slot still blocks it.
    nowUS += 15 * 65536;
    queue(other);
    pump();
    assert(!s.txQueue.count && !s.homeTx.clocks[0].pause.paused);
    nowUS += 16 * 65536;
    // Refresh the anchor to keep the peer clock within its validity interval.
    auto &clock = s.homeTx.clocks[0];
    clock.schedule.heardUS = nowUS;
    queue(dst);
    pump();
    assert(s.txQueue.count == 1 && clock.pause.paused && !clock.pause.forcedResumes);
    nowUS += 65536;
    pump();
    assert(!s.txQueue.count);

    // Independent BA limits still share drain time. At 2.2 ms before
    // the same boundary, 60 + 60 fast frames need more than the guard.
    ++co.peerGeneration;
    s.publishHomeTx(co);
    warm(0, 2); warm(1, 2);
    nowUS += 65536 - 2200;
    co.dataInFlight = 120;
    co.peerDataInFlight = co.second.inFlight = 60;
    queue(dst); queue(other);
    pump();
    assert(s.txQueue.count == 2 && s.homeTx.clocks[0].pause.paused && s.homeTx.clocks[1].pause.paused);
    assert(s.homeTx.allPaused(s.txQueue));
    co.dataInFlight = co.peerDataInFlight = co.second.inFlight = 0;
    nowUS += 70000;
    pump();
    assert(!s.txQueue.count);

    // A non-aggregating station must not price a fast peer's 120 frames
    // at its own rate and miss the entire remaining home window.
    co.peerDataInFlight = co.dataInFlight = 120;
    co.second.ba = MtkAwdl::PeerBaState::Idle;
    co.second.rateIdx = 0;
    ++co.second.generation;
    s.publishHomeTx(co);
    warm(1, 2);
    queue(other);
    pump();
    assert(!s.txQueue.count && radio.lastFrame[4] == other[0]);
    co.second.ba = MtkAwdl::PeerBaState::Active;
    co.second.rateIdx = 11;
    co.dataInFlight = co.peerDataInFlight = 0;

    // A full short BA agreement must not consume the other station's
    // allowance. The shared radio cap still applies across both.
    co.second.window = 4;
    co.dataInFlight = co.second.inFlight = 8;
    queue(other); queue(dst);
    pump();
    assert(s.txQueue.count == 1 && radio.lastFrame[4] == dst[0]);
    co.second.inFlight = 0;
    co.dataInFlight = co.peerDataInFlight = 128;
    pump();
    assert(s.txQueue.count == 1);
    --co.dataInFlight; --co.peerDataInFlight;
    pump();
    assert(!s.txQueue.count && radio.lastFrame[4] == other[0]);
    co.second.window = 64;
    co.dataInFlight = co.peerDataInFlight = 0;

    // Media can enter a full ordinary queue. Its station stops refilling
    // TID 0 until there is room for the more restrictive TID 7 send.
    MtkLLWInterface llw;
    llw.parent = &s;
    IOSkywalkPacket packet, *ptr = &packet;
    prepareMedia(packet);
    s.servicePeers.bind(dst,true);
    auto media = [&] { assert(llw.submit(&llw,nullptr,&ptr,1,nullptr)==1); };
    for (unsigned i=0; i<s.llwCapacity; ++i) media();
    assert(s.llwQueued == s.llwCapacity && !llw.txDrop);
    media();
    assert(llw.txDrop == 1 && llw.rejects.full == 1);
    for (unsigned n=1; n<s.dataCapacity; ++n) queue(dst);
    assert(s.hasDataRoom());
    queue(dst);
    assert(!s.hasDataRoom() && s.txQueue.count == s.dataCapacity + s.llwCapacity);
    s.detachLLW();
    assert(!s.hasDataRoom() && !s.llwQueued && s.txQueue.count == s.dataCapacity);
    pump();
    assert(!s.txQueue.count && s.hasDataRoom());
    s.servicePeers.bind(dst,true);
    for (unsigned n=1; n<s.dataCapacity; ++n) queue(dst);
    queue(other);
    media();
    assert(s.txQueue.count == s.dataCapacity + 1 && llw.txDrop == 1);
    co.dataInFlight = co.peerDataInFlight = 64;
    pump();
    assert(s.llwQueued == 1 && s.txQueue.count == s.dataCapacity);
    assert(radio.lastFrame[4] == other[0]);
    co.dataInFlight = co.peerDataInFlight = 0;
    const auto start = radio.sent.size();
    pump();
    assert(!s.llwQueued && !s.txQueue.count && radio.tids[start] == 7);
    assert(s.homeTx.stats[0].media == 1 && radio.tids[start+1] == 0);

    // TID 0 can be busy even after the bounded media burst when only
    // ordinary BA setup is pending. Allow one further media submission.
    queue(dst);
    for (unsigned i = 0; i < 5; ++i) media();
    radio.busyDst = dst[0];
    radio.busyOrdinaryOnly = true;
    const auto beforeBusy = radio.busyCalls;
    pump();
    assert(!s.llwQueued && s.txQueue.count == 1 && radio.busyCalls == beforeBusy + 1);
    assert(s.homeTx.stats[0].media == 6);
    radio.busyDst = 0;
    radio.busyOrdinaryOnly = false;
    pump();
    assert(!s.txQueue.count);

    // Non-head LLW frames must still pass retirement checks after a rebind.
    queue(other); media();
    s.servicePeers.bind(dst,false);
    s.servicePeers.bind(dst,true);
    pump();
    assert(!s.txQueue.count && !s.llwQueued && s.llwRetired == 1);
    assert(radio.lastFrame[4] == other[0]);

    // A held frame blocks bypass. After the head drains the next pump
    // reindexes the remaining home frames without losing the FIFO order.
    queue(dst);
    s.dataFrames[s.txQueue.head].heldForChannel = 157;
    queue(other);
    pump();
    assert(s.txQueue.count == 1 && radio.lastFrame[4] == dst[0]);
    pump();
    assert(!s.txQueue.count && radio.lastFrame[4] == other[0]);

    // A shared hardware outage must leave both destinations queued.
    radio.result = kIOReturnNotReady;
    queue(dst); queue(other);
    pump();
    assert(s.homeTx.active && s.txQueue.count == 2);
    assert(!s.homeTx.allPaused(s.txQueue));
    radio.result = kIOReturnSuccess;
    // A changed channel preference must invalidate an already indexed
    // destination. No frame may jump a pending visit.
    s.hear(0, 149, nowUS);
    s.currentSessionPlan = {};
    pump();
    assert(s.txQueue.count == 2 && s.txQueue.head == s.txQueue.cursor && s.urgentChannel == 149);
    s.observedPeers[0] = {};
    s.currentSessionPlan = MtkAwdl::buildSessionPlan(s.buildRadioProfile(),true,false,0,false);
    s.currentSessionPlan.hasOwner = true;
    memcpy(s.currentSessionPlan.ownerMac, dst, 6);
    pump();
    assert(s.txQueue.count == 1 && radio.lastFrame[4] == dst[0]);
    pump();
    assert(!s.txQueue.count);

    // Completion-only changes should retire the last published in-flight sample.
    nowUS += 100000;
    co.dataInFlight = co.peerDataInFlight = 1;
    s.publishHomeTx(co);
    assert(s.homeTx.publishedFlight[0] == 1 && !s.homeTx.dirty);
    nowUS += 100000;
    co.dataInFlight = co.peerDataInFlight = 0;
    s.publishHomeTx(co);
    assert(!s.homeTx.publishedFlight[0]);

    // The disabled scheduler and single-station fallback both preserve
    // the original FIFO even when the head is waiting for BA setup.
    for (bool dual : {true,false}) {
        co.second.active = dual;
        s.homeTx.enabled = !dual;
        radio.busyDst = dst[0];
        queue(dst); queue(other);
        pump();
        assert(!s.homeTx.active && s.txQueue.count == 2);
        radio.busyDst = 0;
        pump();
        assert(!s.txQueue.count && radio.lastFrame[4] == other[0]);
    }
}

static void pacingLimits() {
    MtkAwdl::PeerTxView peer;
    peer.ba = MtkAwdl::PeerBaState::Active;
    peer.bw = 80;
    peer.rateIdx = 5;
    peer.amsdu = true;
    auto policy = [&](bool wide, bool fixed) {
        return MtkAwdl::TxPacing::forPeer(peer, true, wide, fixed);
    };
    // A closed BA window only blocks bulk frames. LLW retains its own limit.
    auto fast = policy(true, false);
    assert(!fast.inFlightLimit(true, false) && fast.inFlightLimit(false, false) == 8);
    peer.window = 64;
    fast = policy(true, false);
    assert(fast.inFlightLimit(true, false) == 256 && fast.inFlightLimit(true, true) == 16);
    assert(policy(false, false).inFlightLimit(true, false) == 96);
    assert(policy(true, true).inFlightLimit(true, false) == 8);
    peer.rateIdx = 6;
    assert(policy(true, true).inFlightLimit(true, false) == 48);
    peer.rateIdx = 7;
    assert(policy(true, true).inFlightLimit(true, false) == 64);
}

static void sharedAwayMedia() {
    using namespace MtkAwdl;
    const uint8_t owner[6] = {6,6,6,6,6,6};
    const uint8_t slots[16] = {1,1,149,1,1,1,149,149,1,1,149,1,1,1,149,149};
    uint8_t discovery[16]{};
    discovery[2] = discovery[10] = 149;
    MtkAWDLInterface s;
    AirportItlwm radio;
    MtkLLWInterface llw;
    llw.parent = &s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = true;
    const auto start = nowUS;
    for (unsigned i = 0; i < 2; ++i) {
        s.hear(i, 149, start);
        auto &p = s.observedPeers[i];
        p.lastScheduleUS = start;
        p.sync.awPeriodTU = 16;
        p.sync.downCounterTU = 64;
        memset(p.sync.opClasses, 128, 16);
    }
    auto &first = s.observedPeers[0];
    memcpy(first.address, owner, 6);
    memcpy(first.sync.channels, slots, 16);
    first.noteDataRx(start);
    auto &phone = s.observedPeers[1];
    memset(phone.sync.channels, 149, 16);
    phone.sync.channels[0] = 6;
    s.servicePeers.bind(dst, true);
    s.submitVisitPlan(&radio, discovery, false, nowUS);
    assert(s.currentSessionPlan.matchesOwner(owner) && !s.currentSessionPlan.allowHomeData);
    assert(!radio.intent.peer.supplemental && radio.intent.peer.mask == 0xc4c4);
    assert(s.servicePeers.mediaWindow.mask == 0xfffe);
    IOSkywalkPacket packet, *ptr = &packet;
    prepareMedia(packet);
    auto submit = [&] { assert(llw.submit(&llw, nullptr, &ptr, 1, nullptr) == 1); };
    submit();
    packet.bytes[5] ^= 1;
    submit();
    assert(llw.rejects.owner == 1 && s.llwQueued == 1);
    // Slot 6 overlaps both peers, but is absent from the discovery bitmap.
    nowUS += 6 * visitPeriodUS;
    co.peerWcidActive = true;
    co.peerChannel = 149;
    co.peerBaRxActiveTidMask = 0x81;
    memcpy(co.peerMac, owner, 6);
    co.visitTxUntil = nowUS + 45000;
    radio.counts = co;
    radio.physical = 149;
    s.radioChanged(&radio);
    s.serviceData(&radio, nowUS);
    assert(radio.sent.size() == 1 && !s.llwQueued && s.llwSharedTx == 1 && !s.llwTid7);
    assert(!memcmp(radio.lastFrame.data() + 4, dst, 6) && !s.heldVisit.timeUS);
    assert(s.currentSessionPlan.matchesOwner(owner) && !memcmp(s.timingPeer, owner, 6));
    nowUS = start;
}

static void retainDataVisit() {
    using namespace MtkAwdl;
    const uint64_t start = nowUS;
    AirportItlwm radio;
    MtkAWDLInterface s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = true;
    const uint8_t other[6] = {6,5,4,3,2,1};
    uint8_t slots[16] = {1,1,149,1,1,1,1,1,1,1,149,1,1,1,1,1};
    s.hear(0, 149, start);
    auto &data = s.observedPeers[0];
    memcpy(data.address, other, 6);
    data.lastScheduleUS = start;
    data.sync.awPeriodTU = 16;
    data.sync.downCounterTU = 64;
    data.sync.channels[0] = data.sync.channels[8] = 149;
    data.sync.channels[1] = 6;
    data.sync.opClasses[0] = data.sync.opClasses[8] = 128;
    data.noteDataRx(start);
    auto plan = [&] { s.submitVisitPlan(&radio, slots, false, nowUS); };
    plan();
    assert(s.currentSessionPlan.matchesOwner(other) && !radio.intent.peer.supplemental);
    // Home traffic arrives from the new media peer during an existing visit.
    s.hear(1, 1, start);
    auto &phone = s.observedPeers[1];
    phone.lastScheduleUS = start;
    phone.sync.awPeriodTU = 16;
    phone.sync.downCounterTU = 64;
    memcpy(phone.sync.channels, slots, 16);
    memset(phone.sync.opClasses, 128, 16);
    phone.noteDataRx(start);
    s.servicePeers.bind(dst, true);
    plan();
    assert(s.currentSessionPlan.matchesOwner(dst) && s.currentSessionPlan.allowHomeData);
    assert(s.servicePeers.dataWindow.mask == 0x0101 && radio.intent.peer.mask == 0x0101);
    assert(radio.intent.peer.supplemental && radio.intent.peer.validUntilUS == start + visitOwnerStickyUS);
    assert(s.servicePeers.mediaWindow.mask == 0x0404);
    s.enqueue();
    memcpy(s.dataFrames[s.txQueue.head].bytes, other, 6);
    s.enqueue();
    co.visitTxUntil = start + 45000;
    radio.counts = co;
    radio.physical = 149;
    s.radioChanged(&radio);
    s.serviceData(&radio, nowUS);
    assert(radio.sent.size() == 1 && s.txQueue.count == 1 && !memcmp(radio.lastFrame.data() + 4, other, 6));
    assert(!memcmp(s.dataFrames[s.txQueue.head].bytes, dst, 6));
    radio.physical = 1;
    s.radioChanged(&radio);
    nowUS += visitPeriodUS;
    plan();
    assert(radio.intent.peer.mask == 0x0404 && s.servicePeers.dataWindow.mask);
    nowUS = start + visitOwnerStickyUS;
    phone.noteDataRx(nowUS);
    plan();
    assert(!s.servicePeers.dataWindow.mask && radio.intent.peer.mask == 0x0404);
    assert(s.currentSessionPlan.matchesOwner(dst));
    nowUS = start;
}

static void crossChannelMedia(bool dual) {
    using namespace MtkAwdl;
    const uint8_t owner[6] = {6,6,6,6,6,6};
    const uint8_t slots[16] = {1,1,149,1,1,1,149,149,1,1,149,1,1,1,149,149};
    AirportItlwm radio;
    MtkAWDLInterface s;
    MtkLLWInterface llw;
    llw.parent = &s;
    const auto start = nowUS;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = true;
    co.dualWcid = dual;
    co.peerWcidActive = true;
    co.peerChannel = 1;
    co.peerLastDataAckUS = nowUS;
    memcpy(co.peerMac, owner, 6);
    s.hear(0, 1, nowUS);
    auto &home = s.observedPeers[0];
    memcpy(home.address, owner, 6);
    home.noteDataRx(nowUS);
    s.hear(1, 1, nowUS);
    auto &phone = s.observedPeers[1];
    phone.lastScheduleUS = nowUS;
    phone.sync.awPeriodTU = 16;
    phone.sync.downCounterTU = 64;
    memcpy(phone.sync.channels, slots, 16);
    memset(phone.sync.opClasses, 128, 16);
    auto plan = [&] { s.submitVisitPlan(&radio, slots, false, nowUS); };
    auto pump = [&] { radio.counts = co; s.serviceData(&radio, nowUS); };
    auto move = [&](uint8_t channel) { radio.physical = channel; s.radioChanged(&radio); };
    plan();
    assert(!s.currentSessionPlan.allowAwayVisits && s.currentSessionPlan.matchesOwner(owner));
    s.servicePeers.bind(dst, true);
    plan();
    assert(s.currentSessionPlan.allowAwayVisits && s.currentSessionPlan.matchesOwner(owner));
    assert(s.currentSessionPlan.serviceMask == 0xc4c4 && radio.intent.peer.supplemental);
    const auto generation = s.servicePeers.binding.generation;
    assert(radio.intent.llwGeneration == (dual ? generation : 0));
    assert(radio.intent.llwVisit.mask == (dual ? 0xc4c4 : 0));
    assert(!memcmp(s.timingPeer, owner, 6));
    assert(s.nextPeerVisitUS == start + 2 * visitPeriodUS - 26000);

    IOSkywalkPacket packet, *ptr = &packet;
    prepareMedia(packet);
    auto submit = [&] { assert(llw.submit(&llw, nullptr, &ptr, 1, nullptr) == 1); };
    auto ordinary = [&] {
        s.enqueue();
        memcpy(s.dataFrames[s.txQueue.tail].bytes, owner, 6);
    };
    submit();
    assert(llw.tx == 1 && s.txQueue.visitMedia.depth == 1 && !s.txQueue.count);
    ordinary();
    pump();
    assert(radio.sent.size() == 1 && radio.sent.back() == 1 && s.llwQueued == 1);
    ordinary();
    move(149);
    nowUS = start + 2 * visitPeriodUS - 1000;
    co.visitTxNotBefore = nowUS;
    co.visitTxUntil = nowUS + 45000;
    co.peerWcidActive = false;
    s.dataPumpPending = false;
    pump();
    assert(radio.sent.size() == 1 && s.txQueue.count == 1);
    assert(s.dataPumpPending && s.pump.delay == 1000);
    nowUS += 1000;
    co.ch149Allowed = false; pump(); co.ch149Allowed = true;
    co.visitsAvailable = false; pump(); co.visitsAvailable = true;
    co.visitTxNotBefore = nowUS + 1; pump(); co.visitTxNotBefore = nowUS;
    co.visitTxUntil = nowUS; pump(); co.visitTxUntil = nowUS + 45000;
    radio.result = kIOReturnBusy; pump();
    assert(radio.sent.size() == 1 && s.llwQueued == 1 && s.llwAudit.busy == 1);
    if (dual) {
        co.second.active = true;
        co.second.channel = 149;
        co.second.visitGeneration = generation;
        memcpy(co.second.mac, dst, 6);
        s.llwSecondSequence = 913;
        radio.allowAwayQos = true;
    }
    radio.result = kIOReturnSuccess;
    pump();
    assert(radio.sent.size() == 2 && radio.sent.back() == 149 && !s.llwQueued);
    assert(s.llwSharedTx == 1 && s.llwAwayTx == 1 && s.llwTid7 == unsigned(dual));
    assert(s.llwAudit.visitTid7 == unsigned(dual));
    if (dual) {
        assert(radio.tids.back() == 7 && (ItlAWDL::read16(radio.lastFrame.data() + 22) >> 4) == 913);
        assert(s.llwSecondSequence == 914 && !s.llwSequence && s.llwSecondTid7 == 1);
    }
    assert(!s.heldVisit.timeUS && !s.visitRequests && s.txQueue.count == 1);
    move(1);
    pump();
    assert(radio.sent.size() == 3 && radio.sent.back() == 1);

    if (dual) {
        // A shared 2.4 GHz delivery keeps a reply path even when the
        // advertised 5 GHz window closes. Ordinary RX alone cannot do it.
        nowUS = start + 3 * visitPeriodUS;
        phone.noteDataRx(nowUS);
        assert(!s.canShareHome(dst, nowUS, true));
        s.servicePeers.noteDelivery(dst, 1, nowUS);
        co.peerWcidActive = true;
        co.peerLastDataAckUS = nowUS;
        home.noteDataRx(nowUS);
        plan();
        assert(s.currentSessionPlan.matchesOwner(owner) && !memcmp(s.timingPeer, owner, 6));
        assert(s.canShareHome(dst, nowUS, true) && !s.canShareHome(dst, nowUS, false));
        assert(radio.intent.llwVisit.mask == 0xc4c4);
        assert(!s.canShareHome(dst, nowUS + sessionHomeYieldUS, true));
        assert(!s.servicePeers.homeReply(dst, 6, nowUS));
        assert(!s.servicePeers.homeReply(owner, 1, nowUS));
        ordinary();
        submit();
        radio.busyDst = dst[0];
        pump();
        assert(radio.busyCalls == 1 && !s.txQueue.count && s.llwQueued == 1);
        assert(!memcmp(radio.lastFrame.data() + 4, owner, 6));
        radio.busyDst = 0;
        pump();
        assert(!s.llwQueued && s.llwAudit.homeReplies == 1 && radio.sent.back() == 1);
        assert(!memcmp(radio.lastFrame.data() + 4, dst, 6) && !llw.rejects.owner);
        assert(s.llwSecondSequence == 914 && !memcmp(s.timingPeer, owner, 6));

        memset(phone.sync.channels, 1, 16);
        plan();
        assert(!radio.intent.llwGeneration && !s.servicePeers.mediaWindow.mask);
        move(149);
        submit();
        pump();
        assert(s.llwQueued == 1 && s.txQueue.visitMedia.depth == 1);
        move(1);
        pump();
        assert(!s.llwQueued && s.llwAudit.homeReplies == 2 && radio.sent.back() == 1);
        submit();
        s.servicePeers.bind(dst, false);
        s.servicePeers.bind(dst, true);
        pump();
        assert(!s.llwQueued && s.llwRetired == 1 && s.llwAudit.homeReplies == 2);
        assert(!s.canShareHome(dst, nowUS, true));
        nowUS = start;
        return;
    }

    // The full ordinary store and a waiting visit use disjoint indices.
    for (unsigned i = 0; i < s.dataCapacity; ++i) ordinary();
    assert(!s.hasDataRoom());
    for (unsigned i = 0; i < s.llwCapacity + 1; ++i) submit();
    assert(s.llwQueued == s.llwCapacity && llw.rejects.full == 1);
    assert(!s.txQueue.append(s.dataFrames));
    const auto head = s.txQueue.head;
    s.servicePeers.bind(dst, false);
    s.servicePeers.bind(dst, true);
    plan();
    radio.result = kIOReturnBusy;
    pump();
    assert(!s.llwQueued && s.llwRetired == s.llwCapacity && s.txQueue.head == head);
    submit();
    nowUS += peerTxHoldUS;
    pump();
    assert(!s.llwQueued && s.llwAudit.stale == 1 && radio.sent.size() == 3);
    submit();
    s.detachLLW();
    plan();
    assert(!s.currentSessionPlan.allowAwayVisits && !s.llwQueued && !s.txQueue.visitMedia.depth);
    assert(s.txQueue.count == s.dataCapacity && s.txQueue.head == head);
    nowUS = start;
}

static void denseInteractive() {
    using namespace MtkAwdl;
    AirportItlwm radio;
    MtkAWDLInterface s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    s.homeTx.enabled = true;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    co.resident14 = {7, 149, 0x41};
    co.soloLeadUS = 26000;
    memcpy(co.residentPrimaryMac, dst, 6);
    auto &sp = s.servicePeers;
    s.hear(0, 149, nowUS);
    auto &peer = s.observedPeers[0];
    peer.lastScheduleUS = nowUS;
    peer.sync.awPeriodTU = 16;
    peer.sync.downCounterTU = 64;
    uint8_t slots[16];
    for (unsigned j = 0; j < 16; ++j) {
        slots[j] = (j & 4) ? 1 : 149;
        peer.sync.channels[j] = j == 8 ? 6 : 149;
        peer.sync.opClasses[j] = j == 8 ? 81 : 128;
    }
    const auto &w = radio.intent.peer;
    const auto &plan = s.currentSessionPlan;
    auto refresh = [&] {
        s.submitVisitPlan(&radio, slots, true, nowUS);
        return w.cadence.active(nowUS);
    };
    uint8_t ip[96]{};
    ip[0] = 0x60; ip[6] = 6; ip[52] = 0x50; ip[53] = 0x18;
    auto receive = [&](uint64_t t) { sp.noteOwnerRx(peer, co, 1, true, ip, sizeof(ip), t); };
    receive(nowUS - visitPeriodUS);
    assert(!refresh() && plan.matchesOwner(dst));
    assert(!refresh());
    receive(nowUS);
    assert(refresh() && sp.rtg.active(nowUS) && w.mask == 0xfeff);
    assert(w.cadence.generation == 7 && w.cadence.breaks() == 0x2104);
    assert(!w.replies.mask && !sp.replies.generation && !plan.allowHomeData && !plan.serviceChannel);
    assert(sp.solo.gate == SoloWindowStats::Slots && w.cyclePhaseUS == nowUS % SoloCadence::cycleUS);
    for (unsigned j = 0; j < SoloCadence::visits; ++j) {
        const auto next = nowUS + w.cadence.entryOffset(j);
        s.submitVisitPlan(&radio, slots, true, next - 10000);
        assert(s.nextPeerVisitUS == next && w.cadence.generation == 7);
    }
    const uint8_t self[6] = {10,0,0,0,0,1};
    const uint8_t native[] = {18,2,0,149,124,4,1,0,149,6,5,0,0,0,0,1,0,2,3,0,0x12,0x34,0x56};
    for (bool mi : {false,true}) {
        uint8_t out[512], tlvs[256];
        size_t length = 0;
        ServiceSummary summary{};
        AnnouncementTiming tm{};
        tm.tlv18 = &plan.tlv18;
        tm.rtg = &sp.rtg;
        assert(buildAnnouncement(self,149,1,nowUS,native,sizeof(native),tlvs,sizeof(tlvs),
                                 out,sizeof(out),&length,&summary,mi,tm));
        ItlAWDL::PeerSyncInfo decoded{};
        assert(ItlAWDL::peerSyncFromAction(out,length,&decoded));
        for (unsigned j = 0; j < 16; ++j)
            assert(decoded.channels[j] == ((w.cadence.breaks() & (1u << j)) ? 0 : 149));
    }
    co.soloLeadUS = 0;
    assert(!refresh() && !sp.rtg.active(nowUS) && plan.tlv18.channels[2] == 149);
    co.soloLeadUS = 26000;
    co.resident13.generation = 11;
    assert(!refresh());
    co.resident13 = {};
    for (auto channel : {0, 1, 44, 149}) {
        peer.sync.channels[8] = channel;
        assert(!refresh());
    }
    peer.sync.channels[8] = 6;
    peer.sync.channels[0] = 6;
    assert(!refresh());
    peer.sync.channels[0] = 149;
    assert(refresh());
    s.unicastMI.pending = 1;
    assert(!refresh());
    s.unicastMI.reset();
    assert(refresh());
    sp.homeVisits.noteTx(dst, 1400, nowUS);
    assert(!refresh() && w.mask == 0xfeff);
    sp.homeVisits = {};
    assert(refresh());
    ++co.resident14.generation;
    assert(!refresh());
    --co.resident14.generation;
    assert(refresh());
    assert(sp.bind(dst, true) && !refresh());
    assert(sp.mediaReserved(nowUS) && radio.intent.llwGeneration == sp.binding.generation);
}

static void soloReplyTraffic() {
    using namespace MtkAwdl;
    using Gate = SoloWindowStats;
    const auto start = nowUS;
    AirportItlwm radio;
    MtkAWDLInterface s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    s.homeTx.enabled = true;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    co.resident14 = {7, 149, 0x40};
    memcpy(co.residentPrimaryMac, dst, 6);
    auto &sp = s.servicePeers;
    auto &diag = sp.solo;
    s.hear(0, 149, start);
    s.hear(1, 1, start);
    auto &peer = s.observedPeers[0];
    auto &home = s.observedPeers[1];
    peer.sync.awPeriodTU = 16;
    peer.sync.downCounterTU = 64;
    uint8_t slots[16];
    for (unsigned i = 0; i < 16; ++i) {
        slots[i] = peer.sync.channels[i] = (i & 4) ? 1 : 149;
        peer.sync.opClasses[i] = (i & 4) ? 81 : 128;
    }
    uint8_t ip[1500]{};
    ip[0] = 0x60; ip[6] = 6;
    ip[8] = ip[24] = 0xfe; ip[9] = ip[25] = 0x80;
    ip[23] = 6; ip[39] = 4;
    ip[40] = 0xbb; ip[42] = 0xaa; ip[52] = 0x50; ip[53] = 0x18;
    auto rx = [&](auto &p, unsigned length, bool interactive = true) {
        ip[4] = (length - 40) >> 8; ip[5] = length - 40;
        sp.noteOwnerRx(p, co, 1, interactive, ip, length, nowUS);
    };
    auto refresh = [&] {
        peer.lastScheduleUS = peer.lastFrameUS = nowUS;
        s.submitVisitPlan(&radio, slots, false, nowUS);
        if (sp.replies.mask)
            assert(!s.currentSessionPlan.allowHomeData && s.currentSessionPlan.dataChannel == 149);
    };
    // Unknown or malformed traffic cannot prime a burst allowance.
    SoloRx flow{};
    auto packet = [&](unsigned len, uint64_t at) {
        return flow.burst(co, 1, dst, 149, ip, len, at);
    };
    assert(!packet(1484, start) && !packet(59, start) && !packet(60, start));
    ip[52] = 0x40;
    assert(!packet(90, start));
    ip[52] = 0x50;
    ip[53] = 0x12;
    assert(!packet(90, start));
    ip[53] = 0x18;
    assert(!flow.generation && !packet(1484, start));
    assert(!packet(200, start) && packet(1484, start + 1));
    assert(!flow.burst(co, 6, dst, 149, ip, 1484, start + 2));
    assert(!flow.burst(co, 1, dst, 44, ip, 1484, start + 2));
    assert(!packet(200, start + 100) && packet(1484, start + 50));
    assert(flow.smallUS == start + 100 && !packet(1484, start + 100 + visitOwnerStickyUS));
    for (unsigned i = 0; i < sessionSustainedDataRx1s; ++i) rx(peer, 200);
    refresh();
    refresh();
    assert(sp.replies.mask == 0xf0f0 && diag.entries == 1);
    // Both legs can carry a burst when a TCP sender catches up after a retune.
    for (unsigned i = 0; i < 12; ++i) {
        nowUS += 8 * visitPeriodUS;
        rx(peer, 200);
        for (unsigned j = 0; j < 5; ++j) rx(j & 1 ? home : peer, 1484);
        refresh();
        assert(sp.replies.mask == 0xf0f0 && diag.exits == 0);
    }
    assert(diag.burstPkts == 60 && peer.lastBulkRxUS == nowUS && home.lastBulkRxUS == nowUS);
    // One flow cannot obtain a second allowance by switching channels.
    for (unsigned i = 0; i < 7; ++i) rx(i & 1 ? home : peer, 1484);
    refresh();
    refresh();
    assert(!sp.replies.mask && diag.exits == 1 && diag.reasons[Gate::Rate] == 1);
    assert(diag.gate == Gate::Owner && s.currentSessionPlan.allowHomeData);
    assert(diag.lastMask == 0xf0f0 && diag.lastGeneration == 7);
    s.publishHomeTx(co);
    assert(strstr(s.soloStatus, "entries=1 exits=1 burstPkts=66"));
    assert(strstr(s.soloStatus, "last=rate lastGen=7 lastMask=0xf0f0"));
    // An allowed segment must not erase a previous bulk veto.
    nowUS += 8 * visitPeriodUS;
    rx(peer, 200);
    rx(peer, 1484);
    refresh();
    assert(!sp.replies.mask && diag.last == Gate::Rate && diag.exits == 1);
    auto reopen = [&] {
        nowUS += visitOwnerStickyUS;
        for (unsigned i = 0; i < sessionSustainedDataRx1s; ++i) rx(peer, 200);
        refresh();
        refresh();
        assert(sp.replies.mask == 0xf0f0 && diag.gate == Gate::Open);
    };
    reopen();
    // Same station, different TCP connection or non-interactive traffic.
    ip[43] ^= 1;
    rx(peer, 1484);
    ip[43] ^= 1;
    refresh();
    assert(!sp.replies.mask && diag.last == Gate::BulkRx);
    reopen();
    rx(peer, 1484, false);
    refresh();
    assert(!sp.replies.mask && diag.reasons[Gate::BulkRx] == 2);
    reopen();
    co.infraDataBusy = true;
    refresh();
    assert(!sp.replies.mask && diag.last == Gate::Infra);
    co.infraDataBusy = false;
    refresh();
    co.residentBulkAckUS = nowUS;
    refresh();
    assert(!sp.replies.mask && diag.last == Gate::BulkTx);
    reopen();
    s.hear(2, 149, nowUS);
    s.observedPeers[2].address[5] ^= 1;
    rx(s.observedPeers[2], 200);
    refresh();
    assert(!sp.replies.mask && diag.last == Gate::OtherPeer);
    reopen();
    rx(peer, 1484);
    ++co.resident14.generation;
    refresh();
    assert(!sp.replies.mask && diag.lastGeneration == 7);
    reopen();
    assert(sp.bind(dst, true));
    assert(diag.last == Gate::Companion && !sp.soloRx.generation);
    // A cached registration must not disable burst classification once
    // LLW stops. A fresh delivery must immediately retire the solo flow.
    const uint8_t phone[6] = {10,5,4,3,2,1};
    assert(sp.bind(phone, true));
    sp.noteDelivery(phone, 149, nowUS);
    nowUS += awayScheduleFreshUS;
    reopen();
    const auto bursts = diag.burstPkts;
    rx(peer, 1484);
    refresh();
    assert(diag.burstPkts == bursts + 1 && sp.replies.generation == co.resident14.generation);
    sp.noteDelivery(phone, 149, nowUS);
    assert(!sp.ownerRepliesActive(co, nowUS) && !sp.soloRx.generation);
    refresh();
    assert(!sp.replies.generation && diag.last == Gate::Companion);
    const auto exits = diag.exits;
    sp.reset();
    assert(diag.exits == exits && diag.last == Gate::Companion);
    nowUS = start;
}

enum class Companion { Absent, Active, Cached };

static void ownerHomeAck(Companion state) {
    using namespace MtkAwdl;
    const bool solo = state != Companion::Active;
    const bool cached = state == Companion::Cached;
    const uint64_t start = nowUS;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    AirportItlwm radio;
    MtkAWDLInterface s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    s.homeTx.enabled = true;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    for (unsigned j = 0; j < 2; ++j) {
        s.hear(j, 149, start);
        auto &p = s.observedPeers[j];
        p.lastScheduleUS = start;
        p.sync.awPeriodTU = 16;
        p.sync.downCounterTU = 64;
        for (unsigned k = 0; k < 16; ++k) {
            p.sync.channels[k] = (k & 4) ? 1 : 149;
            p.sync.opClasses[k] = (k & 4) ? 81 : 128;
        }
    }
    auto &primary = s.observedPeers[0];
    memcpy(primary.address, owner, 6);
    for (unsigned j = 0; j < sessionSustainedDataRx1s; ++j) primary.noteDataRx(nowUS);
    auto &sp = s.servicePeers;
    if (state != Companion::Absent) sp.bind(dst, true);
    if (cached) sp.noteDelivery(dst, 149, start - awayScheduleFreshUS);
    uint8_t slots[16];
    memcpy(slots, primary.sync.channels, sizeof(slots));
    s.submitVisitPlan(&radio, slots, false, start);
    auto &plan = s.currentSessionPlan;
    assert(!plan.allowHomeData && plan.matchesOwner(owner));
    co.resident14.generation = 7;
    co.resident14.channel = 149;
    memcpy(co.residentPrimaryMac, owner, 6);
    co.serviceGeneration = radio.intent.llwGeneration;
    if (solo) {
        assert(!co.serviceGeneration && bool(sp.binding.generation) == cached);
        assert(!sp.replies.mask && !plan.tlv18.channels[4]);
        co.resident14.rxMask = 0x41;
        auto refresh = [&] { s.submitVisitPlan(&radio, slots, false, nowUS); };
        refresh();
        assert(!sp.replies.mask);
        primary.noteDataRx(nowUS, true, 96);
        refresh();
        assert(sp.replies.generation == 7 && !sp.joint.active(nowUS));
        assert(!radio.intent.stations.channel && !radio.intent.llwGeneration);
        assert(!plan.serviceChannel && !plan.allowHomeData);
        assert(!memcmp(plan.tlv18.channels, slots, 16));
        // Check the emitted PSF and MIF, including the clock used to
        // index their channel sequences.
        const uint8_t self[6] = {10,0,0,0,0,1};
        const uint8_t native[] = {18,2,0,149,124,4,1,0,149,6,5,0,0,0,0,1,0,2,3,0,0x12,0x34,0x56};
        for (bool mi : {false,true}) {
            uint8_t out[512], tlvs[256];
            size_t length = 0;
            ServiceSummary summary{};
            AnnouncementTiming tm{};
            tm.tlv18 = &plan.tlv18;
            tm.channelWidthMhz = 80;
            tm.rtg = &sp.rtg;
            const auto t = start + 2 * visitPeriodUS;
            assert(buildAnnouncement(self,149,1,t,native,sizeof(native),tlvs,sizeof(tlvs),
                                     out,sizeof(out),&length,&summary,mi,tm));
            ItlAWDL::PeerSyncInfo decoded{};
            assert(ItlAWDL::peerSyncFromAction(out,length,&decoded));
            assert(decoded.awCounter == 8 && !memcmp(decoded.channels, slots, 16));
        }
        slots[4] = 0;
        slots[6] = 6;
        primary.sync.channels[7] = 6;
        refresh();
        assert(sp.replies.mask == 0xf020 && plan.tlv18.channels[5] == 1);
        assert(!plan.tlv18.channels[4] && !plan.tlv18.channels[6] && !plan.tlv18.channels[7]);
        slots[4] = slots[6] = primary.sync.channels[7] = 1;
        primary.sync.awPeriodTU = 8;
        refresh();
        assert(!sp.replies.mask && !sp.rtg.active(nowUS));
        assert(sp.solo.last == SoloWindowStats::Schedule && sp.solo.exits == 1);
        primary.sync.awPeriodTU = 16;
        refresh();
        for (auto &ch : slots) if (ch == 1) ch = 0;
        refresh();
        assert(!sp.replies.mask && sp.solo.last == SoloWindowStats::Slots);
        memcpy(slots, primary.sync.channels, sizeof(slots));
        refresh();
        s.unicastMI.pending = 1;
        refresh();
        assert(!sp.replies.mask && sp.solo.last == SoloWindowStats::Request);
        s.unicastMI.pending = 0;
        co.residentBulkAckUS = nowUS;
        refresh();
        assert(!sp.replies.mask);
        co.residentBulkAckUS = 0;
        primary.lastBulkRxUS = nowUS;
        refresh();
        assert(!sp.replies.mask);
        primary.lastBulkRxUS = 0;
        co.resident14.rxMask = 1;
        refresh();
        assert(!sp.replies.mask);
        co.resident14.rxMask = 0x41;
        s.homeTx.enabled = false;
        refresh();
        assert(!sp.replies.mask);
        s.homeTx.enabled = true;
        refresh();
        assert(sp.replies.mask == 0xf0f0 && sp.rtg.active(nowUS));
        // The latest unicast now arrived at home. Keep the parked WCID
        // and the original away lease, even with repeated replans.
        nowUS = start + 5 * visitPeriodUS;
        s.hear(2, 1, nowUS);
        auto &home = s.observedPeers[2];
        memcpy(home.address, owner, 6);
        for (unsigned j = 0; j < sessionSustainedDataRx1s; ++j) home.noteDataRx(nowUS, true, 96);
        for (unsigned j = 0; j < 3; ++j) {
            refresh();
            assert(plan.matchesOwner(owner) && plan.dataChannel == 149 && !plan.allowHomeData);
            assert(radio.intent.peer.mask == 0x0f0f && radio.intent.peer.replies.mask == 0xf0f0);
            assert(sp.replies.untilUS == start + visitOwnerStickyUS);
        }
    } else {
        assert(sp.joint.active(nowUS) && sp.joint.away == 0x0f0f);
    }
    assert(sp.replies.mask == 0xf0f0 && sp.ownerRepliesActive(co, nowUS));
    // At home the 5 GHz station is resident, but inactive for ordinary TX.
    co.peerWcidActive = false;
    nowUS = start + 5 * visitPeriodUS + 3000;
    assert(sp.ownerReplyEnd(plan, s.observedPeers, 1, nowUS) == start + 8 * visitPeriodUS);
    uint8_t rx[61]{};
    rx[0] = 0x60; rx[5] = 21; rx[6] = 6;
    rx[8] = rx[24] = 0xfe; rx[9] = rx[25] = 0x80;
    rx[23] = 6; rx[39] = 4;
    rx[40] = 0xbb; rx[42] = 0xaa; rx[52] = 0x50; rx[53] = 0x18;
    auto &ack = s.crossTx.ownerAck;
    auto receive = [&] { assert(ack.note(owner, 1, co, rx, sizeof(rx), nowUS)); };
    auto enqueue = [&](unsigned payload = 0, unsigned port = 0xaa) {
        s.enqueue();
        auto &f = s.dataFrames[s.txQueue.tail];
        memcpy(f.bytes, owner, 6);
        f.length = 86 + payload;
        auto *ip = f.bytes + 14;
        ip[5] = 32 + payload; ip[6] = 6; ip[23] = 4; ip[39] = 6;
        ip[40] = port; ip[42] = 0xbb; ip[52] = 0x80; ip[53] = 0x10;
    };
    auto pump = [&] {
        radio.counts = co;
        s.dataPumpPending = false;
        s.serviceData(&radio, nowUS);
        assert(!s.dataRejected);
    };
    auto held = [&] {
        const auto n = s.txQueue.count;
        const auto sent = radio.sent.size();
        pump();
        assert(n && s.txQueue.count == n && radio.sent.size() == sent);
    };
    enqueue();
    held();
    assert(!ack.note(owner, 1, co, rx, 60, nowUS));
    assert(!ack.note(dst, 1, co, rx, sizeof(rx), nowUS));
    assert(!ack.received);
    receive();
    assert(ack.received == 1);
    co.resident14.generation++;
    held();
    co.resident14.generation--;
    co.serviceGeneration++;
    held();
    co.serviceGeneration--;
    co.homeDataHeld = true;
    held();
    co.homeDataHeld = false;
    primary.sync.channels[5] = 6;
    held();
    primary.sync.channels[5] = 1;
    plan.tlv18.channels[5] = 0;
    held();
    plan.tlv18.channels[5] = 1;
    sp.replies.mask &= ~(1u << 5);
    held();
    sp.replies.mask |= 1u << 5;
    co.ownerAckCloseUS = nowUS + PeerTxGrant::packetUS;
    held();
    assert(ack.tail && !s.crossTx.retryOnCompletion);
    co.ownerAckCloseUS += 1000;
    co.sharedInFlight = 1;
    held();
    assert(ack.tail == 2 && !s.crossTx.retryOnCompletion);
    co.ownerAckCloseUS = start + 8 * visitPeriodUS - 50000;
    co.sharedInFlight = 2;
    held();
    assert(ack.credit && ack.window);
    co.sharedInFlight = 0;
    radio.result = kIOReturnBusy;
    held();
    radio.result = kIOReturnNotReady;
    held();
    assert(!s.crossTx.retryOnCompletion);
    radio.result = kIOReturnIOError;
    held();
    assert(ack.busy == 1 && ack.denied == 1 && ack.error == 1);
    radio.result = kIOReturnSuccess;
    nowUS += 1000;
    pump();
    assert(!s.txQueue.count && ack.sent == 1 && ack.maxWaitUS == 1000);
    assert(radio.sent.size() == 1 && radio.sent[0] == 1 && !plan.allowHomeData);
    assert(!s.crossTx.home && !s.crossTx.away && !s.llwQueued);

    // A data segment ahead of the ACK is a barrier on this connection only.
    enqueue(1);
    enqueue();
    held();
    s.txQueue.clear();
    enqueue(1, 0xcc);
    enqueue();
    pump();
    assert(s.txQueue.count == 1 && ack.sent == 2 && s.dataFrames[s.txQueue.head].bytes[54] == 0xcc);
    s.txQueue.clear();
    enqueue(0, 0xcc);
    held();
    s.txQueue.clear();
    // LLW feedback keeps the first turn. Only one owner ACK can follow
    // in the same pump, even when both shared credits are free.
    MtkLLWInterface llw;
    llw.parent = &s;
    if (!cached) sp.noteDelivery(dst, 1, nowUS);
    IOSkywalkPacket packet, *ptr = &packet;
    prepareMedia(packet);
    enqueue();
    enqueue();
    if (!solo) assert(llw.submit(&llw, nullptr, &ptr, 1, nullptr) == 1);
    pump();
    assert(s.txQueue.count == 1 && ack.sent == 3 && !s.llwQueued);
    assert(ack.solo == (solo ? 3u : 0u));
    assert(s.llwAudit.homeReplies == unsigned(!solo) && !s.llwSkipped && !memcmp(radio.lastFrame.data() + 4, owner, 6));
    s.txQueue.clear();
    // Multicast and control flags cannot be bypassed as a pure ACK.
    enqueue();
    s.dataFrames[s.txQueue.head].bytes[0] = 0x33;
    enqueue();
    CrossBandBatch batch;
    batch.prepareAck(s.txQueue, s.dataFrames, plan, co, 1, nowUS, s.crossTx, [&] {
        return sp.ownerReplyEnd(plan, s.observedPeers, 1, nowUS);
    });
    assert(batch.ackIndex == s.txQueue.none);
    s.txQueue.clear();
    enqueue();
    auto &f = s.dataFrames[s.txQueue.head];
    f.bytes[67] |= 2;
    held();
    f.bytes[67] = 0x10;
    nowUS += 40000;
    held();
    nowUS = start + 8 * visitPeriodUS - 1000;
    receive();
    held();
    // Once the home opportunity expires, use the normal away station.
    radio.physical = 149;
    radio.allowAwayQos = co.peerWcidActive = true;
    co.peerChannel = 149;
    memcpy(co.peerMac, owner, 6);
    co.visitId = 1;
    nowUS += 4000;
    co.visitTxUntil = nowUS + 100000;
    s.radioChanged(&radio);
    pump();
    assert(!s.txQueue.count && radio.sent.back() == 149 && ack.away == 1 && ack.awayLate == 1);
    if (solo) {
        nowUS = start + visitOwnerStickyUS;
        s.observedPeers[2].noteDataRx(nowUS, true, 96);
        s.submitVisitPlan(&radio, slots, false, nowUS);
        assert(!sp.ownerRepliesActive(co, nowUS) && !sp.replies.mask);
        assert(!radio.intent.peer.replies.mask && !sp.rtg.active(nowUS));
    }
    nowUS = start;
}

static void jointVisitTx(uint32_t offsetUS) {
    using namespace MtkAwdl;
    const uint64_t start = nowUS;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    AirportItlwm radio;
    MtkAWDLInterface s;
    MtkLLWInterface llw;
    llw.parent = &s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    for (unsigned j = 0; j < 2; ++j) {
        s.hear(j, 149, start);
        auto &p = s.observedPeers[j];
        p.lastScheduleUS = start;
        p.sync.awPeriodTU = 16;
        p.sync.downCounterTU = 64;
        memset(p.sync.opClasses, 128, 16);
        for (unsigned k = 0; k < 16; ++k)
            p.sync.channels[k] = ((k & 4) != 0) == bool(j) ? 149 : 1;
    }
    if (offsetUS) {
        auto &phone = s.observedPeers[1];
        phone.lastScheduleUS = start - visitPeriodUS + offsetUS;
        phone.sync.awCounter = 0xfffc;
    }
    auto &primary = s.observedPeers[0];
    memcpy(primary.address, owner, 6);
    for (unsigned j = 0; j < sessionSustainedDataRx1s; ++j) primary.noteDataRx(nowUS);
    auto &sp = s.servicePeers;
    sp.bind(dst, true);
    const auto *slots = s.observedPeers[1].sync.channels;
    s.submitVisitPlan(&radio, slots, false, nowUS);
    assert(sp.joint.active(nowUS) && sp.joint.primary == 0x0f0f && sp.joint.media == 0xf0f0);
    assert(sp.joint.away & sp.joint.primary);
    assert((sp.joint.away & sp.joint.media) == sp.joint.media);
    co.peerWcidActive = co.second.active = true;
    co.peerChannel = co.second.channel = 149;
    co.second.visitGeneration = co.serviceGeneration = sp.binding.generation;
    memcpy(co.peerMac, owner, 6);
    memcpy(co.second.mac, dst, 6);
    radio.allowAwayQos = true;
    radio.physical = 149;
    s.radioChanged(&radio);
    auto pump = [&] {
        assert(radio.intent.peer.present(149, nowUS));
        co.visitTxUntil = radio.intent.peer.nextRun(nowUS, 0).endUS - 30000;
        radio.counts = co;
        s.dataPumpPending = false;
        s.serviceData(&radio, nowUS);
    };
    // The phone's slot can drain TID 7 without leaking the ordinary head.
    nowUS = start + 4 * visitPeriodUS;
    s.enqueue();
    memcpy(s.dataFrames[s.txQueue.head].bytes, owner, 6);
    IOSkywalkPacket packet, *ptr = &packet;
    prepareMedia(packet);
    assert(llw.submit(&llw, nullptr, &ptr, 1, nullptr) == 1);
    if (offsetUS) {
        // A projected media slot can begin before the phone is present.
        pump();
        assert(radio.sent.empty() && s.dataPumpPending && s.pump.delay == offsetUS);
        nowUS += offsetUS;
    }
    pump();
    assert(s.txQueue.count == 1 && !s.llwQueued && s.llwSecondTid7 == 1);
    assert(radio.sent.size() == 1 && !memcmp(radio.lastFrame.data() + 4, dst, 6));
    // The reverse direction must keep a queued media reply until its peer returns.
    nowUS = start + 8 * visitPeriodUS + offsetUS;
    while (nowUS < start + 12 * visitPeriodUS && !radio.intent.peer.present(149, nowUS))
        nowUS += visitPeriodUS;
    assert(nowUS < start + 12 * visitPeriodUS);
    assert(llw.submit(&llw, nullptr, &ptr, 1, nullptr) == 1);
    pump();
    assert(!s.txQueue.count && s.llwQueued == 1 && radio.sent.size() == 2);
    assert(!memcmp(radio.lastFrame.data() + 4, owner, 6));
    nowUS = start + 12 * visitPeriodUS + offsetUS;
    pump();
    assert(!s.llwQueued && s.llwSecondTid7 == 2 && radio.sent.size() == 3);
    assert(!s.llwSkipped && sp.binding.generation == co.serviceGeneration);
    nowUS = start;
}

static void crossBandStations(bool mediaFirst) {
    using namespace MtkAwdl;
    const uint64_t start = nowUS;
    AirportItlwm radio;
    MtkAWDLInterface s;
    MtkLLWInterface llw;
    llw.parent = &s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    const uint8_t slots[16] = {1,1,149,1,1,1,149,149,1,1,149,1,1,1,149,149};
    auto plan = [&] { s.submitVisitPlan(&radio, slots, false, nowUS); };
    auto observe = [&](unsigned i, const uint8_t *addr, uint8_t channel) {
        s.hear(i, channel, nowUS);
        auto &p = s.observedPeers[i];
        memcpy(p.address, addr, 6);
        p.lastScheduleUS = nowUS;
        p.sync.awPeriodTU = 16;
        p.sync.downCounterTU = 64;
        memcpy(p.sync.channels, slots, 16);
        memset(p.sync.opClasses, 128, 16);
    };
    auto burst = [&](unsigned i, unsigned count) {
        while (count--) s.observedPeers[i].noteDataRx(nowUS);
    };
    auto media = [&] {
        observe(0, dst, 1);
        s.servicePeers.bind(dst, true);
        s.servicePeers.noteDelivery(dst, 1, nowUS);
        burst(0, sessionActiveHomeRx1s);
    };
    auto data = [&] {
        observe(1, owner, 149);
        burst(1, sessionSustainedDataRx1s);
    };
    if (mediaFirst) media(); else data();
    co.peerWcidActive = true;
    memcpy(co.peerMac, mediaFirst ? dst : owner, 6);
    co.peerChannel = mediaFirst ? 1 : 149;
    co.peerLastDataAckUS = nowUS;
    plan();
    if (mediaFirst) data(); else media();
    plan();
    auto check = [&] {
        assert(s.currentSessionPlan.matchesOwner(owner) && radio.intent.dataChannel == 149);
        assert(radio.intent.stations.matches(owner, 149));
        assert(radio.intent.stations.active(1, s.servicePeers.binding.generation, nowUS));
        assert(!s.currentSessionPlan.allowHomeData && s.currentSessionPlan.allowAwayVisits);
        assert(!memcmp(s.timingPeer, owner, 6) && !memcmp(radio.intent.peer.address, owner, 6));
        assert(radio.intent.llwVisit.mask && !memcmp(radio.intent.llwPeer, dst, 6));
        assert(s.canShareHome(dst, nowUS, true) && !s.canShareHome(dst, nowUS, false));
        assert(!s.canShareHome(owner, nowUS, true));
    };
    check();
    // Both peers can send at home between consecutive bursts on the social channel.
    observe(2, owner, 1);
    for (unsigned i = 0; i < 10; ++i) {
        nowUS += 100000;
        if (!(i % 3)) burst(1, sessionSustainedDataRx1s);
        nowUS += 1000;
        burst(2, sessionSustainedDataRx1s);
        burst(0, 1);
        s.servicePeers.noteDelivery(dst, 1, nowUS);
        co.peerLastDataAckUS = nowUS;
        plan();
        check();
    }
    // A home LLW reply cannot release the regular queue or reuse an old primary.
    s.enqueue();
    memcpy(s.dataFrames[s.txQueue.tail].bytes, owner, 6);
    IOSkywalkPacket packet, *ptr = &packet;
    prepareMedia(packet);
    assert(llw.submit(&llw, nullptr, &ptr, 1, nullptr) == 1);
    radio.counts = co;
    radio.counts.homeDataHeld = true;
    for (unsigned i = 0; i < 3; ++i) s.serviceData(&radio, nowUS);
    assert(radio.sent.empty() && s.txQueue.count == 1 && s.llwQueued == 1);
    assert(!s.llwAudit.homeReplies && !s.llwSkipped && !s.llwAudit.busy);
    radio.counts.homeDataHeld = false;
    s.serviceData(&radio, nowUS);
    assert(s.txQueue.count == 1 && s.llwAudit.homeReplies == 1 && !s.llwTid7);
    assert(radio.sent.size() == 1 && radio.sent.back() == 1);
    // A verified aggregate can keep the data path alive when the peer
    // sends its ordinary acknowledgements on a different channel.
    nowUS += visitOwnerStickyUS;
    memcpy(co.aggregateAck.address, owner, 6);
    co.aggregateAck.channel = 149;
    co.aggregateAck.timeUS = nowUS;
    burst(2, sessionSustainedDataRx1s);
    s.servicePeers.noteDelivery(dst, 1, nowUS);
    plan();
    check();
    // Only fresh data on the selected channel can extend the assignment.
    nowUS += visitOwnerStickyUS;
    burst(2, sessionSustainedDataRx1s);
    s.servicePeers.noteDelivery(dst, 1, nowUS);
    plan();
    assert(s.currentSessionPlan.matchesOwner(owner) && radio.intent.dataChannel == 1);
    assert(radio.intent.stations.matches(owner, 1));
    co.concurrentWcid = false;
    plan();
    assert(!radio.intent.stations.channel);
    co.concurrentWcid = true;
    co.offchanNormalSwitch = false;
    plan();
    assert(!radio.intent.stations.channel);
    co.offchanNormalSwitch = true;
    co.peerRaFixed = 1;
    plan();
    assert(!radio.intent.stations.channel);
    co.peerRaFixed = 0;
    plan();
    assert(radio.intent.stations.matches(owner, 1));
    s.submitVisitPlan(&radio, nullptr, false, nowUS);
    assert(!s.servicePeers.stations.channel);
    s.servicePeers.retireBinding();
    plan();
    assert(!radio.intent.llwGeneration && !s.canShareHome(dst, nowUS, true));
    nowUS = start;
}

static void crossBandQueue() {
    using namespace MtkAwdl;
    const auto start = nowUS;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    MtkAWDLInterface s;
    AirportItlwm radio;
    auto &co = radio.counts;
    auto &plan = s.currentSessionPlan;
    s.homeTx.enabled = true;
    s.infraChannel = s.activeChannel = radio.physical = 1;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    co.txRateIdx = 10;
    memcpy(co.peerMac, owner, 6);
    plan.policy.mode = SessionMode::OffChannelSession;
    plan.hasOwner = true;
    memcpy(plan.ownerMac, owner, 6);
    plan.dataChannel = 149;
    plan.allowHomeData = false;
    s.hear(0, 1, nowUS);
    auto &phone = s.observedPeers[0];
    phone.lastScheduleUS = nowUS;
    phone.sync.awPeriodTU = 16;
    phone.sync.downCounterTU = 64;
    memset(phone.sync.channels, 1, 16);
    phone.sync.channels[2] = 149;
    phone.sync.opClasses[2] = 128;
    auto bulk = [&] {
        s.enqueue();
        memcpy(s.dataFrames[s.txQueue.tail].bytes, owner, 6);
    };
    auto control = [&] {
        s.enqueue();
        auto &p = s.dataFrames[s.txQueue.tail];
        p.length = 74;
        auto *ip = p.bytes + 14;
        ip[5] = 20; ip[6] = 6;
        ip[40] = 0xaa; ip[42] = 0xbb;
        ip[52] = 0x50; ip[53] = 0x10;
    };
    auto pump = [&] { s.serviceData(&radio, nowUS); assert(!s.dataRejected); };

    // A home slot alone cannot authorize an off-channel session's reply.
    bulk();
    control();
    pump();
    assert(!s.crossTx.home && s.txQueue.count == 2 && s.urgentChannel == 149);
    phone.noteDataRx(nowUS - 1000);
    s.hear(1, 149, nowUS);
    s.observedPeers[1].noteDataRx(nowUS - 500);
    pump();
    assert(!s.crossTx.home && s.txQueue.count == 2);
    phone.noteDataRx(nowUS);
    s.homeTx.enabled = false;
    pump();
    assert(radio.sent.empty());
    s.homeTx.enabled = true;
    pump();
    assert(s.crossTx.home == 1 && s.crossTx.peerBypass == 1 && s.txQueue.count == 1);
    assert(s.urgentChannel == 149 && radio.sent.back() == 1);
    for (unsigned i = 0; i < 50; ++i) bulk();
    control();
    nowUS += 40000;
    pump();
    assert(s.txQueue.count == 52);

    // An ordinary home RX has aged out. Use the other station's advertised
    // slot even while the owner's aggregate already fills the single limit.
    nowUS = start + 2 * visitPeriodUS;
    s.visiting = radio.allowAwayQos = co.peerWcidActive = true;
    co.peerChannel = s.activeChannel = radio.physical = 149;
    co.peerBaState = PeerBaState::Active;
    co.peerBw = 80;
    co.peerBaWinSize = 64;
    co.visitId = 1;
    co.visitTxUntil = nowUS + 8000;
    co.dataInFlight = 16;
    co.sharedInFlight = 2;
    pump();
    assert(s.crossTx.flight && s.txQueue.count == 52);
    co.sharedInFlight = 0;
    co.visitTxUntil = nowUS + 1000;
    pump();
    assert(s.crossTx.tail && s.txQueue.count == 52);
    co.visitTxUntil = nowUS + 8000;
    pump();
    assert(s.crossTx.away == 1 && s.crossTx.tcp == 2 && s.crossTx.tcpLate == 1);
    assert(s.txQueue.count == 51 && s.crossTx.peerBypass == 2 && radio.tids.back() == 0xff);
    co.dataInFlight = 0;
    co.visitTxUntil = nowUS + 35000;
    pump();
    assert(!s.txQueue.count && !s.urgentChannel && radio.tids.back() == 0);

    // A busy destination cannot consume its packet or stall a ready owner.
    control();
    bulk();
    bulk();
    radio.busyDst = dst[0];
    pump();
    assert(s.crossTx.busy == 1 && radio.busyCalls == 1 && s.crossTx.ownerBypass == 2);
    assert(s.txQueue.count == 1 && !memcmp(s.dataFrames[s.txQueue.head].bytes, dst, 6));
    radio.busyDst = 0;
    pump();
    assert(!s.txQueue.count && s.crossTx.away == 2);
    // A supplemental visit is scoped to the current binding and its mask.
    plan.policy.mode = SessionMode::HomeSession;
    plan.dataChannel = 1;
    plan.serviceChannel = 149;
    plan.allowHomeData = true;
    co.peerWcidActive = false;
    s.servicePeers.bind(dst, true);
    s.servicePeers.noteMedia(dst, nowUS);
    s.servicePeers.mediaWindow = peerWindow(phone, 149, nowUS + visitPeriodUS);
    control();
    pump();
    assert(s.txQueue.count == 1);
    co.serviceGeneration = s.servicePeers.binding.generation;
    pump();
    assert(!s.txQueue.count && s.crossTx.away == 3 && !s.llwQueued);
    nowUS = start;
}

static void crossBandFairness() {
    using namespace MtkAwdl;
    const auto start = nowUS;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    MtkAWDLInterface s;
    AirportItlwm radio;
    auto &co = radio.counts;
    auto &plan = s.currentSessionPlan;
    auto &q = s.txQueue;
    auto &stats = s.crossTx;
    s.homeTx.enabled = true;
    s.infraChannel = 1;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    co.txRateIdx = 10;
    memcpy(co.peerMac, owner, 6);
    plan.policy.mode = SessionMode::OffChannelSession;
    plan.hasOwner = true;
    memcpy(plan.ownerMac, owner, 6);
    plan.dataChannel = 149;
    plan.allowHomeData = false;
    s.hear(0, 1, nowUS);
    s.observedPeers[0].noteDataRx(nowUS);
    auto add = [&](bool primary, bool tcp, uint8_t port) {
        s.enqueue();
        auto &f = s.dataFrames[q.tail];
        if (primary) memcpy(f.bytes, owner, 6);
        f.length = tcp ? 74 : 62;
        auto *ip = f.bytes + 14;
        ip[5] = tcp ? 20 : 8;
        ip[6] = tcp ? 6 : 17;
        ip[40] = 1; ip[43] = port;
        if (tcp) { ip[52] = 0x50; ip[53] = 0x10; }
        else ip[45] = 8;
        return q.tail;
    };
    auto pump = [&] { s.serviceData(&radio, nowUS); assert(!s.dataRejected); };

    // At home the same peer's UDP must stay queued, even with spare credit.
    s.activeChannel = radio.physical = 1;
    const auto held = add(false, false, 1);
    add(true, false, 2);
    add(false, true, 3);
    pump();
    assert(stats.home == 1 && stats.tcp == 1 && stats.peerFlow == 1 && q.head == held && q.count == 2);
    pump();
    assert(stats.home == 1 && q.count == 2);

    nowUS += 1000;
    s.visiting = radio.allowAwayQos = co.peerWcidActive = true;
    co.peerChannel = s.activeChannel = radio.physical = 149;
    co.peerBaState = PeerBaState::Active;
    co.peerBw = 80;
    co.peerBaWinSize = 64;
    co.visitId = 7;
    co.visitTxUntil = nowUS + 50000;
    co.dataInFlight = 112;
    s.hear(1, 149, nowUS);
    s.observedPeers[1].noteDataRx(nowUS);
    add(false, true, 3);
    const auto pending = add(false, true, 3);
    add(false, true, 4);
    for (unsigned n = 0; n < 50; ++n) add(true, false, 2);
    const auto other = add(true, true, 5);
    pump();
    assert(stats.away == 2 && stats.tcp == 3 && stats.pairs == 1 && stats.credit == 1);
    assert(q.head == held && q.cross.peer.pick(true) == pending);
    assert(stats.ownerFlow == 1 && q.tail != other && radio.sent.size() == 17);
    assert(stats.ownerBypass == 14 && stats.peerFlow == 3);

    // Both borrowed descriptors are occupied. The owner gets a bounded
    // drain interval, then resumes even if no credit is returned.
    co.sharedInFlight = 2;
    nowUS += 5000;
    pump();
    assert(stats.drains == 1 && stats.retryOnCompletion && radio.sent.size() == 31);
    nowUS += 4200;
    pump();
    assert(stats.drains == 1 && radio.sent.size() == 47);
    assert(stats.waitUS[CrossBandStats::Credit] == 9200);
    co.sharedInFlight = 1;
    nowUS += 100;
    pump();
    assert(stats.tcp == 3 && q.head == pending && stats.aged == 1);
    // The remaining TCP frame takes the next available descriptor.
    co.sharedInFlight = 0;
    co.dataInFlight = 15;
    pump();
    assert(!q.count && stats.away == 4 && stats.tcp == 4);

    // A real drain of the aggregate must make the datagram eligible even
    // with an owner backlog. Neither a short tail nor busy starts a drain.
    nowUS += visitPeriodUS;
    co.dataInFlight = 112;
    s.observedPeers[1].noteDataRx(nowUS);
    add(false, false, 1);
    add(false, false, 1);
    for (unsigned n = 0; n < 50; ++n) add(true, false, 2);
    nowUS += 5000;
    co.visitTxUntil = nowUS + 1000;
    pump();
    assert(stats.tail && stats.drains == 1 && q.count == 52);
    co.visitTxUntil = nowUS + 40000;
    pump();
    assert(stats.drains == 2 && q.count == 51 && stats.limit && stats.aged == 2);
    co.dataInFlight = 15;
    nowUS += 1500;
    radio.busyDst = dst[0];
    pump();
    assert(stats.busy == 1 && q.count == 1 && stats.waitUS[CrossBandStats::Limit] == 1500);
    radio.busyDst = 0;
    pump();
    assert(!q.count && stats.away == 6);

    // Slow completions can keep the aggregate above the single limit
    // throughout a drain. Only one aged frame may borrow a credit here.
    co.dataInFlight = 112;
    add(false, false, 1);
    add(false, false, 1);
    nowUS += visitPeriodUS / 4;
    co.visitTxUntil = nowUS + 40000;
    s.observedPeers[1].noteDataRx(nowUS);
    co.sharedInFlight = 2;
    pump();
    assert(stats.aged == 2 && q.count == 2);
    co.sharedInFlight = 0;
    radio.busyDst = dst[0];
    pump();
    assert(stats.aged == 2 && q.count == 2);
    radio.busyDst = 0;
    pump();
    assert(stats.aged == 3 && q.count == 1);
    nowUS += visitPeriodUS / 4 - 1;
    pump();
    assert(q.count == 1);
    ++nowUS;
    pump();
    assert(!q.count && stats.aged == 4);

    // The first shared frame can fit even when a second would overrun
    // the same visit. The next visit must authorize the remainder anew.
    co.dataInFlight = 0;
    co.visitTxUntil = nowUS + 2500;
    add(false, true, 6);
    auto last = add(false, true, 7);
    const auto tail = stats.tail;
    pump();
    assert(q.count == 1 && q.head == last && stats.tail == tail + 1);
    nowUS += 3000;
    pump();
    assert(q.count == 1);
    ++co.visitId;
    co.visitTxUntil = nowUS + 20000;
    pump();
    assert(!q.count);
    nowUS = start;
}

static void crossBandTcp() {
    using namespace MtkAwdl;
    struct { uint8_t bytes[257]; uint16_t length; } frame{};
    frame.bytes[12] = 0x86; frame.bytes[13] = 0xdd; frame.bytes[14] = 0x60;
    frame.bytes[20] = 6; frame.bytes[66] = 0x50;
    frame.length = 256; frame.bytes[19] = 202;
    assert(CrossPeerFlows::smallTcp(frame));
    ++frame.length;
    ++frame.bytes[19];
    assert(!CrossPeerFlows::smallTcp(frame));
    --frame.length;
    assert(!CrossPeerFlows::smallTcp(frame));

    const auto start = nowUS;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    MtkAWDLInterface s;
    AirportItlwm radio;
    auto &co = radio.counts;
    auto &plan = s.currentSessionPlan;
    auto &q = s.txQueue;
    auto &stats = s.crossTx;
    s.homeTx.enabled = true;
    s.infraChannel = 1;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    co.txRateIdx = 10;
    memcpy(co.peerMac, owner, 6);
    plan.policy.mode = SessionMode::OffChannelSession;
    plan.hasOwner = true;
    memcpy(plan.ownerMac, owner, 6);
    plan.dataChannel = 149;
    plan.allowHomeData = false;
    auto tcp = [&](unsigned payload = 0) {
        s.enqueue();
        auto &f = s.dataFrames[q.tail];
        f.length = 74 + payload;
        auto *ip = f.bytes + 14;
        ip[5] = 20 + payload; ip[6] = 6;
        ip[40] = 1; ip[43] = 2;
        ip[52] = 0x50; ip[53] = 0x10;
        return q.tail;
    };
    auto pump = [&] { s.serviceData(&radio, nowUS); assert(!s.dataRejected); };

    // At home an aged backlog still needs fresh RX and stays at two credits.
    s.activeChannel = radio.physical = 1;
    s.hear(0, 1, nowUS);
    for (unsigned n = 0; n < 12; ++n) tcp();
    nowUS += visitPeriodUS;
    pump();
    assert(!stats.tcp && stats.waiting == CrossBandStats::Window);
    s.dataPause.paused = true;
    s.wakeForPeerReply(dst, 149);
    s.wakeForPeerReply(owner, 1);
    assert(!s.dataPumpPending && !stats.rxWake);
    s.observedPeers[0].noteDataRx(nowUS);
    s.wakeForPeerReply(dst, 1);
    s.wakeForPeerReply(dst, 1);
    assert(s.dataPumpPending && s.pump.delay == 1 && stats.rxWake == 1);
    s.dataPumpPending = false;
    s.dataPause.paused = false;
    pump();
    assert(stats.tcp == 2 && stats.peak == 2 && !stats.extra && q.count == 10);

    s.visiting = radio.allowAwayQos = co.peerWcidActive = true;
    co.peerChannel = s.activeChannel = radio.physical = 149;
    co.peerBaState = PeerBaState::Active;
    co.peerBw = 80;
    co.peerBaWinSize = 64;
    co.visitId = 7;
    s.hear(1, 149, ++nowUS);
    s.observedPeers[1].noteDataRx(nowUS);
    co.visitTxUntil = nowUS + 45000;
    co.visitTxNotBefore = nowUS + 500;
    pump();
    assert(q.count == 10);
    nowUS = co.visitTxNotBefore;
    pump();
    assert(q.count == 4 && stats.peak == 6 && stats.extra == 4 && stats.retryOnCompletion);
    assert(stats.small == 8 && stats.ackOnly == 8 && stats.smallLate == 8);
    assert(stats.maxSmallUS == nowUS - start);

    // Completions trickling in cannot keep the extra credits occupied.
    co.dataInFlight = co.sharedInFlight = 3;
    pump();
    assert(q.count == 4);
    co.sharedInFlight = 2;
    co.dataInFlight = 12; // Keep four single-frame slots for media.
    pump();
    assert(q.count == 4);
    co.dataInFlight = 2;
    co.visitTxUntil = nowUS + 5000; // A regular descriptor fits, a burst does not.
    pump();
    assert(q.count == 4);
    co.visitTxUntil = nowUS + 45000;
    radio.result = kIOReturnBusy;
    pump();
    assert(q.count == 4 && stats.extra == 4 && stats.busy == 1);
    radio.result = kIOReturnSuccess;
    pump();
    assert(!q.count && stats.extra == 8 && stats.tcp == 12);

    // A single short opportunity can serve a delayed stream first. Its
    // next packet cannot take the displaced flow's turn in the next pump.
    co.dataInFlight = co.sharedInFlight = 0;
    s.enqueue();
    const auto ordinary = q.head;
    auto &datagram = s.dataFrames[ordinary];
    datagram.length = 62;
    datagram.bytes[19] = datagram.bytes[59] = 8;
    datagram.bytes[20] = 17;
    auto &option = s.dataFrames[tcp(12)];
    option.bytes[66] = 0x80;
    const auto last = tcp(1);
    nowUS += CrossBandBatch::graceUS;
    co.visitTxUntil = nowUS + 2000;
    pump();
    assert(q.head == ordinary && q.count == 2 && stats.priority == 1 && stats.ackOnly == 13);
    pump();
    assert(q.head == last && q.count == 1 && stats.priority == 1);
    pump();
    assert(!q.count && stats.small == 14 && stats.ackOnly == 13);

    // Fresh frames, non-TCP frames and malformed headers cannot consume
    // extra credit. An ineligible stream head also protects its successors.
    co.dataInFlight = co.sharedInFlight = 2;
    co.visitTxUntil = nowUS + 40000;
    auto &head = s.dataFrames[tcp()];
    tcp();
    pump();
    assert(q.count == 2);
    nowUS += CrossBandBatch::graceUS;
    head.bytes[66] = 0xf0;
    pump();
    assert(q.count == 2 && stats.extra == 8);
    head.bytes[66] = 0x50;
    pump();
    assert(!q.count && stats.extra == 10);
    s.enqueue();
    nowUS += CrossBandBatch::graceUS;
    pump();
    assert(q.count == 1 && stats.extra == 10);
    co.dataInFlight = co.sharedInFlight = 0;
    pump();
    assert(!q.count);

    // Keep an installed TID 7 station first in the visit, even with a
    // full burst of overdue ordinary TCP for the same destination.
    auto &phone = s.observedPeers[1];
    phone.lastScheduleUS = nowUS;
    phone.sync.awPeriodTU = 16;
    phone.sync.downCounterTU = 64;
    memset(phone.sync.channels, 149, 16);
    s.servicePeers.bind(dst, true);
    s.servicePeers.mediaWindow = peerWindow(phone, 149, nowUS + visitPeriodUS);
    co.serviceGeneration = co.second.visitGeneration = s.servicePeers.binding.generation;
    co.second.active = true;
    co.second.channel = 149;
    co.second.rateIdx = 10;
    memcpy(co.second.mac, dst, 6);
    for (unsigned n = 0; n < 6; ++n) tcp();
    nowUS += CrossBandBatch::graceUS;
    MtkLLWInterface llw;
    llw.parent = &s;
    IOSkywalkPacket packet, *ptr = &packet;
    prepareMedia(packet);
    for (unsigned n = 0; n < q.mediaBurst; ++n)
        assert(llw.submit(&llw, nullptr, &ptr, 1, nullptr) == 1);
    const auto offset = radio.tids.size();
    pump();
    assert(!llw.txDrop && !q.size() && s.llwSecondTid7 == q.mediaBurst);
    assert(radio.tids.size() == offset + q.mediaBurst + 6 && stats.extra == 14);
    for (unsigned n = 0; n < q.mediaBurst; ++n) assert(radio.tids[offset + n] == 7);
    for (unsigned n = 0; n < 6; ++n) assert(radio.tids[offset + q.mediaBurst + n] == 0xff);

    // A media owner and one completion at a time used to leave every
    // reverse ACK waiting for four completions before admitting another.
    s.servicePeers.bind(owner, true);
    co.second = {};
    co.serviceGeneration = s.servicePeers.binding.generation;
    co.dataInFlight = co.sharedInFlight = CrossBandBatch::burstLimit - 1;
    for (unsigned i = 0; i < 12; ++i) tcp();
    nowUS += visitPeriodUS - 1;
    co.visitTxUntil = nowUS + 45000;
    phone.noteDataRx(nowUS);
    pump();
    assert(q.count == 12);
    ++nowUS;
    --co.serviceGeneration;
    pump();
    assert(q.count == 12);
    ++co.serviceGeneration;
    co.dataInFlight = 12;
    pump();
    assert(q.count == 12);
    co.dataInFlight = co.sharedInFlight;
    const auto delayed = stats.ackLate;
    for (unsigned i = 0; i < 12; ++i) {
        pump();
        assert(q.count == 11 - i && stats.peak == CrossBandBatch::burstLimit);
        nowUS += 1000;
    }
    assert(stats.ackRefill == 12 && stats.ackLate == delayed + 12);
    tcp(1);
    tcp();
    nowUS += visitPeriodUS;
    phone.noteDataRx(nowUS);
    co.visitTxUntil = nowUS + 45000;
    pump();
    assert(q.count == 2 && stats.ackRefill == 12);
    co.sharedInFlight = co.dataInFlight = 0;
    pump();
    assert(!q.count);
    nowUS = start;
}

static void crossBandEvidence() {
    using namespace MtkAwdl;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    MtkAWDLInterface s;
    auto &peers = s.servicePeers;
    peers.bind(dst, true);
    peers.noteDelivery(dst, 1, nowUS);
    s.hear(0, 44, nowUS);
    auto &data = s.observedPeers[0];
    memcpy(data.address, owner, 6);
    data.lastScheduleUS = nowUS;
    data.sync.awPeriodTU = 16;
    data.sync.channels[1] = 44;
    MacRadioProfile radio{};
    radio.homeChannel = 1;
    radio.homeAllowed = radio.offchanEnabled = true;
    radio.ch149Allowed = false;
    auto select = [&](uint64_t t) {
        VisitPeerWindow window{};
        peers.selectStations(true, radio, s.observedPeers, {}, s.unicastMI, t, window);
        return window.mask;
    };
    assert(!select(nowUS));
    data.noteDataRx(nowUS);
    assert(!select(nowUS));
    for (unsigned i = 1; i < sessionActiveHomeRx1s; ++i) data.noteDataRx(nowUS);
    assert(select(nowUS) == 2 && peers.stations.matches(owner, 44));
    assert(!select(nowUS + visitOwnerStickyUS) && !peers.stations.channel);
    radio.ch44Allowed = false;
    assert(!select(nowUS));
    radio.ch44Allowed = true;
    radio.homeChannel = 157;
    assert(!select(nowUS));
    radio.homeChannel = 0;
    assert(!select(nowUS));
    radio.homeChannel = 1;
    data.sync.channels[1] = 1;
    assert(!select(nowUS));
    data.sync.channels[1] = 44;
    assert(select(nowUS) == 2);
    // A companion doing its own bulk transfer retains the single-peer path.
    s.hear(1, 1, nowUS);
    AnnouncementCompletions evidence{};
    auto &ack = evidence.aggregateAck;
    memcpy(ack.address, dst, 6);
    ack.channel = 1;
    ack.timeUS = nowUS;
    VisitPeerWindow window{};
    peers.selectStations(true, radio, s.observedPeers, evidence, s.unicastMI, nowUS, window);
    assert(!window.mask && !peers.stations.channel);
    assert(select(nowUS) == 2);
    peers.clearEvidence();
    assert(!peers.stations.channel && !peers.binding.rxUS);
    const auto expiry = peers.mediaUntilUS;
    data.lastScheduleUS = expiry;
    for (unsigned i = 0; i < sessionActiveHomeRx1s; ++i) data.noteDataRx(expiry);
    assert(!select(expiry) && !peers.stations.channel);
}

static void interactiveHandoff() {
    using namespace MtkAwdl;
    const uint8_t owner[] = {6,5,4,3,2,1};
    const uint8_t slots[16] = {149,149,149,149,1,1,1,1,149,149,149,149,1,1,1,1};
    for (unsigned phoneIndex : {0u, 1u}) {
        MtkAWDLInterface s;
        AirportItlwm radio;
        s.infraChannel = s.activeChannel = radio.physical = 1;
        auto &co = s.lastCompletions;
        co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
        co.offchanNormalSwitch = co.peerApRole = true;
        auto &ctrl = s.observedPeers[1 - phoneIndex];
        auto &phone = s.observedPeers[phoneIndex];
        for (auto *p : {&ctrl, &phone}) {
            p->frames = 1;
            p->lastFrameUS = p->lastScheduleUS = nowUS;
            p->sync.awPeriodTU = 16;
            p->sync.downCounterTU = 64;
            memcpy(p->sync.channels, slots, 16);
            memset(p->sync.opClasses, 128, 16);
        }
        memcpy(ctrl.address, owner, 6);
        memcpy(phone.address, dst, 6);
        ctrl.channel = 1;
        phone.channel = 149;
        co.resident14.generation = 7;
        co.resident14.channel = 1;
        co.resident14.rxMask = 0x41;
        memcpy(co.residentPrimaryMac, owner, 6);
        ctrl.noteDataRx(nowUS - 2 * visitOwnerStickyUS, true, 96);
        for (unsigned i = 0; i < sessionSustainedDataRx1s; ++i) phone.noteDataRx(nowUS, false, 120);
        s.servicePeers.bind(dst, true);
        auto plan = [&] { s.submitVisitPlan(&radio, slots, false, nowUS); };
        plan();
        assert(radio.intent.stations.matches(owner, 1) && radio.intent.stations.interactive);
        assert(radio.intent.llwVisit.channel == 149 && radio.intent.llwVisit.mask);
        assert(radio.intent.stations.untilUS == ctrl.lastInteractiveUS + sessionHomeGraceUS);
        // Hearing the same controller on the other band cannot move a
        // working station or refresh the original channel's lease.
        auto &other = s.observedPeers[2];
        other = ctrl;
        other.channel = 149;
        for (unsigned i = 0; i < sessionSustainedDataRx1s; ++i) other.noteDataRx(nowUS, true, 96);
        plan();
        assert(radio.intent.stations.matches(owner, 1));
        assert(radio.intent.stations.untilUS == ctrl.lastInteractiveUS + sessionHomeGraceUS);
        other = {};
        co.resident14.rxMask = 1;
        plan();
        assert(!radio.intent.stations.channel);
        co.resident14.rxMask = 0x41;
        ctrl.lastInteractiveUS = ctrl.lastDataRxUS = nowUS - sessionHomeGraceUS;
        plan();
        assert(!radio.intent.stations.channel);
        assert(radio.intent.residency.matches(dst, s.servicePeers.binding.generation, nowUS));
        assert(!radio.intent.residency.matches(owner, s.servicePeers.binding.generation, nowUS));
        assert(!radio.intent.residency.matches(dst, s.servicePeers.binding.generation, s.servicePeers.mediaUntilUS));
        auto idle = s.servicePeers;
        idle.clearPlan();
        VisitIntent keep{};
        idle.describeVisit(keep, nowUS);
        assert(keep.residency.matches(dst, idle.binding.generation, nowUS));
        assert(!keep.llwGeneration && !keep.llwVisit.mask && !keep.stations.channel);
        idle.retireBinding();
        VisitIntent released{};
        idle.describeVisit(released, nowUS);
        assert(!released.residency.binding);

        // A primary already held by media can yield to verified control
        // traffic, even when both peers have active non-media connections.
        memcpy(co.residentPrimaryMac, dst, 6);
        co.resident14.channel = ctrl.channel = 149;
        co.resident14.rxMask = 0x81;
        memcpy(co.aggregateAck.address, dst, 6);
        co.aggregateAck.channel = 149;
        co.aggregateAck.timeUS = nowUS;
        for (unsigned i = 0; i < sessionActiveHomeRx1s; ++i) ctrl.noteDataRx(nowUS, true, 100);
        plan();
        assert(radio.intent.stations.matches(owner, 149) && radio.intent.stations.interactive);
        assert(s.servicePeers.joint.active(nowUS));
        co.residentBulkAckUS = nowUS;
        plan();
        assert(!radio.intent.stations.channel);
        co.residentBulkAckUS = nowUS - visitOwnerStickyUS;
        plan();
        assert(radio.intent.stations.matches(owner, 149));
        phone.noteDataRx(nowUS, false, 1400);
        plan();
        assert(!radio.intent.stations.channel);
        // Even a single control-size aggregate retains the regular policy
        // when there is no recent interactive flow on the other side.
        phone.lastBulkRxUS = 0;
        ctrl.lastInteractiveUS = nowUS - visitOwnerStickyUS;
        plan();
        assert(!radio.intent.stations.channel);
        co.aggregateAck = {};
        co.resident14.channel = 149;
        memcpy(co.residentPrimaryMac, owner, 6);
        memcpy(co.aggregateAck.address, owner, 6);
        co.aggregateAck.channel = 149;
        co.aggregateAck.timeUS = co.residentBulkAckUS = nowUS;
        phone.dataRxLast1s = phone.dataRateWindowFrames = 0;
        plan();
        assert(radio.intent.stations.matches(owner, 149) && !radio.intent.stations.interactive);
    }
}

static void mixedHomeResidence() {
    using namespace MtkAwdl;
    using Purpose = VisitPeerWindow::Purpose;
    const auto start = nowUS;
    const uint8_t owner[6] = {6,5,4,3,2,1};
    const uint8_t slots[16] = {149,149,149,149,1,1,1,1,149,149,149,149,1,1,1,1};
    AirportItlwm radio;
    MtkAWDLInterface s;
    s.activeChannel = s.infraChannel = radio.physical = 1;
    auto &co = s.lastCompletions;
    co.visitsAvailable = co.offchan = co.dualWcid = co.concurrentWcid = true;
    co.offchanNormalSwitch = co.peerApRole = true;
    co.resident14.generation = 12;
    co.resident14.channel = co.peerChannel = 1;
    co.peerWcidActive = true;
    memcpy(co.residentPrimaryMac, owner, 6);
    memcpy(co.peerMac, owner, 6);
    auto &p = s.observedPeers[0];
    s.hear(0, 1, nowUS);
    memcpy(p.address, owner, 6);
    p.lastScheduleUS = nowUS;
    p.sync.awPeriodTU = 16;
    p.sync.downCounterTU = 64;
    memcpy(p.sync.channels, slots, 16);
    memset(p.sync.opClasses, 128, 16);
    auto plan = [&](bool boost = false) { s.submitVisitPlan(&radio, slots, boost, nowUS); };
    auto &intent = radio.intent;
    auto &w = intent.peer;
    auto &sp = s.servicePeers;
    plan();
    assert(!w.supplemental);
    co.residentPrimaryAckUS = co.peerLastDataAckUS = nowUS;
    for (unsigned i = 0; i < sessionActiveHomeRx1s; ++i) p.noteDataRx(nowUS);
    plan();
    assert(intent.dataChannel == 1 && intent.hasOwner && !memcmp(intent.ownerMac, owner, 6));
    assert(w.supplemental && w.purpose == Purpose::Follow && w.mask == 0x0f0f && w.widthMhz == 80);
    assert(sp.rtg.active(nowUS) && !memcmp(s.currentSessionPlan.tlv18.channels, slots, 16));
    assert(!intent.llwGeneration && !intent.stations.channel);
    for (unsigned i = 0; i < 16; ++i)
        assert(w.present(149, start + i * visitPeriodUS) == (slots[i] == 149));

    // The primary disappears from the TX snapshot while the radio is away.
    co.peerWcidActive = false;
    co.visitTxUntil = start + 3 * visitPeriodUS;
    s.activeChannel = radio.physical = 149;
    s.visiting = true;
    nowUS += 20000;
    s.hear(1, 149, nowUS);
    auto &away = s.observedPeers[1];
    memcpy(away.address, owner, 6);
    away.noteDataRx(nowUS);
    plan();
    assert(intent.dataChannel == 1 && intent.hasOwner && !memcmp(intent.ownerMac, owner, 6));
    assert(w.purpose == Purpose::Follow && !intent.stations.channel);
    s.enqueue();
    memcpy(s.dataFrames[s.txQueue.tail].bytes, owner, 6);
    s.enqueue();
    radio.counts = co;
    s.serviceData(&radio, nowUS);
    assert(radio.sent.size() == 1 && radio.sent.back() == 149 && radio.tids.back() == 0xff);
    assert(s.txQueue.count == 1 && !memcmp(s.dataFrames[s.txQueue.head].bytes, dst, 6));
    s.txQueue.popFront(s.dataFrames);
    s.activeChannel = radio.physical = 1;
    s.visiting = false;
    co.peerWcidActive = true;
    away = {};

    co.infraDataBusy = true;
    plan();
    assert(!w.supplemental && !sp.dataWindow.mask && !sp.rtg.active(nowUS));
    co.infraDataBusy = false;
    co.concurrentWcid = false;
    plan();
    assert(!w.supplemental);
    co.concurrentWcid = true;
    s.hear(1, 1, nowUS);
    away.noteDataRx(nowUS);
    plan();
    assert(!w.supplemental);
    away = {};
    assert(!HomeVisits::bounded(0xc007) && HomeVisits::bounded(0xc003));
    sp.homeVisits.noteData(65536, nowUS);
    plan();
    assert(!w.supplemental);
    nowUS += 500000;
    plan();
    assert(w.purpose == Purpose::Follow);
    nowUS = start + sessionHomeYieldUS;
    plan();
    assert(!w.supplemental);
    uint8_t query[74] = {0x33,0x33,0,0,0,0xfb};
    query[12] = 0x86; query[13] = 0xdd; query[20] = 17;
    query[56] = 0x14; query[57] = 0xe9;
    assert(!HomeVisits::mdnsQuery(query, 73));
    query[64] = 0x80;
    assert(!HomeVisits::mdnsQuery(query, sizeof(query)));
    query[64] = 0;
    sp.homeVisits.noteTx(query, sizeof(query), nowUS);
    plan();
    assert(w.supplemental && w.purpose == Purpose::Browse && w.mask == 3 && !w.dataUntilUS);
    assert(!sp.rtg.active(nowUS) && intent.dataChannel == 1 && !intent.stations.channel);
    uint8_t onlyHome[16];
    memset(onlyHome, 1, sizeof(onlyHome));
    auto profile = s.buildRadioProfile();
    profile.ch149Allowed = false;
    auto probe = sp.homeVisits.candidate(profile, co, s.observedPeers, onlyHome, false, nowUS);
    assert(probe.channel == 44 && probe.mask == 1 && probe.purpose == Purpose::Browse);
    profile.ch44Allowed = false;
    assert(!sp.homeVisits.candidate(profile, co, s.observedPeers, slots, true, nowUS).mask);
    profile = s.buildRadioProfile();
    profile.homeChannel = 149;
    assert(!sp.homeVisits.candidate(profile, co, s.observedPeers, slots, true, nowUS).mask);
    nowUS = start + sessionHomeGraceUS;
    plan(true);
    assert(!w.supplemental);
    co.residentPrimaryAckUS = co.peerLastDataAckUS = nowUS;
    plan();
    assert(!w.supplemental);

    // Keep setup open across one renewal of the schedule. Duplicate
    // enables and beacons alone must not extend the setup deadline.
    s.hear(1, 1, nowUS);
    away.lastScheduleUS = nowUS;
    away.sync = p.sync;
    assert(sp.bind(dst, true));
    plan();
    assert(sp.starting && w.purpose == Purpose::Setup);
    const auto expires = sp.mediaUntilUS;
    nowUS += awayScheduleFreshUS;
    co.residentPrimaryAckUS = co.peerLastDataAckUS = nowUS;
    plan();
    assert(!w.supplemental);
    away.lastScheduleUS = nowUS;
    assert(!sp.bind(dst, true));
    plan();
    assert(w.purpose == Purpose::Setup && sp.mediaUntilUS == expires);
    nowUS = expires;
    co.residentPrimaryAckUS = co.peerLastDataAckUS = away.lastScheduleUS = nowUS;
    plan();
    assert(!w.supplemental && !intent.llwGeneration);
    const uint8_t body[] = {1, 0, 0};
    assert(s.unicastMI.capture(dst, body, sizeof(body), body, sizeof(body), nowUS)
           == UnicastMI::Result::Accepted);
    plan();
    assert(sp.starting && w.purpose == Purpose::Setup && sp.mediaUntilUS > nowUS);
    const auto retry = sp.mediaUntilUS;
    nowUS += 1000;
    plan();
    assert(sp.mediaUntilUS == retry);
    s.unicastMI.reset();
    sp.noteMedia(dst, nowUS);
    plan();
    assert(!sp.starting && w.supplemental && sp.mediaUntilUS == nowUS + awayScheduleFreshUS);
    assert(sp.retireBinding() && !sp.mediaUntilUS);
    nowUS = start;
}

int main() {
    denseInteractive();
    soloReplyTraffic();
    ownerHomeAck(Companion::Active);
    ownerHomeAck(Companion::Absent);
    ownerHomeAck(Companion::Cached);
    jointVisitTx(0);
    jointVisitTx(16 * 1024);
    interactiveHandoff();
    mixedHomeResidence();
    crossBandQueue();
    crossBandFairness();
    crossBandTcp();
    crossBandEvidence();
    crossBandStations(false);
    crossBandStations(true);
    sharedAwayMedia();
    retainDataVisit();
    crossChannelMedia(false);
    crossChannelMedia(true);
    pacingLimits();
    scheduledHomePeers();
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
            auto &p = stream.dataFrames[stream.txQueue.head];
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
        stream.dataFrames[stream.txQueue.head].lowLatency = true;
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
            auto &p = stream.dataFrames[stream.txQueue.head];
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
        stream.dataFrames[stream.txQueue.head].queuedUS -= 100000;
        stream.enqueue();
        stream.serviceData(&camera, nowUS);
        assert(!stream.txQueue.count && !stream.llwQueued && camera.sent.size() == 4);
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
        assert(!stream.txQueue.count && !stream.llwQueued && camera.sent.size() == 4);
        assert(stream.llwAudit.owner==1 && stream.llwSkipped==3);
        media();
        stream.dataFrames[stream.txQueue.head].queuedUS -= 100000;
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
    assert(iface.txQueue.count == 1 && radio.sent.empty() && iface.visitRequests == 1);
    assert(iface.offchanTxHeld == 1 && iface.urgentChannel == 149);
    move(0); assert(!iface.dataPumpPending);
    iface.dataProbe.lastTxUS = nowUS;
    move(149); assert(iface.dataPumpPending && iface.pump.delay == 1);
    pump();
    assert(!iface.txQueue.count && radio.sent.back() == 149 && iface.offchanTxFlushed == 1);
    nowUS += ItlAWDL::PeerDataProbe::intervalUS;
    iface.hear(1, 157, nowUS);
    move(157); iface.enqueue(); pump();
    assert(!iface.txQueue.count && radio.sent.back() == 157 && iface.offchanTxHeld == 1);
    iface.hear(0, 149, nowUS - 15000000);
    move(149); iface.enqueue(); pump();
    assert(iface.txQueue.count == 1 && iface.offchanTxHeld == 2 && !iface.urgentChannel);
    move(157); assert(iface.dataPumpPending); pump();
    assert(!iface.txQueue.count && radio.sent.back() == 157 && iface.offchanTxFlushed == 2);
    iface.hear(0, 149, nowUS);
    iface.hear(1, 157, nowUS - 15000000);
    iface.enqueue(); pump(); nowUS += 799999; pump();
    assert(iface.txQueue.count == 1);
    ++nowUS; pump(); assert(!iface.txQueue.count && radio.sent.back() == 157);
    iface.enqueue(); pump(); assert(iface.txQueue.count == 1);
    radio.counts.visitsAvailable = false; nowUS += 20000; pump();
    assert(!iface.txQueue.count && iface.offchanTxFlushed == 2);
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
        assert(radio.sent.size() == before + limit && iface.txQueue.count == 1);
        radio.counts.dataInFlight = limit;
        pump(); assert(iface.txQueue.count == 1);
        --radio.counts.dataInFlight;
        pump(); assert(!iface.txQueue.count);
    }
    // The first submission crosses the cutoff. Keep its successor queued across the return.
    radio.counts.dataInFlight = 0;
    radio.submitUS = 1;
    radio.counts.visitTxUntil = nowUS + 1;
    const auto sent = radio.sent.size();
    const auto flushes = radio.flushes;
    iface.enqueue(); iface.enqueue(); pump();
    assert(nowUS == radio.counts.visitTxUntil && radio.sent.size() == sent + 1);
    assert(iface.txQueue.count == 1 && radio.flushes == flushes + 1);
    pump(); ++nowUS; pump(); move(0); pump(); move(157); pump();
    assert(iface.txQueue.count == 1 && radio.sent.size() == sent + 1);
    move(149); radio.counts.visitTxUntil = nowUS + 100000; pump();
    assert(!iface.txQueue.count && radio.sent.size() == sent + 2 && radio.sent.back() == 149);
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
    assert(!iface.txQueue.count && radio.kinds.size() == 1 &&
           radio.kinds.back() == MtkAwdl::TxKind::DataBaEligible);

    radio.counts.peerBaState = MtkAwdl::PeerBaState::Active;
    radio.counts.dataInFlight = 0;
    const auto beforeBa = radio.sent.size();
    for (unsigned i = 0; i < 50; ++i) iface.enqueue();
    pump();
    assert(radio.sent.size() == beforeBa + 48 && iface.txQueue.count == 2);
    // Taper in-flight limit to 16 in the final 10 ms before visitTxUntil.
    iface.txQueue.clear();
    radio.counts.visitTxUntil = nowUS + 8000;
    const auto beforeTaper = radio.sent.size();
    for (unsigned i = 0; i < 20; ++i) iface.enqueue();
    pump();
    assert(radio.sent.size() == beforeTaper + 16 && iface.txQueue.count == 4);

    // On 2.4 GHz home (ch 1), IPv6 multicast (33:33:...) must be held for observed 5 GHz social
    // peer (ch 149) with urgentChannel=149 so mDNS/NDP resolves instead of failing with NWError -65553.
    iface.txQueue.clear();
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
        auto &m = iface.allocate();
        m.length = 58; m.queuedUS = nowUS;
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
    assert(iface.txQueue.count == 1 && radio.sent.size() == sentBeforeMcast);
    assert(iface.urgentChannel == 149 && iface.visitRequests == visBeforeMcast + 1);
    // When radio enters 149, multicast flushes cleanly on 149.
    move(149);
    pump();
    assert(!iface.txQueue.count && radio.sent.size() == sentBeforeMcast + 1 &&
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
    iface.txQueue.clear();
    auto pushMcast = [&](uint8_t b2, uint8_t b3, uint8_t b4, uint8_t b5) {
        auto &m = iface.allocate();
        m.length = 58; m.queuedUS = nowUS;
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
    assert(!iface.txQueue.count && radio.sent.size() == sentBefore5gMdns + 1 && radio.sent.back() == 157);
    pushMcast(0x00, 0x00, 0x00, 0xfb);
    pump(); // 2nd mDNS (even) -> held for 149 with urgentChannel=149
    assert(iface.txQueue.count == 1 && iface.urgentChannel == 149);
    move(149); pump();
    assert(!iface.txQueue.count && radio.sent.back() == 149);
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
    iface.txQueue.clear();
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
    assert(iface.txQueue.count == 1 && iface.urgentChannel == 149);
    memcpy(iface.heldVisit.address, dst, 6);
    iface.heldVisit.channel = 149;
    iface.heldVisit.timeUS = nowUS;
    nowUS += 50000;
    move(149);
    pump();
    assert(!iface.txQueue.count && radio.sent.back() == 149);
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
    assert(!iface.txQueue.count && radio.sent.back() == 157 && iface.heldVisit.timeUS == 0);

    // Non-owner home packet must NOT spin-block in serviceData() when timingPeer is locked to another owner.
    const uint8_t otherOwner[6] = {0x02, 9, 9, 9, 9, 9};
    iface.currentSessionPlan = MtkAwdl::buildSessionPlan(
        iface.buildRadioProfile(), true, false, 0, false, 80, nullptr, otherOwner);
    assert(iface.currentSessionPlan.hasOwner);
    memcpy(iface.timingPeer, otherOwner, 6);
    iface.dataActivity.note(dst, nowUS);
    iface.enqueue();
    pump();
    assert(!iface.txQueue.count && radio.sent.back() == 157);
    assert(memcmp(iface.timingPeer, otherOwner, 6) == 0);

    // Early away-channel arrival (visitTxNotBefore > now) holds TX without dropping frames,
    // schedules dataPump for the remaining wait, releases on boundary or early peer RX,
    // and channelChanged resets any pending long wait back to 1 us.
    iface.currentSessionPlan = {};
    iface.txQueue.clear();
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
    assert(iface.txQueue.count == 1 && radio.sent.size() == sentBeforeEarlyHold);
    assert(iface.dataPumpPending && iface.pump.delay == 12000);
    nowUS += 11999;
    pump();
    assert(iface.txQueue.count == 1 && radio.sent.size() == sentBeforeEarlyHold);
    assert(iface.dataPumpPending && iface.pump.delay == 100);
    ++nowUS;
    pump();
    assert(!iface.txQueue.count && radio.sent.size() == sentBeforeEarlyHold + 1 && radio.sent.back() == 149);
    // Early peer RX clears visitTxNotBefore and releases queued TX immediately.
    radio.counts.visitTxNotBefore = nowUS + 12000;
    iface.enqueue();
    pump();
    assert(iface.txQueue.count == 1 && iface.dataPumpPending && iface.pump.delay == 12000);
    // Returning home while dataPumpPending holds a 12 ms delay resets timer to 1 us.
    move(157);
    assert(iface.dataPumpPending && iface.pump.delay == 1);
    move(149);
    radio.counts.visitTxNotBefore = 0;
    pump();
    assert(!iface.txQueue.count && radio.sent.back() == 149);
}
