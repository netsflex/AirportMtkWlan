#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>
#include <random>
#include <HAL/MtkAwdlServicePeers.hpp>
#include <HAL/MtkAwdlTxScheduler.hpp>
#include <HAL/MtkAwdlUnicastMI.hpp>
#include <HAL/MtkLLWSetup.hpp>
#include <HAL/MtkLLWTxAudit.hpp>

using namespace MtkAwdl;
struct Mac {
    uint8_t bytes[6];
    explicit Mac(unsigned n) : bytes{2,1,2,3,4,uint8_t(n)} {}
};
static Mac a(1), b(2), c(3);

static void testCache() {
    PeerCache cache;
    uint8_t event[0x1d0];
    auto unheld=[](const uint8_t *) { return false; };
    uint8_t group[6]={1}, zero[6]{};
    assert(!cache.enqueue(0,group) && !cache.enqueue(6,zero) && !cache.enqueue(5,a.bytes));
    for (unsigned i=0;i<PeerCache::capacity;++i) assert(cache.enqueue(0,Mac(i).bytes));
    assert(!cache.enqueue(0,Mac(100).bytes));
    for (unsigned i=0;i<PeerCache::capacity;++i) assert(cache.enqueue(2,Mac(i).bytes));
    assert(!cache.enqueue(6,a.bytes));
    for (unsigned i=0;i<PeerCache::queueCapacity;++i) {
        assert(cache.pop(event,unheld));
        assert(event[0]==1 && event[4]==(i<32 ? 1 : 3) && event[13]==i%32);
        for (size_t j=14;j<sizeof(event);++j) assert(!event[j]);
    }
    assert(!cache.live && !cache.depth && !cache.pop(event,unheld));

    // Independent model: per-key ordered mailboxes, FIFO among eligible heads.
    std::mt19937 rng(9149);
    std::deque<std::pair<unsigned,unsigned>> queues[32];
    bool live[32]{};
    unsigned pending=0;
    for (unsigned step=0;step<50000;++step) {
        unsigned id=rng()%32;
        if (!(rng()%997)) {
            cache.reset();
            pending=0;
            for (auto &q : queues) q.clear();
            memset(live,0,sizeof(live));
        } else if (rng()&1) {
            unsigned ops[]={0,6,2}, op=ops[rng()%3];
            const bool accepted=cache.enqueue(op,Mac(id).bytes);
            assert(accepted==(pending<PeerCache::queueCapacity));
            if (accepted) {
                queues[id].emplace_back(step,op==2 ? 3 : 1);
                ++pending;
            }
        } else {
            uint32_t mask=rng();
            unsigned best=32;
            for (unsigned j=0;j<32;++j) {
                if (queues[j].empty()) continue;
                if (queues[j].front().second==3 && (mask&(1u<<j))) continue;
                if (best==32 || queues[j].front().first<queues[best].front().first) best=j;
            }
            const bool emitted=cache.pop(event,[&](const uint8_t *p){return mask&(1u<<p[5]);});
            assert(emitted==(best!=32));
            if (emitted) {
                assert(event[13]==best && event[4]==queues[best].front().second);
                live[best]=event[4]==1;
                queues[best].pop_front();
                --pending;
            }
        }
        unsigned total=0;
        for (bool valid : live) total+=valid;
        assert(cache.depth==pending && cache.live==total);
        for (auto &e : cache.entries) if (e.cached || e.pending) {
            assert(e.cached==live[e.mac[5]] && e.pending==queues[e.mac[5]].size());
        }
    }
}

using IOReturn=int;
constexpr int kIOReturnSuccess=0, kIOReturnBusy=1, kIOReturnNotReady=2;
constexpr int kIOReturnBadArgument=3, kIOReturnUnsupported=4, kIOReturnNoResources=5;
constexpr unsigned APPLE80211_VERSION=1;
struct apple80211_llw_params { uint8_t bytes[44]{}; };
#define __MAC_26_0 260000
#define __IO80211_TARGET __MAC_26_0
struct apple80211_awdl_peer_traffic_registration {
    uint8_t peer[6];
    unsigned name_len;
    char name[128];
    unsigned active;
};
struct apple80211_peer_cache_control { unsigned version, operation; uint8_t peer[6]; };
struct apple80211_awdl_oob_request { uint8_t peer[6]; const void *payload; uint16_t data_len; };
static uint8_t state[0x102b0]{};
static uint8_t *peerManagerState(void *) { return state; }
static uint64_t timeUS=500000;
static uint64_t clockUS() { return timeUS; }
static uint8_t payload[]={24,1,0,9,12,2,0,7,8};
struct AirportItlwm {
    unsigned calls=0;
    uint8_t expectedChannel=149, destination=0;
    int result=0;
    int transmitAwdlAnnouncement(const uint8_t *f, size_t n, TxKind kind, uint8_t ch) {
        ++calls;
        assert(kind==TxKind::UnicastMI && ch==expectedChannel && n==40+sizeof(payload));
        destination=f[9];
        assert(f[0]==0xd0 && f[10]==6 && f[30]==3 && !memcmp(f+40,payload,sizeof(payload)));
        return result;
    }
};
struct Event { unsigned code, id, result; };
struct IO80211SkywalkInterface {
    std::vector<Event> events;
    bool locked=false;
    void reportDataPathEvents(unsigned event, void *p, size_t n, bool async);
};
struct MtkAWDLInterface : IO80211SkywalkInterface {
    MtkAwdl::HomeTxScheduler homeTx;
    MtkAwdl::TxQueue<8> txQueue;
    struct Frame { TxLinks links; bool lowLatency; } dataFrames[8]{};
    LLWTxAudit llwAudit;
    unsigned llwQueued = 0;
    PeerCache peerCache;
    UnicastMI unicastMI;
    LLWSetup llwSetup{};
    LLWFlows llwFlows{};
    ServicePeers servicePeers;
    struct PeerObservation {
        uint8_t address[6]{}, channel{};
        unsigned frames{};
        uint64_t lastFrameUS{}, lastDataRxUS{}, lastScheduleUS{};
        ItlAWDL::PeerSyncInfo sync{};
    } observedPeers[2];
    AwayProbeTracker awayProbe{};
    bool infraAllowed = true;
    MacRadioProfile buildRadioProfile() const {
        MacRadioProfile r{};
        r.homeChannel = infraChannel;
        r.homeAllowed = infraAllowed;
        return r;
    }
    bool canShareHome(const uint8_t *, uint64_t, bool) const;
    UnicastMI::Wait unicastMIWait(const uint8_t *, uint64_t, const AnnouncementCompletions &) const;
    unsigned handoffResets = 0;
    void resetLLWRxHandoff() { ++handoffResets; }
    struct Loop { bool inGate() const { return true; } } gate, *workLoop=&gate;
    struct Config {
        struct { int set(apple80211_peer_cache_control *) { return 0; } } peerCache;
        int setTraffic(apple80211_awdl_peer_traffic_registration *p) {
            return p && p->name_len && p->name_len <= 128 ? 0 : kIOReturnBadArgument;
        }
    } configuration;
    bool peerControlEnabled=true, llwLock=true, llwParamsABI=true, reenter=false;
    bool windowStopping=false, ipv6Enabled=true, hardwareMacActive=true, visiting=false;
    uint8_t activeChannel=149, infraChannel=149, announcementFrame[2048]{};
    uint64_t requestedMac=6, appliedHardwareMac=6;
    SessionPlan currentSessionPlan{};
    template<class T> int configure(const char *, T action) {
        assert(!locked); locked=true;
        const int result=action();
        locked=false;
        return result;
    }
    int record(const char *, int value=kIOReturnUnsupported) { return value; }
    void setProperty(const char*,const char*) {}
    int setLLW_PARAMS(apple80211_llw_params *);
    int setAWDL_PEER_TRAFFIC_REGISTRATION(apple80211_awdl_peer_traffic_registration *);
    int setAWDL_OOB_REQUEST(apple80211_awdl_oob_request *);
    int setPEER_CACHE_CONTROL(apple80211_peer_cache_control *);
    void servicePeerControl(AirportItlwm *, const AnnouncementCompletions &);
    void resetPeerControl();
    void clearLLWTraffic();
    int cache(unsigned op, const Mac &mac) {
        apple80211_peer_cache_control cmd{1,op,{}};
        memcpy(cmd.peer,mac.bytes,6);
        return setPEER_CACHE_CONTROL(&cmd);
    }
    int request(const Mac &mac) {
        apple80211_awdl_oob_request req{};
        memcpy(req.peer,mac.bytes,6);
        req.data_len=sizeof(payload);
        req.payload=state+0x2358;
        memcpy(state+0x2358,payload,sizeof(payload));
        memcpy(state+0x2808,&req.data_len,2);
        int result=setAWDL_OOB_REQUEST(&req);
        memset(state+0x2358,0,sizeof(payload)); // native template can change immediately
        return result;
    }
    void bind(const Mac &mac,bool enabled) {
        apple80211_llw_params llw{};
        memcpy(llw.bytes+4,mac.bytes,6);
        llw.bytes[10]=7; llw.bytes[11]=enabled;
        assert(!setLLW_PARAMS(&llw));
    }
};
#include "control.inc"
void IO80211SkywalkInterface::reportDataPathEvents(unsigned event, void *p, size_t n, bool async) {
    auto *iface=static_cast<MtkAWDLInterface *>(this);
    const auto *v=static_cast<const uint8_t *>(p);
    assert(!locked && !async);
    if (event==0x33) {
        assert(n==0x1d0 && v[0]==1);
        events.push_back({event,v[13],v[4]});
        if (iface->reenter && v[4]==1) {
            iface->reenter=false;
            assert(!iface->cache(2,a));
            assert(!iface->request(a));
        }
    } else {
        assert(event==0x45 && n==7 && !iface->unicastMI.references(v));
        events.push_back({event,v[5],v[6]});
    }
}

static void testControl() {
    MtkAWDLInterface iface;
    AirportItlwm radio;
    AnnouncementCompletions counts{};
    auto &events=iface.events;
    auto &tx=iface.unicastMI;
    auto pump=[&] { iface.servicePeerControl(&radio,counts); };
    auto complete=[&](unsigned status) {
        counts.umiDone=++counts.umiIssued;
        counts.umiStatus=status;
        pump();
    };
    auto expect=[&](unsigned code,unsigned id,unsigned result) {
        assert(!events.empty());
        const auto &v=events.front();
        assert(v.code==code && v.id==id && v.result==result);
        events.erase(events.begin());
    };
    // Peer cache entries survive media disconnects and can be refreshed
    // independently of service registration.
    assert(!iface.cache(0,a) && !iface.cache(6,b) && events.empty());
    pump(); pump();
    expect(0x33,1,1); expect(0x33,2,1);
    assert(iface.peerCache.live==2);
    timeUS+=60000000;
    iface.bind(a,true);
    iface.bind(a,true);
    assert(iface.handoffResets == 1);
    auto &flows=iface.llwFlows;
    memcpy(flows.entries[0].peer,a.bytes,6); flows.entries[0].sent=timeUS;
    memcpy(flows.entries[1].peer,b.bytes,6); flows.entries[1].sent=timeUS;
    iface.bind(a,false);
    assert(iface.handoffResets == 2);
    assert(!iface.llwSetup.enabled && !flows.entries[0].sent && flows.entries[1].sent);
    assert(iface.peerCache.live==2 && !iface.peerCache.depth);

    // Admission changes as soon as the peer manager accepts a request,
    // even if the radio has not issued a new visit plan yet.
    auto &sp = iface.servicePeers;
    sp.replies = {timeUS + 100000, 7, 0xf0f0, 1};
    sp.solo.update(sp.replies, SoloWindowStats::Open);
    assert(!iface.request(b) && !sp.replies.mask);
    assert(sp.solo.exits == 1 && sp.solo.last == SoloWindowStats::Request);
    tx.reset();

    // Per-peer dependencies are explicit. A delete held by a native UMI
    // transaction cannot block another key or be overtaken by its own re-add.
    iface.bind(a,true);
    state[0x102ac]=1;
    assert(!iface.cache(2,a) && !iface.cache(0,a) && !iface.cache(2,b));
    pump(); expect(0x33,2,3);
    timeUS+=500000; pump();
    assert(events.empty() && iface.peerCache.depth==2);
    assert(!iface.request(a) && iface.request(a)==kIOReturnBusy);
    state[0x102ac]=0;
    radio.result=kIOReturnBusy; pump();
    radio.result=kIOReturnNotReady; pump();
    assert(events.empty() && tx.pending==1);
    radio.result=0; pump();
    assert(events.empty());
    complete(0); expect(0x45,1,0); expect(0x33,1,3);
    pump(); expect(0x33,1,1);
    // Cancelling the wait before the OOB request releases the deferred removal.
    state[0x102ac]=1; iface.cache(2,a); pump(); assert(events.empty());
    state[0x102ac]=0; pump(); expect(0x33,1,3);

    // Fully re-entrant add -> delete -> MI. The HAL result precedes deletion.
    for (unsigned round=0;round<32;++round) {
        iface.reenter=true;
        iface.cache(0,a); pump();
        expect(0x33,1,1);
        assert(tx.pending==1);
        pump(); assert(events.empty());
        complete(0); expect(0x45,1,0); expect(0x33,1,3);
        assert(!iface.peerCache.live && !tx.pending);
    }

    // A peer without home-channel evidence must wait behind the owner.
    assert(!iface.request(b) && !iface.request(a));
    iface.currentSessionPlan.hasOwner=true;
    memcpy(iface.currentSessionPlan.ownerMac,a.bytes,6);
    auto calls=radio.calls;
    iface.visiting=true; pump(); iface.visiting=false;
    assert(radio.calls==calls);
    pump(); pump(); assert(radio.calls==calls+1);
    complete(1); expect(0x45,1,0xda);
    iface.currentSessionPlan.hasOwner=false;
    pump(); complete(0); expect(0x45,2,0);
    assert(tx.noAck==1);

    // A late completion after reset cannot be credited to a new transaction.
    iface.request(a); pump();
    auto old=++counts.umiIssued;
    // Sync can be disabled and re-enabled between IPv6 state polls.
    flows.entries[1].sent = timeUS;
    auto &queue = iface.txQueue;
    const auto *first = queue.append(iface.dataFrames);
    queue.append(iface.dataFrames)->lowLatency = true;
    ++iface.llwQueued;
    const auto *last = queue.append(iface.dataFrames);
    iface.homeTx.active = true;
    iface.homeTx.clocks[0].bind(c.bytes, 149, 1);
    iface.cache(0,c); iface.resetPeerControl();
    assert(!flows.entries[1].sent);
    assert(!iface.llwQueued && iface.llwAudit.flushed == 1 && queue.count == 2);
    assert(&iface.dataFrames[queue.head] == first && &iface.dataFrames[queue.tail] == last);
    assert(!iface.homeTx.active && !iface.homeTx.clocks[0].channel);
    assert(!tx.pending && !iface.peerCache.depth && !iface.peerCache.live && !iface.servicePeers.binding.generation);
    iface.request(a); pump();
    counts.umiDone=old; pump(); assert(events.empty());
    complete(0); expect(0x45,1,0);
    iface.request(a); pump(); ++counts.umiIssued;
    timeUS+=UnicastMI::completionTimeoutUS;
    pump(); expect(0x45,1,0xda);
    assert(tx.expired==1 && !tx.queuedTimeout);
    iface.request(a); radio.result=kIOReturnBadArgument;
    pump(); expect(0x45,1,0xda);
    assert(tx.failed==1 && !tx.pending);
    iface.peerControlEnabled=false;
    assert(iface.request(a)==kIOReturnUnsupported && !iface.cache(0,a));
    assert(!iface.peerCache.depth);
}

static void testConcurrentServices() {
    MtkAWDLInterface iface;
    AirportItlwm radio;
    AnnouncementCompletions counts{};
    auto &peers = iface.servicePeers;
    auto &plan = iface.currentSessionPlan;
    plan.hasOwner = true;
    memcpy(plan.ownerMac,b.bytes,6);
    plan.policy.mode = SessionMode::HomeOnly;
    plan.dataChannel = 149;
    auto allowed = [&] { return iface.canShareHome(a.bytes,timeUS,true); };
    auto pump = [&] { iface.servicePeerControl(&radio,counts); };
    auto traffic = [&](const Mac &mac, const char *name, bool active) {
        apple80211_awdl_peer_traffic_registration req{};
        memcpy(req.peer,mac.bytes,6);
        req.name_len = unsigned(strlen(name));
        memcpy(req.name,name,req.name_len);
        req.active = active;
        assert(!iface.setAWDL_PEER_TRAFFIC_REGISTRATION(&req));
    };

    iface.bind(a,true);
    assert(!allowed());
    auto &obs = iface.observedPeers[0];
    memcpy(obs.address,a.bytes,6);
    obs.frames = 1;
    obs.channel = 149;
    obs.lastFrameUS = timeUS;
    assert(allowed());
    const auto epoch = peers.generation(a.bytes);
    iface.bind(a,true);
    iface.bind(c,false);
    const uint8_t invalid[6]{};
    assert(!peers.bind(invalid,true));
    assert(epoch && epoch == peers.generation(a.bytes) && allowed());

    // Both destinations progress using one firmware token, including when
    // the MI request precedes the traffic registration for the second peer.
    assert(!iface.request(a) && !iface.request(b));
    pump(); pump();
    assert(radio.calls==1 && iface.unicastMI.shared==1);
    counts.umiDone=++counts.umiIssued;
    pump(); pump();
    assert(radio.calls==2 && iface.unicastMI.shared==1);
    counts.umiDone=++counts.umiIssued;
    pump();
    assert(iface.unicastMI.ok==2 && iface.events.size()==2);
    assert(iface.events[0].id==1 && iface.events[1].id==2 && plan.matchesOwner(b.bytes));
    timeUS+=sessionHomeYieldUS;
    assert(!allowed() && !iface.request(a));
    pump();
    timeUS+=UnicastMI::completionTimeoutUS;
    pump();
    assert(radio.calls==2 && iface.unicastMI.queuedTimeout==1 && iface.events.back().result==0xda);
    assert(iface.unicastMI.lastQueuedWait == UnicastMI::Owner);

    traffic(a,"video",true);
    traffic(a,"video",true);
    traffic(a,"audio",true);
    traffic(b,"input",true);
    assert(peers.active==3);
    peers.noteDelivery(a.bytes,149,timeUS);
    assert(allowed());
    iface.bind(c,true);
    iface.bind(a,false);
    assert(peers.binding.matches(c.bytes) && !allowed());
    assert(peers.generation(a.bytes)!=epoch);
    peers.noteDelivery(a.bytes,149,++timeUS);
    assert(allowed());
    traffic(a,"audio",false);
    traffic(b,"input",false);
    assert(peers.active==1 && allowed());
    iface.visiting=true; assert(!allowed());
    iface.visiting=false;
    iface.infraAllowed=false; assert(!allowed());
    iface.infraAllowed=true;
    iface.hardwareMacActive=false; assert(!allowed());
    iface.hardwareMacActive=true;
    iface.requestedMac=8; assert(!allowed());
    iface.requestedMac=6;
    iface.peerControlEnabled=false; assert(!allowed());
    iface.peerControlEnabled=true;
    plan.policy.mode=SessionMode::OffChannelSession; assert(!allowed());
    plan.policy.mode=SessionMode::HomeSession; assert(allowed());
    iface.activeChannel=iface.infraChannel=plan.dataChannel=6;
    peers.noteDelivery(a.bytes,6,++timeUS);
    assert(!allowed());
    iface.activeChannel=iface.infraChannel=plan.dataChannel=149;
    assert(!allowed());
    peers.noteDelivery(a.bytes,149,++timeUS);
    assert(allowed());
    peers.clearEvidence(); assert(!allowed());
    peers.noteDelivery(a.bytes,149,++timeUS);
    traffic(a,"video",false);
    assert(!allowed() && !peers.active);
    traffic(a,"video",true);
    assert(!allowed());
    iface.resetPeerControl();
    assert(!peers.active && !peers.binding.generation && !allowed());

    for (unsigned i=0; i<PeerCache::capacity; ++i) traffic(Mac(i),"service",true);
    traffic(Mac(100),"overflow",true);
    assert(peers.overflow==1 && !peers.find(Mac(100).bytes));
    for (unsigned i=0; i<PeerCache::capacity; ++i) assert(peers.find(Mac(i).bytes));
}

static void testVisitControl() {
    MtkAWDLInterface iface;
    AirportItlwm radio;
    AnnouncementCompletions counts{};
    counts.offchan = counts.visitsAvailable = true;
    auto &plan = iface.currentSessionPlan;
    auto &tx = iface.unicastMI;
    auto &obs = iface.observedPeers[0];
    auto pump = [&] { iface.servicePeerControl(&radio, counts); };
    auto home = [&](uint8_t channel) {
        iface.visiting = false;
        iface.activeChannel = iface.infraChannel = channel;
        counts.visitTxUntil = counts.visitTxNotBefore = 0;
    };
    auto visit = [&](uint8_t channel) {
        iface.visiting = true;
        iface.activeChannel = channel;
        counts.visitTxNotBefore = timeUS;
        counts.visitTxUntil = timeUS + 45000;
    };
    auto complete = [&](unsigned status) {
        counts.umiDone = ++counts.umiIssued;
        counts.umiStatus = status;
        pump();
    };
    home(1);
    auto profile = iface.buildRadioProfile();
    profile.offchanEnabled = true;
    plan = buildSessionPlan(profile, false, false, 0, false);
    assert(plan.allowAwayVisits && !plan.hasOwner && plan.dataChannel == 1);
    assert(!iface.request(b) && !iface.request(a));
    pump();
    visit(149);
    pump();
    assert(!radio.calls); // No evidence for either destination.
    memcpy(obs.address, a.bytes, 6);
    obs.frames = 1;
    obs.channel = 149;
    obs.lastFrameUS = timeUS;
    visit(44); pump();
    visit(6); pump();
    visit(149);
    counts.ch149Allowed = false; pump(); counts.ch149Allowed = true;
    counts.visitsAvailable = false; pump(); counts.visitsAvailable = true;
    iface.requestedMac = 8; pump(); iface.requestedMac = 6;
    counts.visitTxNotBefore = timeUS + 1; pump();
    counts.visitTxNotBefore = 0;
    counts.visitTxUntil = timeUS; pump();
    counts.visitTxUntil = 0; pump();
    assert(!radio.calls && tx.pending == 2);

    // The unknown head cannot block a known peer. Busy leaves both queued.
    visit(149);
    radio.result = kIOReturnBusy; pump();
    assert(radio.calls == 1 && !tx.away && !tx.submitted);
    radio.result = kIOReturnNotReady; pump();
    assert(radio.calls == 2 && !tx.away && tx.pending == 2);
    radio.result = 0; pump(); pump();
    assert(radio.calls == 3 && radio.destination == 1 && tx.away == 1);
    home(1);
    complete(0);
    assert(tx.ok == 1 && tx.awayOK == 1 && iface.events.back().id == 1);

    // Sharing a management window must not move the active data owner.
    memcpy(obs.address, b.bytes, 6);
    plan = buildSessionPlan(profile, false, true, 149, false, 80, nullptr, a.bytes);
    obs.lastFrameUS = timeUS - sessionHomeYieldUS;
    visit(149); pump();
    assert(plan.matchesOwner(a.bytes) && radio.calls == 3);
    obs.lastFrameUS = timeUS;
    plan = buildSessionPlan(profile, false, true, 44, false, 80, nullptr, b.bytes);
    pump();
    assert(radio.calls == 3);
    plan = buildSessionPlan(profile, false, true, 149, false, 80, nullptr, a.bytes);
    pump();
    assert(radio.calls == 4 && radio.destination == 2 && tx.away == 2 && tx.shared == 1);
    assert(plan.matchesOwner(a.bytes));
    complete(1);
    assert(tx.awayNoAck == 1 && !tx.pending && iface.events.back().result == 0xda);

    // The latest global schedule can arrive on another channel. Its current
    // slot is 6, followed by 44. There is no 44 WCID during discovery.
    plan = buildSessionPlan(profile, false, false, 0, false);
    obs.channel = 6;
    obs.lastScheduleUS = timeUS;
    obs.sync.awPeriodTU = 16;
    obs.sync.downCounterTU = 16;
    obs.sync.channels[0] = 6;
    obs.sync.channels[1] = 44;
    assert(!iface.request(b));
    visit(44); pump();
    assert(radio.calls == 4);
    timeUS += 16384;
    counts.ch44Allowed = false; pump(); counts.ch44Allowed = true;
    radio.expectedChannel = 44;
    pump();
    assert(radio.calls == 5 && tx.away == 3);
    complete(0);
    timeUS += awayScheduleFreshUS;
    visit(44);
    assert(!iface.request(b)); pump();
    counts.awayAck = {{2,1,2,3,4,1},44,timeUS}; pump();
    assert(radio.calls == 5);
    counts.awayAck = {{2,1,2,3,4,2},44,timeUS}; pump();
    assert(radio.calls == 6 && tx.away == 4);
    iface.resetPeerControl();
    complete(0);
    assert(tx.awayOK == 2 && tx.cancelled == 1 && iface.events.size() == 3);

    // A non-social 5 GHz home must remain usable for local peers while a
    // known away-only peer waits for the scheduled visit.
    home(157);
    profile.homeChannel = 157;
    plan = buildSessionPlan(profile, false, false, 0, false);
    obs.channel = 149;
    obs.lastFrameUS = obs.lastScheduleUS = timeUS;
    memset(obs.sync.channels, 149, sizeof(obs.sync.channels));
    assert(!iface.request(b) && !iface.request(c));
    radio.expectedChannel = 157;
    pump();
    assert(radio.calls == 7 && radio.destination == 3);
    complete(0); pump();
    assert(radio.calls == 7 && tx.pending == 1);
    visit(149);
    radio.expectedChannel = 149;
    pump(); complete(0);
    assert(radio.calls == 8 && radio.destination == 2 && tx.awayOK == 3);

    // A newer home schedule supersedes the still-fresh 149 observation.
    timeUS += 65536;
    auto &local = iface.observedPeers[1];
    local = obs;
    local.channel = 157;
    local.lastFrameUS = local.lastScheduleUS = timeUS;
    memset(local.sync.channels, 157, sizeof(local.sync.channels));
    assert(!iface.request(b));
    visit(149); pump();
    assert(radio.calls == 8);
    home(157);
    radio.expectedChannel = 157;
    pump(); complete(0);
    assert(radio.calls == 9 && radio.destination == 2 && tx.awayOK == 3);

    // A missing or cancelled visit cannot turn stale evidence into success.
    home(1);
    assert(!iface.request(a));
    timeUS += UnicastMI::completionTimeoutUS;
    visit(149); pump();
    assert(radio.calls == 9 && tx.queuedTimeout == 1 && iface.events.back().result == 0xda);
    assert(!tx.lastQueuedWait); // No service tick before the deadline.

    // Track gates for this request only, across several different visits.
    home(1);
    profile.homeChannel = 1;
    plan = buildSessionPlan(profile, false, false, 0, false);
    assert(!iface.request(a));
    pump();
    visit(149); pump();
    counts.visitTxUntil = timeUS; pump();
    memcpy(obs.address, a.bytes, 6);
    obs.lastFrameUS = 0;
    obs.lastScheduleUS = timeUS;
    memset(obs.sync.channels, 44, sizeof(obs.sync.channels));
    visit(149); pump();
    assert(radio.calls == 9);
    radio.result = kIOReturnBusy;
    radio.expectedChannel = 149;
    obs.lastFrameUS = timeUS;
    pump();
    assert(radio.calls == 10 && !tx.lastQueuedWait);
    timeUS += UnicastMI::completionTimeoutUS;
    pump();
    assert(tx.queuedTimeout == 2 && tx.lastQueuedWait == (UnicastMI::Radio | UnicastMI::Evidence |
           UnicastMI::Channel | UnicastMI::Schedule | UnicastMI::HalBusy));

    // A second destination waits for the token, even with a usable radio.
    radio.result = 0;
    visit(149);
    obs.lastFrameUS = timeUS;
    assert(!iface.request(a)); pump();
    assert(radio.calls == 11 && !iface.request(b)); pump();
    complete(0);
    timeUS += UnicastMI::completionTimeoutUS;
    pump();
    assert(!tx.pending && tx.queuedTimeout == 3 && tx.lastQueuedWait == UnicastMI::Token);
}

static void testMixedService() {
    MtkAWDLInterface iface;
    AirportItlwm radio;
    AnnouncementCompletions counts{};
    counts.offchan = counts.visitsAvailable = true;
    iface.infraChannel = iface.activeChannel = 1;
    auto profile = iface.buildRadioProfile();
    profile.offchanEnabled = true;
    auto &plan = iface.currentSessionPlan;
    auto &obs = iface.observedPeers[0];
    auto &tx = iface.unicastMI;
    auto &peers = iface.servicePeers;
    const uint8_t slots[16] = {1,1,149,1,1,1,149,149,1,1,149,1,1,1,149,149};
    memcpy(obs.address, a.bytes, 6);
    obs.frames = 1;
    obs.channel = 1;
    obs.lastFrameUS = obs.lastScheduleUS = timeUS;
    obs.sync.awPeriodTU = 16;
    obs.sync.downCounterTU = 64;
    memcpy(obs.sync.channels, slots, 16);
    memset(obs.sync.opClasses, 128, 16);
    auto pump = [&] { iface.servicePeerControl(&radio, counts); };
    auto schedule = [&] {
        plan = buildSessionPlan(profile, true, false, 0, false, 20, nullptr, b.bytes);
        VisitPeerWindow window{};
        peers.planVisits(plan, window, profile, iface.observedPeers, tx, slots, timeUS);
        assert(plan.matchesOwner(b.bytes) && plan.allowHomeData && plan.dataChannel == 1);
        return window;
    };
    auto home = [&] {
        iface.visiting = false;
        iface.activeChannel = 1;
        counts.visitTxUntil = counts.visitTxNotBefore = 0;
    };
    auto send = [&](unsigned expected) {
        auto window = schedule();
        assert(window.supplemental && window.mask == 0xc4c4 && window.channel == 149);
        assert(plan.allowAwayVisits && plan.suppressHomeBusyBlock && plan.serviceChannel == 149);
        const auto run = window.nextRun(timeUS, 26000);
        assert(run.enterUS > timeUS && run.slotStartUS == run.enterUS + 26000);
        timeUS = run.enterUS;
        iface.visiting = true;
        iface.activeChannel = 149;
        counts.visitTxNotBefore = run.slotStartUS;
        counts.visitTxUntil = run.endUS - visitTxMarginUS;
        pump();
        assert(radio.calls == expected - 1);
        timeUS = run.slotStartUS;
        pump();
        assert(radio.calls == expected && radio.destination == 1 && tx.away == expected);
        assert(schedule().mask && tx.ok == expected - 1);
        home();
        counts.umiDone = ++counts.umiIssued;
        pump();
        assert(!tx.pending && tx.shared == expected && tx.awayOK == expected);
    };
    // Both cache-only and traffic-only peers leave the home lock intact.
    peers.traffic(a.bytes, "stream", 6, true);
    assert(!schedule().mask && !plan.allowAwayVisits);
    assert(!iface.request(a));
    send(1);
    assert(!schedule().mask);
    iface.bind(a, true);
    assert(schedule().mask && plan.tlv18.valid && !memcmp(plan.tlv18.channels, slots, 16));
    assert(peers.routesMedia(a.bytes, timeUS) && !peers.routesMedia(b.bytes, timeUS));
    iface.bind(a, false);
    assert(!peers.mediaWindow.mask && !schedule().mask);
    timeUS += visitPeriodUS;
    assert(!iface.request(a));
    send(2);
    assert(!schedule().mask && tx.queuedTimeout == 0);

    iface.bind(a, true);
    profile.ch149Allowed = false;
    assert(!schedule().mask);
    profile.ch149Allowed = true;
    assert(schedule().mask);
    auto &newer = iface.observedPeers[1];
    // A control request in an earlier slot must preserve the camera's
    // advertised sequence and leave the data owner on its home channel.
    newer = obs;
    memcpy(newer.address, c.bytes, 6);
    memset(newer.sync.channels, 44, 16);
    timeUS = obs.lastScheduleUS + 8 * visitPeriodUS;
    newer.lastScheduleUS = timeUS;
    assert(!iface.request(c));
    assert(schedule().channel == 44 && !memcmp(plan.tlv18.channels, slots, 16));
    assert(peers.mediaWindow.channel == 149 && peers.routesMedia(a.bytes, timeUS));
    timeUS += 2 * visitPeriodUS;
    assert(schedule().channel == 149);
    tx.reset();
    newer = obs;
    newer.channel = 149;
    newer.lastScheduleUS = ++timeUS;
    memset(newer.sync.channels, 1, 16);
    assert(!schedule().mask);
    memset(newer.sync.channels, 44, 16);
    assert(schedule().channel == 44);
    memset(newer.sync.channels, 149, 16);
    assert(serviceWindow(iface.observedPeers, a.bytes, profile, newer.sync.channels, timeUS).mask == 0x3333);
    auto otherHome = profile;
    otherHome.homeChannel = 149;
    assert(!serviceWindow(iface.observedPeers, a.bytes, otherHome, slots, timeUS).mask);
    otherHome.homeChannel = 157;
    newer.sync.channels[1] = 157;
    assert(!serviceWindow(iface.observedPeers, a.bytes, otherHome, slots, timeUS).mask);
    peers.noteDelivery(a.bytes, profile.homeChannel, timeUS);
    assert(!schedule().mask);
    peers.clearEvidence();
    assert(schedule().mask);
    timeUS += awayScheduleFreshUS;
    assert(!schedule().mask && !plan.allowAwayVisits);
    iface.resetPeerControl();
}

static void testRtgClock() {
    for (unsigned i = 0; i < 16; ++i) {
        for (auto frac : {0, 1, 32767, 32768, 32769, 65535}) {
            const auto epoch = i * visitPeriodUS + frac;
            const uint16_t inPeer = RtgClock::project(0x0404, 0, epoch);
            assert(RtgClock::project(inPeer, epoch, 0) == 0x0404);
        }
    }
    MtkAWDLInterface iface;
    iface.infraChannel = iface.activeChannel = 1;
    auto radio = iface.buildRadioProfile();
    radio.offchanEnabled = true;
    auto &peers = iface.servicePeers;
    auto &media = iface.observedPeers[0];
    auto &owner = iface.observedPeers[1];
    const uint64_t start = 32 * visitPeriodUS;
    uint64_t now = start;
    uint8_t native[16];
    memset(native, 1, 16);
    native[5] = native[13] = 149;
    media.channel = 1;
    media.frames = 1;
    media.lastFrameUS = media.lastScheduleUS = now;
    media.sync.awPeriodTU = 16;
    media.sync.downCounterTU = 64;
    media.sync.awCounter = 52;
    memset(media.sync.channels, 1, 16);
    for (auto index : {2,5,10,13}) media.sync.channels[index] = 149;
    memcpy(media.address, a.bytes, 6);
    owner = media;
    memcpy(owner.address, b.bytes, 6);
    owner.sync.awCounter = 0;
    memcpy(owner.sync.channels, native, 16);
    peers.bind(a.bytes, true);
    auto &plan = iface.currentSessionPlan;
    auto schedule = [&]() {
        plan = buildSessionPlan(radio, true, false, 0, false, 20, nullptr, b.bytes);
        VisitPeerWindow window{};
        peers.planVisits(plan, window, radio, iface.observedPeers, iface.unicastMI, native, now);
        return window;
    };
    auto window = schedule();
    assert(!memcmp(peers.rtg.address, b.bytes, 6) && peers.rtg.counter(now) == 0);
    assert(window.mask == 0x0404 && plan.serviceMask == 0x2020);
    assert(!memcmp(plan.tlv18.channels, native, 16));
    for (unsigned i = 0; i < 16; ++i) {
        const auto t = start + i * visitPeriodUS;
        assert(window.present(149, t) == (native[i] == 149));
    }
    // A small RX timestamp error must not advance or repeat an event.
    now += 900;
    owner.lastScheduleUS = now;
    assert(schedule().mask == 0x0404 && peers.rtg.counter(now) == 0 && peers.rtg.epochUS == start);
    // An idle binding continues to learn peer schedules but does not
    // leave home. Media can resume without a disable/enable pair.
    now = start + awayScheduleFreshUS;
    media.lastScheduleUS = owner.lastScheduleUS = now;
    assert(!peers.bind(a.bytes, true));
    assert(!schedule().mask && !plan.allowAwayVisits && !peers.rtg.active(now));
    peers.noteMedia(c.bytes, now);
    assert(!schedule().mask);
    peers.noteMedia(a.bytes, now);
    assert(schedule().mask && peers.rtg.active(now));
    owner.sync.awPeriodTU = 32;
    assert(schedule().mask && !peers.rtg.active(now));
    peers.retireBinding();
    assert(!peers.rtg.active(now) && !peers.mediaUntilUS);

    // No earlier request may consume the return margin or a reserved run.
    VisitPeerWindow other{0, start + 32 * visitPeriodUS, 65536, 1, 44};
    VisitPeerWindow reserved{0, start + 32 * visitPeriodUS, 65536, 2, 149};
    assert(!ServicePeers::fitBefore(other, reserved, 1, start));
    reserved.mask = 4;
    assert(ServicePeers::fitBefore(other, reserved, 1, start));
    assert(other.validUntilUS + serviceHomeGapMs * 1000 + visitTxMarginUS ==
           reserved.nextRun(start, visitEntryLead(0, 1, 149)).enterUS);
    assert(!ServicePeers::fitBefore(other, reserved, 1, start + 2 * visitPeriodUS));
}

static void testFrames() {
    UnicastMI tx;
    using Result=UnicastMI::Result;
    auto capture=[&](const Mac &mac,const uint8_t *p,size_t n) {
        return tx.capture(mac.bytes,p,n,payload,sizeof(payload),timeUS);
    };
    assert(capture(a,nullptr,sizeof(payload))==Result::Invalid);
    assert(capture(a,payload,sizeof(payload)-1)==Result::Invalid);
    assert(tx.capture(a.bytes,payload,1201,payload,1201,timeUS)==Result::Invalid);
    uint8_t broken[]={12,255,255,1};
    assert(tx.capture(a.bytes,broken,4,broken,4,timeUS)==Result::Invalid);
    for (unsigned i=0;i<UnicastMI::capacity;++i)
        assert(capture(Mac(i),payload,sizeof(payload))==Result::Accepted);
    assert(capture(Mac(5),payload,sizeof(payload))==Result::Busy);
    tx.reset();
    assert(!tx.pending && tx.cancelled==UnicastMI::capacity);
    // Different services, including both camera directions, are opaque.
    for (auto option : {0x0b,0x0c,0x0e,0x00}) {
        uint8_t tlvs[50]={12,47,0};
        tlvs[24]=4; tlvs[29]=option;
        assert(tx.capture(a.bytes,tlvs,50,tlvs,50,timeUS)==Result::Accepted);
        auto *frame=tx.ready([](const uint8_t *){return UnicastMI::Ready;});
        uint8_t out[90];
        assert(frame && !frame->build(b.bytes,timeUS,out,89));
        assert(frame->build(b.bytes,timeUS,out,90)==90 && !memcmp(out+40,tlvs,50));
        tx.reset();
    }
}

int main() {
    testCache();
    testControl();
    testConcurrentServices();
    testVisitControl();
    testMixedService();
    testRtgClock();
    testFrames();
}
