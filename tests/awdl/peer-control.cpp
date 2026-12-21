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
    int result=0;
    int transmitAwdlAnnouncement(const uint8_t *f, size_t n, TxKind kind, uint8_t ch) {
        ++calls;
        assert(kind==TxKind::UnicastMI && ch==149 && n==40+sizeof(payload));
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
    struct Observation {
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
        auto *frame=tx.ready([](const uint8_t *){return true;});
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
    testFrames();
}
