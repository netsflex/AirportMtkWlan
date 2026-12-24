#pragma once

#include <stdint.h>
#include <string.h>
#include "AWDLSessionState.hpp"
#include "AWDLPeerSchedule.hpp"

namespace MtkAwdl {
constexpr uint64_t visitPeriodUS = 65536;
constexpr uint64_t visitLeadUS = 10000;
constexpr uint64_t visitTxMarginUS = 15000;
constexpr uint16_t serviceHomeGapMs = 60;
constexpr uint64_t peerTxHoldUS = 800000;
// Large ordinary packets in either direction protect a file transfer
// when control traffic on both peers is sufficient to qualify for BA.
constexpr unsigned bulkPacketBytes = 1024;
// Away-channel sync holdover: an iPhone in Idle/Low Power on ch 149 is often heard
// every 2.1-3.1 s across off-channel sweeps; crystal drift over 6 s is < 0.15 ms (< 1% AW).
constexpr uint64_t awayScheduleFreshUS = 6000000;
// Non-aliasing blind-search MIF cadence (21 ms = 1 AW + 4.616 ms): sweeps a full 16.384 ms
// AW in 4 steps (~63 ms) so blind away discovery cannot phase-lock in a peer's doze gap.
constexpr uint64_t awayBlindMifPeriodUS = 21000;
constexpr uint64_t awayAwStartWindowUS = 6000;
constexpr uint64_t awayRxReplyMinIntervalUS = 32000;
constexpr uint64_t awayRxReplyPendingWindowUS = 10000;

// Time of counter zero modulo the full 16-bit AW counter wrap. Four AWs
// form one channel entry. The down counter ends at the next entry boundary.
inline uint64_t awEpochUS(const ItlAWDL::PeerSyncInfo &sync, uint64_t heardUS)
{
    const uint64_t period = uint64_t(sync.awPeriodTU) * 4096;
    if (!period) return 0;
    const auto wrap = period * 16384;
    const auto end = heardUS % wrap + uint64_t(sync.downCounterTU) * 1024;
    return (end + wrap - (sync.awCounter / 4 + 1) * period) % wrap;
}

// The native interface advances four 16 TU AWs per event. Other periods
// remain usable for per-destination radio gates, never as the native clock.
struct RtgClock {
    static constexpr uint64_t wrapUS = visitPeriodUS * 16384;
    uint64_t epochUS = 0, untilUS = 0;
    uint8_t address[6]{};

    bool active(uint64_t now) const { return now < untilUS; }
    uint64_t elapsed(uint64_t now) const {
        return (now % wrapUS + wrapUS - epochUS) % wrapUS;
    }
    uint16_t counter(uint64_t now) const {
        return uint16_t(elapsed(now) / (visitPeriodUS / 4));
    }
    uint64_t boundary(uint64_t now) const {
        return now - elapsed(now) % visitPeriodUS;
    }

    // Sample the middle of each destination slot to select the source
    // entry with the most overlap. TX still checks the exact peer interval.
    static uint16_t project(uint16_t mask, uint64_t source, uint64_t destination) {
        constexpr auto cycle = visitPeriodUS * 16;
        const auto src = source % cycle, dst = destination % cycle;
        // Break half-entry ties symmetrically for the reverse projection.
        const unsigned shift = unsigned((dst + cycle - src + visitPeriodUS / 2 -
                                         unsigned(dst < src)) / visitPeriodUS) & 15;
        return uint16_t((uint32_t(mask) | (uint32_t(mask) << 16)) >> shift);
    }
};

struct AwayMifTimingDecision {
    bool sendNow = true;
    bool aligned = false;
    bool rxReply = false;
    uint64_t deferUS = 0;
};

inline AwayMifTimingDecision evaluateAwayMifTiming(const ItlAWDL::PeerSchedule *schedule,
                                                   uint64_t nowUS,
                                                   bool airDropBoost,
                                                   bool rxReplyPending)
{
    const bool usable = schedule && schedule->timingUsable(nowUS, true, awayScheduleFreshUS) &&
        schedule->presentEntries() > 0;
    const uint64_t fallbackDelay = airDropBoost ? awayBlindMifPeriodUS : 225280ULL;
    auto nextAlignedDelay = [&]() -> uint64_t {
        if (!usable) return fallbackDelay;
        const uint64_t minStep = airDropBoost ? 26000ULL : 210000ULL;
        const uint64_t ahead = schedule->usUntilPresentAw(nowUS + minStep, true, awayScheduleFreshUS);
        return ahead ? (minStep + ahead) : fallbackDelay;
    };
    if (rxReplyPending)
        return {true, usable, true, nextAlignedDelay()};
    if (usable) {
        if (!schedule->inPresentAwStart(nowUS, awayAwStartWindowUS, true, awayScheduleFreshUS)) {
            const uint64_t delay = schedule->usUntilPresentAw(nowUS, true, awayScheduleFreshUS);
            if (delay && delay <= visitPeriodUS * 4)
                return {false, true, false, delay};
        }
        return {true, true, false, nextAlignedDelay()};
    }
    return {true, false, false, fallbackDelay};
}

inline bool visitSocialChannel(uint32_t channel, bool twoGHz, bool ch149Allowed = true)
{
    return (channel == 149 && ch149Allowed) || channel == 44 || (twoGHz && channel == 6);
}

constexpr uint64_t visitPeerFreshUS = sessionPeerFreshUS;

inline bool sequenceContainsChannel(const uint8_t (&channels)[16], uint8_t channel)
{
    return sequenceContains(channels, channel);
}

// Route unicast TX using the unified per-peer locality classifier:
// SameChannel peers ALWAYS route to home; OffChannel peers route to their social channel.
template <class Observations>
uint8_t peerTxChannel(const Observations &peers, const uint8_t *dst,
                      const MacRadioProfile &radio, uint8_t physical, uint64_t now,
                      const AwayProbeTracker *probe = nullptr)
{
    if (dst[0] & 1) return 0;
    const auto cls = classifyPeer(peers, dst, radio, now, probe);
    if (cls.isSameChannel())
        return radio.homeChannel;
    if (cls.isOffChannel()) {
        if (physical && physical != radio.homeChannel && radio.canVisitSocial(physical)) {
            for (const auto &peer : peers) {
                if (!peer.frames || peer.channel != physical || memcmp(peer.address, dst, 6)) continue;
                const auto heard = peer.lastFrameUS > peer.lastDataRxUS ? peer.lastFrameUS : peer.lastDataRxUS;
                if (heard && now >= heard && now - heard < sessionPeerEvidenceUS)
                    return physical;
            }
        }
        return cls.preferredChannel;
    }
    return 0;
}

template <class Observations>
uint8_t peerTxChannel(const Observations &peers, const uint8_t *dst, uint8_t home,
                      uint8_t physical, bool twoGHz, uint64_t now, bool homeAllowed = true)
{
    MacRadioProfile radio{};
    radio.homeChannel = home;
    radio.homeAllowed = homeAllowed;
    radio.offchanEnabled = true;
    radio.allow2GVisits = twoGHz;
    return peerTxChannel(peers, dst, radio, physical, now);
}

struct VisitTraffic {
    uint8_t address[6], channel;
    uint64_t timeUS;

    bool matches(const uint8_t *peer, uint8_t ch) const {
        return timeUS && channel == ch && !memcmp(address, peer, 6);
    }
};

struct VisitRun {
    uint64_t enterUS, endUS;
    uint64_t slotStartUS = 0;
};

inline uint64_t visitEntryLead(uint32_t lastEnterUS, uint8_t homeChannel, uint8_t targetChannel)
{
    const bool crossBand = homeChannel && targetChannel && ((homeChannel <= 14) != (targetChannel <= 14));
    uint64_t lead = crossBand ? 26000 : visitLeadUS;
    if (lastEnterUS) {
        const uint64_t measured = uint64_t(lastEnterUS) + 6000;
        if (measured > lead) lead = measured;
    }
    return lead > 35000 ? 35000 : lead;
}

// A subset of the advertised home slots on the same clock as the visit.
// A lone primary is pinned to its WCID generation. Joint visits instead
// require the current companion assignment at submission.
struct OwnerReplySlots {
    uint64_t untilUS = 0;
    uint32_t generation = 0;
    uint16_t mask = 0;
    uint8_t home = 0;

    uint64_t endUS(uint8_t channel, uint64_t phaseUS, uint64_t now) const {
        if (!mask || !home || channel != home || now >= untilUS) return 0;
        constexpr auto cycle = visitPeriodUS * 16;
        const auto phase = (now % cycle + cycle - phaseUS % cycle) % cycle;
        const unsigned slot = unsigned(phase / visitPeriodUS);
        if (!(mask & (1u << slot))) return 0;
        auto end = now + visitPeriodUS - phase % visitPeriodUS;
        for (unsigned i = 1; i < 16 && (mask & (1u << ((slot + i) & 15))); ++i)
            end += visitPeriodUS;
        return end < untilUS ? end : untilUS;
    }
};

// Divide one dense peer cycle into three visits. The first entry leads
// the peer's return to the social channel. Compute every edge from the
// same epoch so the fractional third of a microsecond never accumulates.
struct SoloCadence {
    static constexpr uint64_t cycleUS = 16 * visitPeriodUS;
    static constexpr unsigned visits = 3;
    static constexpr uint64_t homeUS = serviceHomeGapMs * 1000ULL;
    static constexpr uint64_t returnUS = 9000;
    uint64_t untilUS = 0;
    uint32_t generation = 0;
    uint16_t leadUS = 0;
    uint8_t firstSlot = 0, home = 0;

    bool active(uint64_t now) const { return generation && now < untilUS; }

    uint64_t entryOffset(unsigned index) const {
        return (cycleUS + firstSlot * visitPeriodUS - leadUS + index * cycleUS / visits) % cycleUS;
    }

    // At home, hold for the next departure only during the reserved
    // break. A late start can still use the remainder of an open visit.
    VisitRun window(uint64_t epoch, uint64_t now) const {
        const auto origin = (epoch + entryOffset(0)) % cycleUS;
        const auto phase = (now % cycleUS + cycleUS - origin) % cycleUS;
        const auto next = (phase * visits + visits - 1) / cycleUS + 1;
        const auto edge = now + (next * cycleUS / visits - phase);
        if (edge <= now + returnUS + homeUS) return {edge, 0};
        return {now, edge - returnUS - homeUS};
    }

    // TLV 18 can describe whole entries only. Omit the entry containing
    // the middle of each home dwell. No home-channel TX is granted here.
    uint16_t breaks() const {
        uint16_t mask = 0;
        for (unsigned i = 0; i < visits; ++i) {
            const auto middle = (entryOffset(i) + cycleUS - homeUS / 2) % cycleUS;
            mask |= uint16_t(1u << (middle / visitPeriodUS));
        }
        return mask;
    }
};

struct VisitPeerWindow {
    enum class Purpose : uint8_t { Session, Follow, Browse, Setup, Joint };
    uint64_t cyclePhaseUS, validUntilUS;
    uint32_t periodUS;
    uint16_t mask;
    uint8_t channel;
    uint16_t awayMask = 0;
    uint8_t widthMhz = 20;
    uint8_t channels[16] = {};
    uint8_t address[6] = {};
    bool supplemental = false;
    uint64_t dataUntilUS = 0;
    Purpose purpose = Purpose::Session;
    OwnerReplySlots replies{};
    SoloCadence cadence{};

    bool opportunistic() const {
        return purpose == Purpose::Follow || purpose == Purpose::Browse;
    }

    bool present(uint8_t ch, uint64_t now) const {
        if (!mask || !periodUS || ch != channel || now >= validUntilUS) return false;
        const uint64_t cycle = uint64_t(periodUS) * 16;
        return mask & (1u << ((now % cycle + cycle - cyclePhaseUS) % cycle / periodUS));
    }

    unsigned slotCount() const {
        unsigned n = 0;
        for (unsigned m = mask; m; m &= m - 1) ++n;
        return n;
    }
    bool sparse() const { return slotCount() <= 3; }
    uint16_t maskAt(const RtgClock &rtg, uint64_t now) const {
        return rtg.active(now) && periodUS == visitPeriodUS ?
            RtgClock::project(mask, cyclePhaseUS, rtg.epochUS) : mask;
    }

    // Limit dense service schedules to half a cycle. Blind probes
    // use at most one advertised opportunity per group of four.
    void limitSupplemental(bool probe) {
        if (!probe && slotCount() <= 8) return;
        uint16_t selected = 0;
        for (unsigned i = 0; i < 16; i += 4) {
            unsigned group = mask & (0xfu << i);
            selected |= uint16_t(group & (0u - group));
            if (!probe) {
                group &= group - 1;
                selected |= uint16_t(group & (0u - group));
            }
        }
        mask = selected;
    }

    // cyclePhaseUS is the local clock modulo one peer cycle at the start of slot zero.
    VisitRun nextRun(uint64_t now, uint64_t lead = visitLeadUS) const {
        if (!mask || !periodUS || now >= validUntilUS) return {};
        const uint64_t look = now + lead;
        const uint64_t cycle = uint64_t(periodUS) * 16;
        const uint64_t curPhase = (now % cycle + cycle - cyclePhaseUS) % cycle;
        const unsigned curSlot = unsigned(curPhase / periodUS);
        const uint64_t phase = (look % cycle + cycle - cyclePhaseUS) % cycle;
        unsigned slot = unsigned(phase / periodUS);
        uint64_t end = look + periodUS - phase % periodUS;
        uint64_t enter = now;
        const bool alreadyOnChannel = (mask & (1u << curSlot)) != 0 &&
            (slot == curSlot || (lead < periodUS && slot == ((curSlot + 1) & 15)));
        uint64_t slotStart = alreadyOnChannel ? 0 : (look - phase % periodUS);
        while (!(mask & (1u << slot))) {
            enter = end - lead;
            slotStart = end;
            end += periodUS;
            slot = (slot + 1) & 15;
        }
        for (unsigned i = 1; i < 16 && (mask & (1u << ((slot + i) & 15))); ++i)
            end += periodUS;
        if (end > validUntilUS) end = validUntilUS;
        return enter < end ? VisitRun{enter, end, slotStart} : VisitRun{};
    }

    // While already on the peer's channel with active traffic, allow staying across
    // unspecified (0) extension slots until an explicitly different channel slot.
    VisitRun extendRun(uint64_t now) const {
        if (!mask || !periodUS || now >= validUntilUS) return {};
        const uint64_t cycle = uint64_t(periodUS) * 16;
        const uint64_t phase = (now % cycle + cycle - cyclePhaseUS) % cycle;
        const unsigned slot = unsigned(phase / periodUS);
        if (awayMask & (1u << slot)) return {};
        uint64_t end = now + periodUS - phase % periodUS;
        for (unsigned i = 1; i < 16 && !(awayMask & (1u << ((slot + i) & 15))); ++i)
            end += periodUS;
        if (end > validUntilUS) end = validUntilUS;
        return now < end ? VisitRun{now, end} : VisitRun{};
    }
};

// A single radio calendar in the RTG epoch. Peer masks describe opportunities,
// never permission to transmit to the other station.
struct JointVisits {
    uint16_t primary = 0, media = 0, native = 0, away = 0;
    uint64_t untilUS = 0;

    // Six entries plus the maximum 35 ms entry lead fit the 435 ms
    // return deadline. Two home entries leave room for both moves and
    // the 60 ms minimum home dwell, even across entry 15 -> 0.
    static constexpr unsigned maxAway = 6, minHome = 2;

    bool active(uint64_t now) const { return away && now < untilUS; }

    static uint16_t choose(uint16_t owner, uint16_t llw, uint16_t nativeMask) {
        if (!owner || !llw) return 0;
        // Maximize the sum of the fractions served on the two stations.
        // Multiplying by both populations keeps comparisons integral and
        // makes a sparse peer's few opportunities count proportionally.
        struct Choice {
            uint16_t mask = 0, coverage = 0;
            uint8_t aligned = 0, edges = 0, idle = 0, visits = 0, tailCost = 0;

            bool better(const Choice &other) const {
                if (coverage != other.coverage) return coverage > other.coverage;
                if (aligned != other.aligned) return aligned > other.aligned;
                if (edges != other.edges) return edges > other.edges;
                if (idle != other.idle) return idle < other.idle;
                if (visits != other.visits) return visits < other.visits;
                return tailCost < other.tailCost;
            }
        } best;
        const unsigned ownerWeight = __builtin_popcount(llw);
        const unsigned llwWeight = __builtin_popcount(owner);
        // On ties, keep the first and last opportunity of each burst to
        // avoid extending the gap while that peer is on another channel.
        const auto edges = [](uint16_t mask) {
            const uint16_t prev = uint16_t((mask << 1) | (mask >> 15));
            const uint16_t next = uint16_t((mask >> 1) | (mask << 15));
            return uint16_t(mask & ~(prev & next));
        };
        const uint16_t ownerEdges = edges(owner), llwEdges = edges(llw);
        // Cut the ring at each possible home break. For a prefix, either
        // stay home at its last entry or append a run after a full break.
        // A single unused slot may bridge two useful slots on one visit.
        constexpr unsigned span = 16 - minHome;
        for (unsigned first = 0; first < 16; ++first) {
            Choice prefix[span + 1]{};
            for (unsigned end = 1; end <= span; ++end) {
                prefix[end] = prefix[end - 1];
                Choice run{};
                for (unsigned len = 1; len <= maxAway && len <= end; ++len) {
                    const unsigned start = end - len;
                    const uint16_t bit = uint16_t(1u << ((first + start) & 15));
                    run.mask |= bit;
                    if (!((owner | llw) & bit)) {
                        if (len == 1) break;
                        ++run.idle;
                        continue;
                    }
                    if (owner & bit) run.coverage += ownerWeight;
                    if (llw & bit) run.coverage += llwWeight;
                    // The last entry loses TX time to drain and retuning.
                    // Prefer taking that margin from a less scarce slot.
                    if (len == 1) run.tailCost = uint8_t(run.coverage);
                    if (nativeMask & bit) ++run.aligned;
                    if (ownerEdges & bit) ++run.edges;
                    if (llwEdges & bit) ++run.edges;
                    auto candidate = prefix[start > minHome ? start - minHome : 0];
                    candidate.mask |= run.mask;
                    candidate.coverage += run.coverage;
                    candidate.aligned += run.aligned;
                    candidate.edges += run.edges;
                    candidate.idle += run.idle;
                    candidate.tailCost += run.tailCost;
                    ++candidate.visits;
                    if (candidate.better(prefix[end])) prefix[end] = candidate;
                }
            }
            if (prefix[span].better(best)) best = prefix[span];
        }
        return best.mask;
    }

    void update(uint16_t owner, uint16_t llw, uint16_t nativeMask, uint64_t until) {
        if (owner != primary || llw != media || nativeMask != native) {
            primary = owner;
            media = llw;
            native = nativeMask;
            away = choose(primary, media, native);
        }
        untilUS = until;
    }
};

// Both data owners and service guests use the destination's own AW clock.
template<class Observation>
VisitPeerWindow peerWindow(const Observation &p, uint8_t target, uint64_t until)
{
    VisitPeerWindow window{};
    const uint32_t period = uint32_t(p.sync.awPeriodTU) * 4096;
    if (!period || !target) return {};
    for (unsigned i = 0; i < 16; ++i) {
        if (p.sync.channels[i] == target) window.mask |= uint16_t(1u << i);
        else if (p.sync.channels[i]) window.awayMask |= uint16_t(1u << i);
    }
    if (!window.mask) return {};
    const uint64_t cycle = uint64_t(period) * 16;
    window.cyclePhaseUS = awEpochUS(p.sync, p.lastScheduleUS) % cycle;
    window.validUntilUS = until;
    window.periodUS = period;
    window.channel = target;
    window.widthMhz = advertisedChannelWidth(p.sync.channels, p.sync.opClasses, target);
    memcpy(window.channels, p.sync.channels, sizeof(window.channels));
    memcpy(window.address, p.address, sizeof(window.address));
    return window;
}

template<class Observation, size_t N>
const Observation *serviceSchedule(const Observation (&peers)[N], const uint8_t *mac, uint64_t now)
{
    const Observation *latest = nullptr;
    for (const auto &p : peers) {
        if (!p.frames || !p.lastScheduleUS || now < p.lastScheduleUS ||
            now - p.lastScheduleUS >= awayScheduleFreshUS || memcmp(p.address, mac, 6)) continue;
        if (!latest || p.lastScheduleUS > latest->lastScheduleUS) latest = &p;
    }
    return latest;
}

// A service can use an existing visit without acquiring its owner's station.
// Only a fresh schedule from the requested MAC can open additional windows.
template<class Observation, size_t N>
VisitPeerWindow serviceWindow(const Observation (&peers)[N], const uint8_t *mac,
                              const MacRadioProfile &radio, const uint8_t *slots,
                              uint64_t now, uint8_t existingTarget = 0,
                              const RtgClock &rtg = {}, bool requireCommon = false)
{
    if (!radio.offchanEnabled || radio.isStandalone() || radio.homeIs5GSocial()) return {};
    const auto *latest = serviceSchedule(peers, mac, now);
    if (!latest) return {};
    const auto &sync = latest->sync;
    // Keep a usable 5 GHz home path when the peer still advertises it.
    if (radio.is5G() && radio.homeAllowed && sequenceContains(sync.channels, radio.homeChannel))
        return {};
    if (radio.is5G() && radio.homeAllowed &&
        classifyPeer(peers, mac, radio, now).isSameChannel()) return {};
    const unsigned primary = radio.canVisitSocial(149) ? ItlAWDL::syncChannelSlots(sync, 149) : 0;
    const unsigned alternate = radio.canVisitSocial(44) ? ItlAWDL::syncChannelSlots(sync, 44) : 0;
    const uint8_t target = existingTarget ? existingTarget : (primary >= alternate ? 149 : 44);
    if (!isSocial5G(target) || !radio.canVisitSocial(target)) return {};
    auto window = peerWindow(*latest, target, latest->lastScheduleUS + awayScheduleFreshUS);
    // The existing owner's physical visit already limits this transmission.
    // A native discovery bitmap may omit usable slots within that visit.
    if (!window.mask || existingTarget) return window;
    // Prefer common RTG slots. Before registration the native sequence may
    // still describe discovery, so retain the peer's advertised opportunities.
    uint16_t common = 0;
    for (unsigned i = 0; i < 16; ++i)
        if (slots[i] == target) common |= uint16_t(1u << i);
    if (rtg.active(now) && window.periodUS == visitPeriodUS)
        common = RtgClock::project(common, rtg.epochUS, window.cyclePhaseUS);
    common &= window.mask;
    if (requireCommon && (!common || !rtg.active(now) || window.periodUS != visitPeriodUS ||
                          !sequenceContains(sync.channels, radio.homeChannel))) return {};
    if (common) window.mask = common;
    window.limitSupplemental(!common);
    window.supplemental = true;
    return window;
}

// A snapshot of two unicast data paths on the same home channel.
// The older observation limits the lifetime of the whole pair.
struct HomePair {
    uint8_t primary[6], candidate[6], channel;
    uint32_t generation;
    uint64_t confirmedUS;

    bool matches(const uint8_t *first, uint32_t gen, const uint8_t *other, uint8_t ch, uint64_t now) const {
        return generation && generation == gen && channel && channel == ch && confirmedUS && now >= confirmedUS &&
            now - confirmedUS < sessionHomeYieldUS &&
            !memcmp(primary, first, 6) && !memcmp(candidate, other, 6);
    }
};

// A station assignment outlives individual radio excursions. It grants no
// airtime: each transmission still needs the corresponding physical window.
struct CrossBandStations {
    uint8_t primary[6]{}, channel = 0, home = 0;
    uint32_t generation = 0;
    uint64_t untilUS = 0, replyUntilUS = 0;
    bool interactive = false;

    bool active(uint8_t currentHome, uint32_t binding, uint64_t now) const {
        return binding && generation == binding && home == currentHome && now < untilUS;
    }

    bool matches(const uint8_t *mac, uint8_t ch) const {
        return channel && channel == ch && !memcmp(primary, mac, 6);
    }
};

// A synchronous grant for one ordinary unicast. It cannot change the
// station assignment, request a visit or extend a radio deadline.
struct PeerTxGrant {
    static constexpr uint64_t packetUS = 1500;
    uint8_t owner[6]{}, destination[6]{};
    uint8_t home = 0, channel = 0, dataChannel = 0;
    uint32_t visit = 0, binding = 0;
    uint64_t rxUS = 0, untilUS = 0;
    // The parked primary also needs a live station and time to drain
    // outstanding data before the next departure.
    uint32_t ownerGeneration = 0, aheadUS = 0;

    uint64_t replyUntil() const { return rxUS + (channel == home ? 40000ULL : 60000ULL); }
    bool freshReply(uint64_t now) const { return rxUS && now >= rxUS && now < replyUntil(); }
};

// A binding can outlive a peer calendar. This record only protects an
// already installed station. It cannot grant a visit or authorize a frame.
struct CompanionResidency {
    uint64_t untilUS = 0;
    uint32_t binding = 0;
    uint8_t mac[6]{};

    bool matches(const uint8_t *peer, uint32_t generation, uint64_t now) const {
        return binding && binding == generation && now < untilUS && !memcmp(mac, peer, 6);
    }
};

struct VisitIntent {
    VisitPeerWindow peer{};
    uint64_t urgentUntil = 0;
    uint8_t urgentChannel = 0;
    bool discoveryBoost = false;
    SessionMode sessionMode = SessionMode::Discovery;
    uint8_t dataChannel = 0;
    uint8_t dataWidthMhz = 20;
    bool allowHomeData = true;
    uint16_t minHomeGapMs = 100;
    bool suppressHomeBusyBlock = false;
    uint8_t ownerMac[6] = {};
    bool hasOwner = false;
    bool guardServicePeers = false;
    uint8_t llwPeer[6] = {};
    uint32_t llwGeneration = 0;
    CompanionResidency residency{};
    VisitPeerWindow llwVisit{};
    CrossBandStations stations{};
    HomePair homePair{};
};

inline bool discoveryBoostActive(const uint8_t (&slots)[16], uint8_t infraChannel, bool twoGHz,
                                 bool hasAirDropPtr, bool hasAirDrop, bool ch149Allowed = true) {
    if (hasAirDropPtr || hasAirDrop) return true;
    unsigned socialSlots = 0;
    for (uint8_t ch : slots)
        if (ch != infraChannel && visitSocialChannel(ch, twoGHz, ch149Allowed))
            ++socialSlots;
    return socialSlots >= 4;
}

// Choose the winning fresh peer on an away visit channel for election and clock sync
// without touching home-channel peerSchedule calibration.
template <class Observation, size_t N>
const Observation *selectVisitAnnouncementPeer(const Observation (&peers)[N], uint8_t channel,
                                               const uint8_t *local, const VisitTraffic &ack,
                                               const VisitTraffic &held, uint64_t now,
                                               uint64_t staleUS) {
    if (!channel || !local) return nullptr;
    auto validElection = [&](const Observation &p) {
        const auto &e = p.election;
        if (!e.heardUS || now < e.heardUS || now - e.heardUS >= staleUS || !e.metric || e.hops >= 10)
            return false;
        if (!memcmp(e.master, local, 6) || !memcmp(e.peer, local, 6)) return false;
        for (unsigned i = 0; i < e.treeSize && i < 11; ++i)
            if (!memcmp(e.tree[i], local, 6)) return false;
        return true;
    };
    auto validSchedule = [&](const Observation &p) {
        return p.lastScheduleUS && now >= p.lastScheduleUS && now - p.lastScheduleUS < staleUS;
    };
    auto activeScore = [&](const Observation &p) -> uint64_t {
        uint64_t score = p.lastDataRxUS;
        if (ack.matches(p.address, channel) && ack.timeUS > score) score = ack.timeUS;
        if (held.matches(p.address, channel) && now >= held.timeUS &&
            now - held.timeUS < peerTxHoldUS && held.timeUS > score)
            score = held.timeUS;
        return score && now >= score && now - score < visitPeerFreshUS ? score : 0;
    };

    const Observation *best = nullptr;
    bool bestHasElection = false;
    bool bestHasSchedule = false;
    uint64_t bestActive = 0;
    for (const auto &p : peers) {
        if (!p.frames || p.channel != channel) continue;
        const bool hasElection = validElection(p);
        const bool hasSchedule = validSchedule(p);
        if (!hasElection && !hasSchedule) continue;
        const uint64_t active = activeScore(p);
        bool better = !best;
        if (!better && hasElection != bestHasElection) {
            better = hasElection;
        } else if (!better && hasElection) {
            const auto &a = p.election;
            const auto &b = best->election;
            if (a.metric != b.metric) {
                better = a.metric > b.metric;
            } else if (a.counter != b.counter) {
                better = a.counter > b.counter;
            } else {
                const int cmpMaster = memcmp(a.master, b.master, 6);
                if (cmpMaster != 0) {
                    better = cmpMaster > 0;
                } else if (a.hops != b.hops) {
                    better = a.hops < b.hops;
                } else if (hasSchedule != bestHasSchedule) {
                    better = hasSchedule;
                } else if ((active != 0) != (bestActive != 0)) {
                    better = active != 0;
                } else if (active != bestActive) {
                    better = active > bestActive;
                } else {
                    better = a.heardUS > b.heardUS;
                }
            }
        } else if (!better) {
            if ((active != 0) != (bestActive != 0)) better = active != 0;
            else if (active != bestActive) better = active > bestActive;
            else better = p.lastScheduleUS > best->lastScheduleUS;
        }
        if (better) {
            best = &p;
            bestHasElection = hasElection;
            bestHasSchedule = hasSchedule;
            bestActive = active;
        }
    }
    return best;
}

template <class Observations, class Observation>
bool peerReachableOnHome(const Observations &peers, const Observation &peer,
                         uint8_t home, uint64_t now, bool homeAllowed = true) {
    if (!home || !homeAllowed) return false;
    MacRadioProfile radio{};
    radio.homeChannel = home;
    radio.homeAllowed = homeAllowed;
    radio.offchanEnabled = true;
    radio.allow2GVisits = true;
    return classifyPeer(peers, peer.address, radio, now).isSameChannel();
}

constexpr uint64_t visitOwnerStickyUS = 1500000ULL;

template <class Observations>
VisitPeerWindow activeVisitPeer(const Observations &peers, const MacRadioProfile &radio,
                                const VisitTraffic &ack, const VisitTraffic &held, uint64_t now,
                                const uint8_t *preferredOwner = nullptr,
                                const AwayProbeTracker *probe = nullptr) {
    VisitPeerWindow best{};
    uint64_t latest = 0;
    uint64_t bestScheduleUS = 0;
    bool selectedStickyOwner = false;
    bool selectedHeld = false;
    bool selectedActiveData = false;
    for (const auto &p : peers) {
        if (!p.frames || !p.channel || !p.lastScheduleUS ||
            now < p.lastScheduleUS || now - p.lastScheduleUS >= sessionPeerEvidenceUS)
            continue;
        const auto cls = classifyPeer(peers, p.address, radio, now, probe);
        if (!cls.isOffChannel()) continue;
        const uint8_t target = cls.preferredChannel;
        if (!target || !radio.canVisitSocial(target)) continue;
        if (!cls.dominantSocial && p.channel != target && !sequenceContains(p.sync.channels, target))
            continue;

        const bool pending = held.matches(p.address, target) && now >= held.timeUS &&
            now - held.timeUS < peerTxHoldUS;
        // Per-(peer, channel) data evidence: home-channel RX must never renew an away session.
        uint64_t active = (p.channel == target) ? p.lastDataRxUS : 0;
        for (const auto &other : peers) {
            if (!other.frames || memcmp(other.address, p.address, 6)) continue;
            if (other.channel == target && other.lastDataRxUS > active)
                active = other.lastDataRxUS;
        }
        if (ack.matches(p.address, target) && ack.timeUS > active) active = ack.timeUS;
        uint64_t until = active ? active + visitPeerFreshUS : 0;
        const bool hasActiveData = until && now < until;
        const auto dataUntil = hasActiveData && now >= active ? active + visitOwnerStickyUS : 0;
        const bool isStickyOwner = preferredOwner &&
            !memcmp(p.address, preferredOwner, 6) &&
            hasActiveData && now >= active && now - active < visitOwnerStickyUS;
        if (pending) {
            if (held.timeUS + peerTxHoldUS > until) until = held.timeUS + peerTxHoldUS;
            if (held.timeUS > active) active = held.timeUS;
        }
        // Bounded away verification probe: when a peer advertises a dominant 5 GHz social
        // channel while active on home, drive aligned away visits strictly within the
        // tracker's finite probe deadline instead of infinitely renewing on home traffic.
        const uint64_t probeUntil = (probe && cls.dominantSocial) ?
            probe->probeDeadlineUS(p.address, target, now) : 0;
        if (probeUntil > until) {
            until = probeUntil;
            if (probe->startedUS > active) active = probe->startedUS;
        }
        // Only follow off-channel (including dominant-social 149/80x11) peers that
        // actually have active away data or pending TX with this Mac. An active
        // OffChannelSession owner with recent traffic (<1.5 s) keeps ownership
        // against bystander bursts on the same social channel, while still handing
        // off promptly once idle.
        if (now >= until) continue;
        if (selectedStickyOwner && !isStickyOwner) continue;
        if (selectedStickyOwner == isStickyOwner) {
            if (selectedActiveData && !hasActiveData) continue;
            if (selectedActiveData == hasActiveData) {
                if (selectedHeld && !pending) continue;
                if (selectedHeld == pending &&
                    (active < latest || (active == latest && p.lastScheduleUS <= bestScheduleUS)))
                    continue;
            }
        }
        const auto scheduleEnd = p.lastScheduleUS + sessionPeerEvidenceUS;
        auto window = peerWindow(p, target, until < scheduleEnd ? until : scheduleEnd);
        if (!window.mask) continue;
        window.dataUntilUS = dataUntil;
        if (window.widthMhz < cls.preferredWidthMhz) window.widthMhz = cls.preferredWidthMhz;
        best = window;
        latest = active;
        bestScheduleUS = p.lastScheduleUS;
        selectedStickyOwner = isStickyOwner;
        selectedHeld = pending;
        selectedActiveData = hasActiveData;
    }
    return best;
}

template <class Observations>
VisitPeerWindow activeVisitPeer(const Observations &peers, uint8_t home, bool twoGHz,
                               const VisitTraffic &ack, const VisitTraffic &held, uint64_t now,
                               bool homeAllowed = true, const uint8_t *preferredOwner = nullptr,
                               const AwayProbeTracker *probe = nullptr) {
    MacRadioProfile radio{};
    radio.homeChannel = home;
    radio.homeAllowed = homeAllowed;
    radio.offchanEnabled = true;
    radio.allow2GVisits = twoGHz;
    return activeVisitPeer(peers, radio, ack, held, now, preferredOwner, probe);
}

inline bool holdPeerTx(uint8_t wanted, uint8_t physical,
                       uint64_t queuedAt, uint64_t now)
{
    return wanted && wanted != physical && now - queuedAt < peerTxHoldUS;
}
} // namespace MtkAwdl
