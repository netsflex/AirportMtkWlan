#pragma once
#include "MtkAwdlPeerCache.hpp"
#include "MtkAwdlUnicastMI.hpp"

namespace MtkAwdl {

// The companion binding, traffic registrations and radio schedule change
// independently. Only the AWDL workloop reads or mutates these records.
struct ServicePeers {
    struct Peer {
        uint8_t mac[6]{};
        uint8_t rxChannel = 0;
        uint64_t rxUS = 0;
        uint32_t generation = 0;

        bool matches(const uint8_t *addr) const {
            return generation && !memcmp(mac, addr, 6);
        }
    };
    struct Registration {
        Peer peer;
        uint8_t length = 0;
        char name[128]{};
    };

    Peer binding;
    CrossBandStations stations{};
    VisitPeerWindow mediaWindow{}, dataWindow{};
    RtgClock rtg{};
    uint64_t mediaUntilUS = 0;
    Registration services[PeerCache::capacity]{};
    unsigned active = 0, overflow = 0;
    uint32_t serial = 0;

    uint32_t nextGeneration() {
        if (!++serial) ++serial;
        return serial;
    }

    const Peer *find(const uint8_t *mac) const {
        if (binding.matches(mac)) return &binding;
        if (active)
            for (const auto &s : services)
                if (s.peer.matches(mac)) return &s.peer;
        return nullptr;
    }

    uint32_t generation(const uint8_t *mac) const {
        const auto *peer = find(mac);
        return peer ? peer->generation : 0;
    }

    bool routesMedia(const uint8_t *mac, uint64_t now) const {
        return mediaWindow.mask && now < mediaWindow.validUntilUS && binding.matches(mac) &&
            !memcmp(mediaWindow.address, mac, 6);
    }

    // Only a delivered unicast on the current binding authorizes a reply.
    // Neither ordinary AWDL traffic nor a registration proves this path.
    bool homeReply(const uint8_t *mac, uint8_t home, uint64_t now) const {
        return home && home <= 14 && binding.matches(mac) && binding.rxChannel == home &&
            binding.rxUS && now >= binding.rxUS && now - binding.rxUS < sessionHomeYieldUS;
    }

    bool canReply(const SessionPlan &plan, const uint8_t *mac, uint8_t home, uint64_t now) const {
        return homeReply(mac, home, now) && (plan.allowHomeData ||
            (plan.policy.mode == SessionMode::OffChannelSession && plan.hasOwner &&
             stations.active(home, binding.generation, now) &&
             stations.matches(plan.ownerMac, plan.dataChannel)));
    }

    // Reserve the primary for an ordinary unicast flow. Feedback on the
    // companion and packets waiting for airtime cannot renew this lease.
    template<class Observations>
    void selectStations(bool enabled, const MacRadioProfile &radio, const Observations &peers,
                        const VisitTraffic &aggregate, uint64_t now, VisitPeerWindow &visit) {
        const auto previous = stations;
        stations = {};
        const auto home = radio.homeChannel;
        if (!enabled || !binding.generation || !radio.offchanEnabled || !radio.homeAllowed ||
            radio.band() != RadioBand::Band2G || (mediaUntilUS && now >= mediaUntilUS)) return;
        const bool retained = previous.active(home, binding.generation, now);
        // Compare in order. A home burst cannot displace a live visit,
        // but an idle home path can yield to sustained social traffic.
        struct Priority {
            bool samePeer, liveVisit, bulk, incumbent, away;
            uint64_t last;

            bool beats(const Priority &p) const {
                if (samePeer != p.samePeer) return samePeer;
                if (liveVisit != p.liveVisit) return liveVisit;
                if (bulk != p.bulk) return bulk;
                if (incumbent != p.incumbent) return incumbent;
                if (away != p.away) return away;
                return last > p.last;
            }
        } best{};
        VisitPeerWindow selected{};
        for (const auto &p : peers) {
            if (!p.frames || !p.channel || !electionAddress(p.address)) continue;
            const auto ch = uint8_t(p.channel);
            const bool away = ch != home;
            if (away && (!isSocial5G(ch) || !radio.canVisitSocial(ch))) continue;
            const bool ack = aggregate.matches(p.address, ch) && now >= aggregate.timeUS &&
                now - aggregate.timeUS < visitOwnerStickyUS;
            const auto rx = p.lastDataRxUS;
            const auto last = ack && aggregate.timeUS > rx ? aggregate.timeUS : rx;
            if (!last || now < last || now - last >= visitOwnerStickyUS) continue;
            const auto rate = observationRecentDataRx1s(p, now);
            const bool bulk = ack || rate >= sessionSustainedDataRx1s;
            if (binding.matches(p.address)) {
                // The companion may itself be transferring a file. Leave
                // an established bulk station to the ordinary election.
                if (ack || (!retained && bulk)) {
                    stations = {};
                    return;
                }
                continue;
            }
            const bool samePeer = retained && !memcmp(previous.primary, p.address, 6);
            const bool incumbent = samePeer && previous.channel == ch;
            if (!incumbent && !ack && rate < sessionActiveHomeRx1s) continue;
            const Priority candidate{samePeer, incumbent && away, bulk, incumbent, away, last};
            if (!candidate.beats(best)) continue;
            uint64_t until = last + visitOwnerStickyUS;
            if (mediaUntilUS && until > mediaUntilUS) until = mediaUntilUS;
            if (away) {
                const auto *schedule = serviceSchedule(peers, p.address, now);
                if (!schedule) continue;
                const auto end = schedule->lastScheduleUS + awayScheduleFreshUS;
                if (until > end) until = end;
                auto window = peerWindow(*schedule, ch, until);
                if (!window.mask) continue;
                window.dataUntilUS = until;
                selected = window;
            }
            best = candidate;
            memcpy(stations.primary, p.address, 6);
            stations.channel = ch;
            stations.home = home;
            stations.generation = binding.generation;
            stations.untilUS = until;
        }
        if (!stations.channel) return;
        if (stations.channel != home) visit = selected;
        if (homeReply(binding.mac, home, now))
            stations.replyUntilUS = binding.rxUS + sessionHomeYieldUS;
    }

    void describeVisit(VisitIntent &intent, uint64_t now) const {
        if (!binding.generation || now >= mediaUntilUS) return;
        if (intent.hasOwner && stations.matches(intent.ownerMac, intent.dataChannel))
            intent.stations = stations;
        if (routesMedia(binding.mac, now) && isSocial5G(mediaWindow.channel)) {
            intent.llwVisit = mediaWindow;
            if (intent.llwVisit.validUntilUS > mediaUntilUS)
                intent.llwVisit.validUntilUS = mediaUntilUS;
        } else if (!intent.stations.channel) return;
        memcpy(intent.llwPeer, binding.mac, sizeof(intent.llwPeer));
        intent.llwGeneration = binding.generation;
    }

    void noteMedia(const uint8_t *mac, uint64_t now) {
        if (binding.matches(mac) && now + awayScheduleFreshUS > mediaUntilUS)
            mediaUntilUS = now + awayScheduleFreshUS;
    }

    void clearPlan() {
        stations = {};
        mediaWindow = {};
        dataWindow = {};
        rtg = {};
    }

    // A lower priority visit may use a gap, including only part of its
    // first run. Leave time to return home before the reserved entry.
    static bool fitBefore(VisitPeerWindow &candidate, const VisitPeerWindow &reserved,
                          uint8_t home, uint64_t now) {
        if (!reserved.mask) return true;
        if (reserved.present(reserved.channel, now)) return false;
        const auto next = reserved.nextRun(now, visitEntryLead(0, home, reserved.channel));
        if (!next.endUS) return true;
        constexpr auto margin = serviceHomeGapMs * 1000ULL + visitTxMarginUS;
        if (next.enterUS <= now + margin) return false;
        const auto until = next.enterUS - margin;
        if (candidate.validUntilUS > until) candidate.validUntilUS = until;
        const auto run = candidate.nextRun(now, visitEntryLead(0, home, candidate.channel));
        return run.endUS && run.enterUS < until;
    }

    // Keep an established data source as the reference. A temporary MI
    // for a different station may borrow airtime but cannot move the clock.
    template<class Observations>
    void selectClock(const SessionPlan &plan, const Observations &peers, uint64_t now) {
        const auto *source = plan.hasOwner ? serviceSchedule(peers, plan.ownerMac, now) : nullptr;
        if (!source && plan.policy.mode != SessionMode::OffChannelSession)
            source = serviceSchedule(peers, binding.mac, now);
        if (!source || source->sync.awPeriodTU != 16) {
            rtg = {};
            return;
        }
        const auto epoch = awEpochUS(source->sync, source->lastScheduleUS);
        const auto delta = (epoch + RtgClock::wrapUS - rtg.epochUS) % RtgClock::wrapUS;
        // Keep sub-TU RX jitter from moving an already armed boundary.
        if (!rtg.active(now) || memcmp(rtg.address, source->address, 6) ||
            (delta > 1024 && delta < RtgClock::wrapUS - 1024)) {
            rtg.epochUS = epoch;
            memcpy(rtg.address, source->address, 6);
        }
        rtg.untilUS = source->lastScheduleUS + awayScheduleFreshUS;
        if (rtg.untilUS > mediaUntilUS) rtg.untilUS = mediaUntilUS;
    }

    // Recompute from the current binding on each plan. A registration or
    // cache entry alone must never keep the radio visiting after teardown.
    template<class Observations>
    void planVisits(SessionPlan &plan, VisitPeerWindow &visit, const MacRadioProfile &radio,
                    const Observations &peers, const UnicastMI &requests, const uint8_t *slots,
                    uint64_t now) {
        if (plan.policy.mode == SessionMode::HomeOnly || (!binding.generation && !requests.pending)) {
            clearPlan();
            return;
        }
        const bool awayOwner = plan.policy.mode == SessionMode::OffChannelSession;
        const bool crossBand = radio.band() == RadioBand::Band2G && radio.offchanEnabled &&
            radio.homeAllowed && binding.generation;
        // Bound startup probing. A retained LLW_PARAMS binding and fresh
        // discovery frames alone cannot keep an idle radio leaving home.
        if (crossBand && (!mediaUntilUS || (requests.pending && requests.references(binding.mac))))
            noteMedia(binding.mac, now);
        const bool demand = !crossBand || now < mediaUntilUS;
        const bool mediaAtHome = binding.rxUS && now >= binding.rxUS &&
            now - binding.rxUS < sessionHomeYieldUS && binding.rxChannel == radio.homeChannel &&
            plan.allowHomeData;
        mediaWindow = {};
        dataWindow = {};
        if (crossBand && demand)
            selectClock(plan, peers, now);
        else
            rtg = {};
        // Home reception permits feedback there. Keep explicitly shared
        // slots in a mixed sequence, without adding blind visits.
        if (binding.generation && (!mediaAtHome || (crossBand && demand))) {
            mediaWindow = serviceWindow(peers, binding.mac, radio, slots, now,
                                        awayOwner ? plan.dataChannel : 0, rtg, mediaAtHome);
            if ((!mediaWindow.mask && !mediaAtHome) ||
                (mediaWindow.mask && mediaWindow.periodUS != visitPeriodUS)) rtg = {};
        }
        // An established data visit keeps its timing and width. A second
        // destination can transmit during overlap with its own window.
        if (awayOwner) return;

        VisitPeerWindow guest = demand ? mediaWindow : VisitPeerWindow{};
        // A newly active home service may have displaced a live away
        // data peer. Keep that peer's next radio window without handing
        // it the home station. Held frames alone cannot renew the lease.
        if (rtg.active(now) && plan.policy.mode == SessionMode::HomeSession &&
            visit.mask && now < visit.dataUntilUS && isSocial5G(visit.channel) &&
            visit.periodUS == visitPeriodUS &&
            !binding.matches(visit.address) && !plan.matchesOwner(visit.address)) {
            dataWindow = visit;
            dataWindow.supplemental = true;
            dataWindow.limitSupplemental(false);
            if (dataWindow.validUntilUS > visit.dataUntilUS)
                dataWindow.validUntilUS = visit.dataUntilUS;
            if (!guest.mask || !fitBefore(guest, dataWindow, radio.homeChannel, now))
                guest = dataWindow;
        }
        // Start can precede binding, and stop can follow unbind. Pick the
        // earliest opportunity and keep the live stream on a tie.
        if (requests.pending) {
            const auto reserved = guest;
            auto earliest = UINT64_MAX;
            for (unsigned i = 0; i < UnicastMI::capacity; ++i) {
                const unsigned index = (requests.next + i) % UnicastMI::capacity;
                if (requests.inFlight != UnicastMI::capacity && index != requests.inFlight) continue;
                const auto &f = requests.frames[index];
                if (f.phase == UnicastMI::Phase::Free || now < f.acceptedUS ||
                    now - f.acceptedUS >= UnicastMI::completionTimeoutUS) continue;
                if ((f.phase == UnicastMI::Phase::Submitted && !f.away) ||
                    (mediaWindow.mask && binding.matches(f.mac))) continue;
                auto candidate = serviceWindow(peers, f.mac, radio, slots, now, 0, rtg);
                if (!candidate.mask) continue;
                const uint64_t deadline = f.acceptedUS + UnicastMI::completionTimeoutUS;
                if (candidate.validUntilUS > deadline) candidate.validUntilUS = deadline;
                if (!fitBefore(candidate, reserved, radio.homeChannel, now)) continue;
                const auto run = candidate.nextRun(now, visitEntryLead(0, radio.homeChannel, candidate.channel));
                if (run.endUS && run.enterUS < earliest) {
                    earliest = run.enterUS;
                    guest = candidate;
                }
            }
        }
        if (!guest.mask) return;
        visit = guest;
        plan.allowAwayVisits = plan.policy.allowOffchanVisits = true;
        plan.suppressHomeBusyBlock = true;
        plan.minHomeGapMs = serviceHomeGapMs;
        plan.serviceChannel = guest.channel;
        plan.serviceMask = guest.maskAt(rtg, now);
        // Advertise the same mixed sequence on both sides of the move.
        // A transient control request does not change the service schedule.
        if (demand && (mediaWindow.mask || dataWindow.mask) && radio.homeAllowed) {
            const auto mediaMask = mediaWindow.maskAt(rtg, now);
            const auto dataMask = dataWindow.maskAt(rtg, now);
            plan.tlv18.valid = true;
            for (unsigned i = 0; i < 16; ++i) {
                const auto bit = 1u << i;
                const auto *away = (dataMask & bit) ? &dataWindow :
                    (mediaMask & bit) ? &mediaWindow : nullptr;
                plan.tlv18.channels[i] = away ? away->channel : radio.homeChannel;
                plan.tlv18.widthsMhz[i] = away ? away->widthMhz : radio.homeWidthMhz;
            }
        }
    }

    // AWDL registrations outlive the companion. Retire only the old
    // binding's generation and delivery evidence.
    bool retireBinding() {
        if (!binding.generation) return false;
        const auto next = nextGeneration();
        for (auto &s : services) {
            if (!s.peer.matches(binding.mac)) continue;
            s.peer.generation = next;
            s.peer.rxUS = 0;
            s.peer.rxChannel = 0;
        }
        binding = {};
        mediaUntilUS = 0;
        clearPlan();
        return true;
    }

    // A late disable for the previous peer must not tear down its successor.
    bool bind(const uint8_t *mac, bool enabled) {
        const bool valid = electionAddress(mac);
        if (!enabled) return (!valid || binding.matches(mac)) && retireBinding();
        if (!valid || binding.matches(mac)) return false;
        retireBinding();
        memcpy(binding.mac, mac, 6);
        binding.generation = nextGeneration();
        return true;
    }

    // A remove names one service. Repeated adds are idempotent and a full
    // table never evicts another service or changes the native callback result.
    void traffic(const uint8_t *mac, const char *name, unsigned length, bool enabled) {
        if (!electionAddress(mac) || !length || length > sizeof(services[0].name)) return;
        Registration *empty = nullptr;
        const Peer *existing = nullptr;
        for (auto &s : services) {
            if (!s.length && !empty) empty = &s;
            if (!s.peer.matches(mac)) continue;
            existing = &s.peer;
            if (s.length != length || memcmp(s.name, name, length)) continue;
            if (!enabled) {
                s = {};
                --active;
            }
            return;
        }
        if (!enabled) return;
        if (!empty) { ++overflow; return; }
        if (existing) empty->peer = *existing;
        else {
            memcpy(empty->peer.mac, mac, 6);
            empty->peer.generation = nextGeneration();
        }
        memcpy(empty->name, name, length);
        empty->length = uint8_t(length);
        ++active;
    }

    void noteDelivery(const uint8_t *mac, uint8_t channel, uint64_t now) {
        noteMedia(mac, now);
        auto note = [&](Peer &peer) {
            if (peer.matches(mac) && now > peer.rxUS) {
                peer.rxChannel = channel;
                peer.rxUS = now;
            }
        };
        if (binding.matches(mac)) note(binding);
        else if (active)
            for (auto &s : services) note(s.peer);
    }

    void reset() {
        // Keep serial monotonic across sync disable and companion recreation.
        binding = {};
        mediaUntilUS = 0;
        clearPlan();
        memset(services, 0, sizeof(services));
        active = 0;
    }

    void clearEvidence() {
        clearPlan();
        binding.rxUS = 0;
        if (active)
            for (auto &s : services) s.peer.rxUS = 0;
    }
};
}
