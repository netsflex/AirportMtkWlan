#pragma once
#include "MtkAwdlPeerCache.hpp"
#include "MtkAwdlUnicastMI.hpp"
#include "MtkAwdlHomeVisits.hpp"
#include "MtkAwdlSoloWindow.hpp"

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
    HomeVisits homeVisits{};
    CrossBandStations stations{};
    VisitPeerWindow mediaWindow{}, dataWindow{};
    RtgClock rtg{};
    JointVisits joint{};
    OwnerReplySlots replies{};
    SoloRx soloRx{};
    SoloWindowStats solo{};
    struct {
        uint32_t starts = 0, planned = 0, matched = 0, home = 0, moving = 0;
        uint32_t primary = 0, primaryHit = 0, media = 0, mediaHit = 0;
        uint16_t lastPrimary = 0, lastMedia = 0, lastNative = 0, lastAway = 0;
    } jointStats;
    uint64_t mediaUntilUS = 0;
    bool starting = false;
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

    // LLW_PARAMS can outlive the stream. A new binding gets its first
    // setup opportunity before the planner has assigned a deadline.
    bool mediaReserved(uint64_t now) const {
        return binding.generation && (!mediaUntilUS || now < mediaUntilUS);
    }

    // A control request or first media packet can precede the next plan.
    // Only a media handoff retires the single owner's burst accounting.
    void suspendSolo(SoloWindowStats::Reason reason) {
        if (reason == SoloWindowStats::Companion) soloRx = {};
        if (replies.generation) replies = {};
        solo.update({}, reason);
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
                        const AnnouncementCompletions &counts, const UnicastMI &requests,
                        uint64_t now, VisitPeerWindow &visit) {
        const auto previous = stations;
        stations = {};
        const auto home = radio.homeChannel;
        if (!enabled || !binding.generation || !radio.offchanEnabled || !radio.homeAllowed ||
            radio.band() != RadioBand::Band2G) return;
        // Reserve setup before station selection so a request on a cached
        // binding can restore the pair in the same plan. Beacons and
        // repeated enables cannot extend this deadline.
        if (!mediaUntilUS || (now >= mediaUntilUS && requests.pending && requests.references(binding.mac))) {
            suspendSolo(SoloWindowStats::Companion);
            starting = true;
            mediaUntilUS = now + 12000000;
        }
        if (!mediaReserved(now)) return;
        const bool retained = previous.active(home, binding.generation, now);
        const auto &aggregate = counts.aggregateAck;
        auto recent = [now](uint64_t t, uint64_t limit) {
            return t && t <= now && now - t < limit;
        };
        bool companionBusy = false;
        const bool mediaPrimary = counts.resident14.generation && binding.matches(counts.residentPrimaryMac);
        bool companionBulk = mediaPrimary && recent(counts.residentBulkAckUS, visitOwnerStickyUS);
        // Compare in order. A home burst cannot displace a live visit,
        // but an idle home path can yield to sustained social traffic.
        struct Priority {
            bool samePeer, protectedPath, bulk, incumbent, away;
            uint64_t last;

            bool beats(const Priority &p) const {
                if (samePeer != p.samePeer) return samePeer;
                if (protectedPath != p.protectedPath) return protectedPath;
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
            const bool ack = aggregate.matches(p.address, ch) && recent(aggregate.timeUS, visitOwnerStickyUS);
            const auto rx = p.lastDataRxUS;
            const auto last = ack && aggregate.timeUS > rx ? aggregate.timeUS : rx;
            // The first binding has no previous assignment. Bridge a short
            // idle interval only for the installed TID 6 receiver, on its
            // own channel, using a delivered ordinary TCP frame as evidence.
            const bool resident = counts.resident14.generation && counts.resident14.channel == ch &&
                (counts.resident14.rxMask & (1u << 6)) && !memcmp(counts.residentPrimaryMac, p.address, 6);
            const bool interactive = recent(p.lastInteractiveUS, resident ? sessionHomeGraceUS : visitOwnerStickyUS);
            const bool warm = resident && interactive;
            if (!warm && !recent(last, visitOwnerStickyUS)) continue;
            const auto rate = observationRecentDataRx1s(p, now);
            const bool bulk = ack || rate >= sessionSustainedDataRx1s;
            if (binding.matches(p.address)) {
                companionBusy |= ack || (!retained && bulk);
                companionBulk |= recent(p.lastBulkRxUS, visitOwnerStickyUS);
                continue;
            }
            const bool samePeer = retained ? !memcmp(previous.primary, p.address, 6) : warm;
            const bool incumbent = retained ? samePeer && previous.channel == ch : warm;
            if (!incumbent && !ack && rate < sessionActiveHomeRx1s) continue;
            const Priority candidate{samePeer, incumbent && (away || warm), bulk, incumbent, away, last};
            if (!candidate.beats(best)) continue;
            uint64_t until = last + visitOwnerStickyUS;
            if (warm && until < p.lastInteractiveUS + sessionHomeGraceUS)
                until = p.lastInteractiveUS + sessionHomeGraceUS;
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
            stations.interactive = interactive;
        }
        if (!stations.channel) return;
        // Make the decision after looking at both peers. Control traffic
        // can exceed the packet-rate threshold and use aggregates too.
        // A live payload transfer keeps its original station.
        if ((mediaPrimary && companionBulk) || (companionBusy && (!stations.interactive || companionBulk))) {
            stations = {};
            return;
        }
        if (stations.channel != home) visit = selected;
        if (homeReply(binding.mac, home, now))
            stations.replyUntilUS = binding.rxUS + sessionHomeYieldUS;
    }

    void describeVisit(VisitIntent &intent, uint64_t now) const {
        if (!binding.generation || now >= mediaUntilUS) return;
        intent.residency.binding = binding.generation;
        intent.residency.untilUS = mediaUntilUS;
        memcpy(intent.residency.mac, binding.mac, sizeof(intent.residency.mac));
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
        if (binding.matches(mac) && (starting || now + awayScheduleFreshUS > mediaUntilUS)) {
            if (!mediaReserved(now)) suspendSolo(SoloWindowStats::Companion);
            starting = false;
            mediaUntilUS = now + awayScheduleFreshUS;
        }
    }

    void clearPlan(bool keepSolo = false) {
        stations = {};
        mediaWindow = {};
        dataWindow = {};
        joint = {};
        if (keepSolo && replies.generation) return;
        rtg = {};
        replies = {};
    }

    // Measure against the usable radio channel. A pending retune can be
    // reported to the native stack before it can carry a data frame.
    void noteJointStart(unsigned entry, uint8_t physical, uint8_t home, uint64_t now) {
        if (!joint.active(now)) return;
        auto &s = jointStats;
        s.lastPrimary = joint.primary;
        s.lastMedia = joint.media;
        s.lastNative = joint.native;
        s.lastAway = joint.away;
        const unsigned bit = 1u << (entry & 15);
        const bool away = physical == dataWindow.channel;
        ++s.starts;
        if (!physical) ++s.moving;
        if (joint.away & bit) {
            ++s.planned;
            if (away) ++s.matched;
        } else if (physical == home) ++s.home;
        if (joint.primary & bit) {
            ++s.primary;
            if (away) ++s.primaryHit;
        }
        if (joint.media & bit) {
            ++s.media;
            if (away) ++s.mediaHit;
        }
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
    void selectClock(const SessionPlan &plan, const Observations &peers, uint64_t now, uint64_t until) {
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
        if (rtg.untilUS > until) rtg.untilUS = until;
    }

    template<class Observation>
    void noteOwnerRx(Observation &p, const AnnouncementCompletions &counts, uint8_t home,
                     bool interactive, const uint8_t *ip, size_t length, uint64_t now) {
        const bool burst = interactive && !mediaReserved(now) &&
            soloRx.burst(counts, home, p.address, p.channel, ip, length, now);
        if (burst) {
            ++solo.burstPkts;
            solo.dirty = true;
        }
        p.noteDataRx(now, interactive, length, burst);
    }

    // With equal home and social slot counts the locality classifier
    // follows the most recent RX. A home TCP burst is part of the same
    // visit cycle, provided the installed social receiver is still live.
    // Only traffic on its original channel can renew this exception.
    template<class Observations>
    VisitPeerWindow interactiveVisit(const SessionPlan &previous, const VisitPeerWindow &selected,
                                     const MacRadioProfile &radio, const AnnouncementCompletions &counts,
                                     const Observations &peers, const uint8_t *slots, uint64_t now,
                                     SoloWindowStats::Reason &reason) const {
        using Gate = SoloWindowStats;
        auto stop = [&reason](Gate::Reason why) {
            reason = why;
            return VisitPeerWindow{};
        };
        const auto &station = counts.resident14;
        const auto *mac = counts.residentPrimaryMac;
        const auto target = station.channel;
        if (mediaReserved(now)) return stop(Gate::Companion);
        if (!slots || !radio.is2G() || !radio.homeAllowed) return stop(Gate::Off);
        if (!station.generation || !isSocial5G(target) || !radio.canVisitSocial(target))
            return stop(Gate::Station);
        if (!(station.rxMask & (1u << 6))) return stop(Gate::Tid6);
        if (!previous.matchesOwner(mac) || previous.dataChannel != target ||
            previous.policy.mode != SessionMode::OffChannelSession || previous.allowHomeData ||
            (selected.mask && (selected.channel != target || !previous.matchesOwner(selected.address))))
            return stop(Gate::Owner);
        if (counts.infraDataBusy) return stop(Gate::Infra);
        if (now < homeVisits.busyUntilUS) return stop(Gate::HomeBusy);
        auto recent = [now](uint64_t t) { return t && t <= now && now - t < visitOwnerStickyUS; };
        if (recent(counts.residentBulkAckUS)) return stop(Gate::BulkTx);
        uint64_t heard = 0;
        for (const auto &p : peers) {
            if (!p.frames) continue;
            if (memcmp(mac, p.address, 6)) {
                if (recent(p.lastDataRxUS) || recent(p.lastBulkRxUS)) return stop(Gate::OtherPeer);
                continue;
            }
            if (recent(p.lastBulkRxUS)) {
                if (recent(p.lastSoloBulkRxUS))
                    return stop(p.lastSoloBulkRxUS == soloRx.limitedUS ? Gate::Rate : Gate::BulkRx);
                if (!soloRx.matches(counts, radio.homeChannel) || p.lastBulkRxUS < soloRx.sinceUS)
                    return stop(Gate::BulkRx);
            }
            if (p.channel == target && recent(p.lastInteractiveUS)) heard = p.lastInteractiveUS;
        }
        if (!heard) return stop(Gate::Idle);
        const auto *src = serviceSchedule(peers, mac, now);
        if (!src || src->sync.awPeriodTU != 16) return stop(Gate::Schedule);
        const auto expiry = src->lastScheduleUS + awayScheduleFreshUS;
        auto w = peerWindow(*src, target, heard + visitPeerFreshUS);
        if (!w.mask || (selected.mask && selected.mask != w.mask)) return stop(Gate::Schedule);
        if (selected.mask) w = selected;
        const auto lease = heard + visitOwnerStickyUS;
        auto &r = w.replies;
        r.untilUS = lease < expiry ? lease : expiry;
        if (r.untilUS > w.validUntilUS) r.untilUS = w.validUntilUS;
        r.generation = station.generation;
        r.home = radio.homeChannel;
        for (unsigned i = 0; i < 16; ++i)
            if (slots[i] == r.home && w.channels[i] == r.home && src->sync.channels[i] == r.home)
                r.mask |= uint16_t(1u << i);
        if (!r.mask) {
            // Only partition an established single-station TCP flow.
            // A missing native home slot alone says nothing about when
            // the peer is away. Require one explicit gap on both views.
            reason = Gate::Slots;
            if (!counts.soloLeadUS || counts.resident13.generation || counts.serviceGeneration ||
                now < homeVisits.bulkTxUntilUS || !soloRx.matches(counts, radio.homeChannel) ||
                !recent(soloRx.smallUS) || soloRx.smallUS - soloRx.sinceUS < visitPeriodUS ||
                !selected.mask || target != 149 || w.periodUS != visitPeriodUS ||
                w.slotCount() != 15 || radio.homeChannel == 6) return {};
            const auto hole = unsigned(__builtin_ctz(uint16_t(~w.mask)));
            if (w.channels[hole] != 6 || src->sync.channels[hole] != 6) return {};
            const auto until = soloRx.smallUS + visitOwnerStickyUS;
            w.cadence = {until < r.untilUS ? until : r.untilUS, station.generation,
                         counts.soloLeadUS, uint8_t((hole + 1) & 15), radio.homeChannel};
            r = {};
            return w;
        }
        reason = Gate::Plan;
        return w;
    }

    // Both stations are reachable on one social channel. Keep the original
    // per-destination windows for TX and give the radio their common calendar.
    void planJointVisits(SessionPlan &plan, VisitPeerWindow &visit, const MacRadioProfile &radio,
                         const uint8_t *slots, uint64_t now) {
        if (!slots || !rtg.active(now) || !stations.active(radio.homeChannel, binding.generation, now) ||
            !plan.matchesOwner(visit.address) || !stations.matches(visit.address, visit.channel) ||
            binding.matches(visit.address) || plan.dataChannel != visit.channel ||
            !isSocial5G(visit.channel) || !radio.canVisitSocial(visit.channel) ||
            !visit.mask || visit.supplemental || visit.periodUS != visitPeriodUS ||
            !mediaWindow.mask || mediaWindow.channel != visit.channel ||
            mediaWindow.periodUS != visitPeriodUS || mediaWindow.widthMhz > visit.widthMhz) return;

        uint64_t until = stations.untilUS;
        if (rtg.untilUS < until) until = rtg.untilUS;
        if (visit.validUntilUS < until) until = visit.validUntilUS;
        if (mediaWindow.validUntilUS < until) until = mediaWindow.validUntilUS;
        if (until <= now) return;

        uint16_t native = 0;
        for (unsigned i = 0; i < 16; ++i)
            if (slots[i] == visit.channel) native |= uint16_t(1u << i);
        joint.update(visit.maskAt(rtg, now), mediaWindow.maskAt(rtg, now), native, until);
        dataWindow = visit;
        visit.purpose = VisitPeerWindow::Purpose::Joint;
        visit.mask = joint.away;
        visit.awayMask = uint16_t(~joint.away);
        visit.cyclePhaseUS = rtg.epochUS % (16 * visitPeriodUS);
        visit.validUntilUS = until;
        plan.serviceChannel = visit.channel;
        plan.serviceMask = joint.away;
        plan.tlv18.valid = true;
        visit.replies = {until, 0, 0, radio.homeChannel};
        for (unsigned i = 0; i < 16; ++i) {
            const bool away = joint.away & (1u << i);
            // An unused social slot need not be an explicit native home slot.
            if (!away && slots[i] == radio.homeChannel)
                visit.replies.mask |= uint16_t(1u << i);
            visit.channels[i] = away ? visit.channel : radio.homeChannel;
            plan.tlv18.channels[i] = visit.channels[i];
            plan.tlv18.widthsMhz[i] = away ? visit.widthMhz : radio.homeWidthMhz;
        }
    }

    bool ownerRepliesActive(const AnnouncementCompletions &counts, uint64_t now) const {
        if (!replies.mask || now >= replies.untilUS || !rtg.active(now)) return false;
        // HAL reports the generation installed on the radio. During a
        // solo visit it must be zero even if IO80211 kept the binding.
        if (!replies.generation)
            return mediaReserved(now) && counts.serviceGeneration == binding.generation && joint.active(now);
        return !mediaReserved(now) && !counts.serviceGeneration &&
            counts.resident14.generation == replies.generation &&
            (counts.resident14.rxMask & (1u << 6)) && !memcmp(rtg.address, counts.residentPrimaryMac, 6);
    }

    // Only borrow time already advertised at home. Check the destination
    // in its own clock instead of treating every clear away bit as home.
    template<class Observations>
    uint64_t ownerReplyEnd(const SessionPlan &plan, const Observations &peers, uint8_t home, uint64_t now) const {
        if (!rtg.active(now) || !plan.matchesOwner(rtg.address) ||
            !plan.tlv18.valid || plan.allowHomeData || plan.policy.mode != SessionMode::OffChannelSession)
            return 0;
        auto end = replies.endUS(home, rtg.epochUS, now);
        if (!end || plan.tlv18.channels[(rtg.counter(now) / 4) & 15] != home) return 0;
        const auto *p = serviceSchedule(peers, plan.ownerMac, now);
        if (!p || p->sync.awPeriodTU != 16) return 0;
        const auto w = peerWindow(*p, home, p->lastScheduleUS + awayScheduleFreshUS);
        if (!w.present(home, now)) return 0;
        if (end > rtg.untilUS) end = rtg.untilUS;
        const auto peerEnd = w.nextRun(now, 0).endUS;
        return end < peerEnd ? end : peerEnd;
    }

    // Keep an existing service reservation intact. The resident owner can
    // share its overlap, but cannot lengthen it or take the guest's WCID.
    template<class Observations>
    void planVisits(SessionPlan &plan, VisitPeerWindow &visit, const MacRadioProfile &radio,
                    const Observations &peers, const UnicastMI &requests, const uint8_t *slots,
                    uint64_t now, bool splitEnabled = false, const VisitPeerWindow &home = {}) {
        const auto previousClock = rtg;
        const auto cadence = visit.cadence;
        visit.cadence = {};
        replies = {};
        planServiceVisits(plan, visit, radio, peers, requests, slots, now, splitEnabled);
        if (plan.policy.mode == SessionMode::OffChannelSession) {
            if (joint.active(now)) {
                replies = visit.replies;
            } else if ((visit.replies.generation || cadence.active(now)) && !mediaReserved(now) && !requests.pending &&
                       splitEnabled && plan.matchesOwner(visit.address) && plan.dataChannel == visit.channel) {
                rtg = previousClock;
                selectClock(plan, peers, now, cadence.active(now) ? cadence.untilUS : visit.replies.untilUS);
                if (!rtg.active(now)) return;
                visit.cyclePhaseUS = rtg.epochUS % (16 * visitPeriodUS);
                if (cadence.active(now)) {
                    visit.cadence = cadence;
                    const auto breaks = cadence.breaks();
                    for (unsigned i = 0; i < 16; ++i) {
                        if (!(breaks & (1u << i))) continue;
                        plan.tlv18.channels[i] = plan.tlv18.widthsMhz[i] = 0;
                    }
                    return;
                }
                replies = visit.replies;
                for (unsigned i = 0; i < 16; ++i) {
                    if (!(replies.mask & (1u << i))) continue;
                    plan.tlv18.channels[i] = radio.homeChannel;
                    plan.tlv18.widthsMhz[i] = radio.homeWidthMhz;
                }
            }
            return;
        }
        if (!home.mask || plan.policy.mode != SessionMode::HomeSession ||
            !plan.matchesOwner(home.address) || dataWindow.mask) return;
        const bool follow = home.purpose == VisitPeerWindow::Purpose::Follow;
        if (plan.serviceChannel) {
            if (follow && plan.serviceChannel == home.channel) dataWindow = home;
            return;
        }
        visit = dataWindow = home;
        plan.allowAwayVisits = plan.policy.allowOffchanVisits = true;
        plan.suppressHomeBusyBlock = true;
        plan.minHomeGapMs = follow ? 100 : 350;
        plan.serviceChannel = home.channel;
        if (follow) {
            rtg = previousClock;
            selectClock(plan, peers, now, home.validUntilUS);
            plan.tlv18.valid = true;
            const auto mask = home.maskAt(rtg, now);
            for (unsigned i = 0; i < 16; ++i) {
                const bool away = mask & (1u << i);
                plan.tlv18.channels[i] = away ? home.channel : radio.homeChannel;
                plan.tlv18.widthsMhz[i] = away ? home.widthMhz : radio.homeWidthMhz;
            }
        }
        plan.serviceMask = home.maskAt(rtg, now);
    }

    // Recompute from the current binding on each plan. A registration or
    // cache entry alone must never keep the radio visiting after teardown.
    template<class Observations>
    void planServiceVisits(SessionPlan &plan, VisitPeerWindow &visit, const MacRadioProfile &radio,
                           const Observations &peers, const UnicastMI &requests, const uint8_t *slots,
                           uint64_t now, bool splitEnabled) {
        if (plan.policy.mode == SessionMode::HomeOnly || (!binding.generation && !requests.pending)) {
            clearPlan();
            return;
        }
        const bool awayOwner = plan.policy.mode == SessionMode::OffChannelSession;
        const bool crossBand = radio.band() == RadioBand::Band2G && radio.offchanEnabled &&
            radio.homeAllowed && binding.generation;
        // Continue learning the companion's schedule while idle so its
        // first packet can enter the media FIFO without a new binding.
        if (starting && now >= mediaUntilUS) starting = false;
        const bool requested = crossBand && requests.pending && requests.references(binding.mac);
        if (crossBand && !starting && (!mediaUntilUS || requested)) {
            noteMedia(binding.mac, now);
        }
        const bool demand = !crossBand || mediaReserved(now);
        const bool mediaAtHome = binding.rxUS && now >= binding.rxUS &&
            now - binding.rxUS < sessionHomeYieldUS && binding.rxChannel == radio.homeChannel &&
            plan.allowHomeData;
        mediaWindow = {};
        dataWindow = {};
        joint.untilUS = 0;
        if (crossBand && demand)
            selectClock(plan, peers, now, mediaUntilUS);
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
        if (awayOwner) {
            if (crossBand && splitEnabled && demand)
                planJointVisits(plan, visit, radio, slots, now);
            return;
        }

        VisitPeerWindow guest = demand ? mediaWindow : VisitPeerWindow{};
        if (crossBand && guest.mask) {
            if (starting) guest.purpose = VisitPeerWindow::Purpose::Setup;
            if (guest.validUntilUS > mediaUntilUS) guest.validUntilUS = mediaUntilUS;
        }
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
        starting = false;
        mediaUntilUS = 0;
        // A late disable must not revoke the independent owner's clock.
        clearPlan(true);
        return true;
    }

    // A late disable for the previous peer must not tear down its successor.
    bool bind(const uint8_t *mac, bool enabled) {
        const bool valid = electionAddress(mac);
        if (!enabled) return (!valid || binding.matches(mac)) && retireBinding();
        if (!valid || binding.matches(mac)) return false;
        retireBinding();
        suspendSolo(SoloWindowStats::Companion);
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
        homeVisits = {};
        soloRx = {};
        solo.update({}, SoloWindowStats::Off);
        starting = false;
        mediaUntilUS = 0;
        clearPlan();
        memset(services, 0, sizeof(services));
        active = 0;
    }

    void clearEvidence() {
        clearPlan();
        soloRx = {};
        solo.update({}, SoloWindowStats::Off);
        homeVisits = {};
        binding.rxUS = 0;
        if (active)
            for (auto &s : services) s.peer.rxUS = 0;
    }
};
}
