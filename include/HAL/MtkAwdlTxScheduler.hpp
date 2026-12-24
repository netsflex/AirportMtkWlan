#pragma once
#include "MtkAwdlAnnouncement.hpp"
#include "Awdl/AWDLStationTiming.hpp"
#include "Awdl/AWDLTxQueue.hpp"

namespace MtkAwdl {

// A pause and a probe allowance apply only to the station that supplied
// the timing evidence. The shared BSS still has one airtime and DMA budget.
struct HomeTxScheduler {
    struct Statistics {
        uint32_t sent = 0, media = 0, pauses = 0, bypass = 0, busy = 0;
        uint32_t maxWaitUS = 0;
    };
    ItlAWDL::StationTiming clocks[2];
    Statistics stats[2]{};
    bool enabled = false, active = false;
    uint64_t publishedUS = 0;
    uint32_t publishedFlight[2]{}, publishedDepth = 0;
    bool dirty = false;

    template<class Queue>
    bool allPaused(const Queue &queue) const {
        return active && queue.head != queue.cursor &&
            (queue.peers[0].empty() || clocks[0].pause.paused) &&
            (queue.peers[1].empty() || clocks[1].pause.paused);
    }

    template<class Queue>
    void stop(Queue &queue) {
        if (!active) return;
        active = false;
        dirty = true;
        queue.unindex();
        for (auto &c : clocks) c.reset();
    }

    template<class Queue, class Observations>
    void bind(Queue &queue, const PeerTxView &a, const PeerTxView &b,
              const Observations &observed, uint64_t now) {
        for (unsigned i = 0; i < 2; ++i) {
            const auto &station = i ? b : a;
            auto &clock = clocks[i];
            if (!clock.bind(station.mac, station.channel, station.generation)) continue;
            queue.unindex();
            dirty = true;
            for (const auto &p : observed) {
                if (!p.frames || p.channel != station.channel || !station.matches(p.address)) continue;
                if (p.lastScheduleUS && p.lastScheduleUS <= now &&
                    now - p.lastScheduleUS < ItlAWDL::kPeerScheduleStaleUS)
                    clock.note(p.address, p.sync, p.lastScheduleUS, station.channel);
                if (p.lastDataRxUS <= now)
                    clock.noteRx(p.address, p.lastDataRxUS, station.channel);
            }
        }
        active = true;
    }

    void submitted(unsigned i, bool media, bool bypass, uint64_t queued, uint64_t now) {
        dirty = true;
        auto &s = stats[i];
        ++s.sent;
        s.media += media;
        s.bypass += bypass;
        if (now > queued && now - queued > s.maxWaitUS)
            s.maxWaitUS = now - queued > UINT32_MAX ? UINT32_MAX : uint32_t(now - queued);
    }
};

// A batch keeps a snapshot of the rate and BA limits. Charge each accepted
// frame locally until the next hardware completion snapshot is available.
struct TxPacing {
    unsigned packetUS, guardUS, resumeUS, budget;
    unsigned singleLimit, aggregateLimit;

    static TxPacing forPeer(const PeerTxView &s, bool active, bool wideAllowed, bool fixed) {
        const bool ba = active && s.ba == PeerBaState::Active && (!fixed || s.rateIdx >= 6);
        const bool wide = wideAllowed && ba && (!fixed || s.rateIdx >= 7) && s.bw > 20;
        const bool fast = wide && s.bw == 80 && !fixed;
        const bool amsdu = ba && s.amsdu && !fixed;
        const unsigned single = s.rateIdx >= 6 ? 16u : 8u;
        const unsigned cap = fast ? 128u : wide ? 64u : 48u;
        const unsigned window = unsigned(s.window) * (fast ? 2u : 1u);
        const unsigned aggregate = (window < cap ? window : cap) * (amsdu ? 2u : 1u);
        const unsigned us = fast ? (amsdu ? 14 : 15) : wide ? (s.bw == 80 ? 180 : 120) :
            ba ? (amsdu ? 55 : 75) : !s.rateIdx ? 2500 : s.rateIdx <= 2 ? 1200 : s.rateIdx <= 5 ? 600 : 350;
        return {us, fast ? 1200u : 6000u, fast ? 600u : 4000u,
                fast ? (amsdu ? 256u : 128u) : ba ? (amsdu ? 96u : 64u) : 48u,
                single, ba ? aggregate : single};
    }

    unsigned inFlightLimit(bool bulkUnicast, bool leaving) const {
        if (!bulkUnicast) return singleLimit;
        return leaving && aggregateLimit > 16u ? 16u : aggregateLimit;
    }

    uint64_t drainUS(uint32_t pending) const {
        return guardUS + (uint64_t(pending) + 1) * packetUS;
    }
};

// A home reception authorizes only the reverse flow. Retain the tuple, not
// the packet, and use the original arrival time across reorder releases.
struct OwnerAck {
    uint8_t peer[6]{}, reverse[36]{}, channel = 0;
    uint32_t generation = 0, binding = 0;
    uint64_t rxUS = 0;
    uint32_t received = 0, window = 0, tail = 0, credit = 0, busy = 0, denied = 0, error = 0;
    uint32_t sent = 0, solo = 0, maxWaitUS = 0, away = 0, awayLate = 0;

    bool note(const uint8_t *mac, uint8_t ch, const AnnouncementCompletions &counts,
              const uint8_t *ip, size_t length, uint64_t at) {
        if (!counts.resident14.generation || at <= rxUS ||
            memcmp(counts.residentPrimaryMac, mac, 6) || length < 60 || ip[6] != 6) return false;
        const unsigned header = (ip[52] >> 4) * 4;
        if (header < 20 || length <= 40 + header) return false;
        memcpy(peer, mac, 6);
        memcpy(reverse, ip + 24, 16);
        memcpy(reverse + 16, ip + 8, 16);
        memcpy(reverse + 32, ip + 42, 2);
        memcpy(reverse + 34, ip + 40, 2);
        channel = ch;
        generation = counts.resident14.generation;
        binding = counts.serviceGeneration;
        rxUS = at;
        ++received;
        return true;
    }

    template<class Frame>
    bool matches(const Frame &f) const {
        return !f.lowLatency && CrossPeerFlows::ackOnly(f) &&
            !memcmp(f.bytes, peer, 6) && !memcmp(f.bytes + 22, reverse, sizeof(reverse));
    }
};

struct CrossBandStats {
    OwnerAck ownerAck{};
    uint32_t home = 0, away = 0, ownerBypass = 0, peerBypass = 0;
    uint32_t tcp = 0, tcpLate = 0, maxTcpUS = 0;
    uint32_t small = 0, ackOnly = 0, smallLate = 0, maxSmallUS = 0;
    uint32_t ackLate = 0, ackRefill = 0;
    uint32_t priority = 0, extra = 0, peak = 0, rxWake = 0;
    uint32_t window = 0, flight = 0, tail = 0, busy = 0;
    uint32_t ownerFlow = 0, peerFlow = 0, pairs = 0, credit = 0, limit = 0, drains = 0, aged = 0;
    enum Wait { Window, Credit, Limit, Tail, Busy, None };
    uint64_t waitUS[None]{};
    Wait waiting = None;
    uint16_t waitingIndex = UINT16_MAX;
    uint64_t queuedUS = 0, sinceUS = 0, lastDrainUS = 0, lastAgedUS = 0;
    uint64_t publishedUS = 0;
    bool dirty = false, retryOnCompletion = false;

    // Attribute time between observations only while the same companion
    // head remains queued. A bypass can serve another flow in the meantime.
    void observe(uint16_t i, uint64_t queued, uint64_t now) {
        if (waiting != None && waitingIndex == i && queuedUS == queued && now >= sinceUS) {
            waitUS[waiting] += now - sinceUS;
            dirty = true;
        }
        waitingIndex = i;
        queuedUS = queued;
        sinceUS = now;
        waiting = None;
    }

    void blocked(Wait why) {
        dirty = true;
        waiting = why;
        switch (why) {
        case Window: ++window; break;
        case Credit: ++flight; ++credit; break;
        case Limit: ++flight; ++limit; break;
        case Tail: ++tail; break;
        case Busy: ++busy; break;
        case None: break;
        }
        if (why == Credit || why == Limit || why == Busy) retryOnCompletion = true;
    }

    template<class Frame>
    void noteTcp(const Frame &frame, uint64_t waitUS) {
        ++tcp;
        tcpLate += waitUS >= visitPeriodUS;
        if (waitUS > maxTcpUS)
            maxTcpUS = waitUS > UINT32_MAX ? UINT32_MAX : uint32_t(waitUS);
        if (!CrossPeerFlows::smallTcp(frame)) return;
        ++small;
        if (CrossPeerFlows::ackOnly(frame)) {
            ++ackOnly;
            ackLate += waitUS >= visitPeriodUS;
        }
        smallLate += waitUS >= visitPeriodUS;
        if (waitUS > maxSmallUS)
            maxSmallUS = waitUS > UINT32_MAX ? UINT32_MAX : uint32_t(waitUS);
    }
};

// The grant is for a single destination in the current physical window.
// Account for every accepted descriptor before consulting the next flow.
struct CrossBandBatch {
    static constexpr unsigned sharedLimit = 2;
    static constexpr unsigned burstLimit = sharedLimit + 4;
    static constexpr uint64_t graceUS = visitPeriodUS / 16;
    PeerTxGrant grant{};
    PeerTxGrant reply{};
    uint64_t ackCloseUS = 0;
    uint16_t ackIndex = UINT16_MAX;
    uint16_t index = UINT16_MAX, first = UINT16_MAX;
    unsigned initial = 0, sent = 0, ownerLimit = UINT32_MAX;
    bool tcpOnly = false, tcp = false, blocked = false, aged = false, priority = false;
    bool mediaOwner = false;

    // At most one owner ACK per pump, after media and the ordinary shared
    // peer. Never cross an older segment on the same connection.
    template<class Queue, class Frame, class Deadline>
    void prepareAck(Queue &queue, Frame *frames, const SessionPlan &plan,
                    const AnnouncementCompletions &counts, uint8_t home, uint64_t now,
                    CrossBandStats &stats, Deadline endOfWindow) {
        auto &ack = stats.ownerAck;
        if (!queue.count || queue.cursor != queue.head || !plan.matchesOwner(ack.peer) ||
            ack.channel != home || !ack.generation || ack.generation != counts.resident14.generation ||
            ack.binding != counts.serviceGeneration ||
            !plan.matchesOwner(counts.residentPrimaryMac) || counts.visitId) return;
        reply.home = reply.channel = home;
        reply.rxUS = ack.rxUS;
        if (!reply.freshReply(now)) return;
        if (first == Queue::none) {
            if (!plan.matchesOwner(frames[queue.head].bytes)) return;
            const uint8_t noPeer[6]{};
            queue.cross.extend(frames, queue.head, plan.ownerMac, noPeer);
        }
        const auto &flows = queue.cross.owner;
        for (auto mask = flows.streams; mask; mask &= mask - 1) {
            const auto i = flows.lane[__builtin_ctz(mask)].first;
            const auto &f = frames[i];
            if (!ack.matches(f) || now < f.queuedUS || now - f.queuedUS >= peerTxHoldUS) continue;
            stats.dirty = true;
            const auto end = endOfWindow();
            reply.untilUS = end < reply.replyUntil() ? end : reply.replyUntil();
            if (reply.untilUS <= now + reply.packetUS) {
                ++ack.window;
                return;
            }
            ackCloseUS = counts.ownerAckCloseUS;
            if (ackCloseUS <= now + reply.packetUS) {
                ++ack.tail;
                return;
            }
            memcpy(reply.owner, ack.peer, 6);
            memcpy(reply.destination, ack.peer, 6);
            reply.dataChannel = plan.dataChannel;
            reply.ownerGeneration = ack.generation;
            reply.binding = counts.serviceGeneration;
            ackIndex = i;
            return;
        }
    }

    bool ackReady(const TxPacing &pacing, unsigned pending, uint64_t now, CrossBandStats &stats) {
        if (ackIndex == UINT16_MAX) return false;
        const auto ahead = reply.packetUS * (initial + sent) + uint64_t(pending) * pacing.packetUS;
        const auto finish = now + ahead + reply.packetUS;
        if (finish >= ackCloseUS) {
            ++stats.ownerAck.tail;
        } else if (initial + sent >= sharedLimit || pending >= pacing.singleLimit) {
            ++stats.ownerAck.credit;
            stats.retryOnCompletion = true;
        } else {
            reply.aheadUS = uint32_t(ahead);
            if (finish < reply.untilUS) return true;
            ++stats.ownerAck.window;
        }
        ackIndex = UINT16_MAX;
        return false;
    }

    template<class Queue, class Frame, class Observations>
    void prepare(Queue &queue, Frame *frames, const Observations &peers,
                 const SessionPlan &plan, const AnnouncementCompletions &counts,
                 uint8_t home, uint8_t channel, uint64_t now, CrossBandStats &stats) {
        initial = counts.sharedInFlight;
        if (!queue.count || queue.cursor != queue.head) return;
        auto i = queue.head;
        if (plan.matchesOwner(frames[i].bytes))
            i = queue.otherPeer(frames);
        if (i == Queue::none) return;
        const auto &f = frames[i];
        const auto *mac = f.bytes;
        if (f.lowLatency || f.length < 54 || !electionAddress(mac) || plan.matchesOwner(mac) ||
            now < f.queuedUS) return;
        first = i;
        stats.observe(i, f.queuedUS, now);
        queue.cross.extend(frames, queue.head, plan.ownerMac, mac);
        const bool visiting = channel != home;
        grant.home = home;
        grant.channel = channel;
        grant.dataChannel = plan.dataChannel;
        grant.visit = counts.visitId;
        grant.binding = counts.serviceGeneration;
        memcpy(grant.owner, plan.ownerMac, 6);
        memcpy(grant.destination, mac, 6);
        uint64_t latest = 0;
        for (const auto &p : peers) {
            if (!p.frames || p.lastDataRxUS <= latest || p.lastDataRxUS > now ||
                memcmp(p.address, mac, 6)) continue;
            latest = p.lastDataRxUS;
            grant.rxUS = p.channel == channel ? latest : 0;
        }

        // Only ordinary RX can open a reply on a disallowed home path.
        // On an existing data window the destination's own AW clock can
        // also admit a SYN before the first unicast has been received.
        const bool reply = grant.freshReply(now);
        const auto *schedule = serviceSchedule(peers, mac, now);
        uint64_t end = 0;
        if (schedule) {
            const auto w = peerWindow(*schedule, channel, schedule->lastScheduleUS + awayScheduleFreshUS);
            if (w.present(channel, now)) end = w.nextRun(now, 0).endUS;
        }
        if (reply && !end) end = grant.replyUntil();
        tcpOnly = !visiting && !plan.allowHomeData;
        if (tcpOnly) {
            if (!reply || !queue.cross.peer.streams) end = 0;
            else if (end > grant.replyUntil()) end = grant.replyUntil();
        }
        if (visiting && end > counts.visitTxUntil) end = counts.visitTxUntil;
        grant.untilUS = end;
        if (!end) stats.blocked(CrossBandStats::Window);
    }

    // Reserve only the shared slots while waiting for a credit. A deeper
    // drain helps only when a datagram has credit but needs a shorter queue.
    // Both restrictions share one short allowance per half period.
    void reserve(const TxPacing &pacing, uint64_t queued, uint64_t now, bool single, CrossBandStats &stats) {
        if (now < queued || now - queued < graceUS) return;
        if (!stats.lastDrainUS || now - stats.lastDrainUS >= visitPeriodUS / 2) {
            stats.lastDrainUS = now;
            ++stats.drains;
            stats.dirty = true;
        }
        if (now - stats.lastDrainUS >= graceUS) return;
        const unsigned cap = pacing.budget < pacing.aggregateLimit ? pacing.budget : pacing.aggregateLimit;
        const unsigned limit = single ? pacing.singleLimit - 1 : (cap > sharedLimit ? cap - sharedLimit : cap);
        if (limit < ownerLimit) ownerLimit = limit;
    }

    template<class Queue, class Frame>
    bool ready(const Queue &queue, const Frame *frames, const TxPacing &pacing,
               unsigned pending, uint64_t now, CrossBandStats &stats) {
        if (blocked || !grant.untilUS) return false;
        const auto &flows = queue.cross.peer;
        index = flows.pick(tcpOnly);
        if (index == Queue::none) {
            blocked = true;
            return false;
        }
        blocked = true;
        // Charge an additional non-aggregated transmission for each
        // outstanding borrowed descriptor, including earlier picks here.
        const unsigned outstanding = initial + sent;
        const auto finish = now + grant.packetUS * (1 + outstanding) + uint64_t(pending) * pacing.packetUS;
        if (finish >= grant.untilUS) {
            stats.blocked(CrossBandStats::Tail);
            return false;
        }
        // Give a waiting short stream one turn ahead of the normal
        // rotation. Only a dequeue spends that turn, including across pumps.
        priority = false;
        if (!tcpOnly && !flows.regularDue && flows.streams && !CrossPeerFlows::smallTcp(frames[index])) {
            const auto urgent = flows.waitingTcp(frames, now, graceUS);
            if (urgent != Queue::none) {
                index = urgent;
                priority = true;
            }
        }
        const auto queued = frames[index].queuedUS;
        // Normally a burst drains to the base credit level before refill.
        // If the media peer holds the primary, a delayed reverse ACK may
        // reuse a returned credit. It still needs its own visit, the full
        // return guard and room for the next media burst.
        const bool burst = outstanding >= sharedLimit && grant.visit && grant.channel != grant.home &&
            outstanding < burstLimit &&
            pending + Queue::mediaBurst < pacing.singleLimit && finish + pacing.guardUS < grant.untilUS &&
            now >= queued && now - queued >= graceUS &&
            (initial <= sharedLimit ? CrossPeerFlows::smallTcp(frames[index]) :
             mediaOwner && now - queued >= visitPeriodUS && CrossPeerFlows::ackOnly(frames[index]));
        const bool full = outstanding >= sharedLimit && !burst;
        if (full || pending >= pacing.budget) {
            reserve(pacing, queued, now, false, stats);
            stats.blocked(full ? CrossBandStats::Credit : CrossBandStats::Limit);
            return false;
        }
        aged = false;
        if (pending >= pacing.singleLimit && !CrossPeerFlows::tcp(frames[index])) {
            // A long aggregate can outlast the bounded drain. Give the
            // waiting flow one of the existing credits at most once per
            // quarter period, only where ordinary data is already allowed.
            constexpr uint64_t interval = visitPeriodUS / 4;
            aged = now >= queued && now - queued >= graceUS &&
                (!stats.lastAgedUS || now - stats.lastAgedUS >= interval);
            if (!aged) {
                reserve(pacing, queued, now, true, stats);
                index = flows.pick(true);
                if (index == Queue::none) {
                    stats.blocked(CrossBandStats::Limit);
                    return false;
                }
            }
        }
        tcp = CrossPeerFlows::tcp(frames[index]);
        blocked = false;
        return true;
    }

    template<class Frame>
    void submitted(const Frame &frame, bool bypass, uint64_t now, CrossBandStats &stats) {
        stats.dirty = true;
        ++sent;
        const unsigned outstanding = initial + sent;
        if (grant.channel == grant.home) ++stats.home;
        else ++stats.away;
        stats.peerBypass += bypass;
        stats.peerFlow += index != first;
        stats.pairs += sent == 2;
        stats.priority += priority;
        stats.extra += outstanding > sharedLimit;
        stats.ackRefill += initial > sharedLimit;
        if (outstanding > stats.peak) stats.peak = outstanding;
        if (aged) {
            ++stats.aged;
            stats.lastAgedUS = now;
        }
        if (tcp) stats.noteTcp(frame, now - frame.queuedUS);
    }
};

struct HomeTxWindow {
    uint32_t inFlight = 0;
    TxPacing pacing{};
    uint64_t remainingUS = UINT64_MAX;
    bool blocked = false, unknown = false, probe = false, refill = false, present = false;
    bool recent = false;

    void prepare(HomeTxScheduler &scheduler, unsigned index, const PeerTxView &station,
                 uint64_t now, uint64_t lastDataRxUS, uint64_t pendingUS) {
        auto &clock = scheduler.clocks[index];
        auto &schedule = clock.schedule;
        auto &pause = clock.pause;
        const auto fresh = [now](uint64_t t) {
            return t && t <= now && now - t < RecentDataPeers::probeGraceUS;
        };
        recent = fresh(station.lastAckUS) || fresh(lastDataRxUS);
        const bool reliable = clock.evidence.reliable();
        const auto decision = ItlAWDL::evaluateHomeDataPause(schedule, reliable, true,
            recent, now, pendingUS + pacing.drainUS(0), pacing.resumeUS);
        if (pause.step(decision.pause, now, decision.limitUS) > 0) {
            ++scheduler.stats[index].pauses;
            scheduler.dirty = true;
        }
        blocked = pause.paused;
        if (blocked) return;
        probe = pause.probeAfterTimeout(decision.pause, now);
        refill = clock.probe.canRefill(now);
        const bool timed = reliable && schedule.timingUsable(now, false);
        unknown = !timed && !decision.sparse;
        if (decision.sparse && !probe) {
            // Zero entries denote sleep for a sparse peer. Limit even a
            // long batch to the current confirmed presence run.
            uint64_t into = 0;
            auto eaw = schedule.eawAt(now, &into);
            remainingUS = schedule.eawUS - into;
            for (unsigned i = 1; i < ItlAWDL::kPeerSeqEntries && schedule.presentInEntry(++eaw); ++i)
                remainingUS += schedule.eawUS;
        } else if (timed && !probe) {
            remainingUS = schedule.usUntilAway(now);
        }
        present = decision.sparse ? !decision.pause : timed ?
            (!decision.pause && schedule.presentInEntry(schedule.eawAt(now, nullptr))) :
            baRequestWindow(true, now, station.lastAckUS);
    }

    // Both WCIDs use the same DMA ring. The peer's deadline is independent
    // but every frame already submitted can delay the next transmission.
    bool canDrain(uint64_t elapsedUS, uint64_t pendingUS) const {
        return remainingUS == UINT64_MAX ||
            (remainingUS > elapsedUS && remainingUS - elapsedUS > pendingUS + pacing.drainUS(0));
    }
};

struct HomeTxBatch {
    HomeTxWindow windows[2];
    uint64_t pendingUS = 0;
    unsigned budget = 0, blocked = 0, ordinaryBusy = 0;

    HomeTxBatch(const TxPacing &primary, const TxPacing &secondary) {
        windows[0].pacing = primary;
        windows[1].pacing = secondary;
    }

    template<class Queue, class Observations>
    void prepare(HomeTxScheduler &scheduler, const Queue &queue,
                 const PeerTxView &a, const PeerTxView &b,
                 const AnnouncementCompletions &counts, const Observations &observed, uint64_t now) {
        uint64_t homeRx[2] = {};
        for (const auto &p : observed) {
            if (!p.frames || p.channel != a.channel || !p.lastDataRxUS) continue;
            if (a.matches(p.address)) homeRx[0] = p.lastDataRxUS;
            if (b.matches(p.address)) homeRx[1] = p.lastDataRxUS;
        }
        // Estimate each station's contribution at its own rate. Frames
        // without a current WCID still occupy the shared hardware ring.
        uint32_t unassigned = counts.dataInFlight;
        unsigned longestUS = 0;
        for (unsigned i = 0; i < 2; ++i) {
            const auto &s = i ? b : a;
            auto &w = windows[i];
            w.inFlight = s.inFlight;
            if (w.pacing.budget > budget) budget = w.pacing.budget;
            if (w.pacing.packetUS > longestUS) longestUS = w.pacing.packetUS;
            pendingUS += uint64_t(w.inFlight) * w.pacing.packetUS;
            unassigned = unassigned > w.inFlight ? unassigned - w.inFlight : 0;
        }
        pendingUS += uint64_t(unassigned) * longestUS;
        for (unsigned i = 0; i < 2; ++i) {
            if (queue.peers[i].empty()) {
                scheduler.clocks[i].pause = {};
                continue;
            }
            windows[i].prepare(scheduler, i, i ? b : a, now, homeRx[i], pendingUS);
            if (windows[i].blocked) blocked |= 1u << i;
        }
    }

    void submitted(unsigned i) {
        ++windows[i].inFlight;
        pendingUS += windows[i].pacing.packetUS;
    }
};

} // namespace MtkAwdl
