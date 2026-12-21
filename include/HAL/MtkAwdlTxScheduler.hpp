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
