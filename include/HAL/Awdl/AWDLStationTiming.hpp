#pragma once
#include "AWDLPeerSchedule.hpp"

namespace ItlAWDL {

// Keep timing evidence and probe credit for one installation of a station.
// A WCID can be reused even when the channel and destination stay the same.
struct StationTiming {
    PeerSchedule schedule{};
    PeerWindowEvidence evidence{};
    PeerPauseState pause{};
    PeerDataProbe probe{};
    uint8_t mac[6]{};
    uint8_t channel = 0;
    uint32_t generation = 0;

    StationTiming() { schedule.assumeZero = true; }

    void reset() {
        schedule.reset();
        evidence = {};
        pause = {};
        probe = {};
        memset(mac, 0, sizeof(mac));
        channel = 0;
        generation = 0;
    }

    bool matches(const uint8_t *peer, uint8_t ch) const {
        return peer && ch && ch == channel && !memcmp(mac, peer, sizeof(mac));
    }

    bool bind(const uint8_t *peer, uint8_t ch, uint32_t gen = 0) {
        if (generation == gen && matches(peer, ch)) return false;
        constexpr uint8_t zero[6]{};
        if (!peer || !ch || (peer[0] & 1) || !memcmp(peer, zero, sizeof(zero))) {
            reset();
            return false;
        }
        // A generation change may pass the current address back to bind().
        uint8_t address[6];
        memcpy(address, peer, sizeof(address));
        reset();
        memcpy(mac, address, sizeof(mac));
        channel = ch;
        generation = gen;
        return true;
    }

    bool noteRx(const uint8_t *peer, uint64_t now, uint8_t ch) {
        if (!matches(peer, ch) || now <= probe.lastRxUS) return false;
        probe.lastRxUS = now;
        return true;
    }

    // Both the radio owner and the per-station queues use the same calibration
    // rules. A frame heard on a visit can align the clock without establishing
    // that the peer was present on the home channel.
    static PeerSchedule::Update update(PeerSchedule &schedule, PeerWindowEvidence &evidence,
                                       PeerPauseState &pause, const PeerSyncInfo &sync, uint64_t now,
                                       uint8_t ch, bool home, uint64_t resumeLateUS,
                                       bool *preserved = nullptr) {
        using Update = PeerSchedule::Update;
        uint64_t into = 0;
        const bool anchored = schedule.fresh(now, kPeerCrossChannelStaleUS) && schedule.eawUS;
        const uint32_t prior = anchored ? schedule.eawAt(now, &into) : 0;
        const auto result = schedule.note(sync, now, ch, kPeerCrossChannelStaleUS);
        bool kept = false;
        if (result != Update::Stable) {
            kept = evidence.reanchor(result == Update::Sequence && schedule.known());
            if (kept && pause.paused)
                pause.refreshLimit(now, schedule.pauseLimitDataUS(now, 0, resumeLateUS));
        } else if (home && anchored && into >= kPeerEdgeUS && schedule.eawUS - into >= kPeerEdgeUS) {
            // Score the previous prediction before this frame can change the offset.
            const bool known = schedule.known();
            const auto offset = schedule.entryOffset();
            const bool matched = known && !schedule.awayForData(prior);
            schedule.notePeerEntry(prior, into);
            if (known != schedule.known() || offset != schedule.entryOffset())
                evidence = {};
            else if (known)
                evidence.add(matched);
        }
        if (preserved) *preserved = kept;
        return result;
    }

    bool note(const uint8_t *peer, const PeerSyncInfo &sync, uint64_t now, uint8_t ch,
              bool home = true, uint64_t resumeLateUS = 4000) {
        if (!matches(peer, ch) || !now || now <= schedule.heardUS || !sync.awPeriodTU)
            return false;
        update(schedule, evidence, pause, sync, now, ch, home, resumeLateUS);
        if (home && now > probe.lastRxUS) probe.lastRxUS = now;
        return true;
    }
};

} // namespace ItlAWDL
