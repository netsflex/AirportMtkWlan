#pragma once
#include "MtkAwdlAnnouncement.hpp"

namespace MtkAwdl {

// A station can remain resident on the infrastructure channel while its
// owner spends part of each AW cycle on a social channel. Only real home
// traffic can authorize following that station across bands.
struct HomeVisits {
    static constexpr unsigned queueLimit = 32;
    uint64_t windowUS = 0, busyUntilUS = 0, browseUntilUS = 0, bulkTxUntilUS = 0;
    uint32_t bytes = 0;

    static bool mdnsQuery(const uint8_t *frame, unsigned length) {
        static constexpr uint8_t mdns[] = {0x33, 0x33, 0, 0, 0, 0xfb};
        return length >= 74 && !memcmp(frame, mdns, sizeof(mdns)) &&
            frame[12] == 0x86 && frame[13] == 0xdd && frame[20] == 17 &&
            frame[56] == 0x14 && frame[57] == 0xe9 && !(frame[64] & 0x80);
    }

    void noteData(unsigned length, uint64_t now) {
        if (now < windowUS) return;
        if (!windowUS || now - windowUS >= 100000) {
            windowUS = now;
            bytes = 0;
        }
        if (bytes < 65536) bytes += length;
        if (bytes >= 65536) busyUntilUS = now + 500000;
    }

    void noteTx(const uint8_t *frame, unsigned length, uint64_t now) {
        if (!(frame[0] & 1)) {
            noteData(length, now);
            // Protect an upload before the first firmware completion.
            if (length >= bulkPacketBytes) bulkTxUntilUS = now + visitOwnerStickyUS;
        } else if (mdnsQuery(frame, length)) browseUntilUS = now + 2 * sessionHomeYieldUS;
    }

    // Reject patterns that need long excursions, including runs spanning
    // the end of the sequence. Each run must leave room to return home.
    static bool bounded(uint16_t mask) {
        const uint32_t repeated = uint32_t(mask) | (uint32_t(mask) << 16);
        return !(repeated & (repeated >> 1) & (repeated >> 2) &
                 (repeated >> 3) & (repeated >> 4));
    }

    template<class Observations>
    VisitPeerWindow candidate(const MacRadioProfile &radio, const AnnouncementCompletions &counts,
                              const Observations &peers, const uint8_t *slots, bool boost,
                              uint64_t now) const {
        const auto *mac = counts.residentPrimaryMac;
        if (!radio.is2G() || !radio.homeAllowed || !radio.offchanEnabled || !slots ||
            counts.infraDataBusy || now < busyUntilUS || !counts.resident14.generation ||
            counts.resident14.channel != radio.homeChannel || !electionAddress(mac)) return {};
        uint64_t last = counts.residentPrimaryAckUS;
        for (const auto &p : peers) {
            if (!p.frames || p.channel != radio.homeChannel || !p.lastDataRxUS ||
                now < p.lastDataRxUS) continue;
            if (memcmp(p.address, mac, 6)) {
                if (now - p.lastDataRxUS < sessionHomeYieldUS) return {};
            } else if (p.lastDataRxUS > last) last = p.lastDataRxUS;
        }
        if (!last || now < last || now - last >= sessionHomeGraceUS) return {};
        if (now - last < sessionHomeYieldUS) {
            const auto *src = serviceSchedule(peers, mac, now);
            if (!src || src->sync.awPeriodTU != 16 ||
                now - src->lastScheduleUS >= ItlAWDL::kPeerScheduleStaleUS) return {};
            const auto &sync = src->sync;
            const auto home = ItlAWDL::syncChannelSlots(sync, radio.homeChannel);
            const auto a = radio.canVisitSocial(149) ? ItlAWDL::syncChannelSlots(sync, 149) : 0;
            const auto b = radio.canVisitSocial(44) ? ItlAWDL::syncChannelSlots(sync, 44) : 0;
            if ((!a && !b) || a + b > home) return {};
            const auto expiry = src->lastScheduleUS + ItlAWDL::kPeerScheduleStaleUS;
            const auto lease = last + sessionHomeYieldUS;
            auto w = peerWindow(*src, a >= b ? 149 : 44, expiry < lease ? expiry : lease);
            if (!w.mask || !bounded(w.mask)) return {};
            w.supplemental = true;
            w.purpose = VisitPeerWindow::Purpose::Follow;
            w.dataUntilUS = w.validUntilUS;
            return w;
        }

        // During the quiet tail of a home lease, allow a single short
        // rendezvous per native cycle. A sweep never authorizes unicast.
        if (!boost && now >= browseUntilUS) return {};
        VisitPeerWindow w{};
        for (unsigned i = 0; i < 16; ++i) {
            if (!isSocial5G(slots[i]) || !radio.canVisitSocial(slots[i])) continue;
            w.channel = slots[i];
            w.mask = uint16_t(1u << i);
            if (i < 15 && slots[i + 1] == w.channel) w.mask |= uint16_t(2u << i);
            break;
        }
        if (!w.mask) {
            // A query can precede the first native social sequence.
            if (now >= browseUntilUS) return {};
            w.channel = radio.preferredSocial5G();
            if (!w.channel || !radio.canVisitSocial(w.channel)) return {};
            w.mask = 1;
            boost = false;
        }
        w.periodUS = visitPeriodUS;
        w.validUntilUS = last + sessionHomeGraceUS;
        if (!boost && w.validUntilUS > browseUntilUS) w.validUntilUS = browseUntilUS;
        w.supplemental = true;
        w.purpose = VisitPeerWindow::Purpose::Browse;
        memcpy(w.address, mac, sizeof(w.address));
        return w;
    }
};
}
