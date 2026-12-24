#pragma once
#include "MtkAwdlAnnouncement.hpp"

namespace MtkAwdl {

// Only the single-station reply policy discounts short bursts. Keep the
// original per-peer large-packet evidence for station selection and LLW.
struct SoloRx {
    uint8_t peer[6]{}, tuple[36]{}, home = 0, social = 0;
    uint32_t generation = 0;
    uint64_t sinceUS = 0, smallUS = 0, debtUntilUS = 0, limitedUS = 0;

    bool matches(const AnnouncementCompletions &counts, uint8_t infra) const {
        return generation && generation == counts.resident14.generation && home == infra &&
            social == counts.resident14.channel && !memcmp(peer, counts.residentPrimaryMac, 6);
    }

    // A small TCP data segment establishes the flow. Pure ACKs, a new
    // connection and large segments cannot establish or renew it.
    bool burst(const AnnouncementCompletions &counts, uint8_t infra, const uint8_t *source,
               unsigned channel, const uint8_t *ip, size_t length, uint64_t now) {
        const auto &station = counts.resident14;
        if (!infra || infra > 14 || !station.generation || !(station.rxMask & (1u << 6)) ||
            !isSocial5G(station.channel) || (channel != infra && channel != station.channel) ||
            memcmp(source, counts.residentPrimaryMac, 6) || length < 60 ||
            (ip[0] >> 4) != 6 || ip[6] != 6) return false;
        const unsigned header = (ip[52] >> 4) * 4;
        if (header < 20 || length <= 40 + header || (ip[53] & 0x17) != 0x10) return false;

        const bool current = matches(counts, infra);
        if (current && now < sinceUS) return false;
        const bool known = current && (now <= smallUS || now - smallUS < visitOwnerStickyUS);
        if (known && memcmp(tuple, ip + 8, sizeof(tuple))) return false;
        if (length < bulkPacketBytes) {
            if (!known) {
                memcpy(peer, source, sizeof(peer));
                memcpy(tuple, ip + 8, sizeof(tuple));
                generation = station.generation;
                home = infra;
                social = station.channel;
                sinceUS = now;
                debtUntilUS = limitedUS = 0;
            }
            if (!known || now > smallUS) smallUS = now;
            return false;
        }
        if (!known) return false;

        // Share a 16 KiB allowance across both channels. A half sequence
        // replenishes it. Reordered releases cannot refill it early.
        constexpr uint64_t capacity = 8 * visitPeriodUS;
        constexpr uint64_t usPerByte = capacity / (16 * 1024);
        const auto debt = debtUntilUS > now ? debtUntilUS - now : 0;
        const auto cost = length * usPerByte;
        const bool fits = debt + cost <= capacity;
        if (debt <= capacity) debtUntilUS = now + (fits ? debt + cost : capacity);
        if (!fits && now > limitedUS) limitedUS = now;
        return fits;
    }
};

struct SoloWindowStats {
    enum Reason : uint8_t {
        Open, Off, Companion, Request, Station, Tid6, Owner, Infra, HomeBusy,
        BulkTx, BulkRx, Rate, OtherPeer, Idle, Schedule, Slots, Plan, Count
    };
    static const char *name(Reason reason) {
        static const char *const names[] = {
            "open", "off", "llw", "mi", "station", "tid6", "owner", "infra", "homeBusy",
            "bulkTx", "bulkRx", "rate", "otherPeer", "idle", "schedule", "slots", "plan"
        };
        static_assert(sizeof(names) / sizeof(*names) == Count, "missing solo window reason");
        return names[reason];
    }

    uint32_t entries = 0, exits = 0, reasons[Count]{}, burstPkts = 0;
    uint32_t generation = 0, lastGeneration = 0;
    uint16_t mask = 0, lastMask = 0;
    Reason gate = Off, last = Off;
    bool dirty = false;

    // Count transitions of the completed plan, never the temporary clear
    // while the scheduler rebuilds it. A joint mask has no solo generation.
    void update(const OwnerReplySlots &slots, Reason reason) {
        const uint32_t next = slots.mask ? slots.generation : 0;
        const auto current = next ? Open : reason;
        if (next == generation && current == gate && (!next || mask == slots.mask)) return;
        if (generation && next != generation) {
            last = next ? Station : current;
            lastMask = mask;
            lastGeneration = generation;
            ++exits;
            ++reasons[last];
        }
        if (next && next != generation) ++entries;
        generation = next;
        mask = next ? slots.mask : 0;
        gate = current;
        dirty = true;
    }
};

}
