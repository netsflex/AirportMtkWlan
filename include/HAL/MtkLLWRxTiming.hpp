#pragma once

#include <stdint.h>
#include <string.h>
#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <stdio.h>
#endif

namespace MtkAwdl {

// The device workloop owns this history. Keep it out of the frequently copied
// announcement counters and defer all formatting to the health poll.
struct LLWRxTiming {
    static constexpr unsigned packetLimit = 32, eventLimit = 16;
    static constexpr uint64_t idleUS = 1000000;

    struct Packet {
        uint64_t rxUS, readyUS, enqueueUS;
        uint32_t peer;
        uint16_t sn;
        uint8_t tid, retry;
    };
    struct Burst {
        uint32_t number;
        unsigned count;
        bool dirty;
        Packet packets[packetLimit];
    };
    struct Event {
        uint64_t timeUS;
        uint32_t peer;
        uint16_t sn, head, detail;
        char kind;
    };

    bool enabled;
    uint8_t lastPeer[6];
    uint32_t peerNumber;
    uint64_t lastRxUS;
    unsigned current, bursts, events, published;
    Burst burst[3];
    Event first[eventLimit], recent[eventLimit];
    char text[3072];

    // Consecutive observations of the same peer share an opaque ordinal.
    // Never publish the address, ports, IP headers or packet contents.
    uint32_t peer(const uint8_t *mac) {
        if (!peerNumber || memcmp(lastPeer, mac, sizeof(lastPeer))) {
            memcpy(lastPeer, mac, sizeof(lastPeer));
            ++peerNumber;
        }
        return peerNumber;
    }

    void event(char kind, uint64_t us, const uint8_t *mac, uint16_t sn, uint16_t head, uint16_t detail) {
        if (!enabled) return;
        auto &e = events < eventLimit ? first[events] : recent[events % eventLimit];
        e = {us, peer(mac), sn, head, detail, kind};
        ++events;
    }

    // Pin the first burst. Alternate the other two slots so reconnecting
    // cannot overwrite the first attempt. Reordered arrival times can regress.
    Packet *packet(uint64_t rxUS, const uint8_t *mac, uint16_t sn, uint8_t tid, bool retry) {
        if (!enabled || !rxUS) return nullptr;
        if (!bursts || (rxUS > lastRxUS && rxUS - lastRxUS >= idleUS)) {
            if (bursts) current = current == 1 ? 2 : 1;
            auto &b = burst[current];
            b.number = ++bursts;
            b.count = 0;
        }
        if (rxUS > lastRxUS) lastRxUS = rxUS;
        auto &b = burst[current];
        if (b.count == packetLimit) return nullptr;
        b.dirty = true;
        auto &p = b.packets[b.count++];
        p = {rxUS, 0, 0, peer(mac), sn, tid, uint8_t(retry)};
        return &p;
    }

    template <typename Publish>
    void publish(Publish put, uint64_t nowUS) {
        if (!enabled) return;
        // Avoid formatting while the first packets are still being collected.
        if (burst[current].dirty && burst[current].count < packetLimit &&
            nowUS >= lastRxUS && nowUS - lastRxUS < idleUS) return;
        const char *names[] = {"MtkLLWRxFirst", "MtkLLWRxRecentA", "MtkLLWRxRecentB"};
        for (unsigned i = 0; i < 3; ++i) {
            auto &b = burst[i];
            if (!b.dirty) continue;
            unsigned used = snprintf(text, sizeof(text), "burst=%u n=%u", b.number, b.count);
            for (unsigned j = 0; j < b.count && used < sizeof(text); ++j) {
                const auto &p = b.packets[j];
                used += snprintf(text + used, sizeof(text) - used, " %llu/%u/%u/%u/%u/%llu/%llu",
                    (unsigned long long)p.rxUS, p.peer, unsigned(p.tid), unsigned(p.sn), unsigned(p.retry),
                    (unsigned long long)p.readyUS, (unsigned long long)p.enqueueUS);
            }
            if (put(names[i], text)) b.dirty = false;
        }
        if (published == events) return;
        unsigned used = snprintf(text, sizeof(text), "events=%u", events);
        for (unsigned i = 0; i < events && used < sizeof(text); ++i) {
            if (i == eventLimit && events > 2 * eventLimit) i = events - eventLimit;
            const auto &e = i < eventLimit ? first[i] : recent[i % eventLimit];
            used += snprintf(text + used, sizeof(text) - used, " %llu/%u/%c/%u/%u/%u",
                (unsigned long long)e.timeUS, e.peer, e.kind, unsigned(e.sn), unsigned(e.head), unsigned(e.detail));
        }
        if (put("MtkLLWRxBA", text)) published = events;
    }
};

} // namespace MtkAwdl
