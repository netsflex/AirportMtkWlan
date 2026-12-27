#pragma once

#include <stdint.h>

namespace MtkAwdl {

// Workloop-owned history. RX and radio callbacks only append fixed-size records.
// The gated health poll copies the snapshot to IORegistry, never an mbuf or address.
struct RxBaTrace {
    static constexpr unsigned events = 512, transitions = 128;
    static constexpr uint16_t unknown = 0xffff;
    enum Flag : uint8_t { Retry = 1, Slide = 2, Aggregate = 4, Unselected = 8,
                          ByAge = 16, NoLlwEnqueue = 32 };

    struct Event {
        uint64_t timeUS, firstReleaseUS;
        uint32_t generation, maxHoldUS;
        uint16_t sn, head, next, rxWcid;
        uint8_t queued, depth, channel, phase, kind, flags, window, released;

        void release(uint64_t rxUS, uint64_t now) {
            if (!released) firstReleaseUS = now;
            ++released;
            const auto age = now >= rxUS ? now - rxUS : 0;
            if (age > maxHoldUS) maxHoldUS = age > UINT32_MAX ? UINT32_MAX : uint32_t(age);
        }
    };

    struct Station {
        uint64_t serial;
        uint32_t received, retry, buffered, old, dup, desync, slides, bars;
        uint32_t timeouts, bypass, released, maxHoldUS, maxDepth, discarded;
        Event ring[events];

        void append(Event &e, char kind, uint16_t next, uint16_t depth) {
            e.kind = kind;
            e.next = next;
            e.depth = uint8_t(depth);
            switch (kind) {
            case 'I': case 'B': case 'O': case 'U': case 'X':
                ++received;
                retry += !!(e.flags & Retry);
                buffered += kind == 'B';
                old += kind == 'O';
                dup += kind == 'U';
                desync += kind == 'X';
                // Mirror the forward-window condition without advancing the queue.
                if (e.window && ((e.sn - e.head) & 4095) >= e.window &&
                    ((e.sn - e.head) & 4095) < 2048) {
                    e.flags |= Slide;
                    ++slides;
                }
                break;
            case 'T': ++timeouts; break;
            case 'R': ++bars; break;
            case 'P': ++bypass; break;
            case 'C': discarded += e.queued; break;
            }
            released += e.released;
            if (maxHoldUS < e.maxHoldUS) maxHoldUS = e.maxHoldUS;
            if (maxDepth < depth) maxDepth = depth;
            ring[serial++ % events] = e;
        }
    };

    struct Radio {
        uint64_t timeUS;
        uint32_t enters;
        uint8_t phase, home, away, cancelled;
    };
    // Fixed little-endian layout shared with tools/awdl-tid6.py.
    struct Snapshot {
        uint64_t timeUS, radioSerial;
        uint32_t version, unmatched;
        Radio radio[transitions];
        Station station[2];
    } data;
    static_assert(sizeof(Event) == 40 && sizeof(Radio) == 16 &&
                  sizeof(Snapshot) == 24 + 16 * transitions + 2 * (64 + 40 * events),
                  "Trace records must not expose implicit padding");

    bool enabled;
    uint64_t published, publishedRadio, tailUntilUS;

    // Keep loss and latency totals independent of ring turnover. A timeout
    // can now retire multiple holes, while one hole can span multiple SNs.
    struct Totals {
        uint32_t slideSN, barSN, timeoutSN, agePolls, ageHoles, llwAccepted, over160ms, over250ms;

        void record(const Event &e) {
            const unsigned distance = (e.next - e.head) & 4095;
            const unsigned skipped = distance > e.released ? distance - e.released : 0;
            if (e.kind == 'T') timeoutSN += skipped;
            else if (e.kind == 'R') barSN += skipped;
            else if (e.flags & Slide) slideSN += skipped;
        }
    } totals[2];

    template <class State>
    void radio(uint64_t now, const State &s) {
        if (!enabled) return;
        data.radio[data.radioSerial++ % transitions] =
            {now, s.enters, uint8_t(s.phase), s.home, s.away, uint8_t(s.cancelled)};
    }

    template <class Publish>
    void publish(uint64_t now, Publish put) {
        if (!enabled) return;
        const uint64_t serial = data.station[0].serial + data.station[1].serial + data.unmatched;
        // Keep both sides of a stall visible even when RX falls silent.
        if (published != serial) tailUntilUS = now + 4000000;
        if (published == serial && data.timeUS &&
            (now >= tailUntilUS || publishedRadio == data.radioSerial)) return;
        data.timeUS = now;
        data.version = 1;
        if (put(data)) {
            published = serial;
            publishedRadio = data.radioSerial;
        } else {
            data.timeUS = 0;
        }
    }
};

} // namespace MtkAwdl
