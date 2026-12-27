#pragma once

#include <stdint.h>

// Independent of the visit handshake. Only a live TXWI owns a nonzero tag.
// Keep timed-out entries until TX_FREE or explicit reclaim, including across
// later visits. Running out of trace slots must never delay a transmission.
struct MwxPmTrace {
    static constexpr unsigned slots = 16, history = 32;
    static constexpr uint8_t pending = 0xff, reclaimed = 0xfe;
    struct Event {
        uint64_t submitUS, dmaUS, timeoutUS, intrUS, doneUS;
        uint32_t generation;
        uint16_t msdu, descriptor, count;
        uint8_t status, home, phase, reserved[3];
    };
    struct Snapshot {
        uint64_t timeUS, serial;
        uint32_t version, issued, outstanding, overflow, timedOut, lateOK, lateFail, abandoned;
        Event live[slots], recent[history];
    } data;
    static_assert(sizeof(Event) == 56 && sizeof(Snapshot) == 48 + 56 * (slots + history),
                  "PM trace must have a fixed layout");
    uint64_t lastIntrUS;
    bool enabled, dirty;

    uint8_t begin(uint16_t msdu, uint16_t descriptor, uint8_t home, uint64_t now) {
        if (!enabled || !msdu) return 0;
        dirty = true;
        ++data.issued;
        for (unsigned i = 0; i < slots; ++i) {
            auto &e = data.live[i];
            if (e.msdu) continue;
            e = {};
            e.submitUS = now;
            e.generation = data.issued;
            e.msdu = msdu;
            e.descriptor = descriptor;
            e.status = pending;
            e.home = home;
            ++data.outstanding;
            return uint8_t(i + 1);
        }
        ++data.overflow;
        return 0;
    }

    void timeout(unsigned msdu, uint64_t now) {
        if (!msdu) return;
        for (auto &e : data.live) {
            if (e.msdu != msdu || e.generation != data.issued || e.timeoutUS) continue;
            e.timeoutUS = now;
            ++data.timedOut;
            dirty = true;
            return;
        }
    }

    void dma(unsigned tag, unsigned msdu, unsigned descriptor, uint64_t now) {
        if (!tag || tag > slots) return;
        auto &e = data.live[tag - 1];
        if (e.msdu != msdu || e.descriptor != descriptor || e.dmaUS) return;
        e.dmaUS = now;
        dirty = true;
    }

    void finish(uint8_t &tag, unsigned msdu, uint64_t now, uint8_t phase,
                uint8_t status = reclaimed, uint16_t count = 0) {
        if (!tag || tag > slots) return;
        auto &e = data.live[tag - 1];
        if (!msdu || e.msdu != msdu) return;
        tag = 0;
        e.doneUS = now;
        e.phase = phase;
        e.status = status;
        e.count = count;
        if (lastIntrUS >= e.submitUS && lastIntrUS <= now) e.intrUS = lastIntrUS;
        if (status == reclaimed) ++data.abandoned;
        else if (e.timeoutUS) {
            if (status) ++data.lateFail;
            else ++data.lateOK;
        }
        data.recent[data.serial++ % history] = e;
        e = {};
        --data.outstanding;
        dirty = true;
    }
};
