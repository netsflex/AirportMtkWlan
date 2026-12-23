#pragma once
#include <stdint.h>
#include <string.h>

namespace MtkAwdl {

// One backing store preserves arrival order for the radio/visit planner.
// The auxiliary FIFOs reference the same frames, so changing a station
// never requires copying payloads or merging queues by timestamp.
struct TxLinks {
    uint16_t prev, next, laneNext;
};

// A lane key lives in its first frame. Keep the two overflow FIFOs separate
// so the TCP-only home grant cannot be blocked by another protocol. Once a
// flow spills, new keys of that class stay in overflow until it drains.
struct CrossPeerFlows {
    enum : uint16_t { none = UINT16_MAX };
    enum : unsigned { tracked = 8, lanes = tracked + 2 };
    struct Lane { uint16_t first = none, last = none; };
    Lane lane[lanes]{};
    unsigned active = 0, streams = 0, turn = 0, tcpTurn = 0;
    bool regularDue = false;

    template<class Frame>
    static bool tcp(const Frame &f) { return f.length >= 74 && f.bytes[20] == 6; }

    // Limit expedited service to small, complete IPv6/TCP frames. Options
    // count towards the size limit. No packets are merged or discarded.
    template<class Frame>
    static bool smallTcp(const Frame &f) {
        if (!tcp(f) || f.length > 256) return false;
        const auto *ip = f.bytes + 14;
        const unsigned payload = (unsigned(ip[4]) << 8) | ip[5];
        const unsigned header = (ip[52] >> 4) * 4;
        return f.bytes[12] == 0x86 && f.bytes[13] == 0xdd && (ip[0] >> 4) == 6 &&
            payload + 54 == f.length && header >= 20 && header <= payload;
    }

    template<class Frame>
    static bool ackOnly(const Frame &f) {
        return smallTcp(f) && f.bytes[67] == 0x10 && f.length == 54 + (f.bytes[66] >> 4) * 4;
    }

    // Inspect lane heads only. A short packet never passes older data on
    // the same connection, including connections in the overflow FIFO.
    template<class Frame>
    uint16_t waitingTcp(const Frame *frames, uint64_t now, uint64_t age) const {
        uint16_t oldest = none;
        for (auto mask = streams; mask; mask &= mask - 1) {
            const auto i = lane[__builtin_ctz(mask)].first;
            const auto &f = frames[i];
            if (now >= f.queuedUS && now - f.queuedUS >= age &&
                (oldest == none || f.queuedUS < frames[oldest].queuedUS) && smallTcp(f))
                oldest = i;
        }
        return oldest;
    }

    template<class Frame>
    void append(Frame *frames, uint16_t i) {
        auto &f = frames[i];
        const bool stream = tcp(f);
        const unsigned overflow = tracked + unsigned(stream);
        unsigned slot = overflow;
        if (stream || (f.length >= 62 && f.bytes[20] == 17)) {
            for (unsigned n = 0; n < tracked; ++n) {
                if (lane[n].first == none) {
                    if (slot == overflow && lane[overflow].first == none) slot = n;
                    continue;
                }
                // IPv6 next header, both addresses and both transport ports.
                const auto *key = frames[lane[n].first].bytes;
                if (key[20] == f.bytes[20] && !memcmp(key + 22, f.bytes + 22, 36)) {
                    slot = n;
                    break;
                }
            }
        }
        auto &q = lane[slot];
        if (q.first == none) {
            q.first = i;
            active |= 1u << slot;
            if (stream) streams |= 1u << slot;
        } else frames[q.last].links.laneNext = i;
        q.last = i;
        f.links.laneNext = none;
    }

    uint16_t pick(bool tcpOnly) const {
        const auto mask = tcpOnly ? streams : active;
        if (!mask) return none;
        const auto next = mask & (~0u << (tcpOnly ? tcpTurn : turn));
        return lane[__builtin_ctz(next ? next : mask)].first;
    }

    bool pop(uint16_t i, uint16_t next) {
        for (unsigned n = 0; n < lanes; ++n) {
            if (lane[n].first != i) continue;
            // Using a TCP-only opportunity preserves the turn of a
            // datagram that is waiting for the lower in-flight limit.
            regularDue = pick(false) != i;
            if (!regularDue) turn = (n + 1) % lanes;
            if (streams & (1u << n)) tcpTurn = (n + 1) % lanes;
            lane[n].first = next;
            if (next == none) {
                lane[n].last = none;
                active &= ~(1u << n);
                streams &= ~(1u << n);
            }
            return true;
        }
        return false;
    }
};

// The home scheduler and cross-band scheduler are mutually exclusive. Both
// can use laneNext without adding a link to each of the 1,056 frame slots.
struct CrossFlowIndex {
    CrossPeerFlows owner{}, peer{};
    uint8_t primary[6]{}, other[6]{};
    uint16_t through = UINT16_MAX;

    void reset() {
        if (through != UINT16_MAX) *this = {};
    }

    template<class Frame>
    void extend(Frame *frames, uint16_t head, const uint8_t *a, const uint8_t *b) {
        if (through == UINT16_MAX || memcmp(primary, a, 6) || memcmp(other, b, 6)) {
            *this = {};
            memcpy(primary, a, 6);
            memcpy(other, b, 6);
        }
        auto i = through == UINT16_MAX ? head : frames[through].links.next;
        for (; i != UINT16_MAX; i = frames[i].links.next) {
            auto &f = frames[i];
            if (f.lowLatency || (f.bytes[0] & 1) || (i != head && f.heldForChannel)) break;
            const bool second = memcmp(f.bytes, a, 6) != 0;
            if (second && memcmp(f.bytes, b, 6)) break;
            (second ? peer : owner).append(frames, i);
            through = i;
        }
    }

    void remove(uint16_t i, const TxLinks &links) {
        if (through == UINT16_MAX) return;
        if (!owner.pop(i, links.laneNext) && !peer.pop(i, links.laneNext)) reset();
        else if (through == i) through = links.prev;
    }
};

template<unsigned Capacity>
struct TxQueue {
    static_assert(Capacity < UINT16_MAX, "Frame indices must fit in 16 bits");
    enum : uint16_t { none = UINT16_MAX };
    enum : unsigned { quantum = 3072, mediaBurst = 4 };
    struct Fifo {
        uint16_t first = none, last = none;
        unsigned depth = 0;
    };
    struct Peer {
        Fifo ordinary, media;
        unsigned credit = 0, consecutiveMedia = 0;
        bool empty() const { return !ordinary.depth && !media.depth; }
        bool preferMedia() const {
            return media.depth && (!ordinary.depth || consecutiveMedia < mediaBurst);
        }
    };
    struct Pick {
        uint16_t index = none;
        unsigned peer = 0;
        bool media = false;
    };

    Peer peers[2]{};
    // A companion waiting for a peer window must not become a barrier at
    // the head of the ordinary FIFO. Both lists draw from one free list.
    Fifo visitMedia{};
    unsigned turn = 0, count = 0;
    uint16_t head = none, tail = none;
    uint16_t freeHead = none, unused = 0, cursor = none;
    uint16_t prefixEnd = none;
    CrossFlowIndex cross{};

    void clear() { *this = {}; }
    unsigned size() const { return count + visitMedia.depth; }
    void unindex() {
        cross.reset();
        peers[0] = {};
        peers[1] = {};
        turn = 0;
        cursor = head;
        prefixEnd = none;
    }

    // The caller fills the frame under the workloop gate before indexing.
    template<class Frame>
    Frame *append(Frame *frames, bool forVisit = false) {
        if (size() >= Capacity) return nullptr;
        const auto i = freeHead == none ? unused++ : freeHead;
        if (freeHead != none) freeHead = frames[i].links.next;
        if (forVisit) {
            frames[i].links = {none, none, none};
            if (visitMedia.last == none) visitMedia.first = i;
            else frames[visitMedia.last].links.next = i;
            visitMedia.last = i;
            ++visitMedia.depth;
            return frames + i;
        }
        frames[i].links = {tail, none, none};
        if (tail == none) head = i;
        else frames[tail].links.next = i;
        tail = i;
        if (cursor == none) cursor = i;
        ++count;
        return frames + i;
    }

    // Index only the contiguous home-unicast prefix. A multicast, a held
    // visit or a third peer remains a FIFO barrier in both directions.
    template<class Frame>
    void index(Frame *frames, const uint8_t *primary, const uint8_t *secondary) {
        cross.reset();
        prefixEnd = none;
        while (cursor != none) {
            auto &frame = frames[cursor];
            if (frame.heldForChannel || (frame.bytes[0] & 1)) break;
            const bool second = memcmp(frame.bytes, primary, 6) != 0;
            if (second && memcmp(frame.bytes, secondary, 6)) break;
            auto &peer = peers[second];
            auto &lane = frame.lowLatency ? peer.media : peer.ordinary;
            if (lane.last == none) lane.first = cursor;
            else frames[lane.last].links.laneNext = cursor;
            lane.last = cursor;
            ++lane.depth;
            frame.links.laneNext = none;
            cursor = frame.links.next;
        }
    }

    // Cross-band service can borrow a physical window without installing a
    // station. Keep the planner's FIFO intact and only cross a contiguous
    // run of one other unicast destination. Cache the run end so a blocked
    // 1,024-frame backlog is not rescanned on each TX completion.
    template<class Frame>
    uint16_t otherPeer(const Frame *frames) {
        if (head == none || cursor != head || frames[head].lowLatency || (frames[head].bytes[0] & 1))
            return none;
        if (prefixEnd == none) prefixEnd = head;
        for (;;) {
            const auto next = frames[prefixEnd].links.next;
            if (next == none || frames[next].lowLatency || (frames[next].bytes[0] & 1))
                return none;
            if (memcmp(frames[next].bytes, frames[head].bytes, 6)) return next;
            prefixEnd = next;
        }
    }

    template<class Frame>
    void popOrdinary(Frame *frames, uint16_t index) {
        if (index == head) popFront(frames);
        else unlink(frames, index);
    }

    // Byte-based deficit round robin. An idle/blocked station cannot bank
    // credits. A quantum fits the largest Ethernet frame, so two rounds
    // suffice even if both stations have only a residual credit left.
    template<class Frame>
    Pick choose(const Frame *frames, unsigned blocked, unsigned ordinaryBusy = 0) {
        for (unsigned n = 0; n < 4; ++n) {
            auto &p = peers[turn];
            if (!(blocked & (1u << turn)) && !p.empty()) {
                const bool media = p.preferMedia() || (ordinaryBusy & (1u << turn));
                if (media && !p.media.depth) {
                    turn ^= 1;
                    continue;
                }
                const auto i = (media ? p.media : p.ordinary).first;
                if (!p.credit) p.credit = quantum;
                if (frames[i].length <= p.credit) return {i, turn, media};
                p.credit += quantum;
            }
            turn ^= 1;
        }
        return {};
    }

    template<class Frame>
    void consume(Frame *frames, Pick pick, bool sent) {
        auto &p = peers[pick.peer];
        auto &lane = pick.media ? p.media : p.ordinary;
        lane.first = frames[pick.index].links.laneNext;
        if (!--lane.depth) lane.last = none;
        if (sent) {
            p.credit -= frames[pick.index].length;
            if (pick.media && p.ordinary.depth) ++p.consecutiveMedia;
            else p.consecutiveMedia = 0;
        }
        if (p.empty()) {
            p.credit = p.consecutiveMedia = 0;
        }
        if (!p.credit) turn = pick.peer ^ 1;
        unlink(frames, pick.index);
    }

    template<class Frame>
    void popFront(Frame *frames) {
        const bool indexed = head != cursor;
        unlink(frames, head);
        if (indexed) unindex();
        else cursor = head;
    }

    template<class Frame>
    void popVisit(Frame *frames) {
        const auto i = visitMedia.first;
        visitMedia.first = frames[i].links.next;
        if (!--visitMedia.depth) visitMedia.last = none;
        frames[i].links.next = freeHead;
        freeHead = i;
    }

    template<class Frame>
    void detachMedia(Frame *frames) {
        while (visitMedia.depth) popVisit(frames);
        for (auto i = head; i != none;) {
            const auto next = frames[i].links.next;
            if (frames[i].lowLatency) unlink(frames, i);
            i = next;
        }
        unindex();
    }

private:
    template<class Frame>
    void unlink(Frame *frames, uint16_t i) {
        if (prefixEnd == i) prefixEnd = none;
        auto &link = frames[i].links;
        cross.remove(i, link);
        if (link.prev == none) head = link.next;
        else frames[link.prev].links.next = link.next;
        if (link.next == none) tail = link.prev;
        else frames[link.next].links.prev = link.prev;
        link.next = freeHead;
        freeHead = i;
        --count;
    }
};

} // namespace MtkAwdl
