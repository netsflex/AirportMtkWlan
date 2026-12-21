#pragma once
#include <stdint.h>
#include <string.h>

namespace MtkAwdl {

// One backing store preserves arrival order for the radio/visit planner.
// The four auxiliary FIFOs reference the same frames, so changing a station
// never requires copying payloads or merging queues by timestamp.
struct TxLinks {
    uint16_t prev, next, laneNext;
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

    void clear() { *this = {}; }
    unsigned size() const { return count + visitMedia.depth; }
    void unindex() {
        peers[0] = {};
        peers[1] = {};
        turn = 0;
        cursor = head;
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
        auto &link = frames[i].links;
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
