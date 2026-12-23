#include <HAL/Awdl/AWDLTxQueue.hpp>
#include <algorithm>
#include <cassert>
#include <random>
#include <vector>

namespace {
constexpr uint8_t mac[][6] = {
    {2, 0, 0, 0, 0, 1}, {2, 0, 0, 0, 0, 2}, {2, 0, 0, 0, 0, 3}, {0x33, 0x33, 0, 0, 0, 1}
};

struct Frame {
    MtkAwdl::TxLinks links;
    uint8_t bytes[74], heldForChannel;
    uint16_t length;
    bool lowLatency;
    unsigned id;
};

template<unsigned N>
struct Fixture {
    using Queue = MtkAwdl::TxQueue<N>;
    Queue q;
    Frame frames[N]{};
    unsigned serial = 0;

    uint16_t add(unsigned dest, unsigned length = 120, bool media = false, uint8_t hold = 0) {
        auto *f = q.append(frames);
        assert(f && f >= frames && f < frames + N);
        memcpy(f->bytes, mac[dest], 6);
        f->heldForChannel = hold;
        f->length = length;
        f->lowLatency = media;
        f->id = ++serial;
        return uint16_t(f - frames);
    }

    void index() { q.index(frames, mac[0], mac[1]); }
};

void capacityAndDetach() {
    Fixture<1024> f;
    auto &q = f.q;
    for (unsigned i = 0; i < 1024; ++i) f.add(i % 2, 1500);
    assert(!q.append(f.frames));
    f.index();
    auto p = q.choose(f.frames, 1);
    assert(p.index == 1 && p.peer == 1);
    q.consume(f.frames, p, true);
    assert(f.add(1, 120, true) == 1);
    assert(q.head == 0 && q.tail == 1 && !q.append(f.frames));
    f.index();
    q.detachMedia(f.frames);
    assert(q.count == 1023 && q.tail == 1023);
    for (unsigned i = 0; i < 1024; ++i) {
        if (i == 1) continue;
        assert(q.head == i && f.frames[q.head].id == i + 1);
        q.popFront(f.frames);
    }
    assert(!q.count && q.head == q.none && q.tail == q.none);
    for (unsigned i = 0; i < 1024; ++i) f.add(i % 2, 80, true);
    f.index();
    q.detachMedia(f.frames);
    assert(!q.count && q.cursor == q.none && q.peers[0].empty() && q.peers[1].empty());
    f.add(1);
    f.index();
    assert(q.choose(f.frames, 0).peer == 1);
}

void crossBandPrefix() {
    Fixture<1024> f;
    auto &q = f.q;
    for (unsigned i = 0; i < 1023; ++i) f.add(0, 1500);
    assert(q.otherPeer(f.frames) == q.none);
    const auto tail = f.add(1);
    for (unsigned i = 0; i < 1022; ++i) {
        assert(q.otherPeer(f.frames) == tail);
        q.popFront(f.frames);
    }
    q.popOrdinary(f.frames, tail);
    assert(q.head == q.tail && q.cursor == q.head && q.otherPeer(f.frames) == q.none);
    assert(f.add(1) == tail && q.otherPeer(f.frames) == tail);
    const auto second = f.add(1);
    const auto third = f.add(2);
    q.popOrdinary(f.frames, tail);
    assert(q.otherPeer(f.frames) == second);
    q.popFront(f.frames);
    assert(q.head == second && q.otherPeer(f.frames) == third);
    f.index();
    assert(q.otherPeer(f.frames) == q.none);
    for (bool media : {false,true}) {
        q.clear();
        f.add(0);
        f.add(media ? 1 : 3, 120, media);
        f.add(1);
        assert(q.otherPeer(f.frames) == q.none);
    }
}

void crossBandFlows() {
    Fixture<64> f;
    auto &q = f.q;
    auto add = [&](unsigned peer, unsigned port, bool tcp = true, unsigned addr = 0) {
        const auto i = f.add(peer, 74);
        auto *p = f.frames[i].bytes;
        p[20] = tcp ? 6 : 17;
        p[37] = addr;
        p[57] = port;
        return i;
    };
    auto extend = [&] { q.cross.extend(f.frames, q.head, mac[0], mac[1]); };
    const auto a = add(0, 1);
    const auto udp = add(1, 1, false);
    const auto b = add(0, 1);
    const auto first = add(1, 1);
    const auto second = add(1, 1);
    const auto other = add(1, 1, true, 1);
    const auto control = add(0, 2);
    extend();
    assert(q.cross.peer.pick(false) == udp && q.cross.peer.pick(true) == first);
    q.popOrdinary(f.frames, first);
    assert(q.cross.peer.pick(false) == udp && q.cross.peer.pick(true) == other);
    q.popOrdinary(f.frames, other);
    assert(q.cross.peer.pick(true) == second);
    q.popFront(f.frames);
    assert(q.cross.owner.pick(false) == control);
    q.popOrdinary(f.frames, control);
    assert(q.cross.owner.pick(false) == b && q.head == udp && a != b);
    const auto reused = add(1, 2);
    assert(reused == control);
    extend();
    assert(q.cross.peer.pick(false) == udp);
    q.popFront(f.frames);
    assert(q.cross.peer.pick(false) == second);
    q.cross.extend(f.frames, q.head, mac[1], mac[0]);
    assert(q.cross.peer.pick(true) == b && q.cross.owner.pick(false) == second);
    f.index();
    assert(q.cross.through == q.none && q.peers[0].ordinary.first == b &&
           q.peers[1].ordinary.first == second && f.frames[second].links.laneNext == reused);

    // A slot freed after overflow cannot let newer packets pass a flow
    // which is still waiting in the fallback FIFO.
    q.clear();
    for (unsigned i = 0; i < 8; ++i) add(1, i);
    const auto old = add(1, 8);
    const auto ninth = add(1, 9);
    extend();
    q.popFront(f.frames);
    const auto next = add(1, 9);
    extend();
    while (q.head != old) q.popFront(f.frames);
    assert(q.cross.peer.pick(true) == old && f.frames[ninth].links.laneNext == next);
    q.popFront(f.frames);
    assert(q.cross.peer.pick(true) == ninth);

    for (unsigned barrier = 0; barrier < 4; ++barrier) {
        q.clear();
        add(0, 1);
        const auto before = add(1, 2, false);
        f.add(barrier < 2 ? barrier + 2 : 0, 74, barrier == 2, barrier == 3 ? 44 : 0);
        add(1, 2);
        extend();
        assert(q.cross.through == before && q.cross.peer.pick(true) == q.none);
        q.detachMedia(f.frames);
        assert(q.cross.through == q.none);
    }
}

void barriersAndRebind() {
    for (unsigned dest : {0u, 2u, 3u}) {
        Fixture<8> f;
        auto &q = f.q;
        auto first = f.add(0);
        auto barrier = f.add(dest, 120, false, dest == 0 ? 44 : 0);
        f.index();
        auto after = f.add(1, 120, true);
        f.index();
        assert(q.choose(f.frames, 1).index == q.none);
        auto p = q.choose(f.frames, 0);
        assert(p.index == first);
        q.consume(f.frames, p, true);
        assert(q.head == barrier && q.cursor == barrier);
        assert(q.choose(f.frames, 0).index == q.none);
        q.popFront(f.frames);
        f.index();
        assert(q.choose(f.frames, 0).index == after);
    }

    Fixture<8> f;
    auto &q = f.q;
    f.add(0);
    auto second = f.add(1);
    auto third = f.add(2);
    f.index();
    q.consume(f.frames, q.choose(f.frames, 0), true);
    assert(q.cursor == third);
    q.unindex();
    q.index(f.frames, mac[2], mac[1]);
    assert(q.cursor == q.none && q.head == second);
    auto p = q.choose(f.frames, 0);
    assert(p.index == third && p.peer == 0);
    q.consume(f.frames, p, true);
    q.unindex();
    q.index(f.frames, mac[1], mac[0]);
    assert(q.choose(f.frames, 0).index == second && q.peers[1].empty());
}

void byteFairness() {
    Fixture<8> f;
    auto &q = f.q;
    // Keep both stations backlogged so neither receives an idle credit reset.
    constexpr unsigned size[] = {120, 1498};
    unsigned bytes[2]{}, packets[2]{};
    for (unsigned i = 0; i < 4; ++i) f.add(i % 2, size[i % 2]);
    for (unsigned i = 0; i < 40000; ++i) {
        f.index();
        auto p = q.choose(f.frames, 0);
        assert(p.index != q.none && p.peer < 2);
        bytes[p.peer] += f.frames[p.index].length;
        ++packets[p.peer];
        q.consume(f.frames, p, true);
        f.add(p.peer, size[p.peer]);
        const auto diff = std::max(bytes[0], bytes[1]) - std::min(bytes[0], bytes[1]);
        assert(diff <= q.quantum + size[1]);
    }
    assert(packets[0] > 10 * packets[1]);
}

void busyAndMedia() {
    Fixture<16> f;
    auto &q = f.q;
    const auto a = f.add(0, 120, true);
    f.add(0);
    const auto b = f.add(1);
    f.index();
    auto busy = q.choose(f.frames, 0);
    assert(busy.index == a);
    const auto credit = q.peers[0].credit;
    for (unsigned i = 0; i < 100; ++i) {
        assert(q.choose(f.frames, 3).index == q.none);
        assert(q.choose(f.frames, 0).index == a);
    }
    auto alternate = q.choose(f.frames, 1);
    assert(alternate.index == b);
    q.consume(f.frames, alternate, true);
    assert(q.count == 2 && q.peers[0].credit == credit && !q.peers[0].consecutiveMedia);
    assert(q.choose(f.frames, 0).index == a);
    q.consume(f.frames, busy, false);
    assert(q.peers[0].credit == credit && !q.peers[0].consecutiveMedia);

    f.add(0, 320, true);
    f.add(0, 320, true);
    unsigned run = 0, ordinary = 0;
    for (unsigned i = 0; i < 2000; ++i) {
        f.index();
        auto p = q.choose(f.frames, 0);
        assert(p.index != q.none && p.peer == 0);
        assert(p.media == (run < q.mediaBurst));
        if (p.media) ++run;
        else { run = 0; ++ordinary; }
        q.consume(f.frames, p, true);
        f.add(0, p.media ? 320 : 1500, p.media);
    }
    assert(ordinary == 2000 / (q.mediaBurst + 1));
}

void randomized() {
    constexpr unsigned cap = 37;
    Fixture<cap> f;
    auto &q = f.q;
    struct Entry { uint16_t index; unsigned id, dest; bool media, held; };
    std::vector<Entry> order;
    std::mt19937 rng(0x7922);
    unsigned station[2] = {0, 1};
    for (unsigned step = 0; step < 50000; ++step) {
        unsigned action = rng() % 100;
        if (action < 54 && order.size() < cap) {
            unsigned dest = rng() % 5 ? station[rng() % 2] : rng() % 4;
            bool media = rng() % 5 == 0, held = rng() % 17 == 0;
            auto i = f.add(dest, 54 + rng() % 1445, media, held ? 149 : 0);
            order.push_back({i, f.serial, dest, media, held});
        } else if (action < 88 && !order.empty()) {
            q.index(f.frames, mac[station[0]], mac[station[1]]);
            const unsigned blocked = rng() % 4;
            auto p = q.choose(f.frames, blocked);
            if (p.index != q.none) {
                assert(p.peer < 2 && !(blocked & (1u << p.peer)));
                auto it = std::find_if(order.begin(), order.end(), [&](const Entry &e) {
                    return e.dest == station[p.peer] && e.media == p.media;
                });
                assert(it != order.end() && it->index == p.index);
                assert(q.cursor == q.none || it->id < f.frames[q.cursor].id);
                if (rng() % 8) {
                    q.consume(f.frames, p, rng() % 7 != 0);
                    order.erase(it);
                }
            } else if (q.head == q.cursor) {
                q.popFront(f.frames);
                order.erase(order.begin());
            } else {
                for (unsigned i = 0; i < 2; ++i)
                    assert((blocked & (1u << i)) || q.peers[i].empty());
            }
        } else if (action < 93) {
            q.detachMedia(f.frames);
            order.erase(std::remove_if(order.begin(), order.end(),
                [](const Entry &e) { return e.media; }), order.end());
        } else if (action < 99) {
            q.unindex();
            station[0] = rng() % 3;
            station[1] = (station[0] + 1 + rng() % 2) % 3;
        } else {
            q.clear();
            order.clear();
        }

        q.index(f.frames, mac[station[0]], mac[station[1]]);
        assert(q.count == order.size() && q.unused <= cap);
        bool seen[cap]{}, prefix = true;
        uint16_t prev = q.none, cursor = q.none, next = q.head;
        Fixture<cap>::Queue::Fifo lane[2][2]{};
        for (unsigned i = 0; i < 2; ++i) {
            lane[i][0] = q.peers[i].ordinary;
            lane[i][1] = q.peers[i].media;
        }
        for (const auto &e : order) {
            assert(next == e.index && next < q.unused && !seen[next]);
            seen[next] = true;
            const auto &frame = f.frames[next];
            assert(frame.id == e.id && frame.links.prev == prev);
            assert(frame.lowLatency == e.media && !memcmp(frame.bytes, mac[e.dest], 6));
            if (prefix && (e.held || (e.dest != station[0] && e.dest != station[1]))) {
                prefix = false;
                cursor = next;
            }
            if (prefix) {
                auto &fifo = lane[e.dest != station[0]][e.media];
                assert(fifo.first == next && fifo.depth);
                fifo.first = frame.links.laneNext;
                if (!--fifo.depth) {
                    assert(fifo.last == next);
                    fifo.last = q.none;
                }
            }
            prev = next;
            next = frame.links.next;
        }
        assert(prev == q.tail && next == q.none && q.cursor == cursor);
        for (const auto &pair : lane)
            for (const auto &fifo : pair)
                assert(!fifo.depth && fifo.first == q.none && fifo.last == q.none);
        for (auto i = q.freeHead; i != q.none; i = f.frames[i].links.next) {
            assert(i < q.unused && !seen[i]);
            seen[i] = true;
        }
        for (unsigned i = 0; i < q.unused; ++i) assert(seen[i]);
    }
}
}

int main() {
    crossBandPrefix();
    crossBandFlows();
    capacityAndDetach();
    barriersAndRebind();
    byteFairness();
    busyAndMedia();
    randomized();
}
