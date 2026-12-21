"""Verify that LLW acknowledges delivery only when Skywalk takes ownership."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / "AirportMtkWlan/MtkLLWInterface.cpp").read_text()
start = source.index("bool MtkLLWInterface::receive(")
receive = source[start:source.index("\n}\n", start) + 3]
body = r"""
#include <cassert>
#include <initializer_list>
#include <HAL/Awdl/AWDLDataFrame.hpp>

constexpr int kIOReturnSuccess = 0;
enum Failure { None, OffGate, Allocation, NullPacket, Prepare, Copy, Enqueue };
struct ItlSkywalkPacketView {
    uint8_t bytes[2048]{};
    Failure failure;
    int prepareWithQueue(void *, unsigned, unsigned) { return failure == Prepare; }
    unsigned getPacketBufferCount() { return 1; }
    int setDataLength(unsigned n) { assert(n == 62); return 0; }
    uint8_t *getDataVirtualAddress() { return bytes; }
};
struct ItlSkywalkPoolView {
    ItlSkywalkPacketView packet{};
    unsigned allocations = 0, releases = 0, attempts = 0;
    bool consumed = false;
    int allocatePacket(unsigned, ItlSkywalkPacketView **out, unsigned) {
        ++allocations;
        if (packet.failure != Allocation && packet.failure != NullPacket) *out = &packet;
        return packet.failure == Allocation;
    }
    void deallocatePacket(ItlSkywalkPacketView *p) {
        assert(p == &packet && !consumed && !releases);
        ++releases;
    }
};
int itlPacketSetHeadroom(ItlSkywalkPacketView *, unsigned) { return 0; }
int itlPacketSetLinkHeaderLength(ItlSkywalkPacketView *, unsigned) { return 0; }
unsigned itlPacketGetDataOffset(ItlSkywalkPacketView *) { return 0; }
int itlRxEnqueue(void *queue, ItlSkywalkPacketView *const *p, unsigned n, unsigned) {
    auto *pool = static_cast<ItlSkywalkPoolView *>(queue);
    assert(pool && n == 1 && *p == &pool->packet && !pool->releases);
    ++pool->attempts;
    pool->consumed = pool->packet.failure != Enqueue;
    return pool->consumed ? 0 : 1;
}
struct MtkAWDLInterface { static uint64_t clockUS() { return 123; } };
struct MtkLLWInterface {
    ItlSkywalkPoolView storage{}, *pool = &storage;
    void *queues[2] = {nullptr, pool};
    MtkLLWInterface *loop = this;
    bool parent = true, registered = true;
    bool inGate() const { return storage.packet.failure != OffGate; }
    uint32_t rx = 0, rxDrop = 0, dropped = 0;
    void count(uint32_t &counter, const char *) { ++counter; }
    bool receive(const ItlAWDL::DataFrameView &, uint64_t *);
};

// RECEIVE

int main() {
    for (auto fail : {None, OffGate, Allocation, NullPacket, Prepare, Copy, Enqueue})
    for (bool sample : {false, true}) {
        MtkLLWInterface llw;
        auto &pool = llw.storage;
        pool.packet.failure = fail;
        uint8_t src[6] = {2}, dst[6] = {4}, ip[48] = {0x60, 0, 0, 0, 0, 8, 17};
        if (fail == Copy) ip[5] = 9;
        ItlAWDL::DataFrameView view{{ip, sizeof(ip), 0}, src, dst, 7};
        uint64_t stamp = 0;
        bool delivered = llw.receive(view, sample ? &stamp : nullptr);
        assert(delivered == (fail == None) && delivered == pool.consumed);
        assert(stamp == (sample && delivered ? 123u : 0u));
        assert(pool.allocations == (fail != OffGate));
        assert(pool.releases == (fail == Prepare || fail == Copy || fail == Enqueue));
        assert(pool.attempts == (fail == None || fail == Enqueue));
        assert(llw.rx == delivered && llw.rxDrop == (!delivered && fail != OffGate));
        assert(llw.dropped == llw.rxDrop);
    }
}
"""
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "enqueue"
    subprocess.run(["clang++", "-std=c++14", "-Werror", "-Wall", "-Wextra",
                    "-fsanitize=address,undefined", "-I", root / "include",
                    "-x", "c++", "-", "-o", exe], input=body.replace("// RECEIVE", receive),
                   text=True, check=True)
    subprocess.run([exe], check=True)
