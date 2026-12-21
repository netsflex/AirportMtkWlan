"""Verify station addressing and teardown with two peers sharing an AWDL BSS."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
body = r"""
#include <cassert>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>

#define __packed __attribute__((packed))
#define __aligned(x) __attribute__((aligned(x)))
#define IEEE80211_ADDR_LEN 6
#define IEEE80211_NWID_LEN 32
#undef htole16
#undef htole32
#define htole16(x) (uint16_t(x))
#define htole32(x) (uint32_t(x))
#define GENMASK(high, low) ((UINT32_MAX >> (31 - (high))) & (UINT32_MAX << (low)))
#include "if_mwxreg.h"
#include "MtkMwxAwdlPeer.hpp"

using namespace MwxAwdlPeer;

constexpr uint8_t first[] = {2, 1, 2, 3, 4, 5};
constexpr uint8_t second[] = {6, 5, 4, 3, 2, 1};
constexpr uint8_t third[] = {2, 3, 4, 5, 6, 7};
constexpr ChannelWidth wide{CMD_CBW_80MHZ, 155};

static void checkIndices() {
    static_assert(wcid == 14 && secondWcid == 13 && bmcWcid == 18, "WTBL allocation");
    for (unsigned i = 0; i < 65536; ++i) {
        assert(infraNodeWcid(i) == 1 + i % 13);
        const auto n = infraNodeWcid(i, true);
        assert(n == 1 + i % 12 && !slotConflict(0, 0, MWX_WTBL_RESERVED, n, true));
    }
    assert(!slotConflict(0, 0, MWX_WTBL_RESERVED, secondWcid));
    for (auto index : {wcid, secondWcid, bmcWcid}) {
        assert(slotConflict(0, 0, index, 1, true));
        assert(slotConflict(0, 0, MWX_WTBL_RESERVED, index, true));
    }
}

static void checkWire(uint16_t index, const uint8_t *mac, unsigned aid) {
    const auto cfg = defaultStationConfig();
    for (auto update : {StationUpdate::Create, StationUpdate::Associate, StationUpdate::Remove}) {
        uint8_t bytes[staRequestMax];
        const auto length = buildStationRequest(bytes, mac, 149, true, update, wide, cfg, nullptr, index);
        sta_req_hdr header;
        sta_rec_basic basic;
        memcpy(&header, bytes, sizeof(header));
        memcpy(&basic, bytes + sizeof(header), sizeof(basic));
        assert(header.bss_idx == 1 && header.muar_idx == 1);
        assert(header.wlan_idx_lo == index && !header.wlan_idx_hi);
        assert(basic.aid == (update == StationUpdate::Remove ? 0 : aid));
        assert(!memcmp(basic.peer_addr, mac, 6));
        if (update == StationUpdate::Associate) continue;
        // Walk to the nested WTBL command rather than assuming a fixed PHY profile.
        size_t pos = sizeof(header);
        for (unsigned i = 1; i < header.tlv_num; ++i) {
            assert(pos + 4 <= length);
            pos += bytes[pos + 2] | (unsigned(bytes[pos + 3]) << 8);
        }
        sta_rec_wtbl w;
        assert(pos + sizeof(w) <= length);
        memcpy(&w, bytes + pos, sizeof(w));
        assert(w.tag == STA_REC_WTBL && pos + w.len == length);
        assert(w.wlan_idx_lo == index && !w.wlan_idx_hi && w.operation == WTBL_RESET_AND_SET);
    }
    for (uint8_t tid : {0, 7}) {
        for (bool rx : {false, true}) {
            for (bool enable : {false, true}) {
                auto w = makeWtblBa(33, 64, enable, tid, rx ? mac : nullptr, index);
                auto s = makeStaBa(33, 64, enable, tid, rx, false, index);
                assert(w.header.wlan_idx_lo == index && w.wtbl.wlan_idx_lo == index);
                assert(s.header.wlan_idx_lo == index && s.header.bss_idx == 1);
                assert(s.ba.tid == tid && w.ba.tid == tid);
                assert(s.ba.ba_en == (enable ? 1u << tid : 0));
                if (rx) assert(!memcmp(w.ba.peer_addr, mac, 6) && w.ba.rst_ba_tid == tid);
            }
        }
    }
    assert(makeRaFixedRequest(149, true, wide, 1, index).header.wlan_idx_lo == index);
}

struct Radio {
    bool bss = false;
    unsigned updates = 0, stations = 0;
};

struct Firmware {
    Radio &radio;
    bool present = false, allowed = true, cancelCreate = false;
    uint32_t createError = 0, removeError = 0, assocError = 0;
    unsigned cleared = 0;

    bool canInstall(uint8_t ch) { return allowed && ch == 149; }
    uint32_t bss(const uint8_t *, uint8_t ch, bool enable) {
        assert(ch == 149 && !radio.stations && radio.bss != enable);
        radio.bss = enable;
        ++radio.updates;
        return 0;
    }
    uint32_t rlm(uint8_t, ChannelWidth) {
        assert(radio.bss && !radio.stations);
        ++radio.updates;
        return 0;
    }
    uint32_t station(const uint8_t *, uint8_t ch, StationUpdate update, ChannelWidth = {}) {
        assert(radio.bss && ch == 149);
        if (update == StationUpdate::Create) {
            assert(!present);
            present = true;
            ++radio.stations;
            if (cancelCreate) allowed = false;
            return createError;
        }
        assert(present);
        if (update == StationUpdate::Associate) {
            assert(allowed);
            return assocError;
        }
        if (removeError) return removeError;
        present = false;
        --radio.stations;
        return 0;
    }
    uint32_t drain(uint32_t &pending) { return pending ? ETIMEDOUT : 0; }
    void finishRxBa(uint8_t, uint8_t) {}
    uint32_t clearBa(TxBa &ba) {
        assert(present && !ba.active());
        ba.firmwareMayExist = false;
        ++cleared;
        return 0;
    }
    uint32_t clearRxBa(RxBa &ba, const uint8_t *) {
        assert(present && !ba.active);
        ba.firmwareMayExist = false;
        ++cleared;
        return 0;
    }
};

static void checkLifecycle() {
    Radio radio;
    Firmware a{radio}, b{radio};
    Slot primary{}, other{};
    assert(!primary.replace(a, first, 149, wide) && primary.active);
    primary.rxBa[7].active = primary.rxBa[7].firmwareMayExist = true;
    assert(!other.replaceStation(b, second, 149, wide));
    assert(other.active && !other.bssMayExist && primary.bssMayExist);
    assert(radio.stations == 2 && radio.updates == 2);
    const auto old = other.generation;
    other.ba.firmwareMayExist = other.llw.tx.firmwareMayExist = true;
    other.rxBa[7].active = other.rxBa[7].firmwareMayExist = true;
    other.inFlight = 1;
    assert(other.replaceStation(b, third, 149, wide).code == ETIMEDOUT);
    assert(!other.active && other.staMayExist && other.generation == old && !b.cleared);
    other.inFlight = 0;
    b.removeError = ETIMEDOUT;
    assert(other.replaceStation(b, third, 149, wide).step == FailStep::StaRemove);
    assert(other.staMayExist && other.generation == old && b.cleared == 3);
    assert(primary.rxBa[7].active && !a.cleared);
    b.removeError = 0;
    assert(!other.replaceStation(b, third, 149, wide));
    assert(other.matches(third, 149) && other.generation != old && b.cleared == 3);

    assert(primary.replaceStation(a, second, 149, {CMD_CBW_20MHZ, 149}).step == FailStep::GuardConflict);
    assert(primary.matches(first, 149) && primary.rxBa[7].active);
    assert(!primary.removeStation(a));
    assert(primary.bssMayExist && primary.channel == 149 && other.active && a.cleared == 1);
    assert(!primary.replaceStation(a, second, 149, wide));
    assert(primary.matches(second, 149) && other.matches(third, 149));
    assert(!other.removeStation(b) && !other.channel && primary.active && radio.updates == 2);

    // The MCU may apply a command even if the host misses its completion.
    b.createError = ETIMEDOUT;
    assert(other.replaceStation(b, first, 149, wide).step == FailStep::StaAdd);
    assert(!other.active && other.staMayExist && !other.removeStation(b));
    b.createError = 0;
    b.assocError = EIO;
    assert(other.replaceStation(b, first, 149, wide).step == FailStep::StaAssociate);
    assert(!other.active && other.staMayExist && !other.removeStation(b));
    b.assocError = 0;
    b.cancelCreate = true;
    assert(!other.replaceStation(b, first, 149, wide));
    assert(!other.active && other.staMayExist && !other.removeStation(b));
    assert(primary.active && radio.stations == 1 && radio.updates == 2);
    assert(!primary.remove(a) && !radio.bss && !radio.stations && radio.updates == 3);
}

int main() {
    checkIndices();
    checkWire(wcid, first, 1);
    checkWire(secondWcid, second, 2);
    checkLifecycle();
}
"""

with tempfile.TemporaryDirectory(prefix="mtk-dual-wcid-") as path:
    source = Path(path, "dual.cpp")
    exe = Path(path, "dual")
    source.write_text(body)
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-Wno-missing-field-initializers", "-fsanitize=address,undefined",
                    "-I", str(root / "include"), "-I", str(root / "SimpleMtkWlan/hal_mwx"),
                    str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
