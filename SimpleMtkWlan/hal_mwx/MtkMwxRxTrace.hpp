#pragma once

// Both the observer and the RX parser must locate the same 802.11 header.
static inline unsigned mwx_rx_descriptor_words(uint32_t rxd1)
{
    return 6 + (rxd1 & MT_RXD1_NORMAL_GROUP_4 ? 4 : 0) +
        (rxd1 & MT_RXD1_NORMAL_GROUP_1 ? 4 : 0) + (rxd1 & MT_RXD1_NORMAL_GROUP_2 ? 2 : 0) +
        (rxd1 & MT_RXD1_NORMAL_GROUP_3 ? (rxd1 & MT_RXD1_NORMAL_GROUP_5 ? 20 : 2) : 0);
}

#if defined(MTK_AWDL_HAL)
// One observation per readable TID 7 descriptor from the registered sender.
// A split MPDU can have several descriptors but only one reorder submission.
struct MwxLLWIngress {
    enum Route : uint8_t { FillError, Foreign, Other, Split, Bypass, Primary, Secondary, Routes };
    enum Flag : uint8_t { Retry = 1, Ampdu = 2, NoAck = 4, Fragment = 8, BadFcs = 16,
                          NotLocal = 32, OtherBss = 64, AmsduError = 128 };
    struct Event {
        uint64_t timeUS;
        uint32_t binding;
        uint16_t sn, rxWcid;
        uint8_t channel, phase, flags, format, route, tid, reserved[2];
    };
    static constexpr unsigned capacity = 1024;
    struct Snapshot {
        uint64_t timeUS, serial;
        uint32_t version, counts[Routes];
        Event ring[capacity];
    } data;
    static_assert(sizeof(Event) == 24 && sizeof(Snapshot) == 48 + capacity * 24,
                  "RX trace must have a fixed layout");
    uint64_t published;

    // Run before fill_rx can strip the descriptor or reject the packet.
    // Header-translated and truncated frames cannot identify the sender safely.
    static bool inspect(Event &e, const uint8_t *bytes, size_t length, const uint8_t *sender,
                        const uint8_t *local) {
        if (length < 24) return false;
        uint32_t words[5];
        memcpy(words, bytes, sizeof(words));
        const auto d1 = le32toh(words[1]), d2 = le32toh(words[2]), d3 = le32toh(words[3]);
        if (d2 & MT_RXD2_NORMAL_HDR_TRANS) return false;
        const unsigned offset = mwx_rx_descriptor_words(d1) * 4 +
            2 * ((d2 & MT_RXD2_NORMAL_HDR_OFFSET_MASK) >> MT_RXD2_NORMAL_HDR_OFFSET_SHIFT);
        if (length < offset + 26) return false;
        const auto *f = bytes + offset;
        if (f[0] != 0x88 || (f[1] & 3) || (f[24] & 15) != 7 || memcmp(f + 10, sender, 6)) return false;
        e.sn = ItlAWDL::read16(f + 22) >> 4;
        e.rxWcid = d1 & MT_RXD1_NORMAL_WLAN_IDX_MASK;
        e.channel = (d3 & MT_RXD3_NORMAL_CH_NUM_MASK) >> MT_RXD3_NORMAL_CH_NUM_SHIFT;
        e.format = le32toh(words[4]) & MT_RXD4_NORMAL_PAYLOAD_FORMAT;
        e.tid = (d2 & MT_RXD2_NORMAL_TID) >> 16;
        e.flags = ((f[1] & 8) ? Retry : 0) | ((d2 & MT_RXD2_NORMAL_NON_AMPDU) ? 0 : Ampdu) |
            ((f[24] & 0x60) == 0x20 ? NoAck : 0) | (((f[1] & 4) || (f[22] & 15)) ? Fragment : 0) |
            ((d1 & MT_RXD1_NORMAL_FCS_ERR) ? BadFcs : 0) | (memcmp(f + 4, local, 6) ? NotLocal : 0) |
            (memcmp(f + 16, MtkAwdl::awdlBssid, 6) ? OtherBss : 0) |
            ((d2 & MT_RXD2_NORMAL_AMSDU_ERR) ? AmsduError : 0);
        return true;
    }

    struct Probe {
        MwxLLWIngress *owner = nullptr;
        const MtkAwdl::RxBaTrace::Station *station = nullptr;
        uint32_t before[2];
        Event event{};
        void begin(MwxLLWIngress &trace, const MtkAwdl::RxBaTrace &ba, uint64_t time,
                   uint32_t binding, uint8_t phase) {
            owner = &trace;
            station = ba.data.station;
            for (unsigned i = 0; i < 2; ++i) before[i] = station[i].received;
            event.timeUS = time;
            event.binding = binding;
            event.phase = phase;
        }
        // No mbuf access here. The selected receiver may already have freed it.
        ~Probe() {
            if (!owner) return;
            if (station[0].received != before[0]) event.route = Primary;
            else if (station[1].received != before[1]) event.route = Secondary;
            auto &s = owner->data;
            ++s.counts[event.route];
            s.ring[s.serial++ % capacity] = event;
        }
    };
};
#endif
