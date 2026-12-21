#pragma once
#include "MtkAwdlPeerCache.hpp"

namespace MtkAwdl {

// The companion binding, traffic registrations and radio schedule change
// independently. Only the AWDL workloop reads or mutates these records.
struct ServicePeers {
    struct Peer {
        uint8_t mac[6]{};
        uint8_t rxChannel = 0;
        uint64_t rxUS = 0;
        uint32_t generation = 0;

        bool matches(const uint8_t *addr) const {
            return generation && !memcmp(mac, addr, 6);
        }
    };
    struct Registration {
        Peer peer;
        uint8_t length = 0;
        char name[128]{};
    };

    Peer binding;
    Registration services[PeerCache::capacity]{};
    unsigned active = 0, overflow = 0;
    uint32_t serial = 0;

    uint32_t nextGeneration() {
        if (!++serial) ++serial;
        return serial;
    }

    const Peer *find(const uint8_t *mac) const {
        if (binding.matches(mac)) return &binding;
        if (active)
            for (const auto &s : services)
                if (s.peer.matches(mac)) return &s.peer;
        return nullptr;
    }

    uint32_t generation(const uint8_t *mac) const {
        const auto *peer = find(mac);
        return peer ? peer->generation : 0;
    }

    // AWDL registrations outlive the companion. Retire only the old
    // binding's generation and delivery evidence.
    bool retireBinding() {
        if (!binding.generation) return false;
        const auto next = nextGeneration();
        for (auto &s : services) {
            if (!s.peer.matches(binding.mac)) continue;
            s.peer.generation = next;
            s.peer.rxUS = 0;
            s.peer.rxChannel = 0;
        }
        binding = {};
        return true;
    }

    // A late disable for the previous peer must not tear down its successor.
    bool bind(const uint8_t *mac, bool enabled) {
        const bool valid = electionAddress(mac);
        if (!enabled) return (!valid || binding.matches(mac)) && retireBinding();
        if (!valid || binding.matches(mac)) return false;
        retireBinding();
        memcpy(binding.mac, mac, 6);
        binding.generation = nextGeneration();
        return true;
    }

    // A remove names one service. Repeated adds are idempotent and a full
    // table never evicts another service or changes the native callback result.
    void traffic(const uint8_t *mac, const char *name, unsigned length, bool enabled) {
        if (!electionAddress(mac) || !length || length > sizeof(services[0].name)) return;
        Registration *empty = nullptr;
        const Peer *existing = nullptr;
        for (auto &s : services) {
            if (!s.length && !empty) empty = &s;
            if (!s.peer.matches(mac)) continue;
            existing = &s.peer;
            if (s.length != length || memcmp(s.name, name, length)) continue;
            if (!enabled) {
                s = {};
                --active;
            }
            return;
        }
        if (!enabled) return;
        if (!empty) { ++overflow; return; }
        if (existing) empty->peer = *existing;
        else {
            memcpy(empty->peer.mac, mac, 6);
            empty->peer.generation = nextGeneration();
        }
        memcpy(empty->name, name, length);
        empty->length = uint8_t(length);
        ++active;
    }

    void noteDelivery(const uint8_t *mac, uint8_t channel, uint64_t now) {
        auto note = [&](Peer &peer) {
            if (peer.matches(mac) && now > peer.rxUS) {
                peer.rxChannel = channel;
                peer.rxUS = now;
            }
        };
        if (binding.matches(mac)) note(binding);
        else if (active)
            for (auto &s : services) note(s.peer);
    }

    void reset() {
        // Keep serial monotonic across sync disable and companion recreation.
        binding = {};
        memset(services, 0, sizeof(services));
        active = 0;
    }

    void clearEvidence() {
        binding.rxUS = 0;
        if (active)
            for (auto &s : services) s.peer.rxUS = 0;
    }
};
}
