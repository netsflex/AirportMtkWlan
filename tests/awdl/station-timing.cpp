#include <cassert>
#include <HAL/Awdl/AWDLStationTiming.hpp>

using namespace ItlAWDL;
using Update = PeerSchedule::Update;
constexpr uint8_t first[6] = {2, 1, 2, 3, 4, 5};
constexpr uint8_t second[6] = {2, 1, 2, 3, 4, 6};
constexpr uint8_t home = 149;
constexpr uint64_t epoch = 100000;
constexpr uint64_t period = 64 * 1024;

static PeerSyncInfo sequence(unsigned away) {
    PeerSyncInfo sync{};
    sync.awPeriodTU = 16;
    sync.downCounterTU = 64;
    memset(sync.channels, home, sizeof(sync.channels));
    sync.channels[away] = 6;
    return sync;
}

static void warm(StationTiming &station, const uint8_t *peer, unsigned away) {
    assert(station.bind(peer, home, 1));
    assert(station.schedule.assumeZero);
    auto sync = sequence(away);
    assert(station.note(peer, sync, epoch, home));
    for (unsigned tu = 2; tu < 10; ++tu) {
        sync.downCounterTU = uint16_t(64 - tu);
        assert(station.note(peer, sync, epoch + tu * 1024, home));
    }
    assert(station.evidence.reliable() && station.evidence.matches() == 8);
}

static void independentPauses() {
    StationTiming a, b;
    warm(a, first, 8);
    warm(b, second, 9);
    auto step = [](StationTiming &station, uint64_t now) {
        auto decision = evaluateHomeDataPause(station.schedule, station.evidence.reliable(),
                                              true, true, now, 1200, 600);
        return station.pause.step(decision.pause, now, decision.limitUS);
    };
    const uint64_t now = epoch + 8 * period + 4096;
    assert(step(a, now) == 1 && step(b, now) == 0);
    assert(step(a, now + period) == -1 && step(b, now + period) == 1);
    assert(!a.pause.forcedResumes && !a.pause.paused && b.pause.paused);

    a.probe.lastTxUS = b.probe.lastTxUS = now + period;
    assert(!a.noteRx(second, now + period + 1, home));
    assert(!a.noteRx(first, now + period + 1, 44));
    assert(b.noteRx(second, now + period + 1, home));
    assert(!b.noteRx(second, now + period, home));
    assert(!a.probe.canRefill(now + period + 2));
    assert(b.probe.canRefill(now + period + 2));
}

static void stationReuse() {
    StationTiming station;
    warm(station, first, 8);
    assert(station.pause.step(true, epoch + 8 * period) == 1);
    station.probe.lastTxUS = epoch + 8 * period;
    assert(!station.bind(first, home, 1));
    assert(!station.note(second, sequence(4), epoch + 9 * period, home));
    assert(!station.note(first, sequence(4), epoch + 9 * period, 44));
    assert(!station.note(first, sequence(4), station.schedule.heardUS, home));
    assert(!station.note(first, sequence(4), epoch, home));
    assert(station.evidence.reliable() && station.pause.paused && station.schedule.channels[8] == 6);
    assert(station.bind(station.mac, home, 2));
    assert(station.matches(first, home) && station.generation == 2);
    assert(!station.schedule.valid && station.schedule.assumeZero && !station.evidence.samples);
    assert(!station.pause.paused && !station.probe.lastRxUS && !station.probe.lastTxUS);
    assert(station.note(first, sequence(4), epoch, home));
    assert(station.bind(second, home, 2) && !station.schedule.valid);
    assert(!station.noteRx(first, epoch, home));
    assert(station.note(second, sequence(4), epoch, home));
    assert(station.bind(second, 44, 2) && !station.schedule.valid);
    assert(!station.noteRx(second, epoch, home));
    station.reset();
    assert(!station.matches(second, 44) && !station.generation);
    constexpr uint8_t zero[6]{}, group[6] = {1};
    assert(!station.bind(nullptr, home) && !station.bind(first, 0));
    assert(!station.bind(zero, home) && !station.bind(group, home));
    assert(!station.note(first, sequence(4), epoch, home));
}

static void sequenceChanges() {
    StationTiming station;
    warm(station, first, 8);
    const uint64_t away = epoch + 8 * period;
    const uint64_t start = away - 6000;
    const auto oldLimit = station.schedule.pauseLimitDataUS(start, 6000, 4000);
    assert(station.pause.step(true, start, oldLimit) == 1);
    auto sync = sequence(8);
    sync.channels[9] = 6;
    sync.awCounter = 31;
    sync.downCounterTU = 4;
    bool preserved = false;
    auto apply = [&](uint64_t time) {
        return StationTiming::update(station.schedule, station.evidence, station.pause,
                                     sync, time, home, true, 4000, &preserved);
    };
    assert(apply(away - 4096) == Update::Sequence && preserved);
    assert(station.evidence.reliable() && station.pause.limitUS == oldLimit + period);
    sync.awCounter += 4;
    assert(apply(away - 3072) == Update::Phase && !preserved && !station.evidence.samples);
    station.evidence.add(true);
    assert(apply(away + kPeerCrossChannelStaleUS) == Update::Gap && !preserved);
    assert(!station.evidence.samples);
}

static void visitAndCalibration() {
    StationTiming station;
    assert(station.bind(first, home));
    auto sync = sequence(8);
    sync.awCounter = 65532;
    assert(station.note(first, sync, epoch, home));
    sync.awCounter = 0;
    sync.downCounterTU = 60;
    assert(station.note(first, sync, epoch + period + 4096, home, false));
    assert(station.schedule.anchorEaw == 0 && !station.schedule.phaseErrorUS);
    assert(!station.evidence.samples && station.probe.lastRxUS == epoch);

    // The only missing bin is 7, so the wire bitmap's away entry 8 needs offset 1.
    for (unsigned i = 1; i < 20 * kPeerSeqEntries; ++i) {
        if (i % kPeerSeqEntries == 7) continue;
        sync.awCounter = uint16_t(i * 4);
        const auto now = epoch + (i + 1) * period + 4096;
        assert(station.note(first, sync, now, home));
    }
    assert(station.evidence.reliable() && station.schedule.binFrames == kPeerCalibrateFrames - 1);
    sync.awCounter = 20 * kPeerSeqEntries * 4;
    assert(station.note(first, sync, epoch + (20 * kPeerSeqEntries + 1) * period + 4096, home));
    assert(station.schedule.calibrated && station.schedule.entryOffset() == 1);
    assert(!station.evidence.samples);
}

int main() {
    independentPauses();
    stationReuse();
    sequenceChanges();
    visitAndCalibration();
}
