// Channel move protocol adapted from nekodrop/mtkradio b4a2cb0,
// src/mtk_main.cpp and src/mtk_dev.cpp. The worker owns the radio through return.
static void
mwx_offchan_release_filter(struct mwx_softc *sc)
{
    if (sc->sc_offchan_filter_bits) {
        mwx_set(sc, MT_WF_RFCR(0), sc->sc_offchan_filter_bits);
        sc->sc_offchan_filter_bits = 0;
    }
}

static void
mwx_offchan_publish(struct mwx_softc *sc)
{
    auto *controller = sc->sc_awdl_controller;
    if (!controller) return;
    const auto &v = sc->sc_offchan;
    const char *names[] = {"Home", "Entering", "OffChannel", "Leaving", "Recovery"};
    char stats[768];
    const bool solo = v.cadenceActive(mwx_now_us());
    snprintf(stats, sizeof(stats),
        "en=%u 2g=%u dwellMs=%u homeMs=%u enters=%u returns=%u fails=%u pmFail=%u lastErr=%u "
        "enterUs=%u/%u/%u retUs=%u/%u/%u cur=%u awayBw=%u rx=%u tx=%u state=%s mode=%s hd=%u ib=%u paused=%u "
        "rxOpen=%u actionRx=%u localDataRx=%u dataAck=%u dataFail=%u boost=%u peerAlign=%u sweep=%u peerVis=%u serviceVis=%u "
        "follow=%u browse=%u setup=%u soloGen=%u soloBreaks=0x%04x soloVisits=%u",
        v.enabled, v.twoGHz, v.dwellMs, v.homeMs, v.enters, v.returns, v.fails, v.pmFail, v.lastErr,
        v.enterTime.minimum, v.enterTime.last, v.enterTime.maximum, v.returnTime.minimum,
        v.returnTime.last, v.returnTime.maximum, v.physical(), unsigned(v.awayWidthMhz()),
        v.rx, v.tx, names[unsigned(v.phase)],
        MtkAwdl::sessionModeName(v.sessionMode),
        unsigned(v.allowHomeData), unsigned(v.infraBusy(mwx_now_us())), v.paused,
        v.openUnicast, v.actionRx, v.localDataRx, v.dataAck, v.dataFailed,
        v.discoveryBoost, v.peerAligned(mwx_now_us()), v.sweepVisits, v.peerVisits, v.serviceVisits,
        v.followVisits, v.browseVisits, v.setupVisits, solo ? v.peer.cadence.generation : 0,
        solo ? unsigned(v.peer.cadence.breaks()) : 0, v.cadenceVisits);
    sc->sc_offchan_published_rx = v.rx;
    sc->sc_offchan_published_tx = v.tx;
    sc->sc_offchan_published_us = mwx_now_us();
    controller->setProperty("MtkAwdlOffchanStats", stats);
    controller->setProperty("MtkAwdlOffchanRx", v.rx, 32);
    controller->setProperty("MtkAwdlOffchanTx", v.tx, 32);
    controller->setProperty("MtkAwdlOffchanEnters", v.enters, 32);
    const auto &drain = v.drain;
    snprintf(stats, sizeof(stats),
        "hold=%u leadUs=%u armed=%u early=%u preBusy=%u pending=%u drained=%u expired=%u hardWait=%u hardBusy=%u "
        "llw=%u shared=%u other=%u returnBusy=%u moveFail=%u returnFail=%u "
        "ackBusy=%u ackFlight=%u ackGuardUs=%u",
        drain.holding(sc->sc_offchan_published_us), drain.leadUS, drain.armed, drain.early, drain.preBusy,
        drain.pending, drain.drained, drain.expired, drain.hardWait, drain.hardBusy, drain.busyLlw, drain.busyShared,
        drain.busyOther, drain.returnBusy, drain.moveFailed, drain.returnFailed,
        v.ownerAck.busy, v.ownerAck.inFlight, v.ownerAck.guardUS(sc->sc_awdl_peer.generation));
    controller->setProperty("MtkAwdlDrain", stats);
    const auto &tx = v.llwTx;
    snprintf(stats, sizeof(stats),
        "free0=%u free1=%u free2=%u free3=%u edge=%u edgeFail=%u recent=%u recentFail=%u "
        "late=%u lateFail=%u slow=%u slowFail=%u maxUs=%u ask=%u txs=%u unmatched=%u "
        "ackTimeout=%u rtsTimeout=%u queueTimeout=%u txopTimeout=%u",
        tx.status[0], tx.status[1], tx.status[2], tx.status[3], tx.edge, tx.edgeFail, tx.recent,
        tx.recentFail, tx.late, tx.lateFail, tx.slow, tx.slowFail, tx.maxUS, tx.requests, tx.reports,
        tx.unmatched, tx.ackTimeout, tx.rtsTimeout, tx.queueTimeout, tx.txopTimeout);
    controller->setProperty("MtkLLWVisitTx", stats);
#ifdef KERNEL
    {
        const auto &d = sc->sc_pm_diag;
        char pm[224];
        snprintf(pm, sizeof(pm),
            "ok=%u sendErr=%u nack=%u toNoDone=%u toWaitFree=%u cFailMax=%u okUs=%u/%u "
            "awdlFail=%u/%u bgRest=%u scan=%u(%ums/%uch)",
            d.ok, d.sendErr, d.nack, d.toNoDone, d.toWaitFree, d.cFailMax,
            d.okUsLast, d.okUsMax, d.awdlFailHome, d.awdlFailAway, d.bgRest,
            d.scanCount, d.lastScanMs, d.lastScanCh);
        controller->setProperty("MtkAwdlPmDiag", pm);
    }
#endif
}

static void
mwx_offchan_cancel(struct mwx_softc *sc)
{
    sc->sc_offchan.drain.clear();
    if (!sc->sc_offchan.inVisit()) return;
    sc->sc_offchan.cancelled = true;
    wakeup(&sc->sc_offchan);
}

static bool
mwx_offchan_stop_barrier(struct mwx_softc *sc)
{
    auto *ih = static_cast<pci_intr_handle_t>(sc->sc_ih);
    if (!ih || !ih->workloop) return true;
    return ih->workloop->runAction([](OSObject *, void *arg, void *, void *, void *) -> IOReturn {
        auto *sc = static_cast<struct mwx_softc *>(arg);
        auto &v = sc->sc_offchan;
        v.drain.clear();
        v.drain.leadUS = 0;
        bzero(v.slots, sizeof(v.slots));
        v.syncEnabled = false;
        v.guardServicePeers = false;
        v.llwGeneration = 0;
        v.residency = {};
        v.llwVisit = {};
        v.stations = {};
        v.homePair = {};
        mwx_awdl_standalone_leave(sc);
        v.setOwner(nullptr);
        v.lastAwayData = v.urgentUntil = v.homeBusyUntil = 0;
        if (!v.inVisit()) return kIOReturnSuccess;
        mwx_offchan_cancel(sc);
        auto *ih = static_cast<pci_intr_handle_t>(sc->sc_ih);
        if (ih->workloop->onThread()) {
            sc->sc_offchan_stop = true;
            return kIOReturnBusy;
        }
        while (v.inVisit())
            tsleep_nsec(&v, 0, "mwxhome", MSEC_TO_NSEC(100));
        return kIOReturnSuccess;
    }, ih, sc) == kIOReturnSuccess;
}

static bool
mwx_offchan_ready(struct mwx_softc *sc, bool allowPeerBusy = false)
{
    const auto &ic = sc->sc_ic;
    // MT7921 shares MT7922's off-channel engine (mt7921_mcu_set_chan_info); both
    // chips visit the social channels for AWDL. Only MT7920 has no AWDL radio.
    return (sc->sc_hwtype == MWX_HW_MT7922 || sc->sc_hwtype == MWX_HW_MT7921) &&
        sc->sc_awdl_dev_active && sc->sc_awdl_want_dev &&
        (allowPeerBusy || !sc->sc_awdl_peer_busy) &&
        !sc->sc_detaching && !sc->sc_suspended && !sc->sc_sys_suspended && !sc->sc_resetting &&
        !sc->sc_stopping &&
        sc->sc_fw_loaded && sc->sc_memh && ic.ic_state == IEEE80211_S_RUN &&
        sc->sc_ns_state == IEEE80211_S_RUN && (ic.ic_if.if_flags & IFF_RUNNING) &&
        ic.ic_if.if_link_state == LINK_STATE_UP && ic.ic_bss && ic.ic_bss->ni_chan &&
        ic.ic_bss->ni_chan != IEEE80211_CHAN_ANYC && !ic.ic_wcl_scan_requested &&
        !(sc->sc_flags & (MWX_FLAG_SCANNING | MWX_FLAG_BGSCAN)) &&
        !sc->sc_offchan_bgscan &&
        mwx_now_us() >= sc->sc_awdl_peer_retry_us;
}

static bool
mwx_offchan_allowed(struct mwx_softc *sc, uint8_t ch)
{
    if (ch == 149 && !mtkcc::awdlAllowsChannel149(sc->sc_alpha2))
        return false;
    const auto &channel = sc->sc_ic.ic_channels[ch];
    return channel.ic_freq == (ch == 6 ? 2437 : 5000 + 5 * ch) &&
        !(channel.ic_flags & (IEEE80211_CHAN_DFS | IEEE80211_CHAN_PASSIVE));
}

static bool
mwx_offchan_cadence_ready(struct mwx_softc *sc, uint64_t now)
{
    const auto &v = sc->sc_offchan;
    auto &ic = sc->sc_ic;
    // WCL retains ic_wcl_join_requested after association. The RUN and
    // link checks in the normal visit gate distinguish a completed join.
    if (sc->sc_hwtype != MWX_HW_MT7922 || !v.cadenceAllowed(now) ||
        ic.ic_wcl_mac_reconfig || !mwx_offchan_ready(sc, true)) return false;
    // The visit worker itself stops output while away. Inspect queues
    // only at home, after the infrastructure path has resumed.
    auto &q = ic.ic_if.if_snd;
    return v.phase != Phase::Home ||
        (q.queue && !ifq_is_oactive(&q) && ifq_empty(&q) && mq_empty(&ic.ic_mgtq));
}

static bool
mwx_offchan_due(struct mwx_softc *sc, MwxOffchannel::Visit &visit)
{
    auto &v = sc->sc_offchan;
    const auto now = mwx_now_us();
    const bool due = v.due(now, visit);
    // Use the same planner for lookahead and departure. This includes the
    // actual home gap, PM backoff, peer clock, entry lead and minimum dwell.
    const bool cross = sc->sc_hwtype == MWX_HW_MT7922 && v.phase == Phase::Home &&
        v.normalSwitch && v.home && v.home <= 14 && v.peerAligned(now) &&
        MtkAwdl::isSocial5G(v.peer.channel) &&
        (v.sessionMode == MtkAwdl::SessionMode::OffChannelSession ||
         (v.sessionMode == MtkAwdl::SessionMode::HomeSession && v.peer.supplemental));
    if ((!due && (!cross || !v.drain.leadUS || !v.due(now + v.drain.leadUS, visit))) ||
        !mwx_offchan_ready(sc) || !mwx_offchan_allowed(sc, visit.channel) ||
        ieee80211_chan2ieee(&sc->sc_ic, sc->sc_ic.ic_bss->ni_chan) != v.home) {
        v.drain.clear();
        return false;
    }
    if (!cross || !visit.aligned) {
        v.drain.clear();
        return due;
    }
    // Both timer lookahead and the queued worker must still refer to the
    // same receiver. An intervening completion can invalidate the intent.
    const auto &station = sc->sc_awdl_peer;
    if (v.peer.cadence.active(now) && (!mwx_offchan_cadence_ready(sc, now) ||
        !visit.cadenceGeneration || station.generation != visit.cadenceGeneration ||
        !station.matches(v.ownerMac, visit.channel) || !station.rxBa[6].active || sc->sc_awdl_second.active)) {
        v.drain.clear();
        return false;
    }
    return v.drain.ready(visit, now, due, sc->sc_awdl_completions.dataInFlight);
}

static void
mwx_offchan_data_drained(struct mwx_softc *sc)
{
    auto &v = sc->sc_offchan;
    if (v.phase == Phase::Entering) {
        wakeup(&v);
    } else if (v.phase == Phase::Home && v.drain.waiting && mwx_offchan_ready(sc)) {
        // Wake the worker directly on the last completion. The slot timer
        // also rechecks the deadline if firmware withholds a completion.
        task_add(sc->sc_nswq, &sc->sc_offchan_task);
    }
}

struct MwxVisitRadio {
    struct mwx_softc *sc;
    uint64_t now() const { return mwx_now_us(); }
    void sleepUntil(uint64_t end) {
        const auto t = now();
        if (end > t) tsleep_nsec(&sc->sc_offchan, 0, "mwxvisit", (end - t) * 1000);
    }
    void servicePeer() {
        mwx_offchan_service_awdl_peer(sc);
    }
    void waitPeerIdle() {
        const auto end = now() + 50000;
        while (sc->sc_awdl_peer_busy) {
            const auto t = now();
            if (t >= end) break;
            tsleep_nsec(&sc->sc_awdl_peer_busy, 0, "mwxpeer", min(uint64_t(1000), end - t) * 1000);
        }
    }
    int drain() {
        auto &v = sc->sc_offchan;
        const bool leaving = v.phase == Phase::Leaving;
        const uint64_t budget = leaving ? 10000 : 5000;
        const auto end = now() + budget;
        const auto &counts = sc->sc_awdl_completions;
        if (!leaving && counts.dataInFlight) ++v.drain.hardWait;
        // On return, include pending management replies on the away channel.
        while (counts.dataInFlight || (leaving && v.awayMgmtInFlight)) {
            if (!leaving && v.cancelled) return 0;
            auto t = now();
            if (t >= end) {
                if (!leaving) {
                    ++v.drain.hardBusy;
                    v.drain.busyLlw += v.drain.llwInFlight != 0;
                    v.drain.busyShared += counts.sharedInFlight != 0;
                    if (v.ownerAck.inFlight) {
                        ++v.ownerAck.busy;
                        v.ownerAck.observe(sc->sc_awdl_peer.generation, v.homeSince, MtkAwdl::visitPeriodUS);
                    }
                    v.drain.busyOther += counts.dataInFlight > v.drain.llwInFlight + counts.sharedInFlight;
                }
                return EBUSY;
            }
            sleepUntil(min(t + 1000, end));
        }
        return 0;
    }
    int pm1(bool &sent) {
        sc->sc_offchan_pm_done = sc->sc_offchan_ack = false;
        sc->sc_offchan_tag_pm = true;
        const u_int freeBefore = sc->sc_txwi.mt_nfree;
        const auto startUs = now();
        sent = mwx_send_null_pm(sc, 1) == 0;
        sc->sc_offchan_tag_pm = false;
        const uint64_t pmBudgetUS = (sc->sc_offchan.home && sc->sc_offchan.home <= 14) ? 35000ULL : 25000ULL;
        const auto end = startUs + pmBudgetUS;
        int err = EIO;
        u_int lastFree = freeBefore;
        uint64_t settledAt = 0;
        while (sent && !sc->sc_offchan.cancelled) {
            const auto t = now();
            if (sc->sc_offchan_pm_done) {
                if (!sc->sc_offchan_ack) break;
                const auto free = sc->sc_txwi.mt_nfree;
                if (!settledAt || free != lastFree) {
                    lastFree = free;
                    settledAt = t + 2000;
                }
                if (!sc->sc_awdl_completions.dataInFlight && (free >= freeBefore || t >= settledAt)) {
                    err = 0;
                    break;
                }
            }
            if (t >= end) { err = ETIMEDOUT; break; }
            sleepUntil(min(t + 1000, end));
        }
#ifdef KERNEL
        {
            auto &d = sc->sc_pm_diag;
            const uint32_t elapsed = uint32_t(now() - startUs);
            if (err == 0) {
                ++d.ok;
                d.cFail = 0;
                d.okUsLast = elapsed;
                if (elapsed > d.okUsMax) d.okUsMax = elapsed;
            } else if (!sc->sc_offchan.cancelled) {
                if (!sent) ++d.sendErr;
                else if (sc->sc_offchan_pm_done && !sc->sc_offchan_ack) ++d.nack;
                else if (err == ETIMEDOUT && !sc->sc_offchan_pm_done) ++d.toNoDone;
                else if (err == ETIMEDOUT) ++d.toWaitFree;
                if (++d.cFail > d.cFailMax) d.cFailMax = d.cFail;
            }
        }
#endif
        if (err == ETIMEDOUT && !sc->sc_offchan_pm_done && !sc->sc_offchan.cancelled)
            sc->sc_pm_trace.timeout(sc->sc_offchan_pm_index, now());
        sc->sc_offchan_pm_index = 0;
        return err;
    }
    void pm0() {
        if (mwx_send_null_pm(sc, 0))
            sc->sc_offchan.holdCadence(now() + MtkAwdl::SoloCadence::cycleUS);
    }
    uint32_t filter() const { return mwx_read(sc, MT_WF_RFCR(0)); }
    int move(MwxOffchannel::Channel ch, bool crossBand) {
        int path = 0;
        if (crossBand) {
            path = mt7921_mcu_set_chan_info(sc, MCU_EXT_CMD_SET_RX_PATH, false, ch.primary, ch.width, ch.center);
            if (path && sc->sc_offchan.phase == Phase::Entering) return path;
        }
        int move = mt7921_mcu_set_chan_info(sc, MCU_EXT_CMD_CHANNEL_SWITCH, false, ch.primary, ch.width, ch.center);
        return move ? move : path;
    }
    bool openedUnicast = false;
    void closeVisitRx() {
        if (openedUnicast) {
            mwx_set(sc, MT_WF_RFCR(0), MT_WF_RFCR_DROP_OTHER_UC);
            openedUnicast = false;
        }
    }
    void restore(uint32_t filter, uint8_t ch, bool dwell = false) {
        constexpr uint32_t bits = MT_WF_RFCR_DROP_OTHER_BSS |
            MT_WF_RFCR_DROP_A3_BSSID | MT_WF_RFCR_DROP_A3_MAC | MT_WF_RFCR_DROP_A2_BSSID |
            MT_WF_RFCR_DROP_MCAST | MT_WF_RFCR_DROP_BCAST | MT_WF_RFCR_DROP_MCAST_FILTERED;
        sc->sc_offchan_filter_bits |= filter & bits;
        openedUnicast = dwell && sc->sc_offchan.openUnicast && sc->sc_awdl_dev_active &&
            sc->sc_offchan.enabled && (filter & MT_WF_RFCR_DROP_OTHER_UC);
        const uint32_t visitBit = openedUnicast ? MT_WF_RFCR_DROP_OTHER_UC : 0;
        mwx_write(sc, MT_WF_RFCR(0), filter & ~(bits | visitBit));
        if (!sc->sc_awdl_dev_active || !sc->sc_offchan.enabled) mwx_offchan_release_filter(sc);
        mt7921_mac_set_timing(sc, ch);
    }
    void changed() {
        if (sc->sc_tid6.enabled) sc->sc_tid6.radio(mwx_now_us(), sc->sc_offchan);
        if (sc->sc_offchan.phase == Phase::Entering)
            ifq_set_oactive(&sc->sc_ic.ic_if.if_snd);
        if (sc->sc_offchan.phase == Phase::Recovery) {
            sc->sc_hard_reset = 1;
            if (!sc->sc_offchan_stop && !sc->sc_suspended && !sc->sc_sys_suspended)
                mwx_reset(sc);
            wakeup(&sc->sc_offchan);
        }
        mtkAwdlChannelChanged(sc->sc_awdl_controller);
        mwx_offchan_publish(sc);
    }
    void resume() {
        auto *ifp = &sc->sc_ic.ic_if;
        ifq_clr_oactive(&ifp->if_snd);
        mwx_start(ifp);
#ifdef __PRIVATE_SPI__
        if (ifp->iface) ifp->iface->signalOutputThread();
#endif
        wakeup(&sc->sc_offchan);
    }
};

static MwxOffchannel::Channel
mwx_offchan_resolve_channel(struct mwx_softc *sc, uint8_t primary, uint8_t desiredMhz,
                            bool requireNormalSwitch = true)
{
    const MwxOffchannel::Channel narrow{primary, CMD_CBW_20MHZ, primary};
    if ((requireNormalSwitch && !sc->sc_offchan.normalSwitch) ||
        primary < 36 || desiredMhz <= 20 || sc->sc_awdl_max_bw <= 20)
        return narrow;
    const uint8_t maxBw = desiredMhz < sc->sc_awdl_max_bw ? desiredMhz : sc->sc_awdl_max_bw;
    auto subchannelsValid = [&](uint8_t center, int edge) {
        constexpr int channelLimit = int(sizeof(sc->sc_ic.ic_channels) / sizeof(sc->sc_ic.ic_channels[0]));
        for (int sub = int(center) - edge; sub <= int(center) + edge; sub += 4) {
            if (sub < 36 || sub >= channelLimit)
                return false;
            const auto &ch = sc->sc_ic.ic_channels[sub];
            if (ch.ic_freq != 5000 + 5 * sub ||
                (ch.ic_flags & (IEEE80211_CHAN_DFS | IEEE80211_CHAN_PASSIVE)))
                return false;
        }
        return true;
    };
    if (maxBw >= 80) {
        const uint8_t center80 = primary == 149 ? 155 : primary == 44 ? 42 : 0;
        if (center80 && subchannelsValid(center80, 6))
            return {primary, CMD_CBW_80MHZ, center80};
    }
    if (maxBw >= 40) {
        const uint8_t center40 = primary == 149 ? 151 : primary == 44 ? 46 : 0;
        if (center40 && subchannelsValid(center40, 2))
            return {primary, CMD_CBW_40MHZ, center40};
    }
    return narrow;
}

static bool
mwx_awdl_standalone_hw(const struct mwx_softc *sc)
{
    return sc->sc_fw_loaded && sc->sc_memh && !sc->sc_detaching &&
        !sc->sc_resetting && !sc->sc_dma_resetting && !sc->sc_hard_reset &&
        !sc->sc_suspended && !sc->sc_sys_suspended;
}

// Without a BSS there is no AP to notify or return to. WCL parks a station
// in SCAN between sweeps. ic_wcl_scan_active describes the probe type and
// may still be set after the last sweep completed.
static bool
mwx_awdl_standalone_idle(const struct mwx_softc *sc)
{
    const auto &ic = sc->sc_ic;
    return sc->sc_awdl_standalone_enabled && sc->sc_offchan.syncEnabled &&
        sc->sc_offchan.phase == Phase::Home && ic.ic_opmode == IEEE80211_M_STA &&
        sc->sc_ns_state == ic.ic_state &&
        (ic.ic_state == IEEE80211_S_INIT ||
         (ic.ic_state == IEEE80211_S_SCAN && ic.ic_wcl_scan_idle)) &&
        (ic.ic_if.if_flags & (IFF_UP | IFF_RUNNING)) == (IFF_UP | IFF_RUNNING) &&
        !ic.ic_wcl_scan_requested && !ic.ic_wcl_join_requested && !ic.ic_wcl_mac_reconfig &&
        !(sc->sc_flags & (MWX_FLAG_SCANNING | MWX_FLAG_BGSCAN)) && !sc->sc_offchan_bgscan &&
        !sc->sc_stopping && mwx_awdl_standalone_hw(sc);
}

static uint8_t
mwx_awdl_standalone_target(struct mwx_softc *sc)
{
    if (!mwx_awdl_standalone_idle(sc)) return 0;
    if (mwx_offchan_allowed(sc, 149)) return 149;
    if (mwx_offchan_allowed(sc, 44)) return 44;
    return mwx_offchan_allowed(sc, 6) ? 6 : 0;
}

static uint8_t
mwx_awdl_standalone_channel(struct mwx_softc *sc)
{
    const auto ch = sc->sc_awdl_standalone_chan;
    return ch && ch == mwx_awdl_standalone_target(sc) ? ch : 0;
}

static void
mwx_awdl_standalone_leave(struct mwx_softc *sc)
{
    if (!sc->sc_awdl_standalone_chan) return;
    sc->sc_awdl_standalone_chan = 0;
    sc->sc_awdl_radio_primary = 0;
    sc->sc_awdl_radio_width = {};
    if (mwx_awdl_standalone_hw(sc))
        mwx_offchan_release_filter(sc);
}

static bool
mwx_awdl_standalone_ready(struct mwx_softc *sc)
{
    return !sc->sc_awdl_standalone_busy && !sc->sc_awdl_peer_busy &&
        !mwx_awdl_retry_pending(sc) && mwx_now_us() >= sc->sc_awdl_standalone_retry_us;
}

static void
mwx_awdl_standalone_sync(struct mwx_softc *sc, bool enabled)
{
    auto &v = sc->sc_offchan;
    if (v.syncEnabled != enabled) ++sc->sc_awdl_standalone_gen;
    v.syncEnabled = enabled;
    if (sc->sc_ic.ic_state == IEEE80211_S_RUN) return;
    const auto target = mwx_awdl_standalone_target(sc);
    if (sc->sc_awdl_standalone_chan != target)
        mwx_awdl_standalone_leave(sc);
    if (target && !sc->sc_awdl_standalone_chan && mwx_awdl_standalone_ready(sc))
        task_add(sc->sc_nswq, &sc->sc_offchan_task);
}

// Runs on sc_nswq alongside scan/join. Each MCU wait opens the workloop
// gate, so an arriving WCL request can invalidate either half of the tune.
static void
mwx_awdl_standalone_tune(struct mwx_softc *sc)
{
    const auto target = mwx_awdl_standalone_target(sc);
    if (!target || sc->sc_awdl_standalone_chan || !mwx_awdl_standalone_ready(sc)) return;
    const auto ch = mwx_offchan_resolve_channel(sc, target, sc->sc_awdl_max_bw, false);
    const auto scanGen = sc->sc_scan_gen;
    const auto assocGen = sc->sc_assoc_gen;
    const auto syncGen = sc->sc_awdl_standalone_gen;
    auto current = [&] {
        return scanGen == sc->sc_scan_gen && assocGen == sc->sc_assoc_gen &&
            syncGen == sc->sc_awdl_standalone_gen && target == mwx_awdl_standalone_target(sc);
    };
    const uint32_t filter = mwx_read(sc, MT_WF_RFCR(0));
    sc->sc_awdl_standalone_busy = true;
    int err = mt7921_mcu_set_chan_info(sc, MCU_EXT_CMD_SET_RX_PATH, true,
        target, ch.width, ch.center);
    const bool switchChannel = !err && current();
    if (switchChannel)
        err = mt7921_mcu_set_chan_info(sc, MCU_EXT_CMD_CHANNEL_SWITCH, true,
            target, ch.width, ch.center);
    sc->sc_awdl_standalone_busy = false;
    if (!switchChannel || err || !current()) {
        // Either command can overwrite RFCR. Restore it only while our
        // serial worker still owns the radio, before the next scan/join.
        if (mwx_awdl_standalone_hw(sc) && !sc->sc_stopping &&
            sc->sc_offchan.phase == Phase::Home && sc->sc_ic.ic_state != IEEE80211_S_RUN &&
            !(sc->sc_flags & (MWX_FLAG_SCANNING | MWX_FLAG_BGSCAN)))
            mwx_write(sc, MT_WF_RFCR(0), filter);
        if (err) sc->sc_awdl_standalone_retry_us = mwx_now_us() + 500000;
        return;
    }
    constexpr uint32_t bits = MT_WF_RFCR_DROP_OTHER_BSS | MT_WF_RFCR_DROP_A3_BSSID |
        MT_WF_RFCR_DROP_A3_MAC | MT_WF_RFCR_DROP_A2_BSSID | MT_WF_RFCR_DROP_MCAST |
        MT_WF_RFCR_DROP_BCAST | MT_WF_RFCR_DROP_MCAST_FILTERED;
    sc->sc_offchan_filter_bits |= filter & bits;
    mwx_write(sc, MT_WF_RFCR(0), filter & ~bits);
    mt7921_mac_set_timing(sc, target);
    sc->sc_awdl_radio_primary = target;
    sc->sc_awdl_radio_width = {ch.width, ch.center};
    sc->sc_awdl_standalone_chan = target;
}

static void
mwx_offchan_finish_bgscan(struct mwx_softc *sc)
{
    if (!sc->sc_offchan_bgscan) return;
    auto &ic = sc->sc_ic;
    const bool canScan = !sc->sc_detaching && !sc->sc_suspended && !sc->sc_resetting &&
        !sc->sc_stopping &&
        ic.ic_state == IEEE80211_S_RUN && sc->sc_ns_state == IEEE80211_S_RUN &&
        (ic.ic_flags & IEEE80211_F_BGSCAN);
    if (canScan) {
        // MT7922 firmware blocks MCU_CE_CMD_START_HW_SCAN (13s timeout, 0 off-home beacons)
        // while an active AP-role AWDL peer BSS (bss_idx=1) is installed on band 0.
        // Tear down WCID 14 / BSS 1 on-demand before starting HW scan (DEV_INFO stays active).
        int shutErr = 0;
        if (sc->sc_awdl_peer.bssMayExist || sc->sc_awdl_peer_busy)
            shutErr = mwx_awdl_peer_shutdown(sc, mwx_awdl_peer_radio_ready(sc), false, 6);
        const bool stillPending = sc->sc_offchan_bgscan;
        sc->sc_offchan_bgscan = false;
        // Re-check state and teardown precondition after peer shutdown (commandSleep releases the workloop gate).
        if (!shutErr && !sc->sc_awdl_peer.bssMayExist &&
            stillPending && !sc->sc_detaching && !sc->sc_suspended && !sc->sc_resetting &&
            !sc->sc_stopping &&
            ic.ic_state == IEEE80211_S_RUN && sc->sc_ns_state == IEEE80211_S_RUN &&
            (ic.ic_flags & IEEE80211_F_BGSCAN) && sc->sc_offchan.phase == Phase::Home &&
            !mt7921_mcu_hw_scan(sc, 1)) {
            sc->sc_flags |= MWX_FLAG_BGSCAN;
            return;
        }
        if (!stillPending) return;
    } else {
        sc->sc_offchan_bgscan = false;
    }
    const bool hadBgscan = (ic.ic_flags & IEEE80211_F_BGSCAN) != 0;
    ic.ic_flags &= ~(IEEE80211_F_BGSCAN | IEEE80211_F_DISABLE_BG_AUTO_CONNECT);
    if (hadBgscan && ic.ic_wcl_scan_requested && ic.ic_event_handler) {
        ic.ic_wcl_scan_requested = false;
        ic.ic_event_handler(&ic, IEEE80211_EVT_SCAN_ABORTED, nullptr);
    }
}

static void
mwx_offchan_task(void *arg)
{
    auto *sc = static_cast<struct mwx_softc *>(arg);
    auto *ih = static_cast<pci_intr_handle_t>(sc->sc_ih);
    if (!ih || !ih->workloop) return;
    ih->workloop->runAction([](OSObject *, void *arg, void *, void *, void *) -> IOReturn {
        auto *sc = static_cast<struct mwx_softc *>(arg);
        auto *ih = static_cast<pci_intr_handle_t>(sc->sc_ih);
        MwxOffchannel::Visit visit{};
        if (ih->workloop->onThread()) return kIOReturnSuccess;
        if (sc->sc_offchan_bgscan) {
            mwx_offchan_finish_bgscan(sc);
            return kIOReturnSuccess;
        }
        if (sc->sc_ic.ic_state != IEEE80211_S_RUN) {
            mwx_awdl_standalone_tune(sc);
            return kIOReturnSuccess;
        }
        if (!mwx_offchan_due(sc, visit)) return kIOReturnSuccess;
        auto &v = sc->sc_offchan;
        MwxOffchannel::Channel home{v.home, 0, v.home};
        mwx_node_chan_width(sc->sc_ic.ic_bss, &home.width, &home.center);
        const auto visitChannel = mwx_offchan_resolve_channel(sc, visit.channel, visit.widthMhz);
        MwxVisitRadio radio{sc};
        v.visit(radio, home, visit, visitChannel);
        if (!v.enabled) mwx_offchan_release_filter(sc);
        if (sc->sc_offchan_stop) {
            sc->sc_offchan_stop = false;
            mwx_stop(&sc->sc_ic.ic_if);
            if (sc->sc_offchan_suspend) {
                sc->sc_offchan_suspend = false;
                mwx_write(sc, MT_WFDMA0_HOST_INT_ENA, 0);
                sc->sc_suspended = 1;
            } else if (sc->sc_offchan_restart) {
                (void)mwx_init(&sc->sc_ic.ic_if);
            }
            sc->sc_offchan_restart = false;
        }
        if (v.phase == Phase::Recovery) return kIOReturnSuccess;
        if (!sc->sc_awdl_want_dev && sc->sc_awdl_dev_active && !sc->sc_detaching && !sc->sc_suspended)
            (void)mwx_awdl_peer_shutdown(sc, true, true);
        mwx_offchan_finish_bgscan(sc);
        return kIOReturnSuccess;
    }, ih, sc);
}

void MtkMwx::serviceAwdlSlots(const uint8_t *slots, const MtkAwdl::VisitIntent *intent)
{
    auto *sc = com;
    if (!sc || (sc->sc_hwtype != MWX_HW_MT7922 && sc->sc_hwtype != MWX_HW_MT7921) ||
        !getMainWorkLoop()->inGate()) return;
    auto &v = sc->sc_offchan;
    v.disallowCh149 = !mwx_offchan_allowed(sc, 149);
    mwx_awdl_standalone_sync(sc, slots != nullptr);
    const auto now = mwx_now_us();
    v.setOwner(slots && intent && intent->hasOwner ? intent->ownerMac : nullptr, now);
    v.guardServicePeers = slots && intent && intent->guardServicePeers;
    v.llwGeneration = v.guardServicePeers ? intent->llwGeneration : 0;
    if (v.llwGeneration) memcpy(v.llwPeer, intent->llwPeer, sizeof(v.llwPeer));
    if (!slots || !v.enabled) intent = nullptr;
    v.residency = intent && v.guardServicePeers && sc->sc_awdl_concurrent ?
        intent->residency : MtkAwdl::CompanionResidency{};
    v.llwVisit = intent && v.llwGeneration ? intent->llwVisit : MtkAwdl::VisitPeerWindow{};
    v.stations = intent && v.llwGeneration && sc->sc_awdl_concurrent ?
        intent->stations : MtkAwdl::CrossBandStations{};
    v.homePair = intent && !v.llwGeneration ? intent->homePair : MtkAwdl::HomePair{};
    const bool wasAligned = v.alignedVisit;
    const bool wasBoosted = v.discoveryBoost;
    const bool hadPeer = v.peer.mask != 0;
    const auto prevMode = v.sessionMode;
    const bool prevAllowHomeData = v.allowHomeData;
    v.urgentChannel = intent && mwx_offchan_allowed(sc, intent->urgentChannel) ? intent->urgentChannel : 0;
    v.urgentUntil = intent ? intent->urgentUntil : 0;
    v.peer = intent ? intent->peer : MtkAwdl::VisitPeerWindow{};
    if (v.peer.mask && !mwx_offchan_allowed(sc, v.peer.channel)) v.peer = {};
    v.discoveryBoost = intent && intent->discoveryBoost;
    v.sessionMode = intent ? intent->sessionMode : MtkAwdl::SessionMode::Discovery;
    v.dataChannel = intent ? intent->dataChannel : 0;
    v.dataWidthMhz = intent ? intent->dataWidthMhz : 20;
    v.allowHomeData = intent ? intent->allowHomeData : true;
    v.minHomeGapMs = intent ? intent->minHomeGapMs : 100;
    v.suppressHomeBusyBlock = intent ? intent->suppressHomeBusyBlock : false;
    if (wasBoosted != v.discoveryBoost || hadPeer != (v.peer.mask != 0) ||
        prevMode != v.sessionMode || prevAllowHomeData != v.allowHomeData ||
        ((v.rx != sc->sc_offchan_published_rx || v.tx != sc->sc_offchan_published_tx) &&
         now - sc->sc_offchan_published_us >= 100000))
        mwx_offchan_publish(sc);
    if (!slots || !v.enabled) {
        v.drain.leadUS = 0;
        v.urgentChannel = v.lastAwayChannel = 0;
        v.lastSweepBoosted = false;
        v.sessionMode = MtkAwdl::SessionMode::Discovery;
        v.dataChannel = 0;
        v.dataWidthMhz = 20;
        v.allowHomeData = true;
        v.minHomeGapMs = 100;
        v.suppressHomeBusyBlock = false;
        bzero(v.slots, sizeof(v.slots));
        mwx_offchan_cancel(sc);
        return;
    }
    // Record the return channel even when the first plan is home-only.
    // The interface checks this channel before requesting service visits.
    const auto home = sc->sc_awdl_assoc_channel ? sc->sc_awdl_assoc_channel : sc->sc_awdl_tx_channel;
    if (v.phase == Phase::Home && home != v.home) {
        v.drain.clear();
        v.drain.leadUS = 0;
        v.home = home;
        v.homeSince = now;
        if (sc->sc_tid6.enabled) sc->sc_tid6.radio(now, v);
        v.infraWindowStartUS = v.infraBusyUntil = 0;
        v.cadenceHoldUntil = 0;
        v.infraWindowBytes = 0;
        v.consecutivePmFails = 0;
        mwx_offchan_publish(sc);
    }
    if (v.homeLocked(now)) {
        v.lastAwayData = 0;
        v.lastAwayChannel = 0;
        mwx_offchan_cancel(sc);
        return;
    }
    uint8_t eligible[sizeof(v.slots)];
    for (unsigned i = 0; i < sizeof(eligible); ++i)
        eligible[i] = MtkAwdl::visitSocialChannel(slots[i], v.twoGHz, !v.disallowCh149) &&
                      mwx_offchan_allowed(sc, slots[i]) ? slots[i] : 0;
    if (v.lastAwayChannel && !mwx_offchan_allowed(sc, v.lastAwayChannel)) v.lastAwayChannel = 0;
    const bool changed = memcmp(v.slots, eligible, sizeof(eligible)) != 0;
    if (changed) memcpy(v.slots, eligible, sizeof(v.slots));
    if (v.phase != Phase::Home) {
        if (!mwx_offchan_ready(sc, v.phase == Phase::Away)) mwx_offchan_cancel(sc);
        else if (!v.cancelled && v.phase != Phase::Leaving &&
                 (changed || wasAligned || v.peerAligned(now) || wasBoosted != v.discoveryBoost)) {
            const auto plan = v.plan(now);
            if (plan.channel != v.away) mwx_offchan_cancel(sc);
            else {
                const auto previousEnd = v.visitEnd;
                v.applyPlan(plan);
                if (v.visitEnd < previousEnd) wakeup(&v);
            }
        }
        return;
    }
    MwxOffchannel::Visit visit{};
    if (mwx_offchan_due(sc, visit))
        task_add(sc->sc_nswq, &sc->sc_offchan_task);
}
