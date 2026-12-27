# MT7922 integration and verification

This branch builds on v2.4.7 (`06e3366`). The upstream release already
includes the optional LLW interface, peer cache and unicast master
indications from [PR #60](https://github.com/Arxusion/AirportMtkWlan/pull/60).

## What changed

| Area | Behavior | Implementation and diagnostics |
|---|---|---|
| Wi-Fi startup and shutdown | Request MCU ownership, check ROM readiness and quiesce DMA before reusing rings. Bound recovery attempts and stop retrying if register access disappears. | [Firmware initialization](wifi-firmware-init.md) |
| Bluetooth recovery | Wi-Fi leaves Bluetooth alone by default. Optional USB recovery requires an explicitly identified controller and root port. The Bluetooth firmware driver limits recovery attempts per location. | [Recovery policy](bluetooth-recovery.md) |
| LLW receive handoff | When TID 7 reordering starts, skip the contiguous prefix already delivered directly to Skywalk. Preserve the first unconfirmed sequence number and the firmware starting sequence. | [Receive timing](llw-rx-timing.md) |
| AWDL scheduling | Restore standalone channel tuning when infrastructure Wi-Fi is idle. Track service registrations, the LLW binding and radio ownership separately. Discard queued media from retired bindings. | [Peer control](llw0-camera.md#peer-control) |
| Concurrent stations | On a compatible 5 GHz home channel, WCIDs 14 and 13 share one BSS. Each station tracks its own rate, sequence numbers and BA agreements. Pending requests are retained per TID. | [Dual WCID](llw0-camera.md#experimental-dual-wcid-on-mt7922) |
| Cross-channel MI and LLW | Combine native RTG timing and peer schedules for visits and TLV 18. An idle LLW registration can outlive its radio reservation. | [Service visits](llw0-camera.md#cross-channel-service-visits) |
| Cross-band data | Keep station identities across short retunes. Schedule eligible unicast flows independently and admit reverse TCP ACKs in shared home slots. | [Home replies](llw0-camera.md#returning-tcp-acks-on-the-home-channel) and [cross-band TX](llw0-camera.md#cross-band-unicast-transmission) |
| LLW reorder and diagnostics | Use arrival time to expire buffered TID 7 frames from the bound peer. Correlate RX, reorder and late PM completions by driver time. | [Counters and traces](llw0-camera.md#reading-the-counters) |

## Selecting a comparison

Build the Tahoe AWDL target from a checkout with the MacKernelSDK submodule.

```sh
AWDL=1 AIRPORT_OS=tahoe bash build-macos.sh Release AirportMtkWlan
```

Keep a bootable copy of the previous EFI. Choose one configuration per boot.

| Boot arguments | Behavior |
|---|---|
| Omit `-mtkllw` | Leave the companion off and keep the normal infrastructure WCID range. |
| `-mtkllw amtk_awdl_dual=0` | Enable LLW and keep a single AWDL station. Use this to isolate the effect of the second WCID. |
| `-mtkllw amtk_awdl_dual=1` | Reserve WCID 13 and require a live LLW binding for secondary admission. |
| `-mtkllw` | Reserve WCID 13 and allow two active home-channel AWDL peers even before an LLW session. Schedule eligible unicast traffic independently. Equivalent to `amtk_awdl_dual=2 amtk_awdl_sched=1` with `-mtkllw`. |
| `-mtkllw amtk_awdl_sched=0` | Keep ordinary dual-station admission and use the original shared FIFO and timing policy. |
| `-mtkllw amtk_llw_timing=1` | Also collect per-packet receive timing and TID 7 negotiation history. Leave the timing option off for normal use. |

The second station can share a 5 GHz home channel or serve the bound LLW
peer during a 5 GHz visit from 2.4 GHz. The latter path uses only the
overlap of the LLW schedule and the physical visit. The timing owner
stays in place. Temporary radio visits can preserve both stations.
Replacing the shared BSS requires confirmed secondary removal. A rejected
delete defers another attempt until the retry interval expires.

Closing the LLW companion retires its binding and queued media. Independent
AWDL service registrations remain valid. A deferred Block Ack response
cannot replace a newer request for the same station and TID.

To check ordinary admission, run `sh tools/awdl-concurrent.sh 90` after
boot with the camera and microphone disconnected. Keep Universal Control
active during a Mac-to-iPhone AirDrop transfer. Look for an increase in
`ordinaryAdd` with `bound=0`. Compare the aggregate completion increments
for both stations combined (`dAgg`) and WCID 13 alone (`dAgg13`). Either
station may carry the file. Compare the same file and channel in mode 1
and check cursor responsiveness separately. A stall counter reports
backpressure and cannot establish packet loss.

## Comparing home-channel transmit scheduling

Use the same two peers, file and connection order with and without
`amtk_awdl_sched=0`. Keep `-mtkllw` and the default dual mode in both runs.
Check that both WCIDs are active on the same 5 GHz channel. Record cursor
responsiveness and transfer time. Repeat with LLW audio active, then check
single-peer throughput and cross-channel discovery separately.

`sh tools/awdl-concurrent.sh 90` displays the scheduler state in `sched`.
The following pairs are ordered by WCID 14/13. A dash means the sample or
delta was unavailable. The scheduler first publishes after a pair qualifies.

| Column | Meaning |
|---|---|
| `dSent` | Successful driver submissions during the interval. Use firmware and application counters to verify delivery. |
| `dBypass` | Submissions ahead of the global FIFO head, including LLW priority within one station. |
| `dPause` | Transitions into a per-station timing pause. |
| `maxWaitUS` | Peak enqueue-to-submission delay in microseconds over the interface lifetime for each WCID slot. |
| `inFlight` | Outstanding dedicated data frames at the most recent snapshot. |

The stations share one DMA ring. If both peers leave the channel together,
both queues can pause. The scheduler cannot prevent scan interruptions
or guarantee an application-level latency bound.

## Standalone scanning

When Wi-Fi is on without an infrastructure association, a hardware scan
can interrupt standalone AWDL. The radio can leave the home channel long
enough to drop the data link. Universal Control may pause even when the
TCP connection survives. The integration branch retains the original
scan path. It excludes the batched scan and remain-on-channel experiments.
Neither experiment demonstrated uninterrupted reception.

## Hardware observations

Early dual-station runs used MT7922 on Tahoe 26.7.3 (`25G342`), channel
149 at 80 MHz. The station assignments were correlated with service
registrations. A BA mask alone does not identify a service.

| Connection order | WCID 14 | WCID 13 | Observed result |
|---|---|---|---|
| Universal Control, then iPhone microphone | Universal Control, RX `0x41` | iPhone, RX `0x81` | TID 7 TX and RX BA became active. All 16 sampled audio windows reported zero packet loss. |
| iPhone camera, then Universal Control | iPhone, RX `0x81` | Universal Control, RX `0x41` | Wireless preview reached about 30 fps. TID 7 RX BA became active. TID 7 submissions increased without a new local TX BA request. |

Video required a separate receiver-side capability workaround. Two
previews transitioned to `Paused`, reported audio reconfiguration error
`32016` and disconnected about 12 seconds after the pause. LLW packets
continued to arrive during recovery. Universal Control also experienced
TCP timeouts. Its first observed timeout preceded secondary removal.
In another run an established Universal Control flow continued to receive
bytes across the camera disconnect. These observations leave the cause
open. A subsequent preview ran for over four minutes.

Treat [RDLink resolution failures](llw0-camera.md#known-issue-with-rdlink-address-resolution-after-a-service-update)
before registration separately from pauses during media delivery. A later
RDLink connection timeout alone cannot establish that an AAAA record was
missing. Native video compatibility, pause recovery, Sidecar and sustained
concurrent throughput remain unverified.

### Cross-channel observations

With Wi-Fi on channel 1 and AWDL visiting 149, all 27 submitted unicast
MIs had successful TX-free completions. Six additional requests associated
with Universal Control expired before submission. The build used for
this run predates `lastQueuedWait`, so the blocking conditions are unknown.
During about three minutes, IO80211 removed the peer from the real-time
group 24 times after missing RTG TLVs. Similar events occurred in a
same-channel run. The event count cannot establish how often the cursor
stalled or which layer missed a TLV.

## Regression checks

Host tests cover secondary retry and idle cleanup, bootstrap errors,
per-destination TX limits, overlapping RX BA requests, local TID 7 resets,
rapid sync restarts and unicast MI eligibility. They also check that the
scheduler sees updated bindings, ACK times and Wi-Fi demand even when the
published counters stay unchanged. Run `bash tests/run-all.sh` and
`bash tests/awdl/check-sequoia-protocol-abi.sh`.

For hardware regression checks, compare both connection orders with the
single-station control. Verify Wi-Fi reconnects, bidirectional AirDrop
file hashes, Universal Control responsiveness and a channel change while
one service remains active. Check microphone playback and pause/resume
independently of packet counters. Test the project's Bluetooth firmware
driver separately on a system that loads it.
