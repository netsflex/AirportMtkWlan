# Experimental LLW companion for AWDL

The optional `llw0` interface shares the AWDL radio and MAC address. Wireless iPhone microphone recording in QuickTime has been verified on an MT7922 running macOS Tahoe 26.7.3 (25G342, x86_64). Wireless video reached the receiver with a separate AVConference capability workaround. That workaround is outside the driver. See the [hardware observations and limits](mt7922-integration.md#hardware-observations) for video, session recovery and concurrent use.

## Build and enable

```sh
AWDL=1 AIRPORT_OS=tahoe bash build-macos.sh Release AirportMtkWlan
bash tests/run-all.sh
```

Keep a bootable copy of the previous EFI. Install the resulting `AirportMtkWlan.kext` in the test EFI, keep AWDL enabled, add `-mtkllw` to the boot arguments and reboot. Remove the argument and reboot to disable the companion.

The peer control path requires an MT7922, build 25G342, the companion worker and the announcement timer. A separate boot argument, `-mtknoumi`, disables both logical peer caching and unicast MI handling while retaining the companion. The default transmit format is RFC 1042. The optional `amtk_llw_mixed=1` setting enables an alternate framing experiment for periodic probes.

## Data path

- The AWDL workloop serializes queue access. LLW can occupy up to 32 slots across both queues. The driver checks the destination on admission and again before transmission. It discards frames tagged with a retired service generation. In the shared FIFO, LLW frames expire after 100 ms when ordinary AWDL traffic is waiting. Media queued for a specific visit can wait up to 800 ms in a separate FIFO.
- Eligible LLW UDP packets use the voice queue and TID 7 with separate sequence numbers and Block Ack state. Other packets use non-QoS framing. LLW completions do not train the bulk AWDL rate controller.
- Ordinary AWDL traffic takes precedence on receive. For Apple-encapsulated UDP replies with an IPv6 address starting with `fd`, the driver can match one of 16 recent LLW flows for up to 30 seconds. A probe reply may change its source port only when the MAC addresses, IPv6 endpoints and local port identify a unique flow.
- Changing or disabling a binding retires the old peer's flow matches. Disabling AWDL sync also discards queued LLW frames, including those accepted before binding. Ordinary AWDL frames retain their order while IPv6 stays up. IO80211 controls service registrations separately.

## Peer control

The logical cache holds 32 peers and up to 64 pending operations. Adding a peer leaves the hardware WCID selection unchanged. Operations 0 and 6 report an add or refresh, and operation 2 reports removal through event `0x33`. The workloop commits each change before notifying IO80211 so callbacks can safely submit another operation. Requests retain FIFO order per MAC. A deferred deletion leaves other peers eligible.

A queued or submitted unicast master indication (MI) holds a reference to its peer. For the bound peer, deletion also checks the manager's Ensemble UMI status during the interval before IO80211 submits the MI. This read uses a private, build-specific layout at offset `0x102ac` where 1 means WAIT. The status is shared across the manager and cannot distinguish concurrent services by itself. Verify the layout before extending support to other builds.

The driver validates the manager-owned template and TLV boundaries, then copies the payload under the controller gate. Event `0x45` identifies requests by MAC, so each destination can have one request pending. Up to four destinations may queue requests. A single firmware completion token limits submissions to one at a time. Only a matching successful TX-free completion reports success. The failure deadline is 1.5 seconds from acceptance, including time waiting for the radio. Disabling AWDL sync or tearing down the interface cancels pending operations and clears cached state.

Unicast MI can use a permitted 5 GHz home channel or a visit to channel 149 or 44. A request can share a different owner's visit when the destination is reachable on the planned channel. During discovery or a home session, a pending request can schedule a visit before LLW binds or after it unbinds. This requires a fresh schedule from the destination and expires at the original request deadline.

The interface checks the destination's latest schedule and can respond immediately to a frame or data ACK from that peer on the visited channel. Without a fresh schedule, recent activity on that channel is required. The HAL rechecks the transmit window before submission, preserving the return margin.

### Reading unicast MI counters

In `MtkAwdlUnicastMI`, `away`, `awayOK` and `awayNoAck` count off-channel submissions and their TX-free outcomes, even when completion arrives after returning home. These are subsets of `submitted`, `ok` and `noAck`. Subtract `queuedTimeout` from `timeout` to count requests that expired after submission.

When `queuedTimeout` increases, `lastQueuedWait` shows the gates observed for the most recent request that expired before submission. Bits accumulate within that request. Zero means no blocking check was recorded. The mask gives neither the duration nor the order of the waits.

| Bit | Condition |
|---|---|
| `0x01` | IPv6, the hardware MAC or a 5 GHz channel was unavailable. |
| `0x02` | Another request held the firmware completion token. |
| `0x04` | The request was for a different owner and home-channel sharing was unavailable. |
| `0x08` | The channel, visit plan or transmit interval excluded the destination. |
| `0x10` | The visit lacked a fresh peer schedule and recent activity from the destination. |
| `0x20` | The peer's schedule did not put it at the start of an eligible availability window. |
| `0x40` | The HAL returned `kIOReturnBusy` or `kIOReturnNotReady`. |

## Concurrent peers

The scheduling owner directs timing and channel visits. A separate table tracks the current LLW binding and up to 32 traffic registrations keyed by MAC and service name. Removing a service preserves the other registrations. A delayed disable naming an older MAC cannot clear a newer binding.

On a permitted 5 GHz home channel in `HomeOnly` or `HomeSession`, a second peer can exchange traffic under these conditions.

- A recent unicast LLW delivery to Skywalk permits replies to a bound or registered peer on that channel. Before the first delivery, the explicit LLW binding also needs a recent AWDL observation classified as local to that channel.
- A validated native unicast MI request can precede registration. It still needs recent home-channel evidence. A cache entry by itself is insufficient.
- Home sharing evidence expires after 1.5 seconds. Channel transitions, off-channel visits and restricted channels cannot use this exception.

Shared LLW traffic uses TID 7 only when the destination has an eligible hardware station and QoS is available. While service tracking is active, the firmware worker rechecks replacement eligibility before DELBA and verifies ownership between installation steps.

On a permitted 2.4 GHz home channel, the bound LLW peer can receive replies for 1.5 seconds after its most recent unicast LLW delivery to Skywalk on that channel. An ordinary AWDL observation or a traffic registration alone cannot open this path. Replies arriving during a visit can wait in the media FIFO. The driver rechecks the binding generation and radio state before sending. When the data owner is on another band, only the assigned companion can use this exception. Its replies use non-QoS LLW frames and leave the ordinary home data gate closed.

### Cross-channel service visits

The data owner retains its station and BA state. With concurrent WCIDs and normal switching on MT7922, a 2.4 GHz home channel can share one radio schedule between an off-channel data owner and a distinct bound LLW peer. Both peers must have fresh 16 TU clocks and advertise the same permitted social channel, 44 or 149, at a compatible width. Other off-channel sessions keep the owner's visits and allow LLW only during overlap with the bound peer.

The scheduler projects both peers' availability onto the owner's RTG clock. TLV 18 on both bands and the radio use the same repeating 16-entry sequence. Each entry spans four AWs (65.536 ms). A visit can use up to six consecutive entries. At least two entries separate visits, including across the cycle boundary, to accommodate both channel changes and the minimum home dwell. The scheduler maximizes the sum of the fractions of each peer's available entries covered. It uses native slot overlap and the edges of peer bursts to resolve ties, then minimizes idle entries, switches and the cost of the return margin.

Both unicast paths still check the destination's original clock. A media frame can wait for the exact opening inside a projected entry. Regular data for the owner stops early enough to drain before that peer leaves, even when the radio stays for LLW. The shared schedule expires with the earliest station lease, peer window or RTG deadline.

During discovery or a home session, the driver uses the latest schedule from the bound peer, valid for up to six seconds. It prefers slots shared with the native channel sequence. With no common slots it tries at most one advertised opportunity per four slots. Dense sequences reserve at least half the slots for home. The driver advertises the mixed sequence in TLV 18 while the binding needs these visits. A pending MI can use an earlier window if there is time to return home before the reserved visit.

On MT7922 with a 2.4 GHz association, a cross-band LLW session can use a fresh 16 TU peer clock. The data owner supplies the reference when available. A bound media peer can supply it during discovery or when the home owner has no schedule. The native availability window events and the synchronization counters in announcements use this reference on both channels. The scheduler maps each destination's slots to the reference by time overlap. Actual transmissions still require the destination's own window and a valid radio interval.

After LLW arrives at home, separate supplemental media visits require a mixed schedule advertising home and a 5 GHz social channel, a valid clock and common native slots. The driver can still use overlapping time on an existing data visit. It never extends a visit to complete station setup.

When a home session takes over, a second peer with a recent away data ACK or reception can retain service windows for up to 1.5 seconds after that traffic. Only frames addressed to that peer may leave the ordinary FIFO during its supplemental window. The home station keeps its WCID and BA ownership.

Supplemental media visits allow up to 131 ms of dwell and require at least 60 ms back home between visits. Scan exclusion, power-save handshakes, retry backoff and the return margin still apply. The LLW FIFO checks the binding generation, channel, peer window and HAL transmit interval before each submission. It can submit up to four frames per batch. A waiting frame leaves the ordinary home FIFO free to drain.

### Returning TCP ACKs on the home channel

With a 2.4 GHz association, a single resident 5 GHz owner with active TID 6 RX BA can advertise home slots shared by the native and peer schedules. Only pure TCP ACKs for a recently received reverse flow can use this path. Ordinary traffic keeps its original route. A pending unicast MI, LLW setup or active media, another active peer or a busy infrastructure link takes precedence.

IO80211 can retain the LLW binding and traffic registration after a stream stops. Once the six-second media hold expires, the owner can use shared home slots while the companion stays registered. The driver continues to learn the companion's schedule. A matching unicast MI can restart setup before station selection. A new LLW submission or delivery also revokes the single-owner opportunity without waiting for a new registration.

During the handoff the radio must report no installed LLW generation before the single-owner ACK path can transmit. The primary WCID generation, TID 6 agreement and peer clock must still match. Joint replies require the current companion generation.

An IPv6 TCP data segment below 1,024 bytes on TID 6 identifies one incoming flow for up to 1.5 seconds. Only another small data segment on that flow renews the interval. Larger segments on that connection share a 16 KiB burst allowance across both channels, replenished over eight 65,536 µs slots. Exceeding it restores the usual bulk hold. Large packets from another flow and outbound bulk ACK evidence retain their original protection. Dual-station selection still sees every large packet.

When there is no shared home slot, the MT7922 scheduler can divide a dense single-peer cycle into three visits. This requires an established interactive flow, 15 of 16 entries on channel 149 and the same channel 6 gap in both schedules. It excludes home channel 6, an installed secondary, pending service work and recent bulk traffic. Each planned return reserves 60 ms at home plus a 9 ms return margin. The radio rechecks infrastructure demand and power-save readiness before leaving.

TLV 18 omits the entry containing the midpoint of each home stay. This advertises unavailability on the visit channel without granting home TX. In `MtkAwdlOffchanStats`, compare `soloGen` and `soloBreaks` for the plan with the change in `soloVisits` for actual visits.

### Following a resident peer from 2.4 GHz

With concurrent WCIDs and normal channel switching enabled on MT7922, a 2.4 GHz home session can use the following opportunities. The counters in `MtkAwdlOffchanStats` count entries into the away phase. They do not measure packet delivery.

| Counter | Radio policy |
| --- | --- |
| `follow` | Follow the resident owner's fresh mixed 16 TU schedule on 149 or 44. Home data or an ACK within 1.5 seconds and a schedule younger than two seconds are required. The social slots may occupy at most half the cycle and four consecutive slots. Return starts before the next home block. The minimum home gap is 100 ms. |
| `browse` | During the quiet remainder of the six-second home lease, use one run of up to two native social slots per cycle for discovery. An outbound multicast mDNS query can request a single slot if the native sequence has no eligible social channel. The minimum home gap is 350 ms. |
| `setup` | A new LLW binding or a matching unicast MI after expiry can start a twelve-second setup interval. Each peer schedule still expires after six seconds. Repeated configuration and discovery frames cannot extend setup. The first media packet switches to the usual six-second activity interval, refreshed by LLW traffic and pending MI for that binding. |

The first two opportunities yield to bulk traffic, a busy infrastructure link, a competing active home peer and existing service reservations. A resident owner can share the overlap with a reserved service visit on the same channel. Its ordinary replies use the basic data path without changing the resident WCID or BA state. A discovery-only visit permits multicast mDNS queries from the ordinary queue.

Compare deltas in `MtkAwdlUnicastMI` with `MtkAwdlSessionState.service` and `mask` for the planned supplemental channel and slots. `MtkAwdlOffchanStats.serviceVis` counts actual supplemental visits, a subset of `peerVis`. Sharing an existing data visit leaves `serviceVis` unchanged. In `MtkLLWAudio`, check `visitDepth` for queued frames, `awayTx` for off-channel submissions and `awayRx` for off-channel deliveries to Skywalk.

`MtkAwdlRtgWindows` counts native window starts while the shared clock is in use. `planned` counts starts scheduled on 44 or 149, `matched` counts those reporting the scheduled channel and `reported` counts all starts reporting either channel. These are window boundary observations. Use media counters to verify delivery.

For joint visits, compare deltas in `MtkAwdlJointWindows`. `starts` counts RTG events with a live joint plan. `matched / planned` measures physical arrivals on the advertised away channel. `home` counts correct home arrivals and `moving` counts events during a transition. `primaryHit / primary` and `mediaHit / media` measure coverage of each projected peer mask at those boundaries. A shared entry can count for both peers. `lastPrimary`, `lastMedia`, `lastNative` and `lastAway` retain the most recent masks after the plan ends. Bit zero denotes RTG entry zero.

### Experimental dual WCID on MT7922

On an MT7922 Tahoe AWDL build, `-mtkllw` reserves a second station index at attach, before infrastructure node allocation. Activation requires working peer control and a compatible AP-role BSS. Add `amtk_awdl_dual=0` to keep the single-station path, including the original infrastructure allocation range. Other chips and configurations without `-mtkllw` keep that range.

The first peer uses WCID 14. A live LLW binding and a second eligible peer on the same 5 GHz home channel can use WCID 13. Both share the AP-role AWDL BSS, channel width and center frequency. Infrastructure nodes use indices 1 through 12 while dual WCID is enabled. The second station uses VHT and does not inherit the first peer's HE capabilities. The driver tracks Block Ack agreements, sequence numbers, RX reordering and TX completions separately.

The experimental default (`amtk_awdl_dual=2`) also admits ordinary AWDL traffic before any camera or microphone session. A live LLW binding takes priority. With the visit scheduler enabled, an ordinary pair requires a recent home-channel ACK or active unicast reception on WCID 14 and exactly one other active unicast sender on that channel. The existing activity counter must reach four frames for an RX path to qualify. Evidence for both peers expires after 1.5 seconds. An urgent visit, a competing candidate or a MAC transition blocks admission. Only a subsequent request for the confirmed peer can install WCID 13. The worker rechecks the primary generation, binding and current pair across firmware waits. A matching LLW session can reuse the station.

Either station may own the schedule. The other station can initiate TID 0 Block Ack negotiation when it has received unicast data and a transmit acknowledgement on the home channel within the previous 20 ms. Use `amtk_awdl_dual=1` for the previous LLW-only admission and negotiation policy.

With a 2.4 GHz association and normal channel switching, a distinct bound LLW peer can use WCID 13 during a visit to 149 or 44. WCID 14 must own the AP-role BSS and be parked at home or match the visit channel and width. A station-only update requires at least 10 ms left in both the peer window and the radio transmit interval. The worker checks the visit ID and both generations across MCU waits. It leaves the BSS, channel configuration and the first station's agreements in place.

In dual mode 2, the driver reserves WCID 14 for a distinct ordinary data source while the companion is active. A new source needs at least four recent unicast receptions or a successful aggregated transmission. Only traffic on the selected channel can renew the 1.5-second assignment. A visit also requires a fresh advertised window on an allowed channel. A home burst from either peer cannot displace a live visit. Expiry returns control to the regular session election.

On a 2.4 GHz association, the radio owner can change before `LLW_PARAMS` identifies the companion. With normal switching enabled, a recently receiving station with active TID 6 BA can defer replacement for up to 1.5 seconds after the owner changes. Visits continue during that interval. Once the binding arrives, an installed TID 6 receiver can retain its channel for up to six seconds from its last ordinary TID 6 TCP reception there. Traffic on another band cannot extend that deadline.

In dual mode 2, the installed pair has a separate lifetime. While the LLW binding and media demand remain valid, the driver can retain both stations across an idle primary or a missing calendar. This grants no airtime. The ordinary peer can resume on the other band using the existing receive agreement and non-aggregated replies. An ordinary non-QoS or TID 0 frame of at least 1,024 bytes on that band permits the normal migration checks for 1.5 seconds. This transfer hint is scoped to the primary, secondary generation and target channel. A new binding or a different media channel releases the old pair's protection.

When media starts first, the companion may already hold WCID 14. Short control traffic can also produce aggregate acknowledgements. When a distinct eligible peer has recent TID 6 TCP traffic, the driver checks for larger ordinary transfers before moving the companion. It uses recent ordinary IP receptions or acknowledged aggregate frames of at least 1,024 bytes as transfer evidence. This heuristic does not identify applications. The worker rechecks acknowledged transfers and waits for outstanding transmissions and pending Block Ack work before transferring the primary. It can reuse the AP-role BSS when the channel and width match. A change of owner, binding or physical visit invalidates queued station work.

The visiting station carries eligible UDP feedback as non-aggregated QoS data on TID 7 with its own sequence numbers. It can accept a TID 7 receive Block Ack agreement, including the handoff from direct delivery. Transmit aggregation negotiation remains on the home channel. The visiting station can transmit only inside the bound peer's window on the matching channel. An unavailable station leaves the existing non-QoS fallback available.

In dual mode 2 with normal switching and a 2.4 GHz association, a short return home preserves the same peer's 5 GHz station and Block Ack agreements. The 1.5-second interval starts at installation and renews on unicast reception or a confirmed data transmission on the installed channel. A visiting secondary also requires a matching LLW binding.

An active TID 7 receive agreement on WCID 13 uses one sequence space across the home and installed visit channels. A matching transmitter and LLW binding generation let local QoS frames, complete A-MSDUs and compressed BARs advance that window even when their descriptors arrive during a retune or after the visit ends. This receive path cannot request a station change or grant transmit time. A peer DELBA still closes the agreement.

On MT7922, either station can use arrival-based expiry for the current LLW transmitter's active TID 7 agreement. At each expiry check the driver advances through the furthest buffered MPDU that has waited at least 150 ms, then releases any contiguous frames. A gap with only younger frames behind it keeps its recovery time. Retuning does not restart the wait. The poll interval can add latency beyond 150 ms. Other traffic keeps the existing gap timer.

If the driver removes the companion station or locally resets an active TID 7 agreement after a sequence mismatch, it retains the binding generation and BSSID convention for recovery. A burst of eight eligible frames from that binding or a Block Ack Request (BAR) can trigger a rate-limited recipient DELBA during a permitted visit. A peer DELBA clears the burst-based recovery state. A BAR is sufficient evidence even on a fresh binding. Direct delivery continues until a new ADDBA exchange establishes the receive window. The driver never copies the old sequence window into a new station.

A recent aggregated transmission acknowledged on the 2.4 GHz primary protects an active home transfer during short 5 GHz visits. Once the evidence on the installed channel expires, a request on the other band can move the station. The worker rechecks the owner, station generation, radio visit and traffic before replacing it.

Retuning the shared BSS first requires confirmed secondary removal. If that fails, the driver defers the retune. A rejected second station leaves the first station usable. Idle cleanup allows a remaining peer to return to the original path after LLW ends.

Both stations retain pending RX Block Ack requests per TID during MCU setup. Each packet uses its destination's rate and agreement to determine the submission limit.

### Independent home-channel transmission

In dual mode 2, two compatible home-channel stations can transmit independently. Each tracks timing evidence, pause timeouts, probe allowance and outstanding data frames. The driver checks the station generation before retiring outstanding frames. Both stations share a hardware submission limit. The drain estimate includes work already submitted to either station at its own rate.

The driver indexes consecutive home-channel unicast frames by destination and traffic class. Byte-based deficit round robin gives each eligible station a 3072-byte quantum. Each station prioritizes up to four LLW frames in a row while ordinary traffic is waiting. A busy TID 0 can yield another opportunity to TID 7. While this policy is active, the 32 LLW slots are available in addition to the 1024 ordinary slots.

Multicast, a held frame or a third destination ends the indexed prefix. The driver preserves arrival order across these boundaries. A station change invalidates the index.

### Cross-band unicast transmission

With a 2.4 GHz association, normal channel switching and dual mode 2, the MT7922 can serve a second unicast destination during an existing radio window. The driver indexes the ordinary unicast prefix for the two destinations in place. Multicast, LLW, a third destination and a pending channel hold behind the head end the prefix. The head retains its channel gate. This policy leaves the channel plan, dwell time and return margin unchanged.

Each destination rotates among IPv6 flows using the protocol, source and destination addresses and ports. Eight flows per destination have individual FIFOs. Additional flows share two ordered queues, one for TCP and one for other traffic. Each connection retains packet order. The owner uses this rotation only with an active matching station on its data channel. The single-owner path keeps its original submission policy.

An ordinary unicast can use the destination's advertised slot or recent ordinary unicast reception on the current channel. When the session otherwise blocks home data, only TCP with fresh home reception can use this path, for at most 40 ms after reception. A supplemental visit also requires a matching service window. The HAL checks the owner, binding generation, channel, visit and deadline again before submission.

The normal limit is two shared descriptors, including any still outstanding. The driver checks the remaining window before each submission. A unicast from the waiting peer on the active channel can wake the transmitter even while the owner is paused. The transmitter rechecks the grant and rings the DMA doorbell immediately for TCP. Borrowed frames use ordinary non-QoS AWDL encapsulation and leave both stations' Block Ack state and rate feedback untouched.

An IPv6/TCP frame of at most 256 bytes including the Ethernet header can take an early turn after waiting 4.096 ms. Only the first frame of a flow qualifies. The displaced flow keeps the next regular turn across callbacks. A TCP-only home opportunity also preserves the waiting datagram's turn.

During an existing away visit, these waiting small frames can use up to four additional descriptors. The driver must have room for a full four-frame LLW burst and enough time for outstanding work, the new frame and the pacing guard. Normally the shared count must return to two or fewer before the next burst. When the bound media peer owns the window, an ACK-only frame at the head of another peer's flow can reuse a returned descriptor after waiting 65.536 ms. The limit stays at six away and two at home. No packet is removed to make room.

After 4.096 ms of waiting, an eligible flow can reserve space as the owner refills its aggregate. When shared credit runs out the owner leaves two slots free. If an ordinary datagram needs a shorter queue, the owner can briefly stop refilling above the non-aggregate limit. These restrictions share a maximum of 4.096 ms per 32.768 ms and require a valid window. A waiting datagram can also use one existing shared credit above the non-aggregate limit once per 16.384 ms. The total budget and TCP-only home restriction always apply. Set `amtk_awdl_sched=0` to compare the original FIFO policy with both WCIDs reserved.

### Draining home traffic before a visit

For aligned 5 GHz visits from a 2.4 GHz association, the MT7922 checks the normal visit plan up to 10 ms ahead. The lead starts at zero. Each visit adjusts it by the time spent waiting for outstanding data at departure minus 2 ms, clamped to 0–10 ms. Reaching the wait limit selects the full lead for the next opportunity. A valid data session or supplemental service visit can stop new AWDL data submissions while the radio is still at home. The interface keeps ordinary, shared, group and LLW packets queued. The HAL checks admission again before allocating a descriptor. Infrastructure data and AWDL management remain eligible during this stage.

If descriptors are still outstanding when the visit becomes due, the last completion wakes the worker. The slot timer limits this wait to 10 ms and preserves the planner's 30 ms minimum remaining window plus 3 ms for dispatch. Repeated checks cannot extend the hold. A changed owner, an ineligible plan or a scan releases it. The worker rechecks the plan before suspending the infrastructure queue. The final 5 ms drain must succeed before PM=1. The existing PM backoff and return sequence still apply.

Discovery sweeps, standalone operation, same-band visits and MT7921 use the original entry policy.

### Reading the counters

| Property | Interpretation |
|---|---|
| `MtkAwdlDualWcid` | `enabled` indicates reservation. `active` indicates current secondary TX eligibility. Check `add`, `remove` and `errors` for station operations. An away visit can temporarily clear `active`. |
| `MtkAwdlDualWcid` cross-band fields | `split` is the LLW binding generation for the current assignment. `gen14` and `gen13` are the generations of matching installed stations, including parked stations. Zero means no match. A stable pair should retain both values across radio visits. |
| `MtkAwdlResidency` | `gen14` and `gen13` identify installed stations even outside a split assignment. Zero means inactive. `ch14` and `ch13` give the installed channels. `rx14` and `rx13` are receive Block Ack masks by TID. `pair` identifies the live media binding protecting an installed pair. It can remain nonzero when `MtkAwdlDualWcid.split` expires. These fields do not indicate the current radio channel or permission to transmit. |
| `MtkAwdlDualWcid.concurrent`, `ordinaryAdd` | Ordinary admission policy and cumulative successful secondary installs without an LLW binding. |
| `MtkAwdlSecondAggTxSent` | Successful firmware completions of TID 0 frames submitted with aggregation enabled on WCID 13. Included in `MtkAwdlPeerAggTxSent`. |
| `MtkAwdlSchedulerEnabled` | Peer control and the scheduler option allow independent scheduling. The home and cross-band paths have separate admission checks. |
| `MtkAwdlSoloWindow` | `gate` gives the current single-owner decision. On 2.4 GHz, `gate=open` can coexist with `MtkLLWPeers.bound=1` after the media hold expires. `last`, `lastGen` and `lastMask` retain the most recent exit reason, station generation and previous home mask. The per-reason counters count exits, once per open interval. `burstPkts` counts large segments within the allowance. `rate` means the allowance was exceeded, `bulkRx` means other protected RX evidence and `bulkTx` means outbound bulk traffic. |
| `MtkAwdlOwnerAck` | `homeMask` is the current reply mask, including joint windows. `solo` counts the single-owner subset of `sent`. `tail` counts admission attempts rejected near departure. A queued ACK can be checked more than once. |
| `MtkAwdlCrossTx` | `home` and `away` count borrowed submissions. `ownerBypass` and `peerBypass` count successful submissions ahead of the other destination. `tcp` covers all borrowed TCP traffic. `tcpLate` counts those submissions that waited at least 65,536 µs in the driver queue. `maxTcpUS` is the maximum such TCP queue time across all borrowed TCP submissions. |
| `MtkAwdlCrossTx` limits | `window`, `flight`, `tail` and `busy` count scheduling attempts blocked by eligibility, outstanding frames, remaining time or a HAL retry. Multiple attempts can refer to one packet. `pending`, `ok`, `fail` and `maxDoneUS` cover all borrowed frames and measure outstanding work, firmware results and maximum descriptor completion time. |
| `MtkAwdlCrossTCP` | `small` counts small borrowed TCP submissions. `ackOnly` counts the subset with only the ACK flag and no payload. `late` counts small frames queued for at least 65,536 µs and `maxUS` reports their maximum queue time across all small frames. These counters do not identify applications. |
| `MtkAwdlCrossTCP` opportunities | `priority` counts early turns and `extra` counts submissions above the normal shared limit. `peak` is the maximum shared count at submission. `rxWake` counts wake requests from matching ordinary unicast reception. |
| `MtkAwdlCrossTCP` acknowledgements | `ackLate` counts ACK-only submissions that waited at least 65,536 µs. `ackRefill` counts those admitted while more than two shared descriptors were still outstanding at the start of the batch. |
| `MtkAwdlCrossFair` | `ownerFlow` and `peerFlow` count successful submissions ahead of another flow to the same destination. `pairs` counts batches with at least two borrowed submissions. `drains` counts bounded refill reservations and `aged` counts datagrams admitted above the single-frame limit. |
| `MtkAwdlCrossFair` waits | `credit` and `limit` split `flight` into shared descriptor and global pacing constraints. `windowUS`, `creditUS`, `limitUS`, `tailUS` and `busyUS` sum the time between observations of the same companion queue head, attributed to the last constraint seen. These are sampled estimates across flows. |
| `MtkAwdlScheduler` | `active` indicates a qualified pair. `depth` covers the full queue. Paired values use WCID 14/13 order. `media` counts LLW submissions and `busy` counts busy returns. See the [comparison guide](mt7922-integration.md#comparing-home-channel-transmit-scheduling) for other fields. |
| `MtkAwdlDualWcid.ba`, `win`, `rateIdx` | Secondary TID 0 TX agreement, window and rate index. The index tracks the driver's rate ladder. |
| `MtkLLWNegotiation.rxActive`, `MtkAwdlDualWcid.rxMask` | Primary and secondary RX agreement masks. Bit 7 means TID 7. A mask alone cannot identify a device or measure loss. |
| `MtkLLWAudio.secondTid7` | Cumulative secondary TID 7 submissions. This can stay flat when WCID 14 carries LLW. |
| `MtkAwdlRxBaStats` | `head` and `q` describe WCID 14 TID 0. Fields ending in `7` describe WCID 13 TID 7. `rx7` counts MPDUs submitted to reorder, including retries. `homeEdge7` and `awayEdge7` count submissions outside the respective channel gate. `ooo7` counts buffered MPDUs and `to7` counts expired gaps. `head7` and `q7` show the current head and queue depth. Compare counter deltas within a station generation. |
| `MtkLLWRoutes` | `homeReply` counts submissions through the 2.4 GHz reply path. `homeOK` and `homeFail` cover all home LLW completions. `awayTid7Wcid13` and `awayOther` count visit submissions. Compare each with `away13OK` / `away13Fail` or `otherOK` / `otherFail`. Firmware completion alone cannot confirm media delivery. |
| `MtkAwdlDrain` | `leadUs` gives the current admission lead. `early` counts holds armed before the visit was due. `preBusy` counts early holds with data in flight. `pending` counts visits still waiting at departure, `drained` counts those cleared at home and `expired` counts handoffs to the final drain with data still in flight. Cancellation can end a wait without either outcome. |
| `MtkAwdlDrain` errors | `hardBusy` counts final entry drain timeouts. `llw`, `shared` and `other` indicate which kinds of data were outstanding at timeout and may overlap. `returnBusy` counts return drain timeouts. `moveFail` and `returnFail` count failed radio moves. See `MtkAwdlPmDiag` for PM=1 outcomes. |
| `MtkLLWVisitTx` | WCID 13 away TID 7 completions by raw TX_FREE status (`free0` is success). `edge` marks submission within 5 ms of the earlier of the peer window end and the radio TX cutoff. `recent` requires data from this station on its installed channel in the last 20 ms of this visit. `late` marks completion after the radio TX cutoff or outside the original visit. `slow` marks at least 10 ms to completion. The groups overlap. Each has a corresponding failure count. Completion time includes host processing. |
| `MtkLLWVisitTx` samples | Up to one in four eligible frames requests a separate Connac2 TXS report. Negotiation probes take priority. `txs` counts reports matched by WCID, station generation, sequence and age. ACK, RTS, queue and TXOP timeout bits are independent. Compare their deltas with matched reports. |
| `MtkLLWBa7` | `state` and `run` describe primary TX negotiation. `sent`, `active` and `agg` accumulate requests, activations and BA-enabled submissions across stations. Compare deltas within one session. |

Firmware completions and the shared reorder drop count cannot establish per-peer delivery. Check the application separately.

Run `python3 tools/awdl-tid6.py --llw --events --seconds 60` to correlate TID 6, TID 7, RX descriptors and PM=1 completions on the same driver clock. Each source has independent ring cursors. Check `overwritten` before inferring a missing event.

- `MtkLLWRxStages` observes readable TID 7 QoS headers from the bound sender before RX parsing. A split aggregate may produce several descriptors for one reorder entry. Truncated and header-translated frames are excluded. This trace cannot distinguish loss over the air from filtering before DMA.
- `MtkLLWTid7Wcid14` and `MtkLLWTid7Wcid13` count expiry passes that advanced the window (`agePolls`), disjoint gaps retired (`ageHoles`) and sequence numbers skipped by expiry, slides or BARs (`timeoutSN`, `slideSN`, `barSN`). Compare `released` with `llwAccepted`, which counts a released MPDU once if any subframe reached the LLW queue. `over160ms` and `over250ms` measure the wait through reorder release.
- `MtkAwdlPmLate` tracks PM=1 tokens through timeout and later TX_FREE. `lateOK` and `lateFail` classify the reported status as zero or nonzero. They cannot establish when the AP received the frame. `dmaUS` records host observation of descriptor reclaim and `intrUS` the last observed interrupt handler entry during the request. Neither is a hardware timestamp. `pmReclaim` means the token was released without a matching completion. Trace overflow leaves the handshake unchanged.

### Single-station baseline

Compare both connection orders on the same home channel. Start with one active service, add the other, then remove each in turn. Record the assigned WCID and its peer alongside the deltas in `sharedTx`, `radio`, `tid7`, `delivered` and the RX BA mask. The scheduling owner and hardware peer can differ. A rising `sharedTx` counter alone does not identify the station used for transmission.

The host test in `tests/awdl/test-peer-channel-tx.py` models 600 LLW submissions per run. When the timing peer changes but the camera keeps the station, all 600 can retain TID 7. When the other peer holds the station for the entire run, all 600 are still submitted but none use TID 7. The test checks framing and admission only. For hardware comparisons, separate failures before service registration from interruptions after media delivery begins.

## Verification

```sh
ioreg -r -c MtkAWDLInterface -l -w0 | grep -E '"Mtk(LLW(Build|Audio|Setup|Peers|Rejects|Skips|Ba7|Negotiation)|Awdl(DualWcid|Residency|Scheduler|CrossTx|CrossFair|SchedulerEnabled|PeerControlEnabled|PeerCache|UnicastMI))" ='
netstat -ibn | grep -E '^(llw0|awdl0) .*<Link'
```

1. In QuickTime, start an audio-only recording with the iPhone microphone. Compare the counters before and during recording, then check playback. Repeat after reconnecting and after switching the iPhone between Macs.
2. Check that pending peer and MI operations drain. Cached peers can outlive a media session. `lastRegActive` describes only the most recent registration callback. `fwOK` counts firmware completions, while `delivered` counts packets passed to Skywalk.
3. For regression checks, compare bidirectional AirDrop transfers with LLW enabled and disabled. Verify file hashes and check Universal Control separately. Universal Control can work without increasing the LLW counters.
4. Keep the media inputs fixed and connect Universal Control from another Mac. Compare `MtkLLWPeers.sharedTx` and `MtkLLWRejects.owner` before, during and after the overlap. The former counts successful shared submissions to the HAL. `retired` tracks discarded frames from earlier service generations. In `MtkAwdlUnicastMI`, `shared` counts non-owner submissions. A zero shared count is expected if the scheduler never selected a competing owner.

## Open issue with periodic media loss

The receiver has reported recurring video sequence gaps during mixed-channel operation, including before a file transfer began and while both WCID generations were stable. In one interval, 37 of 38 comparable events had a preceding gap within 50 ms of the 16-entry schedule period (1.048576 s). Similar symptoms have been reported on the same band. Their timing and cause on that path still need verification.

Track this separately from station replacement. Compare the receiver's gap timestamps with peer availability, actual radio entry and exit, and per-station reception on both same-band and cross-band links. A sequence gap at playout can also reflect late arrival. Firmware TX completions alone cannot establish over-the-air loss.

## Known issue with RDLink address resolution after a service update

On an earlier build, the same iPhone changed the SRV target and port of an existing RDLink instance. Eleven address lookups for the new target returned no observed AAAA result. Audio-only attempts timed out before RemoteCamera registration. When the old datapath ended, mDNSResponder logged an AAAA goodbye for the original target. A new instance subsequently resolved and audio resumed.

The cause remains open. Correlate the datapath events in wifip2pd with the SRV target in rapportd, the matching interface and name hash in mDNSResponder, and the stream state in ContinuityCaptureAgent. The old goodbye alone cannot establish whether the new record was published.

## References

- AirportItlwm [companion registration](https://github.com/minhnhan-tran/AirportItlwm/blob/bd8061d/AirportItlwm/AirportItlwmAWDLInterface.cpp) and [asynchronous peer completions](https://github.com/minhnhan-tran/AirportItlwm/blob/8ed69285c02692e20787c7014dc6013f1b682237/AirportItlwm/AirportItlwmAWDLInterface.cpp#L3332-L3366)
- WTLWireless [peer cache operations](https://github.com/watchthelight-labs/WTLWireless/blob/9558b3be4b588e388e472cdc496c23ced25e6f06/src/native/WTLWirelessAwdlIf.cpp#L1466-L1494), [unicast requests](https://github.com/watchthelight-labs/WTLWireless/blob/9558b3be4b588e388e472cdc496c23ced25e6f06/src/native/WTLWirelessAwdlIf.cpp#L1065-L1096) and [framing](https://github.com/watchthelight-labs/WTLWireless/blob/9558b3be4b588e388e472cdc496c23ced25e6f06/src/core/MtkNet.cpp#L2763-L2785)
