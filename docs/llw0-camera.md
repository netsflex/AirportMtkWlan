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

- The AWDL workloop serializes queue access. LLW can occupy up to 32 slots. The driver checks the destination on admission and again before transmission. It discards frames tagged with a retired service generation. When ordinary AWDL traffic is waiting, an LLW frame expires after 100 ms in the queue.
- Eligible LLW UDP packets use the voice queue and TID 7 with separate sequence numbers and Block Ack state. Other packets use non-QoS framing. LLW completions do not train the bulk AWDL rate controller.
- Ordinary AWDL traffic takes precedence on receive. For Apple-encapsulated UDP replies with an IPv6 address starting with `fd`, the driver can match one of 16 recent LLW flows for up to 30 seconds. A probe reply may change its source port only when the MAC addresses, IPv6 endpoints and local port identify a unique flow.
- Changing or disabling a binding retires the old peer's flow matches. IO80211 controls service registrations separately. The LLW parameter callback tracks the binding without programming firmware parameters.

## Peer control

The logical cache holds 32 peers and up to 64 pending operations. Adding a peer leaves the hardware WCID selection unchanged. Operations 0 and 6 report an add or refresh, and operation 2 reports removal through event `0x33`. The workloop commits each change before notifying IO80211 so callbacks can safely submit another operation. Requests retain FIFO order per MAC. A deferred deletion leaves other peers eligible.

A queued or submitted unicast master indication (MI) holds a reference to its peer. For the bound peer, deletion also checks the manager's Ensemble UMI status during the interval before IO80211 submits the MI. This read uses a private, build-specific layout at offset `0x102ac` where 1 means WAIT. The status is shared across the manager and cannot distinguish concurrent services by itself. Verify the layout before extending support to other builds.

The driver validates the manager-owned template and TLV boundaries, then copies the payload under the controller gate. Event `0x45` identifies requests by MAC, so each destination can have one request pending. Up to four destinations may queue requests. A single firmware completion token limits submissions to one at a time. Transmission requires the same 5 GHz home channel. Only a matching successful TX-free completion reports success. The failure deadline is 1.5 seconds from acceptance, including time waiting for the radio. Disabling AWDL sync or tearing down the interface cancels pending operations and clears cached state.

## Concurrent peers

The scheduling owner directs timing and channel visits. A separate table tracks the current LLW binding and up to 32 traffic registrations keyed by MAC and service name. Removing a service preserves the other registrations. A delayed disable naming an older MAC cannot clear a newer binding.

On a permitted 5 GHz home channel in `HomeOnly` or `HomeSession`, a second peer can exchange traffic under these conditions.

- A recent unicast LLW delivery to Skywalk permits replies to a bound or registered peer on that channel. Before the first delivery, the explicit LLW binding also needs a recent AWDL observation classified as local to that channel.
- A validated native unicast MI request can precede registration. It still needs recent home-channel evidence. A cache entry by itself is insufficient.
- Evidence expires after 1.5 seconds. Channel transitions, off-channel visits and restricted channels cannot use the sharing exception. Shared traffic cannot request a visit or rebind the timing peer.

Shared LLW traffic uses TID 7 only when the destination has an eligible hardware station and QoS is available. While service tracking is active, the firmware worker rechecks replacement eligibility before DELBA and verifies ownership between installation steps.

### Experimental dual WCID on MT7922

On an MT7922 Tahoe AWDL build, `-mtkllw` reserves a second station index at attach, before infrastructure node allocation. Activation requires working peer control and a compatible AP-role BSS. Add `amtk_awdl_dual=0` to keep the single-station path, including the original infrastructure allocation range. Other chips and configurations without `-mtkllw` keep that range.

The first peer uses WCID 14. A live LLW binding and a second eligible peer on the same 5 GHz home channel can use WCID 13. Both share the AP-role AWDL BSS, channel width and center frequency. Infrastructure nodes use indices 1 through 12 while dual WCID is enabled. The second station uses VHT and does not inherit the first peer's HE capabilities. The driver tracks Block Ack agreements, sequence numbers, RX reordering and TX completions separately.

The experimental default (`amtk_awdl_dual=2`) also admits ordinary AWDL traffic before any camera or microphone session. A live LLW binding takes priority. With the visit scheduler enabled, an ordinary pair requires a recent home-channel ACK or active unicast reception on WCID 14 and exactly one other active unicast sender on that channel. The existing activity counter must reach four frames for an RX path to qualify. Evidence for both peers expires after 1.5 seconds. An urgent visit, a competing candidate or a MAC transition blocks admission. Only a subsequent request for the confirmed peer can install WCID 13. The worker rechecks the primary generation, binding and current pair across firmware waits. A matching LLW session can reuse the station.

Either station may own the schedule. The other station can initiate TID 0 Block Ack negotiation when it has received unicast data and a transmit acknowledgement on the home channel within the previous 20 ms. Use `amtk_awdl_dual=1` for the previous LLW-only admission and negotiation policy.

The timing owner still controls visits. The secondary cannot schedule a visit or transmit on the away channel. Retuning the shared BSS first requires confirmed secondary removal. If that fails, the driver defers the retune. A rejected second station leaves the first station usable. Idle cleanup allows a remaining peer to return to the original path after LLW ends.

Both stations retain pending RX Block Ack requests per TID during MCU setup. Each packet uses its destination's rate and agreement to determine the submission limit.

### Independent home-channel transmission

In dual mode 2, two compatible home-channel stations can transmit independently. Each tracks timing evidence, pause timeouts, probe allowance and outstanding data frames. The driver checks the station generation before retiring outstanding frames. Both stations share a hardware submission limit. The drain estimate includes work already submitted to either station at its own rate.

The driver indexes consecutive home-channel unicast frames by destination and traffic class. Byte-based deficit round robin gives each eligible station a 3072-byte quantum. Each station prioritizes up to four LLW frames in a row while ordinary traffic is waiting. A busy TID 0 can yield another opportunity to TID 7. While this policy is active, the 32 LLW slots are available in addition to the 1024 ordinary slots.

Multicast, a held frame or a third destination ends the indexed prefix. The driver preserves arrival order across these boundaries. A station change invalidates the index. Single-station operation and channel visits use the shared FIFO. Set `amtk_awdl_sched=0` to compare that policy with both WCIDs installed.

| Property | Interpretation |
|---|---|
| `MtkAwdlDualWcid` | `enabled` indicates reservation. `active` indicates current secondary TX eligibility. Check `add`, `remove` and `errors` for station operations. An away visit can temporarily clear `active`. |
| `MtkAwdlDualWcid.concurrent`, `ordinaryAdd` | Ordinary admission policy and cumulative successful secondary installs without an LLW binding. |
| `MtkAwdlSecondAggTxSent` | Successful firmware completions of TID 0 frames submitted with aggregation enabled on WCID 13. Included in `MtkAwdlPeerAggTxSent`. |
| `MtkAwdlSchedulerEnabled` | Peer control and the scheduler option allow independent scheduling. Actual use also requires dual mode 2 and a compatible pair. |
| `MtkAwdlScheduler` | `active` indicates a qualified pair. `depth` covers the full queue. Paired values use WCID 14/13 order. `media` counts LLW submissions and `busy` counts busy returns. See the [comparison guide](mt7922-integration.md#comparing-home-channel-transmit-scheduling) for other fields. |
| `MtkAwdlDualWcid.ba`, `win`, `rateIdx` | Secondary TID 0 TX agreement, window and rate index. The index tracks the driver's rate ladder. |
| `MtkLLWNegotiation.rxActive`, `MtkAwdlDualWcid.rxMask` | Primary and secondary RX agreement masks. Bit 7 means TID 7. A mask alone cannot identify a device or measure loss. |
| `MtkLLWAudio.secondTid7` | Cumulative secondary TID 7 submissions. This can stay flat when WCID 14 carries LLW. |
| `MtkLLWBa7` | `state` and `run` describe primary TX negotiation. `sent`, `active` and `agg` accumulate requests, activations and BA-enabled submissions across stations. Compare deltas within one session. |

Firmware completions and the shared reorder drop count cannot establish per-peer delivery. Check the application separately.

### Single-station baseline

Compare both connection orders on the same home channel. Start with one active service, add the other, then remove each in turn. Record the assigned WCID and its peer alongside the deltas in `sharedTx`, `radio`, `tid7`, `delivered` and the RX BA mask. The scheduling owner and hardware peer can differ. A rising `sharedTx` counter alone does not identify the station used for transmission.

The host test in `tests/awdl/test-peer-channel-tx.py` models 600 LLW submissions per run. When the timing peer changes but the camera keeps the station, all 600 can retain TID 7. When the other peer holds the station for the entire run, all 600 are still submitted but none use TID 7. The test checks framing and admission only. For hardware comparisons, separate failures before service registration from interruptions after media delivery begins.

## Verification

```sh
ioreg -r -c MtkAWDLInterface -l -w0 | grep -E '"Mtk(LLW(Build|Audio|Setup|Peers|Rejects|Skips|Ba7|Negotiation)|Awdl(DualWcid|Scheduler|SchedulerEnabled|PeerControlEnabled|PeerCache|UnicastMI))" ='
netstat -ibn | grep -E '^(llw0|awdl0) .*<Link'
```

1. In QuickTime, start an audio-only recording with the iPhone microphone. Compare the counters before and during recording, then check playback. Repeat after reconnecting and after switching the iPhone between Macs.
2. Check that pending peer and MI operations drain. Cached peers can outlive a media session. `lastRegActive` describes only the most recent registration callback. `fwOK` counts firmware completions, while `delivered` counts packets passed to Skywalk.
3. For regression checks, compare bidirectional AirDrop transfers with LLW enabled and disabled. Verify file hashes and check Universal Control separately. Universal Control can work without increasing the LLW counters.
4. Keep the media inputs fixed and connect Universal Control from another Mac. Compare `MtkLLWPeers.sharedTx` and `MtkLLWRejects.owner` before, during and after the overlap. The former counts successful shared submissions to the HAL. `retired` tracks discarded frames from earlier service generations. In `MtkAwdlUnicastMI`, `shared` counts non-owner submissions and `queuedTimeout` counts requests that expired before submission. A zero shared count is expected if the scheduler never selected a competing owner.

## Known issue with RDLink address resolution after a service update

On an earlier build, the same iPhone changed the SRV target and port of an existing RDLink instance. Eleven address lookups for the new target returned no observed AAAA result. Audio-only attempts timed out before RemoteCamera registration. When the old datapath ended, mDNSResponder logged an AAAA goodbye for the original target. A new instance subsequently resolved and audio resumed.

The cause remains open. Correlate the datapath events in wifip2pd with the SRV target in rapportd, the matching interface and name hash in mDNSResponder, and the stream state in ContinuityCaptureAgent. The old goodbye alone cannot establish whether the new record was published.

## References

- AirportItlwm [companion registration](https://github.com/minhnhan-tran/AirportItlwm/blob/bd8061d/AirportItlwm/AirportItlwmAWDLInterface.cpp) and [asynchronous peer completions](https://github.com/minhnhan-tran/AirportItlwm/blob/8ed69285c02692e20787c7014dc6013f1b682237/AirportItlwm/AirportItlwmAWDLInterface.cpp#L3332-L3366)
- WTLWireless [peer cache operations](https://github.com/watchthelight-labs/WTLWireless/blob/9558b3be4b588e388e472cdc496c23ced25e6f06/src/native/WTLWirelessAwdlIf.cpp#L1466-L1494), [unicast requests](https://github.com/watchthelight-labs/WTLWireless/blob/9558b3be4b588e388e472cdc496c23ced25e6f06/src/native/WTLWirelessAwdlIf.cpp#L1065-L1096) and [framing](https://github.com/watchthelight-labs/WTLWireless/blob/9558b3be4b588e388e472cdc496c23ced25e6f06/src/core/MtkNet.cpp#L2763-L2785)
