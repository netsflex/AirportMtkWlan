# LLW receive timing

The Tahoe AWDL build collects receive timing on MT7922 with
`-mtkllw amtk_llw_timing=1`. Omit `amtk_llw_timing=1` for normal use.
Enabling this diagnostic leaves the negotiated Block Ack (BA) window
and receive behavior unchanged. Bound LLW TID 7 frames use
[arrival-based expiry](llw0-camera.md#experimental-dual-wcid-on-mt7922)
even with timing collection disabled.
No capture process is required. Start the microphone, allow a few seconds
for publication and run `sh tools/llw-rx-timing.sh` from the checkout.

The existing health poll publishes snapshots on `AirportItlwm`. The first
burst retains up to 32 LLW delivery attempts in `MtkLLWRxFirst` for the lifetime of the HAL.
After at least one second without LLW arrivals, a new burst uses one of
two alternating slots, `MtkLLWRxRecentA` and `MtkLLWRxRecentB`. These are
traffic boundaries. Multiple application requests may share a burst.
Short bursts are published after an idle interval. The first 16 and latest
16 TID 7 BA events are retained independently in `MtkLLWRxBA`.

## Reading the snapshot

Packet rows are in delivery order. The raw property fields are
`rxUS/peer/tid/sn/retry/readyUS/enqueueUS`. Timestamps use microseconds
since boot on the driver's monotonic clock. The script prints the last two
as intervals. The ordinal changes when consecutive observations switch peer.
No address, packet body or audio sample is published.

- `rxUS` is the software receive time before reordering. It excludes time
  spent on the radio, in firmware or waiting for the interrupt handler.
- `tid=16` marks an unavailable QoS field, including stripped A-MSDU headers.
- `toLLW_US` runs from RX to the call into the LLW interface, including
  reordering, dispatch and demultiplexing. Packets discarded before this
  call do not produce packet rows.
- `enqueue_US` covers the LLW call through successful Skywalk enqueue.
  A raw enqueue time of zero means no successful enqueue was observed.

BA rows have the form `us/peer/event/x/y/z`. Both AWDL stations share the
TID 7 history, so match the peer, sequence numbers and time before attributing
an event to an LLW packet.

| Event | Meaning | x | y | z |
|---|---|---|---|---|
| P, Q | Request waiting for peer installation, or queued for an installed peer | SSN | window | token |
| I, F | Firmware installation started, or failed or cancelled | SSN | window | token |
| A, C | RX agreement activated, or an active agreement handled another request | SSN | head | token |
| D | Direct path during pending setup or firmware state change | packet SN | candidate SSN | token |
| G, R | Queue changed from empty to buffered, or a packet emptied it | packet SN | resulting head | queued |
| B | Block Ack Request before advancing | BAR SSN | old head | queued |
| T | Reorder expiry | old head | new head | previously queued |
| O, U, X | Old, duplicate or desynchronized sequence | packet SN | head | queued |
| L | Peer ended the RX agreement | SSN | head | token |

A duplicate request can generate C without I. D alone does not establish
successful delivery. A direct delivery may also precede Q and have no D.
Check the packet's enqueue time against the activation time.

On MT7922 the initial home-channel TID 7 agreement can show a host head
ahead of the requested starting sequence number (SSN). The host counts
consecutive complete LLW packets starting at the SSN that were delivered
directly to Skywalk within the BA freshness interval. The first unconfirmed
sequence stays at the head. Firmware retains the original SSN. This decision
is independent of the timing history and its sample limits.

If G still shows a wait for a delivered SSN, check both R (including a
window advance) and T (expiry). A 150 ms application delay alone does not
establish a BA stall.
