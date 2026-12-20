# Wi-Fi firmware initialization

## Startup sequence

When a PCI function survives a restart, a readable chip ID alone cannot
establish that the MCU can exchange messages. The driver requests ownership,
resets WFSYS and stops WFDMA before programming ring addresses. A forced
reset gets a second idle check. The interrupt handler stays gated until
the queues and timers are ready and the interrupt workloop enables DMA.

On MT7922, attach reads LPCTL and MISC before writing either ownership
request. If the host owns a device without a ready N9 image, attach
requests driver ownership directly. A ready image still receives the
firmware-to-driver wake cycle. This separates the ownership failure in
[#11](https://github.com/Arxusion/AirportMtkWlan/issues/11) from the
resident firmware case in [#17](https://github.com/Arxusion/AirportMtkWlan/issues/17).
An existing firmware owner always requires a successful driver request.
The driver checks ownership again after the Wi-Fi reset, before DMA setup.

### MT7922 ownership recovery

If both the initial driver request and the retry after WFSYS reset fail,
attach can try one Wi-Fi whole-path reset before PCIe FLR. It runs only
before interrupt registration and DMA startup. The path verifies that
PCI bus mastering is off and the connectivity block reports the expected
MT7922 version. It requests TX halt and checks the DMA engine and both HIF
busy indicators. A busy interface prevents the pulse.

The [MT7922 callbacks](https://github.com/MotorolaMobilityLLC/vendor-mediatek-kernel_modules-connectivity-wlan-core-gen4-mt79xx/blob/7f93dfc5b08fda5d9cd600451d0401b6fe3030da/chips/mt7922/mt7922.c#L508-L516)
and [PCIe reset sequence](https://github.com/MotorolaMobilityLLC/vendor-mediatek-kernel_modules-connectivity-wlan-core-gen4-mt79xx/blob/7f93dfc5b08fda5d9cd600451d0401b6fe3030da/chips/mt7961/hal_wfsys_reset_mt7961.c#L81-L165)
use the Wi-Fi reset at `0x70002600`. Attach saves and verifies the L1
mapping, pulses bit 0, verifies release and restores the original selector.
The Bluetooth reset register, USB controller and parent bridge are outside
this procedure. An inaccessible device or unverified release or restoration
ends attach. Recoverable errors leave the endpoint PCIe fallbacks available.

After a pulse, attach verifies the connectivity block version and
`INIT_DONE` before an explicit firmware-to-host handoff. Only a confirmed
host owner can proceed to DMA setup. The normal startup, runtime reset,
sleep and shutdown paths do not use this pulse.

### ROM readiness and retries

When an MT7922 firmware attempt reads an initial MISC value of zero,
attach waits up to 500 ms for the ROM download state while checking
ownership. If N9 becomes ready directly, the driver skips the download.
A readiness timeout returns before any patch command is issued, so it
cannot count as a lost semaphore reply.

The first firmware attempt uses those fresh rings. An attach-time timeout,
I/O error or transient busy result can trigger at most two further attempts.
Each transition resets WFSYS and WFDMA once and rebuilds the queues. A failed
reset ends the attempt. The runtime watchdog and system wake paths retain
their own recovery policies.

During bootstrap, an all-ones register read in the ownership or firmware
readiness poll returns `ENXIO`. The retry loop stops before scheduling
another DMA reset. An ordinary poll timeout retains its existing retry policy.

The MCU can return a busy status for the ROM patch semaphore. That reply
uses the existing contention retry path. A missing reply leaves ownership
unknown. The driver never assumes a grant or starts a duplicate download
while the original request is outstanding.

If an MT7922 patch acquire times out, the next attempt sends
`NIC_POWER_CTRL` in restart mode after the WFSYS and ring reset. It checks
that TX17 consumed the request and that the ROM reached the download state
(up to one second each), then confirms ownership before requesting the
semaphore again. The command has no MCU reply. This follows the
[mt76 restart request](https://github.com/torvalds/linux/blob/master/drivers/net/wireless/mediatek/mt76/mt76_connac_mcu.c#L2797-L2808)
and [firmware state check](https://github.com/torvalds/linux/blob/master/drivers/net/wireless/mediatek/mt76/mt792x_core.c#L1031-L1040),
restricted here to recovery. A busy reply, a release timeout or a runtime
reset does not trigger this command.

## MT7922 restart and teardown

Both front ends leave PCI bus mastering disabled until fresh rings and
the interrupt handler are ready. An early ownership failure therefore
requires no WFDMA writes in detach. Once DMA has started, detach masks
interrupts, stops DMA and resets WFSYS if the host still owns the chip.
It also clears and reads back the PCI bus master bit. If neither DMA idle
nor bus isolation can be confirmed, the driver retains the DMA allocations
until reboot to avoid reusing pages the device may still access.

On restart and power off, the driver attempts the same Wi-Fi stop under
the command gate. It allows up to 100 ms to acquire the gate and drain
workers, dropping the gate between attempts. If work cannot drain in time,
it skips the hardware reset. A suspended device or a device still owned
by firmware only gets PCI isolation. This is separate from system sleep.
The [WTLWireless restart path](https://github.com/watchthelight-labs/WTLWireless/blob/734ca92/src/core/MtkFw.cpp#L544-L557)
uses a similar Wi-Fi stop sequence. There is no parent bridge reset or
shared power rail cycle.

## Reading the evidence

Read the PCI provider even when there is no Wi-Fi interface.

```sh
ioreg -r -c IOPCIDevice -l -w0 -d 1 | grep '"MtkWiFiBootstrap"'
```

The property describes the latest HAL attach on this PCI function.
For each probe, `attach ownership entry` in `MtkDebugLog` records the
original LPCTL, MISC and whether the driver requested a firmware handoff.
Compare the first entry with subsequent probes. A set LPCTL bit 2 at
entry and one set only after handoff are different failure modes.
`bootstrap ROM restart` reports the attempt and the state poll result.

| Field | Meaning |
| --- | --- |
| `attached` | HAL initialization and MAC validation completed. Check interface registration separately. |
| `attempts` | Hardware initialization attempts within this attach. Zero means initialization did not reach the firmware loop. |
| `polledReplies` | Pending requests completed by the normal MCU decoder while the bootstrap poll held the interrupt workloop gate. |
| `timeouts` | MCU commands whose response wait expired during this attach. |
| `lastTimeout` | Last timed-out command. The ROM patch semaphore command is `0x10`. |
| `entryLPCTL`, `entryMISC` | First ownership sample, retained even when the log rotates. An unavailable value is `0xffffffff`. |
| `rgu` | `unused` for no whole-path recovery, `ok` for a successful recovery, otherwise the stage that stopped it. |
| `rguError` | Error returned by that recovery, retained even if FLR or a later step succeeds. |
| `romWaits`, `romTimeouts` | Number of zero-state waits and expired waits before patch commands. |

The recovery stages are `isolate`, `version`, `halt`, `idle`, `map`,
`assert`, `release`, `restore`, `infra`, `init`, `own` and `unhalt`.
Check `attached` separately. Restoring ownership alone does not establish
firmware readiness, network association or Bluetooth availability.

For a request still pending after the first sleep, the driver checks the
interrupt status and the two MCU receive rings under the same gate as the
interrupt handler. Further checks are bounded by the existing wait budget.
An early and a final snapshot appear in the PCI provider's `MtkDebugLog`
while the request is outstanding. Capture the log promptly, as it rotates.

- `tx17` shows the CPU producer and DMA consumer indices. A persistent
  difference on the first request suggests that the device has yet to
  consume its descriptor.
- `rx0` and `rx4` show the software consumer and DMA producer indices.
  A difference can indicate a pending response. The normal receive path
  also checks descriptor ownership before consuming it.
- `sta`, `ena`, `pcie`, `glo` and `lpctl` describe interrupt status,
  interrupt masks, DMA state and ownership at the sample. A successful
  poll alone cannot distinguish a lost interrupt from a delayed handler.
- If the transmit ring advanced but both receive rings remained empty,
  inspect device ownership and MCU readiness before changing timeouts.

## Validation

Compare cold boots and repeated warm restarts with the same Bluetooth
stack. Record the loaded binary UUID, the PCI summary and firmware log,
the Wi-Fi interface and association, and Bluetooth availability. Also
check traffic, sleep and wake after a successful attach. A clean boot
cannot by itself establish the cause of an intermittent failure.

The initialization order follows the rationale in MediaTek's
[mt7921e probe fix](https://github.com/torvalds/linux/commit/525c469e5de9bf7e53574396196e80fc716ac9eb)
and the [mt76 DMA reset sequence](https://github.com/torvalds/linux/blob/master/drivers/net/wireless/mediatek/mt76/mt792x_dma.c#L386-L412).
