# Wi-Fi firmware initialization

## Startup sequence

When a PCI function survives a restart, a readable chip ID alone cannot
establish that the MCU can exchange messages. The driver requests ownership,
resets WFSYS and stops WFDMA before programming ring addresses. A forced
reset gets a second idle check. The interrupt handler stays gated until
the queues and timers are ready and the interrupt workloop enables DMA.

The first firmware attempt uses those fresh rings. An attach-time timeout,
I/O error or transient busy result can trigger at most two further attempts.
Each transition resets WFSYS and WFDMA once and rebuilds the queues. A failed
reset ends the attempt. The runtime watchdog and system wake paths retain
their own recovery policies.

The MCU can return a busy status for the ROM patch semaphore. That reply
uses the existing contention retry path. A missing reply leaves ownership
unknown. The driver never assumes a grant or starts a duplicate download
while the original request is outstanding.

## Reading the evidence

Read the PCI provider even when there is no Wi-Fi interface.

```sh
ioreg -r -c IOPCIDevice -l -w0 -d 1 | grep '"MtkWiFiBootstrap"'
```

The property describes the latest HAL attach on this PCI function.

| Field | Meaning |
| --- | --- |
| `attached` | HAL initialization and MAC validation completed. Check interface registration separately. |
| `attempts` | Hardware initialization attempts within this attach. Zero means initialization did not reach the firmware loop. |
| `polledReplies` | Pending requests completed by the normal MCU decoder while the bootstrap poll held the interrupt workloop gate. |
| `timeouts` | MCU commands whose response wait expired during this attach. |
| `lastTimeout` | Last timed-out command. The ROM patch semaphore command is `0x10`. |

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
