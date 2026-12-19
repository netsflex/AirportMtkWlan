# Bluetooth recovery on MediaTek combo adapters

The PCI Wi-Fi function and USB Bluetooth function can start independently.
The presence of the Wi-Fi driver, an AWDL build or a particular CPU does not
identify a Bluetooth port or imply that the Bluetooth firmware driver is in use.

## Default behavior

- **AirportMtkWlan** leaves Bluetooth reset under the control of the Bluetooth
  stack. It performs no startup BTSYS pulse or xHCI register writes. This
  applies to both Wi-Fi-only and AWDL builds, including systems using a
  separate Bluetooth implementation.
- **AirportMtkBtFw** sends WMT `FUNC_CTRL=0` on restart and power-off when it
  can open the device. It checks the reply before acknowledging shutdown.
  This step is available only when this firmware driver is loaded.
- During firmware setup, a confirmed transport timeout, unresponsive request
  or exhausted WMT patch-progress wait can trigger one recovery attempt for
  a recognized chip. Unknown devices, missing firmware and protocol errors
  do not trigger recovery. Use `-mtkbtfwresetoff` to suppress both the
  firmware driver's BTSYS reset and its asynchronous USB reset.
- The firmware driver reserves a recovery attempt on the USB parent at the
  device's location. It retains the original device for the asynchronous
  reset and skips a busy, detached or superseded device. A replacement probe
  on the same parent and port cannot restart the retry loop. Successful
  firmware handoff clears the reservation. Replacing the parent creates
  a new recovery context.

## Optional recovery when USB enumeration fails

Use this only for an internal combo module with a confirmed physical USB
mapping and repeated address assignment failures. A board can set
`mtk-bt-usb-location` on its **Wi-Fi PCI device** to the four little-endian
bytes of the corresponding USB port's 32-bit `locationID`. Record the full
location on a healthy boot. A bare port number is ambiguous on systems with
multiple controllers. Remove the property if the board or USB mapping changes.

Without the property the Wi-Fi driver creates no recovery timer. The legacy
opt-outs `-mtkbtportresetoff`, `-mtknobtsubsysreset` and
`-mtknolatesubsysreset` each disable this optional path. The old force-port,
GPIO and strong-reset switches no longer request hardware operations.

The first check runs 15 seconds after Wi-Fi startup. The driver requires one
unambiguous port, no attached child, no other recognized MediaTek Bluetooth
device, no firmware recovery reservation and a positive
`kPortStatAddressFailureCount`. A second check one second later must see the
same port and an unchanged count. Missing statistics or a changing topology
prevent the pulse. On an eligible, powered MT7921 or MT7922 the Wi-Fi HAL
can issue one BT bus reset on the combo chip. It never writes to the USB
host controller. Sleep cancels the startup sequence. The driver checks for
reappearance once, three seconds after the pulse.

This fallback cannot guarantee re-enumeration if the host has disabled the
port. Leave it unconfigured when ownership is uncertain. A visible USB node
does not establish that HCI or pairing works.

## Verification

Run `bash tools/bt-warm-diag.sh` after a cold boot and again after Restart.
Record the USB location, address and enumeration failure counts, and the
following properties when available.

| Property | Meaning |
| --- | --- |
| `MtkBtRecovery` | `disabled` by default. The optional path reports the reason it skipped recovery or the observed USB result. |
| `MtkBtSubsysReset` | PCI-side pulse return code. Zero means the pulse completed. |
| `MtkBtFwStatus`, `FirmwareLoaded` | Firmware handoff state on the current USB device. |
| `MtkBtFwResetAttempts`, `MtkBtFwSubsystemReset`, `MtkBtFwResetResult` | Attempt, BTSYS result and any asynchronous USB reset error on the original device. These can disappear when the device terminates. |

Test third-party Bluetooth and the project's Bluetooth suite separately.
Verify Bluetooth discovery and reconnection, Wi-Fi association, sleep/wake
and an unrelated USB input device. A warm restart from an older driver
does not exercise the new firmware driver's shutdown hook until the next
restart. Keep a bootable fallback EFI.
