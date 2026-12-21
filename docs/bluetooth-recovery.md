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
- Register transfers must complete all four bytes. After a BTSYS reset,
  the firmware driver polls for completion for up to one second and stops
  on the first failed read. A failed poll leaves the reserved asynchronous
  USB recovery available.
- The firmware driver reserves a recovery attempt on the USB parent at the
  device's location. It retains the original device for the asynchronous
  reset and skips a busy, detached or superseded device. A replacement probe
  on the same parent and port cannot restart the retry loop. Successful
  firmware handoff clears the reservation. Replacing the parent creates
  a new recovery context.

## Optional recovery when USB enumeration fails

Use this only for an internal combo module with repeated USB address
assignment failures. On a healthy boot, run `bash tools/bt-warm-diag.sh`.
Find the port containing the module's Bluetooth VID and PID. Verify the
same controller path and port number after a restart. USB bus numbers
can change between boots, so a saved `locationID` can point at an unrelated
port on another controller.

Set both properties on the **Wi-Fi PCI device** in board configuration.

| Property | Value |
| --- | --- |
| `mtk-bt-usb-controller` | Exact `acpi-path` of the USB controller's PCI provider, including `IOACPIPlane:/`. Use a string or up to 255 printable ASCII bytes without spaces. A single trailing NUL is accepted. |
| `mtk-bt-usb-port` | The root port's `port` property as four little-endian bytes. The script prints the decimal number and the hex data in parentheses. Port 11 is `0b000000`. |

Only direct ports on PCI USB controllers are supported. Leave recovery
disabled for hubs, missing ACPI paths or uncertain mappings. Recheck the
pair after any firmware, ACPI or USB mapping changes. The earlier
`mtk-bt-usb-location` property alone cannot enable recovery.

Without a valid pair the Wi-Fi driver creates no recovery timer. The legacy
opt-outs `-mtkbtportresetoff`, `-mtknobtsubsysreset` and
`-mtknolatesubsysreset` each disable this optional path. The old force-port,
GPIO and strong-reset switches no longer request hardware operations.

The first check runs 15 seconds after Wi-Fi startup. The driver requires one
unambiguous port, no attached child, no other recognized MediaTek Bluetooth
device, no firmware recovery reservation and a positive
`kPortStatAddressFailureCount`. A second check one second later must see the
same controller and port registry IDs, current USB location and failure
count. Missing statistics or a changing topology prevent the pulse.
On an eligible, powered MT7921 or MT7922 the Wi-Fi HAL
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
| `MtkBtUsbController`, `MtkBtUsbPort` | Configured controller path and physical port. Incomplete or invalid pairs report `invalid-mapping`. |
| `MtkBtUsbLocation` | USB location resolved for this boot. A missing or ambiguous match reports `port-unconfirmed`. A changed attachment between checks reports `port-changed`. |
| `MtkBtSubsysReset` | PCI-side pulse return code. Zero means the pulse completed. |
| `MtkBtFwStatus`, `FirmwareLoaded` | Firmware handoff state on the current USB device. |
| `MtkBtFwResetAttempts`, `MtkBtFwSubsystemReset`, `MtkBtFwResetResult` | Attempt, BTSYS result and any asynchronous USB reset error on the original device. These can disappear when the device terminates. |

Test third-party Bluetooth and the project's Bluetooth suite separately.
Verify Bluetooth discovery and reconnection, Wi-Fi association, sleep/wake
and an unrelated USB input device. A warm restart from an older driver
does not exercise the new firmware driver's shutdown hook until the next
restart. Keep a bootable fallback EFI.
