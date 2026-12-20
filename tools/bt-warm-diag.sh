#!/usr/bin/env bash
#
# bt-warm-diag.sh — one-shot dump of the MediaTek Bluetooth bring-up state.
#
# Run after a warm reboot to capture everything needed to diagnose why the
# BT USB function did not come up. Reads the persistent IORegistry logs
# (MtkBtFwLog / MtkBtPatcherLog / MtkDebugLog) plus live USB/port state.

set -u

hr() { printf '\n===== %s =====\n' "$1"; }

hr "boot / uptime"
uptime
sysctl -n kern.boottime

hr "loaded MTK kexts (version + UUID)"
kmutil showloaded 2>/dev/null | grep -iE 'AirportMtk|MtkWlan|BtFw|BtPatcher'

hr "AirportItlwm BT properties"
ioreg -w0 -r -c AirportItlwm -l 2>/dev/null \
    | grep -E '"MtkBt(Recovery|UsbController|UsbPort|UsbLocation|SubsysReset|CoexProfileActive)" =' \
    || echo "(no Wi-Fi recovery status)"

python3 - <<'PY'
import plistlib
import subprocess
from collections import Counter
from xml.parsers.expat import ExpatError

def registry(name, depth=2):
    try:
        return plistlib.loads(subprocess.check_output(
            ["ioreg", "-a", "-r", "-c", name, "-l", "-d", str(depth)]))
    except (OSError, subprocess.CalledProcessError, plistlib.InvalidFileException, ExpatError):
        print("Could not read " + name)
        return []

def show_log(entries, key, title, words=()):
    print("\n===== %s (%s) =====" % (title, key))
    found = False
    for entry in entries:
        log = entry.get(key)
        if not isinstance(log, str):
            continue
        found = True
        for line in log.splitlines():
            if not words or any(word in line.lower() for word in words):
                print(line)
    if not found:
        print("(%s not present)" % key)

usb_devices = registry("IOUSBHostDevice", 1)
pci_devices = registry("IOPCIDevice")
show_log(usb_devices, "MtkBtFwLog", "BT firmware kext log")
show_log(usb_devices, "MtkBtPatcherLog", "BT patcher log")
show_log(pci_devices, "MtkDebugLog", "Wi-Fi driver BT reset log",
         ("bt", "reset", "subsys", "pinmux"))

print("\n===== USB ports with attached devices or enumeration failures =====")
# Join direct PCI -> host -> port edges by registry ID within this boot.
# A hub port cannot inherit the mapping of its upstream root port.
paths = {}
for pci in pci_devices:
    path = pci.get("acpi-path")
    if (isinstance(path, str) and path.startswith("IOACPIPlane:/") and
            len("IOACPIPlane:/") < len(path) <= 255 and all("!" <= c <= "~" for c in path)):
        for child in pci.get("IORegistryEntryChildren", []):
            if child.get("IORegistryEntryID"):
                paths[child["IORegistryEntryID"]] = path

direct = {}
for host in registry("AppleUSBHostController"):
    path = paths.get(host.get("IORegistryEntryID"))
    if not path:
        continue
    for port in host.get("IORegistryEntryChildren", []):
        raw = port.get("port")
        if (port.get("IORegistryEntryID") and isinstance(raw, bytes) and
                len(raw) == 4 and 1 <= int.from_bytes(raw, "little") <= 255):
            direct[port["IORegistryEntryID"]] = (path, raw)

counts = Counter(direct.values())
for port in registry("AppleUSBHostPort"):
    stats = port.get("port-statistics", {})
    failures = stats.get("kPortStatAddressFailureCount", 0)
    enum = stats.get("kPortStatEnumerationFailureCount", 0)
    pending = any(key.startswith("MtkBtFwResetOwner-") for key in port)
    children = port.get("IORegistryEntryChildren", [])
    if not (children or failures or enum or pending):
        continue
    loc = port.get("locationID", 0) & 0xffffffff
    print("port=%08x addressFailures=%d enumFailures=%d fwResetPending=%d" %
          (loc, failures, enum, pending))
    mapping = direct.get(port.get("IORegistryEntryID"))
    if mapping and counts[mapping] == 1 and port.get("port") == mapping[1]:
        path, raw = mapping
        print("  mtk-bt-usb-controller=%s mtk-bt-usb-port=%d (%s)" %
              (path, int.from_bytes(raw, "little"), raw.hex()))
    for dev in children:
        if "idVendor" in dev and "idProduct" in dev:
            print("  %04x:%04x" % (dev["idVendor"], dev["idProduct"]),
                  *(key + "=" + str(dev[key]) for key in
                    ("FirmwareLoaded", "MtkBtFwStatus", "MtkBtFwResetAttempts",
                     "MtkBtFwSubsystemReset", "MtkBtFwResetResult") if key in dev))
PY

hr "IOBluetooth controllers"
ioreg -w0 -r -c IOBluetoothHostController 2>/dev/null | grep -iE 'Address|Vendor|Product|Transport|Power|Class' | head -15 \
    || echo "(no IOBluetoothHostController)"

hr "NVRAM bluetooth keys"
for k in bluetoothInternalControllerInfo bluetoothActiveControllerInfo bluetoothExternalDongleFailed; do
    printf '%-32s ' "$k"; nvram "$k" 2>/dev/null || echo "(unset)"
done

echo
echo "===== done ====="
