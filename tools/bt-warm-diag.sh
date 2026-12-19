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

hr "BT firmware kext log (MtkBtFwLog)"
ioreg -w0 -r -c IOUSBHostDevice -l 2>/dev/null \
    | python3 -c 'import sys,re
d=sys.stdin.read()
m=re.search(r"\"MtkBtFwLog\" = \"(.*?)\"(?=\s*[,}])", d, re.S)
print(m.group(1).replace("\\n","\n").replace("\\t","\t").replace("\\\"","\"") if m else "(MtkBtFwLog not present — device never probed AirportMtkBtFw)")'

hr "BT patcher log (MtkBtPatcherLog)"
ioreg -w0 -r -l 2>/dev/null \
    | python3 -c 'import sys,re
d=sys.stdin.read()
m=re.search(r"\"MtkBtPatcherLog\" = \"(.*?)\"(?=\s*[,}])", d, re.S)
print(m.group(1).replace("\\n","\n").replace("\\t","\t").replace("\\\"","\"") if m else "(MtkBtPatcherLog not present)")'

hr "WiFi driver BT reset log (MtkDebugLog BT lines)"
ioreg -w0 -r -c AirportItlwm -l 2>/dev/null \
    | python3 -c 'import sys,re
d=sys.stdin.read()
m=re.search(r"\"MtkDebugLog\" = \"(.*?)\"(?=\s*[,}])", d, re.S)
if not m:
    print("(MtkDebugLog not present)"); raise SystemExit
for line in m.group(1).replace("\\n","\n").split("\n"):
    low=line.lower()
    if any(k in low for k in ["bt","reset","subsys","pinmux","btsys","mtkbt"]):
        print(line)'

hr "USB ports with attached devices or enumeration failures"
python3 - <<'PY'
import plistlib
import subprocess
from collections import Counter

def registry(name):
    try:
        return plistlib.loads(subprocess.check_output(
            ["ioreg", "-a", "-r", "-c", name, "-l", "-d", "2"]))
    except (OSError, subprocess.CalledProcessError, plistlib.InvalidFileException):
        print("Could not read " + name)
        return []

# Join direct PCI -> host -> port edges by registry ID within this boot.
# A hub port cannot inherit the mapping of its upstream root port.
paths = {}
for pci in registry("IOPCIDevice"):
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
