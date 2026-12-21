"""Verify that the diagnostic maps direct USB ports independently of bus numbering."""
import os
from pathlib import Path
import plistlib
import subprocess
import tempfile

script = Path(__file__).resolve().parents[2] / "tools/bt-warm-diag.sh"
path = "IOACPIPlane:/_SB/PCI0@0/BRG0@0/XHC0@0"
other = "IOACPIPlane:/_SB/PCI0@0/BRG1@0/XHC0@0"


def snapshot(directory, name, entries):
    (directory / name).write_bytes(plistlib.dumps(entries))


with tempfile.TemporaryDirectory() as tmp:
    directory = Path(tmp)
    ioreg = directory / "ioreg"
    ioreg.write_text("""#!/bin/sh
case "$4" in
    IOUSBHostDevice|IOPCIDevice|AppleUSBHostController|AppleUSBHostPort) cat "$4" ;;
    AirportItlwm) echo '"MtkBtUsbPort" = 11' ;;
esac
""")
    ioreg.chmod(0o755)
    for cmd in ("uptime", "sysctl", "kmutil", "nvram"):
        (directory / cmd).symlink_to(ioreg)

    snapshot(directory, "IOUSBHostDevice", [
        {"MtkBtFwLog": "firmware started\nreply=\"ok\"\n", "sibling": "private value"},
        {"MtkBtPatcherLog": "patcher started\n", "MtkDebugLog": "private BT log"}])
    snapshot(directory, "IOPCIDevice", [
        {"acpi-path": p, "IORegistryEntryChildren": [{"IORegistryEntryID": i}],
         "MtkDebugLog": "BT reset %d\nprivate Wi-Fi log\n" % i, "sibling": "private reset"}
        for i, p in ((1, path), (2, other))])
    direct = {"IORegistryEntryID": 3, "port": bytes.fromhex("0b000000")}
    failed = dict(direct, IORegistryEntryID=4, locationID=0x80b00000 - 2**32,
                  **{"port-statistics": {"kPortStatAddressFailureCount": 2}})
    malformed = dict(failed, IORegistryEntryID=5, port=b"\x0b")
    hub = dict(failed, IORegistryEntryID=6, locationID=0x01920000)
    duplicates = [dict(failed, IORegistryEntryID=i, port=bytes.fromhex("0c000000"))
                  for i in (7, 8)]
    snapshot(directory, "AppleUSBHostController", [
        {"IORegistryEntryID": 1, "IORegistryEntryChildren": [direct, malformed, *duplicates]},
        {"IORegistryEntryID": 2, "IORegistryEntryChildren": [failed]}])

    for location in (0x00b00000, 0x01b00000):
        device = {"idVendor": 0x0489, "idProduct": 0xe0d8, "FirmwareLoaded": True}
        current = dict(direct, locationID=location, IORegistryEntryChildren=[device])
        snapshot(directory, "AppleUSBHostPort", [current, failed, malformed, hub, *duplicates])
        output = subprocess.check_output(
            ["bash", script], cwd=directory, text=True,
            env=dict(os.environ, PATH=tmp + os.pathsep + os.environ["PATH"]))
        assert '"MtkBtUsbPort" = 11' in output
        assert 'firmware started\nreply="ok"' in output and "patcher started" in output
        assert "BT reset 1" in output and "BT reset 2" in output
        assert "private" not in output
        assert "port=%08x " % location in output
        assert "0489:e0d8 FirmwareLoaded=True" in output
        assert "port=80b00000 addressFailures=2" in output
        assert output.count("mtk-bt-usb-controller=") == 2
        before, after = output.split("0489:e0d8")
        for controller, section in ((path, before), (other, after)):
            assert f"mtk-bt-usb-controller={controller} mtk-bt-usb-port=11 (0b000000)" in section
