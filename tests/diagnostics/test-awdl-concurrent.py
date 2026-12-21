"""Verify throughput units, WCID changes, counter resets and output privacy."""
import os
from pathlib import Path
import plistlib
import subprocess
import tempfile

script = Path(__file__).resolve().parents[2] / "tools/awdl-concurrent.sh"

with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    for cmd in ("netstat", "ioreg"):
        stub = root / cmd
        stub.write_text("""#!/bin/sh
set -eu
file=${0##*/}.step
n=$(cat "$file")
cat "${0##*/}.$n"
echo $((n+1)) > "$file"
""")
        stub.chmod(0o755)
        (root / (cmd + ".step")).write_text("0")
    for i in range(3):
        tx = (9000000000, 9050000000, 100)[i]
        (root / f"netstat.{i}").write_text(
            f"awdl0 1484 <Link#11> 02:de:ad:be:ef:01 4 0 {i*125000} 8 0 {tx} 0\n"
            "awdl0 1484 fe80::%awdl0 private 4 - 9 2 - 7 -\n" +
            (f"llw0 1500 <Link#12> 02:de:ad:be:ef:01 4 0 {i*1000000} 8 0 0 0\n" if i < 2 else ""))
        record = {"IORegistryEntryID": 3, "MtkAwdlPeerWcidMac": "02:de:ad:be:ef:01",
                  "MtkAwdlActiveChannel": (149, 149, 44)[i], "MtkAwdlInfraChannel": 149,
                  "MtkAwdlPeerWcidActive": True, "MtkAwdlPeerBaState": "active",
                  "MtkAwdlPeerBaRxActiveTidMask": 65, "MtkAwdlTxRateIdx": 15,
                  "MtkAwdlPeerWcidEvicts": 10+i, "MtkAwdlTxQueueStalls": (13, 61, 0)[i],
                  "MtkAwdlTxQueueWakeups": 9+i*46, "MtkAwdlIPv6FirmwareFailed": 2+i*3,
                  "MtkAwdlDataLinkDowns": 0, "MtkLLWPeers": "bound=0 registrations=1",
                  "MtkAwdlPeerAggTxSent": i*1200, "MtkAwdlSecondAggTxSent": i*1150,
                  "MtkAwdlDualWcid": "enabled=1 second=13 active=1 ba=active rxMask=0x1 "
                                    f"rateIdx=11 add={5+i} remove={4+i} errors=0 peer=private " +
                                    (f"concurrent=1 ordinaryAdd={5+i}" if i < 2 else "")}
        (root / f"ioreg.{i}").write_bytes(plistlib.dumps([record]))
    env = dict(os.environ, PATH=tmp + os.pathsep + os.environ["PATH"])
    out = subprocess.check_output(["sh", script, "2"], cwd=tmp, env=env, text=True, timeout=10)
    assert "private" not in out and "02:de" not in out
    _, header, base, transfer, reset = out.splitlines()
    assert base.split()[1:3] == ["-/-", "-/-"]
    row = dict(zip(header.split(), transfer.split()))
    tx, rx = map(float, row["awdl0"].split("/"))
    assert 100 < tx < 450 and abs(tx / rx - 400) < 6
    assert row["llw0"].startswith("0.00/") and abs(float(row["llw0"].split("/")[1]) / rx - 8) < .1
    assert transfer.split()[3:] == "149/149 0 1/1 1/1 active/active 0x41/0x1 15/11 1 48 46 3 0 1200 1150 1 1 0 1 6".split()
    row = dict(zip(header.split(), reset.split()))
    assert row["awdl0"].startswith("-/") and row["llw0"] == "-/-"
    assert row["ch/infra"] == "44/149" and row["dual/concurrent"] == "1/-"
    assert row["dStall"] == row["dOrdinaryAdd"] == row["ordinaryAdd"] == "-"
