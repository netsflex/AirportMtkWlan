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
    schedulers = [
        "active=1 sent=11/270 media=0/1 pauses=0/1 bypass=8/4 busy=0/0 maxWaitUS=148/110 inFlight=1/0 depth=8",
        "active=1 sent=23/993 media=0/1 pauses=0/3 bypass=9/10 busy=0/7 maxWaitUS=159/512 inFlight=0/24 depth=132",
        "active=0 sent=0/1000 pauses=0/0 bypass=0/0 maxWaitUS=0/0 inFlight=0/0",
        "active=1 sent=4/1200 pauses=7/9 bypass=5/1 maxWaitUS=private/121 inFlight=02:de:ad:be:ef:01",
        None,
    ]
    for i, scheduler in enumerate(schedulers):
        tx = (9000000000, 9050000000, 100, 200, 300)[i]
        (root / f"netstat.{i}").write_text(
            f"awdl0 1484 <Link#11> 02:de:ad:be:ef:01 4 0 {i*125000} 8 0 {tx} 0\n"
            "awdl0 1484 fe80::%awdl0 private 4 - 9 2 - 7 -\n" +
            (f"llw0 1500 <Link#12> 02:de:ad:be:ef:01 4 0 {i*1000000} 8 0 0 0\n" if i < 2 else ""))
        record = {"IORegistryEntryID": 3 if i < 3 else 4, "MtkAwdlPeerWcidMac": "02:de:ad:be:ef:01",
                  "MtkAwdlActiveChannel": 149 if i < 2 else 44, "MtkAwdlInfraChannel": 149,
                  "MtkAwdlPeerWcidActive": True, "MtkAwdlPeerBaState": "active",
                  "MtkAwdlPeerBaRxActiveTidMask": 65, "MtkAwdlTxRateIdx": 15,
                  "MtkAwdlPeerWcidEvicts": 10+i, "MtkAwdlTxQueueStalls": (13, 61, 0, 0, 0)[i],
                  "MtkAwdlTxQueueWakeups": 9+i*46, "MtkAwdlIPv6FirmwareFailed": 2+i*3,
                  "MtkAwdlDataLinkDowns": 0, "MtkLLWPeers": "bound=0 registrations=1",
                  "MtkAwdlPeerAggTxSent": i*1200, "MtkAwdlSecondAggTxSent": i*1150,
                  "MtkAwdlDualWcid": "enabled=1 second=13 active=1 ba=active rxMask=0x1 "
                                    f"rateIdx=11 add={5+i} remove={4+i} errors=0 peer=private " +
                                    (f"concurrent=1 ordinaryAdd={5+i}" if i < 2 else "")}
        if scheduler is not None:
            record["MtkAwdlScheduler"] = scheduler + " peer=private"
        (root / f"ioreg.{i}").write_bytes(plistlib.dumps([record]))
    env = dict(os.environ, PATH=tmp + os.pathsep + os.environ["PATH"])
    out = subprocess.check_output(["sh", script, "4"], cwd=tmp, env=env, text=True, timeout=12)
    assert "private" not in out and "02:de" not in out
    _, header, base, transfer, reset, restart, legacy = out.splitlines()
    assert header.split()[-6:] == "sched dSent dBypass dPause maxWaitUS inFlight".split()
    assert all(len(line.split()) == len(header.split()) for line in (base, transfer, reset, restart, legacy))
    assert base.split()[1:3] == ["-/-", "-/-"]
    assert base.split()[-6:] == "1 -/- -/- -/- 148/110 1/0".split()
    row = dict(zip(header.split(), transfer.split()))
    tx, rx = map(float, row["awdl0"].split("/"))
    assert 100 < tx < 450 and abs(tx / rx - 400) < 6
    assert row["llw0"].startswith("0.00/") and abs(float(row["llw0"].split("/")[1]) / rx - 8) < .1
    assert transfer.split()[3:-6] == "149/149 0 1/1 1/1 active/active 0x41/0x1 15/11 1 48 46 3 0 1200 1150 1 1 0 1 6".split()
    assert transfer.split()[-6:] == "1 12/723 1/6 0/2 159/512 0/24".split()
    assert reset.split()[-6:] == "0 -/7 -/- 0/- 0/0 0/0".split()
    assert restart.split()[-6:] == "1 -/- -/- -/- -/121 -/-".split()
    assert legacy.split()[-6:] == "- -/- -/- -/- -/- -/-".split()
    row = dict(zip(header.split(), reset.split()))
    assert row["awdl0"].startswith("-/") and row["llw0"] == "-/-"
    assert row["ch/infra"] == "44/149" and row["dual/concurrent"] == "1/-"
    assert row["dStall"] == row["dOrdinaryAdd"] == row["ordinaryAdd"] == "-"
