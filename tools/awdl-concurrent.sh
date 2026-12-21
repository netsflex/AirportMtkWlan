#!/bin/sh
# Compare AWDL transfers with and without LLW. No packet capture or root access.
set -eu
export LC_ALL=C
exec python3 -u - "$@" <<'PY'
import argparse
import plistlib
import subprocess
import time
from xml.parsers.expat import ExpatError

parser = argparse.ArgumentParser(prog="awdl-concurrent.sh")
parser.add_argument("seconds", nargs="?", type=int, default=60, help="sample duration (default 60)")
seconds = parser.parse_args().seconds
if seconds < 1:
    parser.error("seconds must be positive")


def read(*cmd):
    return subprocess.check_output(cmd, stderr=subprocess.DEVNULL, timeout=5)


def links():
    result = {}
    for line in read("netstat", "-ibn").splitlines():
        f = line.split()
        if len(f) >= 10 and f[0] in (b"awdl0", b"llw0") and f[2].startswith(b"<Link#"):
            # The address column may be empty. Count from the trailing Coll field.
            if f[-2].isdigit() and f[-5].isdigit():
                result[f[0]] = (f[2], int(f[-2]), int(f[-5]))
    return result


def rates(before, after, elapsed):
    if not before or not after or before[0] != after[0]:
        return "-/-"
    return "/".join("%.2f" % ((y - x) * 8e-6 / elapsed) if y >= x else "-"
                    for x, y in zip(before[1:], after[1:]))


def number(value):
    try:
        return int(value, 0) if isinstance(value, str) else int(value)
    except (TypeError, ValueError):
        return None


def pair(left, right, fmt="d"):
    return "/".join(format(n, fmt) if n is not None else "-"
                    for n in (number(left), number(right)))


def state(value):
    return value if value in ("idle", "requested", "active", "failed", "disabled") else "-"


def fields(record, key):
    return dict(item.split("=", 1) for item in record.get(key, "").split() if "=" in item)


def monitor():
    print("Mbps TX/RX. Station pairs are primary/secondary. d columns show increments. '-' means unavailable.")
    print("Time awdl0 llw0 ch/infra bound dual/concurrent active txBA rxBA rateIdx "
          "dEvict dStall dWake dFwFail dDown dAgg dAgg13 dAdd dDel dErr dOrdinaryAdd ordinaryAdd")
    previous, counters, entry = {}, [], None
    last = time.monotonic()
    for tick in range(seconds + 1):
        if tick:
            time.sleep(max(0, last + 1 - time.monotonic()))
        current = links()
        now = time.monotonic()
        stamp = time.strftime("%H:%M:%S")
        records = plistlib.loads(read("ioreg", "-a", "-r", "-c", "MtkAWDLInterface", "-l", "-d", "1"))
        if len(records) != 1:
            raise SystemExit("Expected one MtkAWDLInterface. Check that AWDL is enabled.")
        record = records[0]
        p = {k[len("MtkAwdl"):]: v for k, v in record.items() if k.startswith("MtkAwdl")}
        s = fields(record, "MtkAwdlDualWcid")
        bound = number(fields(record, "MtkLLWPeers").get("bound"))
        totals = [number(p.get(k)) for k in ("PeerWcidEvicts", "TxQueueStalls", "TxQueueWakeups",
                                              "IPv6FirmwareFailed", "DataLinkDowns",
                                              "PeerAggTxSent", "SecondAggTxSent")]
        totals += [number(s.get(k)) for k in ("add", "remove", "errors", "ordinaryAdd")]
        if not tick or entry != record.get("IORegistryEntryID"):
            previous, counters = {}, [None] * len(totals)
        print(stamp, *(rates(previous.get(k), current.get(k), now - last) for k in (b"awdl0", b"llw0")),
              pair(p.get("ActiveChannel"), p.get("InfraChannel")),
              "-" if bound is None else bound, pair(s.get("enabled"), s.get("concurrent")),
              pair(p.get("PeerWcidActive"), s.get("active")),
              state(p.get("PeerBaState")) + "/" + state(s.get("ba")),
              pair(p.get("PeerBaRxActiveTidMask"), s.get("rxMask"), "#x"),
              pair(p.get("TxRateIdx"), s.get("rateIdx")),
              *(y - x if x is not None and y is not None and y >= x else "-"
                for x, y in zip(counters, totals)), "-" if totals[-1] is None else totals[-1])
        previous, last, counters, entry = current, now, totals, record.get("IORegistryEntryID")


try:
    monitor()
except KeyboardInterrupt:
    pass
except (OSError, subprocess.SubprocessError, plistlib.InvalidFileException, ExpatError):
    raise SystemExit("Cannot read AWDL counters. Check netstat and ioreg.")
PY
