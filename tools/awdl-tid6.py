#!/usr/bin/env python3
"""Read MT7922 TID 6 and radio snapshots. Output one JSON object per line.

Run with --events --seconds 60 during traffic. Each snapshot supplies the
epochOffsetUS to add to nonzero kernel timestamps from the same boot. Radio
events mark driver phase transitions, including cancelled visits. RX channel
and rxWcid are from the descriptor. Group RX operations by (wcid, generation)
and use serial for queue order. A bypass marked unselected identifies a known
sender outside its selected station. Unmatched senders are counted separately.

timeUS uses the first arrival for an A-MSDU. firstReleaseUS marks the first
handoff from the reorder queue to the AWDL parser. maxHoldUS is the longest
wait of any MPDU released by that operation. Neither measures TCP acceptance.
The cumulative counters span station reuse. overwritten counts ring entries
unavailable since the last read, or since startup on the first read.
"""

import argparse
import ctypes
import json
import plistlib
import struct
import subprocess
import time


# See MtkAwdlTid6Trace.hpp. Ring serials are independent and count from one.
HEADER = struct.Struct("<QQII")
RADIO = struct.Struct("<QIBBBB")
COUNTERS = struct.Struct("<Q14I")
EVENT = struct.Struct("<QQII4H8B")
PHASES = ("home", "entering", "away", "leaving", "recovery")
NAMES = "serial rx retry buffered old dup desync slides bars timeouts bypass released maxHoldUS maxDepth discarded".split()
FIELDS = "timeUS firstReleaseUS generation maxHoldUS sn head next rxWcid queued depth channel phase kind flags window released".split()
KINDS = dict(I="inOrder", B="buffered", O="old", U="duplicate", X="desync",
             T="timeout", R="bar", P="bypass", F="flush", C="clear", A="reset", M="incompleteAMSDU")
FLAGS = ("retry", "slide", "aggregate", "unselected")
RF_COUNT, RX_COUNT = 128, 512
SIZE = HEADER.size + RF_COUNT * RADIO.size + 2 * (COUNTERS.size + RX_COUNT * EVENT.size)


def decode(blob, previous, events):
    if len(blob) != SIZE:
        raise ValueError("unexpected TID 6 snapshot length")
    stamp, serial, version, unknown = HEADER.unpack_from(blob)
    if version != 1:
        raise ValueError("unsupported TID 6 snapshot version")
    if stamp < previous.get("timeUS", 0):
        previous.clear()
    previous["timeUS"] = stamp
    result = dict(timeUS=stamp, unmatched=unknown, radioSerial=serial, overwritten={})
    rows = []

    def ring(key, total, capacity):
        start = previous.get(key, 0)
        if start > total:
            start = 0
        previous[key] = total
        if total - start > capacity:
            result["overwritten"][key] = total - start - capacity
        return range(max(start, total - capacity), total) if events else ()

    pos = HEADER.size
    for i in ring("radio", serial, RF_COUNT):
        t, enters, phase, home, away, cancelled = RADIO.unpack_from(blob, pos + i % RF_COUNT * RADIO.size)
        rows.append(dict(timeUS=t, kind="radio", serial=i+1, phase=PHASES[phase],
                         home=home, away=away, cancelled=bool(cancelled), enters=enters))
    pos += RF_COUNT * RADIO.size
    for wcid in (14, 13):
        key = "wcid%d" % wcid
        stats = dict(zip(NAMES, COUNTERS.unpack_from(blob, pos)))
        pos += COUNTERS.size
        result[key] = stats
        for i in ring(key, stats["serial"], RX_COUNT):
            e = dict(zip(FIELDS, EVENT.unpack_from(blob, pos + i % RX_COUNT * EVENT.size)))
            e.update(serial=i+1, wcid=wcid, kind=KINDS[chr(e["kind"])], phase=PHASES[e["phase"]])
            e["flags"] = [s for bit, s in enumerate(FLAGS) if e["flags"] & (1 << bit)]
            for name in ("sn", "rxWcid"):
                if e[name] == 65535:
                    e[name] = None
            rows.append(e)
        pos += RX_COUNT * EVENT.size
    return result, sorted(rows, key=lambda e: e["timeUS"])


def clock_offset():
    # Match mwx_now_us directly. A Python monotonic clock can have a different origin.
    lib = ctypes.CDLL(None)
    lib.mach_absolute_time.restype = ctypes.c_uint64
    base = (ctypes.c_uint32 * 2)()
    if lib.mach_timebase_info(ctypes.byref(base)) or not base[1]:
        raise RuntimeError("no Mach timebase")
    start = time.time_ns()
    ticks = lib.mach_absolute_time()
    return ((start + time.time_ns()) // 2 - ticks * base[0] // base[1]) // 1000


def snapshot():
    raw = subprocess.check_output(["/usr/sbin/ioreg", "-a", "-r", "-d", "1", "-c", "AirportItlwm", "-l"])
    for device in plistlib.loads(raw):
        if "MtkAwdlTid6Trace" in device:
            return device["MtkAwdlTid6Trace"]
    raise SystemExit("MtkAwdlTid6Trace is unavailable on the loaded driver")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--events", action="store_true", help="include retained and newly published radio and TID 6 events")
    parser.add_argument("--seconds", type=int, default=0, help="poll for N seconds instead of reading once")
    args = parser.parse_args()
    previous = {}
    end = time.monotonic() + args.seconds
    while True:
        blob = snapshot()
        if HEADER.unpack_from(blob)[0] != previous.get("timeUS"):
            totals, rows = decode(blob, previous, args.events)
            print(json.dumps(dict(totals, kind="snapshot", epochOffsetUS=clock_offset())))
            for row in rows:
                print(json.dumps(row, separators=(",", ":")))
        if time.monotonic() >= end:
            break
        time.sleep(0.5)


if __name__ == "__main__":
    main()
