#!/usr/bin/env python3
"""Read MT7922 TID 6 and radio snapshots. Add --llw for TID 7, RXD and PM=1.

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


# See MtkAwdlRxBaTrace.hpp. Ring serials are independent and count from one.
HEADER = struct.Struct("<QQII")
RADIO = struct.Struct("<QIBBBB")
COUNTERS = struct.Struct("<Q14I")
EVENT = struct.Struct("<QQII4H8B")
PHASES = ("home", "entering", "away", "leaving", "recovery")
NAMES = "serial rx retry buffered old dup desync slides bars timeouts bypass released maxHoldUS maxDepth discarded".split()
FIELDS = "timeUS firstReleaseUS generation maxHoldUS sn head next rxWcid queued depth channel phase kind flags window released".split()
KINDS = dict(I="inOrder", B="buffered", O="old", U="duplicate", X="desync",
             T="timeout", R="bar", P="bypass", F="flush", C="clear", A="reset", M="incompleteAMSDU")
FLAGS = ("retry", "slide", "aggregate", "unselected", "byAge", "noLlwEnqueue")
RF_COUNT, RX_COUNT = 128, 512
SIZE = HEADER.size + RF_COUNT * RADIO.size + 2 * (COUNTERS.size + RX_COUNT * EVENT.size)


def decode(blob, previous, events):
    if len(blob) != SIZE:
        raise ValueError("unexpected reorder snapshot length")
    stamp, serial, version, unknown = HEADER.unpack_from(blob)
    if version != 1:
        raise ValueError("unsupported reorder snapshot version")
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


TRACE_HEADER = struct.Struct("<QQ8I")
RXD = struct.Struct("<QIHH6B2x")
PM = struct.Struct("<5QI3H3B3x")
RX_ROUTES = "fillError foreign other split bypass primary secondary".split()
RX_FLAGS = "retry ampdu noAck fragment badFcs notLocal otherBss amsduError".split()
PM_STATS = "issued outstanding overflow timedOut lateOK lateFail abandoned".split()
PM_FIELDS = "submitUS dmaUS timeoutUS intrUS doneUS generation msdu descriptor count status home phase".split()


def decode_stage(blob, previous, events, pm=False):
    layout, live, capacity = (PM, 16, 32) if pm else (RXD, 0, 1024)
    if len(blob) != TRACE_HEADER.size + layout.size * (capacity + live):
        raise ValueError("unexpected stage snapshot length")
    stamp, serial, version, *stats = TRACE_HEADER.unpack_from(blob)
    if version != 1:
        raise ValueError("unsupported stage snapshot version")
    start = previous.get("serial", 0)
    if serial < start or stamp < previous.get("timeUS", 0):
        start = 0
    result = dict(timeUS=stamp, serial=serial, overwritten=max(0, serial - capacity - start))
    result.update(zip(PM_STATS if pm else RX_ROUTES, stats))
    rows = []
    if pm:
        result["pending"] = []
        for i in range(live):
            e = dict(zip(PM_FIELDS, PM.unpack_from(blob, TRACE_HEADER.size + i * PM.size)))
            if e["msdu"]:
                result["pending"].append(e)
    if events:
        for i in range(max(start, serial - capacity), serial):
            values = layout.unpack_from(blob, TRACE_HEADER.size + (live + i % capacity) * layout.size)
            if pm:
                e = dict(zip(PM_FIELDS, values))
                e.update(kind="pmReclaim" if e["status"] == 254 else "pmFree",
                         timeUS=e["doneUS"], phase=PHASES[e["phase"]])
            else:
                t, binding, sn, wcid, channel, phase, flags, fmt, route, tid = values
                e = dict(kind="rxd", timeUS=t, binding=binding, sn=sn, rxWcid=wcid,
                         channel=channel, phase=PHASES[phase], format=fmt, route=RX_ROUTES[route],
                         descriptorTid=tid, flags=[s for bit, s in enumerate(RX_FLAGS) if flags & (1 << bit)])
            rows.append(dict(e, serial=i+1))
    previous.update(timeUS=stamp, serial=serial)
    return result, rows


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


def snapshots(llw):
    raw = subprocess.check_output(["/usr/sbin/ioreg", "-a", "-r", "-d", "1", "-c", "AirportItlwm", "-l"])
    for device in plistlib.loads(raw):
        if "MtkAwdlTid6Trace" in device:
            yield "tid6", device["MtkAwdlTid6Trace"]
            if llw:
                for key, name in (("tid7", "MtkAwdlTid7Trace"), ("rxd", "MtkLLWRxStages"), ("pm", "MtkAwdlPmTrace")):
                    if name not in device:
                        raise SystemExit(name + " is unavailable on the loaded driver")
                    yield key, device[name]
            return
    raise SystemExit("MtkAwdlTid6Trace is unavailable on the loaded driver")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--events", action="store_true", help="include retained and newly published events")
    parser.add_argument("--llw", action="store_true", help="also read TID 7, RX descriptors and PM completions")
    parser.add_argument("--seconds", type=int, default=0, help="poll for N seconds instead of reading once")
    args = parser.parse_args()
    previous = {}
    end = time.monotonic() + args.seconds
    while True:
        for key, blob in snapshots(args.llw):
            cursor = previous.setdefault(key, {})
            if HEADER.unpack_from(blob)[0] == cursor.get("timeUS"):
                continue
            if key in ("tid6", "tid7"):
                totals, rows = decode(blob, cursor, args.events)
            else:
                totals, rows = decode_stage(blob, cursor, args.events, key == "pm")
            source = {"source": key} if args.llw else {}
            print(json.dumps(dict(totals, kind="snapshot", epochOffsetUS=clock_offset(), **source)))
            for row in rows:
                print(json.dumps(dict(row, **source), separators=(",", ":")))
        if time.monotonic() >= end:
            break
        time.sleep(0.5)


if __name__ == "__main__":
    main()
