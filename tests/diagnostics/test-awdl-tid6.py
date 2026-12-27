"""Verify the binary TID 6 snapshot, loss reporting and radio timestamps."""
from pathlib import Path
import runpy
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
tool = runpy.run_path(str(root / "tools/awdl-tid6.py"))
source = r"""
#include <HAL/MtkAwdlRxBaTrace.hpp>
#include <cassert>
#include <cstdio>

int main() {
    using Trace = MtkAwdl::RxBaTrace;
    Trace trace{};
    unsigned calls = 0;
    auto publish = [&](const Trace::Snapshot &s) {
        ++calls;
        if (calls == 1) return false;
        return fwrite(&s, sizeof(s), 1, stdout) == 1;
    };
    struct { unsigned enters; uint8_t phase, home, away; bool cancelled; } rf{3, 2, 1, 149, false};
    trace.radio(1, rf);
    trace.publish(1, publish);
    assert(!calls && !trace.data.radioSerial);
    trace.enabled = true;
    trace.publish(2, publish);
    trace.publish(3, publish);
    trace.publish(4, publish);
    assert(calls == 2);
    for (unsigned i = 0; i != Trace::transitions + 1; ++i)
        trace.radio(100 + i, rf);
    auto &primary = trace.data.station[0];
    auto &other = trace.data.station[1];
    for (unsigned i = 0; i != Trace::events + 2; ++i) {
        Trace::Event e{1000+i, 0, 7, 0, 1, 4095, 0, 14, 0, 0, 149, 2, 0, 0, 64, 0};
        primary.append(e, 'B', 4095, 1);
    }
    Trace::Event slide{2000, 0, 9, 0, 63, 4095, 0, 14, 1, 0, 1, 3, 0, Trace::Retry, 64, 0};
    slide.release(1500, 2100);
    slide.release(1000, 2150);
    primary.append(slide, 'I', 2, 0);
    Trace::Event timeout{151500, 0, 4, 0, Trace::unknown, 40, 0, Trace::unknown, 1, 0, 0, 0, 0, 0, 64, 0};
    timeout.release(1500, 151500);
    other.append(timeout, 'T', 42, 0);
    trace.publish(152000, publish);
    trace.publish(153000, publish);
    assert(calls == 3);
    rf.phase = 0;
    trace.radio(154000, rf);
    trace.publish(155000, publish);
    assert(calls == 4);
    trace.radio(5000000, rf);
    trace.publish(5000001, publish);
    assert(calls == 4);
}
"""

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "trace"
    subprocess.run(["clang++", "-std=c++14", "-Werror", "-Wall", "-Wextra",
                    "-fsanitize=address,undefined", "-I", str(root / "include"),
                    "-x", "c++", "-", "-o", str(exe)], input=source.encode(), check=True)
    blob = subprocess.check_output([exe])

size = tool["SIZE"]
decode = tool["decode"]
assert len(blob) == 3 * size
prev = {}
initial, rows = decode(blob[:size], prev, True)
assert initial["timeUS"] == 3 and not rows
active, rows = decode(blob[size:2*size], prev, True)
assert len(rows) == 128 + 512 + 1 and active["overwritten"] == {"radio": 1, "wcid14": 3}
assert active["wcid14"]["buffered"] == 514 and active["wcid14"]["slides"] == 1
assert active["wcid13"]["timeouts"] == 1 and active["wcid13"]["released"] == 1
assert rows[0]["phase"] == "away" and rows[0]["timeUS"] == 101 and rows[0]["home"] == 1
assert rows[-1]["kind"] == "timeout" and rows[-1]["sn"] is None and rows[-1]["wcid"] == 13
event = rows[-2]
assert event["generation"] == 9 and event["flags"] == ["retry", "slide"]
assert event["firstReleaseUS"] == 2100 and event["maxHoldUS"] == 1150 and event["released"] == 2
assert not decode(blob[size:2*size], prev, True)[1]
tail, rows = decode(blob[2*size:], prev, True)
assert not tail["overwritten"] and len(rows) == 1 and rows[0]["phase"] == "home"
for invalid in (blob[:size-1], bytes(size)):
    try:
        decode(invalid, {}, True)
    except ValueError:
        continue
    raise AssertionError("invalid snapshot accepted")
