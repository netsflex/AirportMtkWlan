"""Exercise the Tahoe capability vector and WCL join before/after transition selection."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = r"""
#include <cassert>
#include "AirportMtkWlan/WCL/WCL.hpp"
using namespace AirportWCL;

int main() {
    for (unsigned awdl = 0; awdl <= 1; ++awdl) {
        uint8_t caps[21] = {};
        caps[2] = 0x1e;
        caps[5] = 0x40;
        caps[9] = 2 | awdl;
        addTahoeSecurityCapabilities(caps, false);
        assert(!caps[6] && caps[9] == (2 | awdl));
        addTahoeSecurityCapabilities(caps, true);
        assert(caps[6] == 1 && caps[9] == (10 | awdl));
        assert(caps[2] == 0x1e && caps[5] == 0x40);
    }
    const uint8_t pure[] = {48,20,1,0,0,15,172,4,1,0,0,15,172,4,
                            1,0,0,15,172,8,0xcc,0};
    uint8_t request[0x2cc] = {};
    request[0x10] = 1;
    request[0x15] = 0x10;
    request[0x1c] = 1;
    request[0x20] = 'a';
    request[0x44] = 32;
    request[0x48] = 10;
    memset(request + 0x50, 'x', 32);
    request[0xd4] = sizeof(pure);
    memcpy(request + 0xd6, pure, sizeof(pure));
    request[0x214] = 1;
    request[0x21c] = 2;
    JoinRequest j = {};
    assert(decodeJoin(request, sizeof(request), j));
    preparePersonalJoin(j);
    assert(j.upperAuth == 0x1000 && isPassphrase(j));
    assert(classifyLegacyAuth(j) == LegacyAuth::Personal);
    assert(j.rsnLength == sizeof(pure) && !memcmp(j.rsn, pure, sizeof(pure)));
    j.rsnLength = 0;
    preparePersonalJoin(j);
    assert(j.upperAuth == 0x1000);
    // A malformed override must not change the requested authentication.
    j.rsnLength = sizeof(pure) - 1;
    preparePersonalJoin(j);
    assert(j.upperAuth == 0x1000 && classifyLegacyAuth(j) == LegacyAuth::Invalid);
    j.rsnLength = 0;
    j.upperAuth = 8;
    j.keyCipher = 6;
    assert(!isPassphrase(j) && classifyLegacyAuth(j) == LegacyAuth::Personal);
    // GCMP as group cipher also ends in 08. It must not be mistaken for SAE.
    const uint8_t mixed[] = {48,24,1,0,0,15,172,8,1,0,0,15,172,4,
                             2,0,0,15,172,2,0,15,172,8,0xc0,0};
    j.upperAuth = 0x1000;
    j.rsnLength = sizeof(mixed);
    memcpy(j.rsn, mixed, sizeof(mixed));
    preparePersonalJoin(j);
    assert(j.upperAuth == 0x1000 && j.rsnLength == sizeof(mixed));
    assert(!memcmp(j.rsn, mixed, sizeof(mixed)));
    j.rsn[24] = 0x80;
    preparePersonalJoin(j);
    assert(j.upperAuth == 8 && j.rsnLength == 22 && j.rsn[19] == 2);
    // Replaying the deferred request must leave the entire RSN unchanged.
    const JoinRequest prepared = j;
    preparePersonalJoin(j);
    assert(j.upperAuth == 8 && j.rsnLength == 22);
    assert(!memcmp(j.rsn, prepared.rsn, j.rsnLength));
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "wcl-security"
    subprocess.run(["clang++", "-std=c++14", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-I", str(root), "-x", "c++", "-", "-o", str(exe)],
                   input=source, text=True, check=True)
    subprocess.run([exe], check=True)
