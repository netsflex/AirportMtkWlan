"""Compile the driver's SAE state machine with host packet and HMAC adapters."""
from pathlib import Path
import random
import subprocess
import tempfile

here = Path(__file__).resolve().parent
net = here.parents[1] / 'mtk80211/openbsd/net80211'
source = (net / 'ieee80211_sae.cpp').read_text()
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp)
    # Omit only the kernel headers. The test compiles the driver's own SAE code.
    (path / 'sae-driver.inc').write_text(source[source.index('struct u256 {'):])
    subprocess.run(['clang++', '-std=c++14', '-O1', '-fsanitize=address,undefined',
                    '-fno-sanitize-recover=all', '-Wno-deprecated-declarations',
                    '-I', tmp, '-I', str(net), str(here / 'test-sae.cpp'),
                    '-o', str(path / 'test')], check=True)
    subprocess.run([str(path / 'test')], check=True)
    # Cross-check 512-bit reduction including boundary and carry cases.
    rng = random.Random(19)
    prime = 2**256 - 2**224 + 2**192 + 2**96 - 1
    cases = [0, 1, prime - 1, prime, prime + 1, prime**2 - 1, prime**2, 2**512 - 1]
    cases += [1 << i for i in range(512)]
    cases += [rng.getrandbits(512) for _ in range(10000)]
    result = subprocess.check_output([str(path / 'test'), 'reduce'],
                                     input=b''.join(x.to_bytes(64, 'little') for x in cases))
    assert result == b''.join((x % prime).to_bytes(32, 'little') for x in cases)
