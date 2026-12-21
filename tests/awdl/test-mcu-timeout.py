"""Inject timeouts and ownership changes into the MCU, station and BA paths."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
driver = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()


def section(first, after):
    start = driver.index(first)
    return driver[start:driver.index(after, start)]


he_flags = (root / "mtk80211/openbsd/net80211/ieee80211.h").read_text().splitlines()
methods = [
    "\n".join(line for line in he_flags if line.startswith("#define IEEE80211_HE_") and "CAP" in line),
    section("static inline uint8_t\nyy_he_bits(", "static void\nmwx_yy_sta_he_tlv("),
    section("static uint8_t\nmwx_mcu_next_seq(", "int\nmwx_mcu_send_mbuf("),
    section("static inline MwxAwdlPeer::Slot &\nmwx_awdl_slot(", "static uint32_t\tmwx_awdl_send_command"),
    section("int\nmwx_mcu_wait_resp_int(", "int\nmwx_mcu_wait_resp_msg("),
    section("static uint32_t\nmwx_awdl_send_command(", "#endif"),
    section("static bool\nmwx_awdl_peer_radio_ready(", "static void\nmwx_awdl_peer_unlock("),
    section("static void\nmwx_awdl_observe_he(", "static void\nmwx_awdl_ba_error("),
    "static MtkAwdl::AnnouncementCompletions snapshot(mwx_softc *com, uint8_t curChan) {\n"
    "MtkAwdl::AnnouncementCompletions counts; const auto &other = com->sc_awdl_second;\n"
    "const bool dataAllowed = true;\n" +
    section("\tconst auto &peer = com->sc_awdl_peer;\n\tcounts =", "\tconst auto &he = com->sc_awdl_he;") +
    "return counts; }\n",
]
with tempfile.TemporaryDirectory(dir=root / "build", prefix="awdl-timeout-") as tmp:
    out = Path(tmp)
    (out / "mcu.inc").write_text("\n".join(methods))
    exe = out / "timeout"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers", "-fsanitize=address,undefined",
                    "-I", str(out), "-I", str(root / "include"), "-I", str(root / "SimpleMtkWlan/hal_mwx"),
                    str(Path(__file__).with_name("mcu-timeout.cpp")), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
