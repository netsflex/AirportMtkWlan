from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
src = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()


def extract_fn(sig: str) -> str:
    idx = src.index(sig)
    start = src.index("{", idx)
    depth = 0
    for i in range(start, len(src)):
        if src[i] == "{":
            depth += 1
        elif src[i] == "}":
            depth -= 1
            if depth == 0:
                return src[idx : i + 1]
    raise RuntimeError(f"Unmatched braces for {sig}")


load_fw_fn = extract_fn("int\nmwx_load_firmware(struct mwx_softc *sc)")
init_fn = extract_fn("int\nmt7921_mcu_init(struct mwx_softc *sc)")
reg_poll_fn = extract_fn("int\nmwx_poll(")
sem_ctrl_fn = extract_fn("int\nmwx_mcu_patch_sem_ctrl(struct mwx_softc *sc, int semget)")
restart_fn = extract_fn("static int\nmwx_bootstrap_restart_download(")
poll_fn = extract_fn("static int\nmwx_bootstrap_poll_reg(")

assert "resetOnTimeout = false" in src or ", false);" in sem_ctrl_fn, \
    "mwx_mcu_patch_sem_ctrl must pass resetOnTimeout=false to avoid async mwx_reset mid-attach"
assert "preinit hardware init returned EAGAIN" in src, \
    "mwx_preinit must retry mwx_init_hardware on EAGAIN"

harness = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#define __packed __attribute__((packed))
#define MWX_HW_MT7921 0
#define MWX_HW_MT7922 1
#define MT_CONN_ON_MISC 0x1
#define MT_CONN_ON_LPCTL 0x2
#define MT_TOP_LPCR_HOST_BAND0 0x3
#define MT_TOP_LPCR_HOST_DRV_OWN 1
#define MT_TOP_LPCR_HOST_FW_OWN 2
#define MT_PCIE_MAC_PM 0x4
#define MT_PCIE_MAC_PM_L0S_DIS 1
#define PCIE_LPCR_HOST_OWN_SYNC 4
#define MT_TOP_MISC_FW_STATE 7
#define MT_TOP_MISC2_FW_PWR_ON 1
#define MT_DMA_DMA_IDX 12
#define MCU_CMD_NIC_POWER_CTRL 4
#define MT_TOP_MISC2_FW_N9_RDY 0x3
#define MT7921_ROM_PATCH "mwx-mt7961_patch_mcu_1_2_hdr"
#define MT7921_FIRMWARE_WM "mwx-mt7961_ram_code_1"
#define MT7922_ROM_PATCH "mwx-mt7922_patch_mcu_1_1_hdr"
#define MT7922_FIRMWARE_WM "mwx-mt7922_ram_code_1"
#define MT7920_ROM_PATCH "mwx-mt7961_patch_mcu_1a_2_hdr"
#define MT7920_FIRMWARE_WM "mwx-mt7961_ram_code_1a"
#define PATCH_SEC_TYPE_MASK 0xffff
#define PATCH_SEC_TYPE_INFO 0x2
#define MCU_CMD_FW_SCATTER 0xee
#define MCU_CMD_PATCH_SEM_CONTROL 0x10
#define MWX_FW_CHUNK_SIZE 4096
#define FW_FEATURE_OVERRIDE_ADDR 0x1
#define FW_FEATURE_NON_DL 0x2
#define FW_START_OVERRIDE 0x1
#define M_DEVBUF 0
#define DEVNAME(sc) "mwx0"
#define MWX_DEV_LOG(...) ((void)0)
#define DPRINTF(...) ((void)0)

typedef unsigned char u_char;

static inline uint32_t htole32(uint32_t x) { return x; }
static inline uint32_t le32toh(uint32_t x) { return x; }
static inline uint32_t be32toh(uint32_t x) { return __builtin_bswap32(x); }
static inline uint32_t htobe32(uint32_t x) { return __builtin_bswap32(x); }

struct mwx_patch_hdr {
    char build_date[16];
    char platform[4];
    uint32_t hw_sw_ver;
    uint32_t patch_ver;
    uint16_t checksum;
    uint16_t reserved;
    struct {
        uint32_t patch_ver;
        uint32_t subsys;
        uint32_t feature;
        uint32_t n_region;
        uint32_t crc;
        uint32_t reserved[11];
    } desc;
} __packed;

struct mwx_patch_sec {
    uint32_t type;
    uint32_t offs;
    uint32_t size;
    union {
        uint32_t spec[13];
        struct {
            uint32_t addr;
            uint32_t len;
            uint32_t sec_key_idx;
            uint32_t align_len;
            uint32_t reserved[9];
        } info;
    };
} __packed;

struct mwx_fw_trailer {
    uint8_t chip_id;
    uint8_t eco_code;
    uint8_t n_region;
    uint8_t format_ver;
    uint8_t format_flag;
    uint8_t reserved[2];
    char fw_ver[10];
    char build_date[15];
    uint32_t crc;
} __packed;

struct mwx_fw_region {
    uint32_t decomp_crc;
    uint32_t decomp_len;
    uint32_t decomp_blk_sz;
    uint8_t reserved[4];
    uint32_t addr;
    uint32_t len;
    uint8_t feature_set;
    uint8_t reserved1[15];
} __packed;

struct mwx_softc {
    unsigned sc_st = 0, sc_memh = 0;
    int sc_hwtype = MWX_HW_MT7921;
    int sc_detaching = 0;
    bool sc_is_mt7920 = false;
    bool sc_bootstrapping = false, sc_boot_restart_download = false, sc_dma_resetting = false;
    unsigned sc_boot_attempts = 0, sc_boot_rom_waits = 0, sc_boot_rom_timeouts = 0;
    struct { unsigned mq_regbase = 0xd4410, mq_prod = 1; } sc_txmcuq;
};

struct State {
    std::vector<int> sem_wait_rvs;
    std::vector<uint32_t> sem_vals;
    size_t sem_idx = 0;
    uint32_t lpctl = 0, misc = 0, lpctl_after = 0;
    uint32_t poll_reg = 0, poll_value = 0;
    unsigned elapsed_ms = 0, transition_ms = 0;
    int restarts = 0, restart_error = 0;
    unsigned misc_reads = 0, lpctl_reads = 0;
    bool tx_stalled = false;
    int sem_get_calls = 0;
    int sem_rel_calls = 0;
    int patch_dl_calls = 0;
    int patch_start_calls = 0;
    int wm_dl_calls = 0;
    int fw_start_calls = 0;
    int delay_calls = 0;
    int alloc_count = 0;
    int free_count = 0;
    bool saw_reset_on_timeout_true = false;
    std::string last_patch;
    std::string last_wm;
} g;

static uint64_t mwx_now_us() { return g.elapsed_ms * 1000ULL; }
static void IOSleep(unsigned ms) { g.elapsed_ms += ms; }
static uint32_t mwx_read(struct mwx_softc *sc, uint32_t reg) {
    if (reg == MT_TOP_LPCR_HOST_BAND0) return 0;
    if (reg == MT_CONN_ON_LPCTL) {
        ++g.lpctl_reads;
        return g.lpctl;
    }
    if (reg == sc->sc_txmcuq.mq_regbase + MT_DMA_DMA_IDX)
        return g.tx_stalled ? 0 : sc->sc_txmcuq.mq_prod;
    assert(reg == MT_CONN_ON_MISC);
    ++g.misc_reads;
    if (g.elapsed_ms < g.transition_ms) return 0;
    if (g.lpctl_after) g.lpctl = g.lpctl_after;
    return g.misc;
}
static uint32_t mwx_get_data_mode(struct mwx_softc *, uint32_t) { return 0; }
static uint32_t mwx_mcu_gen_dl_mode(uint8_t) { return 0; }
static void delay(int) { g.delay_calls++; }

static int loadfirmware(const char *name, u_char **buf, size_t *len) {
    g.alloc_count++;
    if (strstr(name, "patch")) {
        g.last_patch = name;
        size_t total = sizeof(mwx_patch_hdr) + sizeof(mwx_patch_sec) + 16;
        u_char *p = (u_char *)calloc(1, total);
        auto *hdr = (mwx_patch_hdr *)p;
        hdr->desc.n_region = htobe32(1);
        auto *sec = (mwx_patch_sec *)(p + sizeof(mwx_patch_hdr));
        sec->type = htobe32(PATCH_SEC_TYPE_INFO);
        sec->offs = htobe32((uint32_t)(sizeof(mwx_patch_hdr) + sizeof(mwx_patch_sec)));
        sec->info.addr = htobe32(0x900000);
        sec->info.len = htobe32(16);
        *buf = p;
        *len = total;
        return 0;
    }
    g.last_wm = name;
    size_t total = 16 + sizeof(mwx_fw_region) + sizeof(mwx_fw_trailer);
    u_char *p = (u_char *)calloc(1, total);
    auto *fwhdr = (mwx_fw_trailer *)(p + total - sizeof(mwx_fw_trailer));
    fwhdr->n_region = 1;
    auto *reg = (mwx_fw_region *)((u_char *)fwhdr - sizeof(mwx_fw_region));
    reg->addr = htole32(0x100000);
    reg->len = htole32(16);
    *buf = p;
    *len = total;
    return 0;
}

static void free(void *p, int, size_t) {
    g.free_count++;
    std::free(p);
}

static int mwx_mcu_send_msg(struct mwx_softc *, uint32_t cmd, void *data, size_t len, int *seq) {
    if (cmd == MCU_CMD_NIC_POWER_CTRL) {
        assert(!seq && len == 4 && !memcmp(data, "\x01\0\0\0", 4));
        ++g.restarts;
        return g.restart_error;
    }
    assert(cmd == MCU_CMD_PATCH_SEM_CONTROL);
    uint32_t op = *(uint32_t *)data;
    if (op == 1)
        g.sem_get_calls++;
    else
        g.sem_rel_calls++;
    *seq = 1;
    return 0;
}

static int mwx_mcu_wait_resp_int(struct mwx_softc *, uint32_t, int, uint32_t *val, bool resetOnTimeout = true) {
    if (resetOnTimeout)
        g.saw_reset_on_timeout_true = true;
    size_t idx = g.sem_idx < g.sem_wait_rvs.size() ? g.sem_idx : g.sem_wait_rvs.size() - 1;
    int rv = g.sem_wait_rvs[idx];
    if (val)
        *val = g.sem_vals[idx];
    g.sem_idx++;
    return rv;
}

static int mwx_mcu_init_download(struct mwx_softc *, uint32_t addr, uint32_t, uint32_t) {
    if (addr == 0x900000)
        g.patch_dl_calls++;
    else
        g.wm_dl_calls++;
    return 0;
}

static int mwx_mcu_send_firmware(struct mwx_softc *, int, u_char *, size_t, size_t) { return 0; }
static int mwx_mcu_start_patch(struct mwx_softc *) { g.patch_start_calls++; return 0; }
static int mwx_mcu_start_firmware(struct mwx_softc *, uint32_t, uint32_t) { g.fw_start_calls++; return 0; }
static unsigned mwx_reg_addr(mwx_softc *, unsigned reg) { return reg; }
static unsigned bus_space_read_4(unsigned, unsigned, unsigned reg) {
    if (reg == g.poll_reg) return g.poll_value;
    return reg == MT_CONN_ON_MISC ? MT_TOP_MISC2_FW_N9_RDY : 0;
}
static void mwx_write(mwx_softc *, unsigned, unsigned) {}
static void mwx_set(mwx_softc *, unsigned, unsigned) {}
static int mt7921_mcu_get_nic_capability(mwx_softc *) { return 0; }
static int mt7921_mcu_fw_log_2_host(mwx_softc *, int) { return 0; }

int mwx_mcu_patch_sem_ctrl(struct mwx_softc *sc, int semget);

""" + "\n\n".join((reg_poll_fn, poll_fn, load_fw_fn, sem_ctrl_fn, restart_fn, init_fn)) + r"""

int main() {
    mwx_softc sc;

    // 1. Contention (PATCH_NOT_DL_SEM_FAIL x3) then acquired -> uploads patch, releases sem, uploads WM
    g = State{};
    g.sem_wait_rvs = {0, 0, 0, 0, 0};
    g.sem_vals     = {0, 0, 0, 2, 3}; // FAIL x3, SUCCESS, REL_SUCCESS
    assert(mwx_load_firmware(&sc) == 0);
    assert(g.sem_get_calls == 4);
    assert(g.sem_rel_calls == 1);
    assert(g.patch_dl_calls == 1);
    assert(g.patch_start_calls == 1);
    assert(g.wm_dl_calls == 1);
    assert(g.fw_start_calls == 1);
    assert(g.alloc_count == g.free_count);
    assert(!g.saw_reset_on_timeout_true);

    // 2. Contention (x2) then PATCH_IS_DL (already downloaded by BT) -> skips patch & release, uploads WM
    g = State{};
    g.sem_wait_rvs = {0, 0, 0};
    g.sem_vals     = {0, 0, 1}; // FAIL x2, PATCH_IS_DL
    assert(mwx_load_firmware(&sc) == 0);
    assert(g.sem_get_calls == 3);
    assert(g.sem_rel_calls == 0);
    assert(g.patch_dl_calls == 0);
    assert(g.patch_start_calls == 0);
    assert(g.wm_dl_calls == 1);
    assert(g.fw_start_calls == 1);
    assert(g.alloc_count == g.free_count);

    // 3. Persistent contention exhausts 10 attempts cleanly without releasing or leaking
    g = State{};
    g.sem_wait_rvs = {0};
    g.sem_vals     = {0}; // always PATCH_NOT_DL_SEM_FAIL
    assert(mwx_load_firmware(&sc) == EAGAIN);
    assert(g.sem_get_calls == 10);
    assert(g.sem_rel_calls == 0);
    assert(g.delay_calls == 9);
    assert(g.alloc_count == g.free_count);

    // 4. ETIMEDOUT returns immediately without resetOnTimeout=true so mwx_init_hardware recovers cleanly
    g = State{};
    g.sem_wait_rvs = {ETIMEDOUT};
    g.sem_vals     = {0};
    assert(mwx_load_firmware(&sc) == ETIMEDOUT);
    assert(g.sem_get_calls == 1);
    assert(g.sem_rel_calls == 0);
    assert(!g.saw_reset_on_timeout_true);
    assert(g.alloc_count == g.free_count);

    // 5. Detaching stops retry loop immediately
    sc.sc_detaching = 1;
    g = State{};
    g.sem_wait_rvs = {0};
    g.sem_vals     = {0};
    assert(mwx_load_firmware(&sc) == EAGAIN);
    assert(g.sem_get_calls == 1);
    assert(g.delay_calls == 0);

    // 6. MT7920 selects 1a firmware blobs while reusing MT7921 path
    sc = mwx_softc{};
    sc.sc_is_mt7920 = true;
    g = State{};
    g.sem_wait_rvs = {0, 0};
    g.sem_vals     = {2, 3}; // SUCCESS, REL_SUCCESS
    assert(mwx_load_firmware(&sc) == 0);
    assert(g.last_patch == MT7920_ROM_PATCH);
    assert(g.last_wm == MT7920_FIRMWARE_WM);
    assert(g.alloc_count == g.free_count);

    // Nonzero MISC, runtime reloads and earlier chips keep their original path.
    auto prepare = [&] {
        sc = mwx_softc{};
        sc.sc_hwtype = MWX_HW_MT7922;
        sc.sc_bootstrapping = true;
        sc.sc_boot_attempts = 1;
        g = State{};
        g.sem_wait_rvs = {0, 0};
        g.sem_vals = {2, 3};
    };
    // Both ownership and firmware-ready polls must distinguish a lost BAR
    // from a timeout. Runtime polls retain the original masked comparison.
    for (unsigned reg : {MT_TOP_LPCR_HOST_BAND0, MT_CONN_ON_MISC}) {
        for (bool boot : {false, true}) {
            for (bool gone : {false, true}) {
                prepare();
                sc.sc_bootstrapping = boot;
                g.misc = MT_TOP_MISC2_FW_PWR_ON;
                g.poll_reg = reg;
                g.poll_value = gone ? UINT32_MAX :
                    (reg == MT_TOP_LPCR_HOST_BAND0 ? MT_TOP_LPCR_HOST_FW_OWN : 0);
                int expected = EIO;
                if (gone && boot) expected = ENXIO;
                if (gone && !boot && reg == MT_CONN_ON_MISC) expected = 0;
                assert(mt7921_mcu_init(&sc) == expected);
                assert(g.fw_start_calls == (reg == MT_CONN_ON_MISC));
                assert(g.alloc_count == g.free_count);
            }
        }
    }
    for (uint32_t misc : {1u, 2u, 4u, 0x100u, 0x103u}) {
        prepare();
        g.misc = misc;
        assert(!mwx_load_firmware(&sc));
        assert(g.sem_get_calls == (misc == 0x103 ? 0 : 1));
        assert(!g.lpctl_reads && !g.elapsed_ms && !sc.sc_boot_rom_waits);
    }
    for (bool runtime : {false, true}) {
        prepare();
        sc.sc_hwtype = runtime ? MWX_HW_MT7922 : MWX_HW_MT7921;
        sc.sc_bootstrapping = !runtime;
        assert(!mwx_load_firmware(&sc) && g.sem_get_calls == 1);
        assert(!g.lpctl_reads && !g.elapsed_ms && !sc.sc_boot_rom_waits);
    }

    // A delayed ROM can become ready on the last poll with unrelated bits set.
    prepare();
    g.transition_ms = 500;
    g.misc = 0x101;
    assert(!mwx_load_firmware(&sc) && g.sem_get_calls == 1 && g.fw_start_calls == 1);
    assert(g.elapsed_ms == 500 && g.lpctl_reads >= 2);
    assert(sc.sc_boot_rom_waits == 1 && !sc.sc_boot_rom_timeouts);

    // N9 may complete initialization without exposing the intermediate ROM state.
    for (uint32_t misc : {3u, 0x103u}) {
        prepare();
        g.transition_ms = misc == 3 ? 2 : 500;
        g.misc = misc;
        assert(!mwx_load_firmware(&sc) && g.elapsed_ms == g.transition_ms);
        assert(sc.sc_boot_rom_waits == 1 && !sc.sc_boot_rom_timeouts);
        assert(!g.alloc_count && !g.sem_get_calls && !g.fw_start_calls);
    }

    // A pre-command failure must not trigger the lost-reply recovery path.
    auto blocked = [&](int expected) {
        assert(mwx_load_firmware(&sc) == expected);
        assert(!g.alloc_count && !g.sem_get_calls && !g.sem_rel_calls);
        assert(!sc.sc_boot_restart_download && !g.restarts);
    };
    prepare();
    g.transition_ms = 1;
    g.misc = 5; // PWR_ON bit alone is insufficient.
    blocked(ETIMEDOUT);
    assert(g.elapsed_ms == 500 && sc.sc_boot_rom_waits == 1 && sc.sc_boot_rom_timeouts == 1);
    ++sc.sc_boot_attempts;
    g.transition_ms = 503;
    g.misc = 1;
    assert(!mwx_load_firmware(&sc) && g.sem_get_calls == 1);
    assert(sc.sc_boot_rom_waits == 2 && sc.sc_boot_rom_timeouts == 1 && !g.restarts);
    for (unsigned ms : {0u, 3u}) {
        prepare();
        g.transition_ms = ms;
        g.misc = UINT32_MAX;
        blocked(ENXIO);
        assert(g.elapsed_ms == ms && sc.sc_boot_rom_waits == (ms != 0) && !sc.sc_boot_rom_timeouts);
    }
    for (uint32_t lpctl : {4u, UINT32_MAX}) {
        prepare();
        g.lpctl = lpctl;
        blocked(ENXIO);
        assert(!g.elapsed_ms && !sc.sc_boot_rom_timeouts);

        prepare();
        g.transition_ms = 4;
        g.misc = lpctl == 4 ? 1 : 0x103;
        g.lpctl_after = lpctl;
        blocked(ENXIO);
        assert(g.elapsed_ms == 4 && g.lpctl_reads >= 2 && !sc.sc_boot_rom_timeouts);
    }
    for (bool detach : {false, true}) {
        prepare();
        sc.sc_detaching = detach;
        sc.sc_dma_resetting = !detach;
        blocked(ENXIO);
        assert(!g.lpctl_reads && !g.elapsed_ms);
    }

    // A missing acquire reply is distinct from a busy semaphore or a lost release.
    for (int path = 0; path < 5; ++path) {
        g = State{};
        sc = mwx_softc{};
        sc.sc_bootstrapping = path != 1;
        sc.sc_hwtype = path == 2 ? MWX_HW_MT7921 : MWX_HW_MT7922;
        sc.sc_boot_attempts = 1;
        g.sem_wait_rvs = {path == 3 ? 0 : ETIMEDOUT};
        g.sem_vals = {0};
        assert(mwx_mcu_patch_sem_ctrl(&sc, path != 4) == (path == 3 ? EAGAIN : ETIMEDOUT));
        assert(sc.sc_boot_restart_download == (path == 0));
        if (path) {
            assert(!mwx_bootstrap_restart_download(&sc) && !g.restarts);
            continue;
        }
        assert(mwx_bootstrap_restart_download(&sc) == ENXIO);
        ++sc.sc_boot_attempts;
        g.lpctl = 4;
        assert(mwx_bootstrap_restart_download(&sc) == ENXIO && !g.restarts);
        g.lpctl = 0;
        g.restart_error = EIO;
        assert(mwx_bootstrap_restart_download(&sc) == EIO && !g.misc_reads);
        g.restart_error = 0;
        g.tx_stalled = true;
        assert(mwx_bootstrap_restart_download(&sc) == ETIMEDOUT && !g.misc_reads);
        assert(g.elapsed_ms == 1000);
        g.tx_stalled = false;
        assert(mwx_bootstrap_restart_download(&sc) == ETIMEDOUT && sc.sc_boot_restart_download);
        assert(g.elapsed_ms == 2000);
        g.misc = MT_TOP_MISC2_FW_PWR_ON;
        g.lpctl_after = PCIE_LPCR_HOST_OWN_SYNC;
        assert(mwx_bootstrap_restart_download(&sc) == ENXIO && sc.sc_boot_restart_download);
        g.lpctl_after = 0;
        g.lpctl = 0;
        assert(!mwx_bootstrap_restart_download(&sc) && !sc.sc_boot_restart_download);
        assert(!mwx_bootstrap_restart_download(&sc) && g.restarts == 5 && g.elapsed_ms == 2000);
        assert(g.sem_get_calls == 1 && !g.sem_rel_calls && !g.patch_dl_calls);
    }
    std::puts("OK: ROM readiness, firmware semaphore retry, ROM restart and PATCH_IS_DL tests passed");
    return 0;
}
"""

with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "firmware-semaphore"
    subprocess.run(["clang++", "-std=gnu++14", "-Wall", "-Wextra", "-Wno-sign-compare",
                    "-fsanitize=address,undefined", "-x", "c++", "-", "-o", str(exe)],
                   input=harness, text=True, check=True)
    subprocess.run([exe], check=True)
