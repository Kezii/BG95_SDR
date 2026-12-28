/*
 * dsp_edl_engine.c -- Volatile Hexagon QDSP6v67 SDR Engine for BG95SDR.
 *
 * Compiled with `clang --target=hexagon-unknown-none-elf -mv67 -O2 -ffreestanding`.
 *
 * Two link targets share this exact engine:
 *   1. Real-hardware OCIMEM volatile EDL binary (`bg95_dsp_edl.bin` @ 0x08620000):
 *        - SdrSmemCtrl ("SDRC") @ 0x08610000
 *        - IQRN ring header     @ 0x08610110 (base_off = 0x0210, size = 0x8000)
 *        - IQRN ring data       @ 0x08610210..0x0861820F
 *   2. QEMU `mdm9205` verification ELF (`bg95_dsp_edl.elf` @ 0x80000000, -DQEMU_DDR_SMEM):
 *        - SdrSmemCtrl ("SDRC") @ 0x81E77C00 (SMEM PA 0x81E52000 + 0x25C00)
 *        - IQRN ring header     @ 0x81E77D10 (base_off = 0x25E10, size = 0x10000)
 *        - IQRN ring data       @ 0x81E77E10..0x81E87E0F
 *
 * Performs:
 *   - SdrSmemCtrl ("SDRC") and IQRN ring initialization
 *   - Continuous dsp_heartbeat incrementing + UNIV_STMR timestamp reads
 *   - Direct silicon hardware MIPI RFFE master (`0x0431FD14 + bus*0x1C`,
 *     busy poll `0x0431FD08` bits 8:6, CCS M3 reset hold `0x0431FC04 = 0`)
 *     for `ctrl->rffe_req_seq` & HWID `0x21B` SDR105 (`0x09`) / IOTFE (`0x0A`) /
 *     QM52042 (`0x0E`) RX-only programming (TX PA strictly OFF)
 *   - Live RXFE (`0x04360000`) / MEMPOOL (`0x04330000` / `0x043A0000`) CS16
 *     capture path when `STREAM_FLAG_TEST_TONE` is clear
 *   - Coherent fixed-point Q15 complex NCO CS16 test-tone mode when
 *     `STREAM_FLAG_TEST_TONE` is set (default in QEMU verification ELF)
 */

#include <stdint.h>

#ifdef QEMU_DDR_SMEM
#define IPC_BASE_ADDR       0x81E52000u
#define SDR_CTRL_ADDR       0x81E77C00u
#define IQRN_HDR_ADDR       0x81E77D10u
#define IQRN_DATA_OFF       0x00025E10u
#define IQRN_DATA_ADDR      0x81E77E10u
#define IQRN_RING_SIZE      0x00010000u
#else
#define IPC_BASE_ADDR       0x08621000u
#define SDR_CTRL_ADDR       0x08621000u
#define IQRN_HDR_ADDR       0x08621110u
#define IQRN_DATA_OFF       0x00000210u
#define IQRN_DATA_ADDR      0x08621210u
#define IQRN_RING_SIZE      0x00007000u
#endif

/* ---- MDM9205 MSS_TOP Silicon Physical Addresses (MMUEN=0) ---- */
#define CCS_BASE_PA         0x04300000u
#define CCS_RESET_CTRL_PA   0x0431FC04u /* write 0 to hold CCS M3 for direct RFFE */
#define CCS_RFFE_BUSY_PA    0x0431FD08u /* RO busy bitmap: bits [8:6] = bus 2..0 */
#define CCS_RFFE_M0_BASE_PA 0x0431FD14u /* RFFE_MASTER[bus] = +bus * 0x1C (+0 CMD, +4 DATA) */
#define CCS_RFFE_STRIDE     0x0000001Cu

#define UNIV_STMR_ADDR      0x04328980u /* UNIV_STMR (0x04328800) + 0x180 19.2 MHz [P] */

#define MEMPOOL_PHY_BASE_PA 0x04330000u /* QEMU/BG95SDR MEMPOOL_PHY DTR sample ring */
#define MP_PHY_ID_VER_OFF   0x0000u
#define MP_PHY_ID_MAGIC     0x92050100u
#define MP_CTRL_OFF         0x0100u
#define MP_BANK_SEL_OFF     0x0104u
#define MP_SAMPLE_RATE_OFF  0x0108u
#define MP_RX0_LEVEL_OFF    0x0114u
#define MP_RX_DATA_PORT_OFF 0x0140u

#define RXFE_TOP_BASE_PA    0x04360000u
#define RXFE_WB_BASE_PA     0x04364000u
#define RXFE_NB0_BASE_PA    0x04370000u
#define RXFE_BRDG_BASE_PA   0x0437F000u
#define MEMPOOL_SRAM_PA     0x043A0000u /* Direct MEMPOOL sample SRAM aperture */
#define MEMPOOL_SRAM_MASK   0x00003FFCu /* 16 KiB wrap, 4-byte CS16 aligned */

/* Authentic BG95-M3 HWID 0x21B MIPI RFFE USIDs */
#define USID_SDR105         0x09u /* Bus 0: Qualcomm SDR105 RFIC */
#define USID_IOTFE          0x0Au /* Bus 1: Qualcomm IOTFE (QFE/PA/ASM) */
#define USID_QM52042        0x0Eu /* Bus 1: Qorvo QM52042 FEM */

#define SDR_CTRL_MAGIC      0x43524453u /* "SDRC" */
#define SDR_CTRL_VERSION    1u
#define IQRN_MAGIC          0x4E524951u /* "IQRN" */
#define IQRN_VERSION        1u

#define CS16_PAIRS_PER_BLK  124u
#define BLOCK_BYTES         (CS16_PAIRS_PER_BLK * 4u) /* 496 bytes */

#define STREAM_STOP         0u
#define STREAM_RX           1u
#define STREAM_TX           2u
#define STREAM_DUPLEX       3u

#define STREAM_FLAG_FRAMED  (1u << 0)
#define STREAM_FLAG_TONE    (1u << 1)

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t cmd_seq;
    uint32_t ack_seq;
    uint64_t rx_freq_hz;
    uint64_t tx_freq_hz;
    uint32_t rx_rate_hz;
    uint32_t tx_rate_hz;
    uint32_t rx_bw_hz;
    uint32_t tx_bw_hz;
    int32_t  rx_gain_mdb;
    int32_t  lna_gain_mdb;
    int32_t  vga_gain_mdb;
    int32_t  tia_gain_mdb;
    int32_t  tx_gain_mdb;
    uint32_t rx_ant;
    uint32_t tx_ant;
    uint32_t agc_enable;
    uint32_t dc_offset_enable;
    uint32_t stream_mode;
    uint32_t stream_flags;
    uint32_t rffe_req_seq;
    uint32_t rffe_ack_seq;
    uint32_t rffe_bus_usid;
    uint32_t rffe_addr;
    uint32_t rffe_val_rw;
    uint32_t rffe_resp_val_status;
    uint32_t dsp_status;
    uint32_t dsp_heartbeat;
    uint32_t rffe_ops;
    uint32_t rx_frames;
    uint32_t rx_drops;
    uint32_t tx_frames;
    uint32_t tx_underruns;
} SdrSmemCtrl;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t base_off;
    uint32_t size;
    uint32_t head;
    uint32_t tail;
    uint32_t seq;
    uint32_t format;
    uint32_t overflow;
    uint32_t block_bytes;
    uint32_t crc16;
    uint32_t reserved;
} IqrnHeader;

/* Exact layout assertions matching hal/bg95-hal/src/sdr_proto.rs */
_Static_assert(sizeof(SdrSmemCtrl) == 0x90, "SdrSmemCtrl size mismatch");
_Static_assert(sizeof(IqrnHeader) == 0x30, "IqrnHeader size mismatch");

/* Quarter-wave Q15 sine lookup table: round(32767 * sin(k * pi / 128)), k = 0..64 */
static const int16_t SIN_Q15_QUARTER[65] = {
        0,   804,  1608,  2410,  3212,  4011,  4808,  5602,
     6393,  7179,  7962,  8739,  9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
    18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
    27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
    30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
    32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
    32767
};

#ifndef QEMU_DDR_SMEM
/* Proven SDR105 fine-gain LUT values (`0x8EDC..0x8EF0`, +1 dB steps) */
static const uint16_t SDR105_FINE_LUT_VALS[6] = {
    0x004Fu, 0x0059u, 0x0064u, 0x0070u, 0x007Eu, 0x008Du
};
#endif

static inline void dsp_barrier(void) {
    __asm__ volatile("barrier\n\t" ::: "memory");
}

static inline uint32_t mmio_read32(uint32_t addr) {
    return *(volatile uint32_t *)addr;
}

static inline void mmio_write32(uint32_t addr, uint32_t val) {
    *(volatile uint32_t *)addr = val;
}

static inline int16_t sin_q15(uint8_t idx) {
    uint8_t q = idx >> 6;
    uint8_t i = idx & 0x3Fu;
    switch (q) {
        case 0:  return SIN_Q15_QUARTER[i];
        case 1:  return SIN_Q15_QUARTER[64u - i];
        case 2:  return (int16_t)(-SIN_Q15_QUARTER[i]);
        default: return (int16_t)(-SIN_Q15_QUARTER[64u - i]);
    }
}

static inline int16_t cos_q15(uint8_t idx) {
    return sin_q15((uint8_t)(idx + 64u));
}

static inline uint32_t read_univ_stmr(void) {
    return mmio_read32(UNIV_STMR_ADDR);
}

/* ---- Direct Hardware MIPI RFFE Master (`0x0431FD14 + bus*0x1C`) ---- */

static int rffe_wait_idle(uint8_t bus) {
    uint32_t mask = 1u << (6u + (uint32_t)(bus & 3u));
    for (uint32_t i = 0; i < 4096u; i++) {
        if ((mmio_read32(CCS_RFFE_BUSY_PA) & mask) == 0u) {
            return 1;
        }
    }
    return 0;
}

static uint8_t rffe_direct_rw(
    uint8_t bus,
    uint8_t usid,
    uint16_t addr,
    uint8_t val,
    uint8_t is_read,
    uint8_t *status_out
) {
    if (bus > 2u) {
        *status_out = 1u;
        return 0u;
    }
    uint32_t cmd_pa = CCS_RFFE_M0_BASE_PA + (uint32_t)bus * CCS_RFFE_STRIDE;
    uint32_t data_pa = cmd_pa + 4u;

    /* Hold CCS M3 in reset for direct DSP MIPI RFFE master access */
    mmio_write32(CCS_RESET_CTRL_PA, 0u);
    dsp_barrier();

    if (!rffe_wait_idle(bus)) {
        *status_out = 2u;
        return 0u;
    }

    if (addr <= 0x1Fu) {
        /* Mode 1 standard 5-bit register R/W */
        uint32_t base = is_read ? 0x44010000u : 0x40000000u;
        uint32_t cmd = base | (((uint32_t)(usid & 0x0Fu)) << 22);
        uint32_t data = (((uint32_t)(addr & 0xFFu)) << 8) | (uint32_t)val;
        mmio_write32(cmd_pa, cmd);
        dsp_barrier();
        mmio_write32(data_pa, data);
    } else {
        /* Mode 2 Extended (8-bit) or Extended-Long (16-bit) */
        mmio_write32(cmd_pa, is_read ? 0x00030000u : 0x00020000u);
        dsp_barrier();
        if (!is_read) {
            mmio_write32(data_pa, (uint32_t)val);
            dsp_barrier();
        }
        uint32_t mode = (addr <= 0xFFu) ? 2u : 3u;
        uint32_t cmd = (mode << 28)
                     | (((uint32_t)(usid & 0x0Fu)) << 22)
                     | (1u << 17)
                     | (((uint32_t)(is_read ? 1u : 0u)) << 16)
                     | (uint32_t)addr;
        mmio_write32(cmd_pa, cmd);
    }
    dsp_barrier();

    if (!rffe_wait_idle(bus)) {
        *status_out = 2u;
        return 0u;
    }

    *status_out = 0u;
    if (is_read) {
        return (uint8_t)(mmio_read32(data_pa) & 0xFFu);
    }
    return val;
}

#ifndef QEMU_DDR_SMEM
static void rffe_sdr105_wr32(uint16_t addr, uint32_t data) {
    uint32_t cmd_pa = CCS_RFFE_M0_BASE_PA; /* Bus 0: SDR105 */
    uint32_t data_pa = cmd_pa + 4u;
    if (!rffe_wait_idle(0u)) {
        return;
    }
    mmio_write32(cmd_pa, 0x00020000u);
    dsp_barrier();
    mmio_write32(data_pa, data);
    dsp_barrier();
    uint32_t cmd = (3u << 28)
                 | ((uint32_t)USID_SDR105 << 22)
                 | (3u << 18) /* 4 bytes */
                 | (1u << 17)
                 | (uint32_t)addr;
    mmio_write32(cmd_pa, cmd);
    dsp_barrier();
    (void)rffe_wait_idle(0u);
}

/* Program RX-only front-end + SDR105 fine gain + RXFE arm on live silicon.
 * Keeps SDR105 TX gate (0x8A00) and IOTFE/QM52042 PAs strictly OFF. */
static uint32_t apply_silicon_rx_config(volatile SdrSmemCtrl *ctrl) {
    uint32_t ops = 0u;
    uint8_t st = 0u;

    /* Ensure TX stays muted on SDR105 (0x8A00=0), IOTFE (0x00=0), QM52042 (0x00=0) */
    mmio_write32(CCS_RESET_CTRL_PA, 0u);
    dsp_barrier();
    rffe_sdr105_wr32(0x8A00u, 0u);
    ops++;
    (void)rffe_direct_rw(1u, USID_IOTFE, 0x00u, 0x00u, 0u, &st);
    (void)rffe_direct_rw(1u, USID_IOTFE, 0x1Cu, 0x01u, 0u, &st);
    (void)rffe_direct_rw(1u, USID_QM52042, 0x00u, 0x00u, 0u, &st);
    (void)rffe_direct_rw(1u, USID_QM52042, 0x1Cu, 0x07u, 0u, &st);
    ops += 4u;

    /* Select low-band vs mid-band IOTFE/QM52042 RX switch */
    uint8_t asm_r01 = (ctrl->rx_freq_hz >= 1400000000ull) ? 0x08u : 0x06u;
    (void)rffe_direct_rw(1u, USID_QM52042, 0x02u, 0x05u, 0u, &st);
    (void)rffe_direct_rw(1u, USID_QM52042, 0x1Cu, 0x01u, 0u, &st);
    (void)rffe_direct_rw(1u, USID_IOTFE, 0x0Bu, 0x0Cu, 0u, &st);
    (void)rffe_direct_rw(1u, USID_IOTFE, 0x01u, asm_r01, 0u, &st);
    (void)rffe_direct_rw(1u, USID_IOTFE, 0x1Cu, 0x01u, 0u, &st);
    ops += 5u;

    /* Map RX gain (0..78000 mdB) to SDR105 fine-gain LUT G0..G5 */
    int32_t g = ctrl->rx_gain_mdb;
    if (g < 0) g = 0;
    if (g > 78000) g = 78000;
    uint32_t step = (uint32_t)((g >> 10) / 13);
    if (step > 5u) step = 5u;
    uint32_t idx = 5u - step;
    rffe_sdr105_wr32((uint16_t)(0x8EDCu + idx * 4u), (uint32_t)SDR105_FINE_LUT_VALS[idx]);
    ops++;

    /* Configure RXFE top/WB/NB0 for live capture if RX active */
    if (ctrl->stream_mode == STREAM_RX || ctrl->stream_mode == STREAM_DUPLEX) {
        mmio_write32(RXFE_TOP_BASE_PA + 0x000u, 1u);
        mmio_write32(RXFE_TOP_BASE_PA + 0x004u, 1u);
        mmio_write32(RXFE_WB_BASE_PA + 0x040u, 1u);
        mmio_write32(RXFE_WB_BASE_PA + 0x044u, 0x0A01u);
        mmio_write32(RXFE_WB_BASE_PA + 0x03Cu, 0x45u);
        mmio_write32(RXFE_NB0_BASE_PA + 0x0B4u, 0x10u);
        if (mmio_read32(MEMPOOL_PHY_BASE_PA + MP_PHY_ID_VER_OFF) == MP_PHY_ID_MAGIC) {
            mmio_write32(MEMPOOL_PHY_BASE_PA + MP_BANK_SEL_OFF, 0u);
            mmio_write32(MEMPOOL_PHY_BASE_PA + MP_SAMPLE_RATE_OFF, ctrl->rx_rate_hz);
        }
    } else {
        mmio_write32(RXFE_WB_BASE_PA + 0x03Cu, 0x44u);
        mmio_write32(RXFE_BRDG_BASE_PA + 0x040u, 0u);
    }
    dsp_barrier();
    return ops;
}
#endif

static void init_ipc_and_ring(volatile SdrSmemCtrl *ctrl, volatile IqrnHeader *ring) {
    if (ctrl->magic != SDR_CTRL_MAGIC) {
        ctrl->magic = SDR_CTRL_MAGIC;
        ctrl->version = SDR_CTRL_VERSION;
        ctrl->cmd_seq = 0u;
        ctrl->ack_seq = 0u;
        ctrl->rx_freq_hz = 915000000ull;
        ctrl->tx_freq_hz = 915000000ull;
        ctrl->rx_rate_hz = 1920000u;
        ctrl->tx_rate_hz = 1920000u;
        ctrl->rx_bw_hz = 1400000u;
        ctrl->tx_bw_hz = 1400000u;
        ctrl->rx_gain_mdb = 30000;
        ctrl->lna_gain_mdb = 18000;
        ctrl->vga_gain_mdb = 12000;
        ctrl->tia_gain_mdb = 0;
        ctrl->tx_gain_mdb = 0;
        ctrl->rx_ant = 0u;
        ctrl->tx_ant = 2u;
        ctrl->agc_enable = 0u;
        ctrl->dc_offset_enable = 1u;
#ifdef QEMU_DDR_SMEM
        /* In standalone QEMU DSP verification, start RX streaming immediately so
         * pmemsave proves both SdrSmemCtrl and IQRN CS16 sample production. */
        ctrl->stream_mode = STREAM_RX;
        ctrl->stream_flags = STREAM_FLAG_FRAMED | STREAM_FLAG_TONE;
#else
        ctrl->stream_mode = STREAM_STOP;
        ctrl->stream_flags = STREAM_FLAG_FRAMED;
#endif
        ctrl->rffe_req_seq = 0u;
        ctrl->rffe_ack_seq = 0u;
    }

    ctrl->dsp_status = 1u;
    ctrl->dsp_heartbeat = 1u;
    ctrl->rffe_ops = 0u;
    ctrl->rx_frames = 0u;
    ctrl->rx_drops = 0u;
    ctrl->tx_frames = 0u;
    ctrl->tx_underruns = 0u;

    /* Initialize IQRN ring header: 16SC (fmt=1), dec=0, rate=1920 kHz */
    ring->magic = IQRN_MAGIC;
    ring->version = IQRN_VERSION;
    ring->base_off = IQRN_DATA_OFF;
    ring->size = IQRN_RING_SIZE;
    ring->head = 0u;
    ring->tail = 0u;
    ring->seq = 0u;
    ring->format = (1u << 24) | 1920u;
    ring->overflow = 0u;
    ring->block_bytes = BLOCK_BYTES;
    ring->crc16 = 0u;
    ring->reserved = 0u;
    dsp_barrier();
}

static void emit_tone_cs16_block(
    volatile SdrSmemCtrl *ctrl,
    volatile IqrnHeader *ring,
    uint32_t *nco_phase,
    int32_t gain_mdb,
    uint32_t stmr_ts
) {
    uint32_t head = ring->head;
    uint32_t tail = ring->tail;
    uint32_t used = head - tail;
    if (used + BLOCK_BYTES > IQRN_RING_SIZE) {
        ring->overflow = ring->overflow + 1u;
        ctrl->rx_drops = ctrl->rx_drops + 1u;
        return;
    }

    int32_t clamped = gain_mdb;
    if (clamped < 0) clamped = 0;
    if (clamped > 78000) clamped = 78000;
    /* Scale gain 0..78 dB -> Q15 amplitude 1024..28024 without hardware divide */
    int32_t amp = 1024 + ((clamped >> 10) * 354);
    if (amp > 28024) amp = 28024;

    volatile uint8_t *ring_mem = (volatile uint8_t *)IQRN_DATA_ADDR;
    uint32_t mask = IQRN_RING_SIZE - 1u;
    uint32_t off = head & mask;
    uint32_t phase = *nco_phase;
    const uint32_t step = (1u << 28); /* +fs/16 complex exponential */

    for (uint32_t i = 0; i < CS16_PAIRS_PER_BLK; i++) {
        uint8_t idx = (uint8_t)(phase >> 24);
        phase += step;
        int16_t iv = (int16_t)(((int32_t)cos_q15(idx) * amp) >> 15);
        int16_t qv = (int16_t)(((int32_t)sin_q15(idx) * amp) >> 15);
        uint32_t packed = ((uint32_t)(uint16_t)iv) | (((uint32_t)(uint16_t)qv) << 16);

        volatile uint32_t *slot = (volatile uint32_t *)(ring_mem + off);
        *slot = packed;
        off = (off + 4u) & mask;
    }

    *nco_phase = phase;
    dsp_barrier();

    ring->head = head + BLOCK_BYTES;
    dsp_barrier();
    ring->seq = ring->seq + 1u;
    ring->reserved = stmr_ts;
    ctrl->rx_frames = ctrl->rx_frames + 1u;
    dsp_barrier();
}

/* Live RXFE / MEMPOOL CS16 sample reader for non-tone RX mode.
 * Reads 124 packed CS16 pairs (496 B) from MEMPOOL_PHY (0x04330000) when present,
 * or directly from the MEMPOOL capture SRAM window (0x043A0000) after RXFE arm. */
static void emit_live_rxfe_mempool_block(
    volatile SdrSmemCtrl *ctrl,
    volatile IqrnHeader *ring,
    uint32_t *mempool_off,
    uint32_t stmr_ts
) {
    uint32_t head = ring->head;
    uint32_t tail = ring->tail;
    uint32_t used = head - tail;
    if (used + BLOCK_BYTES > IQRN_RING_SIZE) {
        ring->overflow = ring->overflow + 1u;
        ctrl->rx_drops = ctrl->rx_drops + 1u;
        return;
    }

    volatile uint8_t *ring_mem = (volatile uint8_t *)IQRN_DATA_ADDR;
    uint32_t mask = IQRN_RING_SIZE - 1u;
    uint32_t off = head & mask;

    if (mmio_read32(MEMPOOL_PHY_BASE_PA + MP_PHY_ID_VER_OFF) == MP_PHY_ID_MAGIC) {
        uint32_t level = mmio_read32(MEMPOOL_PHY_BASE_PA + MP_RX0_LEVEL_OFF);
        if (level < CS16_PAIRS_PER_BLK) {
            return;
        }
        for (uint32_t i = 0; i < CS16_PAIRS_PER_BLK; i++) {
            uint32_t packed = mmio_read32(MEMPOOL_PHY_BASE_PA + MP_RX_DATA_PORT_OFF);
            *(volatile uint32_t *)(ring_mem + off) = packed;
            off = (off + 4u) & mask;
        }
    } else {
        /* Read packed CS16 pairs from MEMPOOL SRAM aperture (0x043A0000) */
        uint32_t mp = *mempool_off;
        for (uint32_t i = 0; i < CS16_PAIRS_PER_BLK; i++) {
            uint32_t packed = mmio_read32(MEMPOOL_SRAM_PA + (mp & MEMPOOL_SRAM_MASK));
            *(volatile uint32_t *)(ring_mem + off) = packed;
            off = (off + 4u) & mask;
            mp = (mp + 4u) & MEMPOOL_SRAM_MASK;
        }
        *mempool_off = mp;
    }

    dsp_barrier();
    ring->head = head + BLOCK_BYTES;
    dsp_barrier();
    ring->seq = ring->seq + 1u;
    ring->reserved = stmr_ts;
    ctrl->rx_frames = ctrl->rx_frames + 1u;
    dsp_barrier();
}

void dsp_edl_main(void) {
    volatile SdrSmemCtrl *ctrl = (volatile SdrSmemCtrl *)SDR_CTRL_ADDR;
    volatile IqrnHeader  *ring = (volatile IqrnHeader  *)IQRN_HDR_ADDR;

    init_ipc_and_ring(ctrl, ring);

    uint32_t last_cmd_seq = ctrl->cmd_seq;
    uint32_t last_rffe_seq = ctrl->rffe_req_seq;
    uint32_t heartbeat = 1u;
    uint32_t nco_phase = 0u;
    uint32_t mempool_off = 0u;
    uint32_t rffe_ops = 0u;

    /* Ensure CCS base reference is visible for link-time provenance */
    (void)CCS_BASE_PA;

    for (;;) {
        uint32_t stmr_ts = read_univ_stmr();

        /* 1. Acknowledge host tune/rate/bw/gain/stream commands */
        uint32_t cseq = ctrl->cmd_seq;
        if (cseq != last_cmd_seq) {
            /* rate_hz / 1000 using exact reciprocal multiply (no libgcc udivsi3) */
            uint32_t rate_khz = (uint32_t)((((uint64_t)ctrl->rx_rate_hz) * 0x10624DD3ull) >> 38) & 0xFFFFu;
            if (rate_khz == 0u) rate_khz = 1920u;
            ring->format = (1u << 24) | rate_khz;
#ifndef QEMU_DDR_SMEM
            rffe_ops += apply_silicon_rx_config(ctrl);
#else
            rffe_ops += 1u;
#endif
            ctrl->rffe_ops = rffe_ops;
            ctrl->dsp_status = 1u | ((ctrl->stream_mode & 0x3u) << 1);
            dsp_barrier();
            ctrl->ack_seq = cseq;
            dsp_barrier();
            last_cmd_seq = cseq;
        }

        /* 2. Execute raw MIPI RFFE debug peek/poke directly on RFFE_MASTER[bus] */
        uint32_t rseq = ctrl->rffe_req_seq;
        if (rseq != last_rffe_seq) {
            uint32_t bus_usid = ctrl->rffe_bus_usid;
            uint8_t bus = (uint8_t)((bus_usid >> 8) & 0x0Fu);
            uint8_t usid = (uint8_t)(bus_usid & 0x0Fu);
            uint16_t addr = (uint16_t)(ctrl->rffe_addr & 0xFFFFu);
            uint8_t val = (uint8_t)(ctrl->rffe_val_rw & 0xFFu);
            uint8_t is_read = (uint8_t)((ctrl->rffe_val_rw >> 8) & 1u);
            uint8_t status = 0u;
            uint8_t resp = rffe_direct_rw(bus, usid, addr, val, is_read, &status);
            rffe_ops += 1u;
            ctrl->rffe_ops = rffe_ops;
            ctrl->rffe_resp_val_status = ((uint32_t)status << 8) | (uint32_t)resp;
            dsp_barrier();
            ctrl->rffe_ack_seq = rseq;
            dsp_barrier();
            last_rffe_seq = rseq;
        }

        /* 3. Emit CS16 I/Q samples into IQRN when RX/Duplex active */
        uint32_t mode = ctrl->stream_mode;
        if (mode == STREAM_RX || mode == STREAM_DUPLEX) {
            if ((ctrl->stream_flags & STREAM_FLAG_TONE) != 0u) {
                emit_tone_cs16_block(ctrl, ring, &nco_phase, ctrl->rx_gain_mdb, stmr_ts);
            } else {
                emit_live_rxfe_mempool_block(ctrl, ring, &mempool_off, stmr_ts);
            }
        }

        /* 4. Publish monotonic DSP heartbeat */
        heartbeat += 1u;
        ctrl->dsp_heartbeat = heartbeat;
        dsp_barrier();

        /* Light pacing spin so OCIMEM bus stays responsive to A7 DWC3 DMA */
        for (volatile uint32_t d = 0; d < 256u; d++) {
            __asm__ volatile("nop");
        }
    }
}
