#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace bg95usb {

// ---- USB Device Descriptors (SDR_USB_PROTOCOL.md §1) ---------------------

constexpr uint16_t kUsbVid          = 0x2C7Cu;
constexpr uint16_t kUsbPid          = 0x0795u;
constexpr uint16_t kUsbVidQuectel   = 0x2C7Cu;
constexpr uint16_t kUsbPidStockBg95 = 0x0700u;
constexpr uint16_t kUsbVidQualcomm  = 0x05C6u;
constexpr uint16_t kUsbPidEdl       = 0x9008u;
constexpr uint8_t  kUsbInterface    = 0u;
constexpr uint8_t  kEpBulkIn        = 0x81u;
constexpr uint8_t  kEpBulkOut       = 0x01u;
constexpr size_t   kUsbMaxPacketHs  = 512u;

// ---- Vendor EP0 Control Requests (SDR_USB_PROTOCOL.md §2) ----------------

constexpr uint8_t kBmReqVendorOut   = 0x40u;
constexpr uint8_t kBmReqVendorIn    = 0xC0u;

constexpr uint8_t kReqGetInfo       = 0x01u; // IN  32 B
constexpr uint8_t kReqSetFreq       = 0x10u; // OUT  8 B {u64 freq_hz}
constexpr uint8_t kReqGetFreq       = 0x11u; // IN   8 B {u64 freq_hz}
constexpr uint8_t kReqSetSampleRate = 0x12u; // OUT  4 B {u32 rate_hz}
constexpr uint8_t kReqGetSampleRate = 0x13u; // IN   4 B {u32 rate_hz}
constexpr uint8_t kReqSetBandwidth  = 0x14u; // OUT  4 B {u32 bw_hz}
constexpr uint8_t kReqGetBandwidth  = 0x15u; // IN   4 B {u32 bw_hz}
constexpr uint8_t kReqSetGain       = 0x16u; // OUT  8 B {u32 elem_id, i32 gain_mdb}, wValue=elem
constexpr uint8_t kReqGetGain       = 0x17u; // IN   4 B {i32 gain_mdb}, wValue=elem
constexpr uint8_t kReqSetAntenna    = 0x18u; // OUT  4 B {u32 ant_id}
constexpr uint8_t kReqGetAntenna    = 0x19u; // IN   4 B {u32 ant_id}
constexpr uint8_t kReqSetAgc        = 0x1Au; // OUT  4 B {u32 enable}
constexpr uint8_t kReqGetAgc        = 0x1Bu; // IN   4 B {u32 enable}
constexpr uint8_t kReqSetDcOffset   = 0x1Cu; // OUT  4 B {u32 enable}
constexpr uint8_t kReqStreamCtrl    = 0x20u; // OUT  8 B {u32 mode, u32 flags}
constexpr uint8_t kReqGetStats      = 0x21u; // IN  24 B
constexpr uint8_t kReqRffeRw        = 0x30u; // OUT  4 B {u8 val, u8 is_read, u16 rsvd}
constexpr uint8_t kReqRffeGetLast   = 0x31u; // IN   4 B {u8 val, u8 status, u16 rsvd}

// Volatile RAM-boot DSP & Reboot EP0 Vendor Opcodes
constexpr uint8_t kReqDspLoad       = 0x40u; // OUT <= 512 B, wValue=off&0xFFFF, wIndex=(mem<<8)|((off>>16)&0xFF)
constexpr uint8_t kReqDspBoot       = 0x41u; // OUT  8 B {u32 entry_pa, u32 flags}
constexpr uint8_t kReqDspStatus     = 0x42u; // IN  16 B {u32 state, u32 entry_pa, u32 loaded_bytes, u32 dsp_heartbeat}
constexpr uint8_t kReqRebootEdl     = 0xFEu; // OUT  0 B, wValue=delay_ms
constexpr uint8_t kReqRebootStock   = 0xFFu; // OUT  0 B, wValue=delay_ms

// REQ_DSP_LOAD target memory regions
constexpr uint8_t  kDspMemOcimem    = 0u;    // OCIMEM @ 0x08620000
constexpr uint8_t  kDspMemDdr       = 1u;    // DDR    @ 0x80000000
constexpr uint32_t kDspOcimemBase   = 0x08620000u;
constexpr uint32_t kDspDdrBase      = 0x80000000u;
constexpr size_t   kDspLoadMaxChunk = 512u;

// REQ_DSP_BOOT flags (matching bg95_hal::sdr_proto)
constexpr uint32_t kDspBootFlagHwReset = 1u << 0;
constexpr uint32_t kDspBootFlagRfRails = 1u << 1;

// Channel index (wIndex)
constexpr uint16_t kChRx = 0u;
constexpr uint16_t kChTx = 1u;

// Gain element IDs (wValue & payload elem_id)
constexpr uint32_t kGainOverall = 0u;
constexpr uint32_t kGainLna     = 1u;
constexpr uint32_t kGainVga     = 2u;
constexpr uint32_t kGainTia     = 3u;
constexpr uint32_t kGainTxPa    = 4u;

// Antenna IDs
constexpr uint32_t kAntRxMain   = 0u;
constexpr uint32_t kAntRxAux    = 1u;
constexpr uint32_t kAntTxMain   = 2u;
constexpr uint32_t kAntLoopback = 3u;

// Stream modes
constexpr uint32_t kStreamStop   = 0u;
constexpr uint32_t kStreamRx     = 1u;
constexpr uint32_t kStreamTx     = 2u;
constexpr uint32_t kStreamDuplex = 3u;

// Stream flags
constexpr uint32_t kStreamFlagFramedHdr = 1u << 0;
constexpr uint32_t kStreamFlagTestTone  = 1u << 1;
constexpr uint32_t kStreamFlagLoopback  = 1u << 2;

// GET_INFO capability bits
constexpr uint32_t kCapRx       = 1u << 0;
constexpr uint32_t kCapTx       = 1u << 1;
constexpr uint32_t kCapCs16     = 1u << 2;
constexpr uint32_t kCapDspSmem  = 1u << 3;
constexpr uint32_t kCapTestTone = 1u << 4;
constexpr uint32_t kCapLoopback = 1u << 5;

// Bulk I/Q framed header (SDR_USB_PROTOCOL.md §3)
constexpr size_t   kIqFrameHdrSize  = 16u;
constexpr size_t   kIqMaxPairsPerHs = (kUsbMaxPacketHs - kIqFrameHdrSize) / 4u; // 124 pairs
constexpr uint16_t kIqFlagOverflow  = 1u << 0;
constexpr uint16_t kIqFlagTestTone  = 1u << 1;
constexpr uint16_t kIqFlagTxBurst   = 1u << 2;
constexpr uint16_t kIqFlagCs8       = 1u << 3; // Packed 8-bit signed I/Q (2 B/pair, scaled i16 >> 3)
constexpr uint64_t kVstmrRateHz     = 19200000ULL; // 19.2 MHz UNIV_STMR / QTimer

// ---- Safe Little-Endian Wire Helpers -------------------------------------

inline uint16_t getLe16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) |
           (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t getLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline int32_t getLeI32(const uint8_t *p) {
    uint32_t u = getLe32(p);
    int32_t s = 0;
    std::memcpy(&s, &u, sizeof(s));
    return s;
}

inline uint64_t getLe64(const uint8_t *p) {
    return static_cast<uint64_t>(getLe32(p)) |
           (static_cast<uint64_t>(getLe32(p + 4)) << 32);
}

inline int16_t getLeI16(const uint8_t *p) {
    uint16_t u = getLe16(p);
    int16_t s = 0;
    std::memcpy(&s, &u, sizeof(s));
    return s;
}

inline void putLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void putLeI16(uint8_t *p, int16_t s) {
    uint16_t u = 0;
    std::memcpy(&u, &s, sizeof(u));
    putLe16(p, u);
}

inline void putLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void putLeI32(uint8_t *p, int32_t s) {
    uint32_t u = 0;
    std::memcpy(&u, &s, sizeof(u));
    putLe32(p, u);
}

inline void putLe64(uint8_t *p, uint64_t v) {
    putLe32(p, static_cast<uint32_t>(v & 0xFFFFFFFFu));
    putLe32(p + 4, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFu));
}

// ---- Decoded Protocol Structures -----------------------------------------

struct Bg95DeviceInfo {
    char     magic[4]     = {'B', 'S', 'D', 'R'};
    uint16_t version      = 1;
    uint16_t hwid         = 0x021Bu;
    uint32_t caps         = 0;
    uint32_t minFreqKhz   = 699000u;
    uint32_t maxFreqKhz   = 2200000u;
    uint32_t maxRateHz    = 15360000u;
    uint32_t dspStatus    = 0;
    uint32_t fwRev        = 0;

    static bool decode(const uint8_t *buf, size_t len, Bg95DeviceInfo &out) {
        if (!buf || len < 32u) return false;
        if (buf[0] != 'B' || buf[1] != 'S' || buf[2] != 'D' || buf[3] != 'R') {
            return false;
        }
        std::memcpy(out.magic, buf, 4);
        out.version    = getLe16(buf + 4);
        out.hwid       = getLe16(buf + 6);
        out.caps       = getLe32(buf + 8);
        out.minFreqKhz = getLe32(buf + 12);
        out.maxFreqKhz = getLe32(buf + 16);
        out.maxRateHz  = getLe32(buf + 20);
        out.dspStatus  = getLe32(buf + 24);
        out.fwRev      = getLe32(buf + 28);
        return true;
    }
};

struct Bg95Stats {
    uint32_t rxFrames     = 0;
    uint32_t rxDrops      = 0;
    uint32_t txFrames     = 0;
    uint32_t txUnderruns  = 0;
    uint32_t rffeOps      = 0;
    uint32_t dspHeartbeat = 0;

    static bool decode(const uint8_t *buf, size_t len, Bg95Stats &out) {
        if (!buf || len < 24u) return false;
        out.rxFrames     = getLe32(buf + 0);
        out.rxDrops      = getLe32(buf + 4);
        out.txFrames     = getLe32(buf + 8);
        out.txUnderruns  = getLe32(buf + 12);
        out.rffeOps      = getLe32(buf + 16);
        out.dspHeartbeat = getLe32(buf + 20);
        return true;
    }
};

struct Bg95DspStatus {
    uint32_t state        = 0;
    uint32_t entryPa      = 0;
    uint32_t loadedBytes  = 0;
    uint32_t dspHeartbeat = 0;

    static bool decode(const uint8_t *buf, size_t len, Bg95DspStatus &out) {
        if (!buf || len < 16u) return false;
        out.state        = getLe32(buf + 0);
        out.entryPa      = getLe32(buf + 4);
        out.loadedBytes  = getLe32(buf + 8);
        out.dspHeartbeat = getLe32(buf + 12);
        return true;
    }
};

struct Bg95IqFrameHdr {
    uint8_t  magic[4] = {'B', 'Q', 'I', '1'};
    uint16_t flags    = 0;
    uint16_t nPairs   = 0;
    uint32_t seq      = 0;
    uint32_t vstmrTs  = 0;

    static bool decode(const uint8_t *buf, size_t len, Bg95IqFrameHdr &out) {
        if (!buf || len < kIqFrameHdrSize) return false;
        if (buf[0] != 'B' || buf[1] != 'Q' || buf[2] != 'I' || buf[3] != '1') {
            return false;
        }
        std::memcpy(out.magic, buf, 4);
        out.flags   = getLe16(buf + 4);
        out.nPairs  = getLe16(buf + 6);
        out.seq     = getLe32(buf + 8);
        out.vstmrTs = getLe32(buf + 12);
        return true;
    }

    void encode(uint8_t out[kIqFrameHdrSize]) const {
        out[0] = 'B';
        out[1] = 'Q';
        out[2] = 'I';
        out[3] = '1';
        putLe16(out + 4, flags);
        putLe16(out + 6, nPairs);
        putLe32(out + 8, seq);
        putLe32(out + 12, vstmrTs);
    }
};

inline long long vstmrTicksToNs(uint64_t ticks) {
    // 1e9 / 19.2e6 = 625 / 12
    return static_cast<long long>((ticks * 625ULL) / 12ULL);
}

inline uint32_t nsToVstmrTicks(long long timeNs) {
    if (timeNs <= 0) return 0u;
    uint64_t ticks = (static_cast<uint64_t>(timeNs) * 12ULL) / 625ULL;
    return static_cast<uint32_t>(ticks & 0xFFFFFFFFULL);
}

} // namespace bg95usb
