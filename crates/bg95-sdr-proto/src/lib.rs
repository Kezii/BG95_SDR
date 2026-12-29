#![cfg_attr(not(test), no_std)]
//! Frozen BG95SDR USB Wire Protocol (`BSDR` v1) & SMEM A7<->DSP IPC.
//!
//! `no_std`, zero-allocation exact implementation of `SDR_USB_PROTOCOL.md`:
//! - USB 2.0 HS Descriptors (`VID = 0x2C7C`, `PID = 0x0795`, Vendor IF0,
//!   EP1 IN `0x81` Bulk 512 B, EP1 OUT `0x01` Bulk 512 B)
//! - EP0 Vendor Control Request opcodes & little-endian payload codecs
//! - `Bg95IqFrameHdr` (`"BQI1"`, 16-byte header + CS16 I/Q pairs)
//! - [`smem_ipc`]: Shared SMEM SDR Control + Ring IPC block (`"SDRC"`) between
//!   Cortex-A7 (`VA 0x019A_5C00`) and Hexagon DSP (`PA 0x81E7_7C00` / `VA 0xEC52_5C00`).

/// Quectel VID (shared across BG95 family).
pub const USB_VID: u16 = 0x2C7C;
/// BG95SDR PID (non-overlapping with stock `0x0700`).
pub const USB_PID: u16 = 0x0795;

/// Bulk IN endpoint address (RX I/Q stream, DWC3 physical EP 3).
pub const EP_RX_IN: u8 = 0x81;
/// Bulk OUT endpoint address (TX I/Q stream, DWC3 physical EP 2).
pub const EP_TX_OUT: u8 = 0x01;
/// DWC3 physical endpoint index for EP1 OUT (`0x01`).
pub const DWC3_PHYS_EP_OUT: u8 = 2;
/// DWC3 physical endpoint index for EP1 IN (`0x81`).
pub const DWC3_PHYS_EP_IN: u8 = 3;
/// USB 2.0 High-Speed Bulk maximum packet size.
pub const MAX_PACKET_SIZE: u16 = 512;

/// Protocol magic `"BSDR"` (`GET_INFO`).
pub const BSDR_MAGIC: [u8; 4] = *b"BSDR";
/// Protocol version.
pub const PROTOCOL_VER: u16 = 1;
/// MDM9205 hardware ID (`0x021B`).
pub const HWID_MDM9205: u16 = 0x021B;
/// Bulk framed I/Q packet header magic `"BQI1"`.
pub const BQI1_MAGIC: [u8; 4] = *b"BQI1";
/// Size of [`Bg95IqFrameHdr`] in bytes.
pub const FRAME_HDR_BYTES: usize = 16;
/// Maximum CS16 (4-byte) sample pairs fitting in one 512-byte USB HS Bulk packet.
pub const MAX_CS16_PAIRS_PER_USB_PKT: u16 = ((MAX_PACKET_SIZE as usize - FRAME_HDR_BYTES) / 4) as u16;

/// SDR105 minimum tuning frequency (430 MHz: D=6 VCO 2580 MHz, covers 70 cm / 433 ISM / B31 / B71).
pub const MIN_FREQ_HZ: u64 = 430_000_000;
/// SDR105 maximum tuning frequency (2300 MHz: D=2 VCO 4580+ MHz silicon ceiling).
pub const MAX_FREQ_HZ: u64 = 2_300_000_000;

/// Supported baseband complex sample rates (Hz).
/// `0.24..7.68 MSps`: full 16-bit CS16 (100% duty);
/// `10.24 / 12.288 / 15.36 MSps`: CLK_ADC overclock + packed 8-bit CS8 (`IQ_FLAG_CS8`, 100% duty).
pub const SUPPORTED_RATES: [u32; 9] = [
    240_000,
    480_000,
    960_000,
    1_920_000,
    3_840_000,
    7_680_000,
    10_240_000,
    12_288_000,
    15_360_000,
];

/// Supported analog/RXFE filter bandwidths (Hz).
pub const SUPPORTED_BANDWIDTHS: [u32; 7] = [
    200_000,
    1_400_000,
    3_000_000,
    5_000_000,
    10_000_000,
    15_000_000,
    20_000_000,
];

/// Capability bitmask in `GET_INFO` (`DeviceInfo.caps`).
pub const CAP_RX: u32 = 1 << 0;
pub const CAP_TX: u32 = 1 << 1;
pub const CAP_CS16: u32 = 1 << 2;
pub const CAP_DSP_SMEM: u32 = 1 << 3;
pub const CAP_TEST_TONE: u32 = 1 << 4;
pub const CAP_LOOPBACK: u32 = 1 << 5;

/// `STREAM_CTRL` flags.
pub const STREAM_FLAG_FRAMED_HDR: u32 = 1 << 0;
pub const STREAM_FLAG_TEST_TONE: u32 = 1 << 1;
pub const STREAM_FLAG_LOOPBACK: u32 = 1 << 2;

/// `Bg95IqFrameHdr.flags` bits.
pub const IQ_FLAG_OVERFLOW: u16 = 1 << 0;
pub const IQ_FLAG_TEST_TONE: u16 = 1 << 1;
pub const IQ_FLAG_TX_BURST: u16 = 1 << 2;
/// Packed 8-bit signed I/Q (`2 B/pair`, 248 pairs per 512 B USB packet, scaled `i16 >> 3`).
pub const IQ_FLAG_CS8: u16 = 1 << 3;

/// USB string descriptors (indices 1, 2, 3).
pub const STRING_MANUFACTURER: &str = "BG95SDR (Embassy)";
pub const STRING_PRODUCT: &str = "BG95SDR MDM9205 SDR105";
pub const STRING_SERIAL: &str = "BG95SDR01";

/// Volatile EDL DSP load targets (`REQ_DSP_LOAD` `wIndex >> 8`).
pub const DSP_TARGET_OCIMEM: u8 = 0;
pub const DSP_TARGET_DDR: u8 = 1;
/// OCIMEM physical/identity base for volatile Hexagon DSP binary (`bg95_dsp_edl.bin`).
pub const DSP_OCIMEM_BASE: usize = 0x0862_0000;
/// Maximum volatile DSP binary size in OCIMEM (32 KiB: `0x0862_0000..0x0862_7FFF`).
pub const DSP_OCIMEM_MAX_LEN: usize = 0x8000;
/// DDR physical base for Hexagon DSP image loading (`target_mem = 1`).
pub const DSP_DDR_BASE: usize = 0x8000_0000;
/// Maximum payload bytes per `REQ_DSP_LOAD` control OUT transfer.
pub const DSP_LOAD_CHUNK_MAX: usize = 512;

/// `REQ_DSP_BOOT` flag: bit 0 = perform real QDSP6SS hardware reset-release sequence.
pub const DSP_BOOT_FLAG_HW_RESET: u32 = 1 << 0;
/// `REQ_DSP_BOOT` flag: bit 1 = bring up PME9205 RF rails (`SMPS2`/`LDO5`/`LDO3`/`LDO6`/`RF_CLK1`)
/// over SPMI `PMIC_ARB v2` before releasing QDSP6v67 (cold-EDL mode).
pub const DSP_BOOT_FLAG_RF_RAILS: u32 = 1 << 1;

/// `REQ_DSP_STATUS.state` values.
pub const DSP_STATE_IDLE: u32 = 0;
pub const DSP_STATE_LOADED: u32 = 1;
pub const DSP_STATE_BOOTING: u32 = 2;
pub const DSP_STATE_RUNNING: u32 = 3;
pub const DSP_STATE_ERR: u32 = 0xFF;

/// USB String Descriptor 0 (English US `0x0409`).
pub const STRING_LANGID: [u8; 4] = [4, 0x03, 0x09, 0x04];

/// USB 2.0 High-Speed Device Descriptor (18 bytes).
pub const DEVICE_DESCRIPTOR: [u8; 18] = [
    18,                         // bLength
    0x01,                       // bDescriptorType = DEVICE
    0x00, 0x02,                 // bcdUSB = 2.00
    0xFF,                       // bDeviceClass = Vendor Specific
    0x53,                       // bDeviceSubClass = 'S'
    0x01,                       // bDeviceProtocol = 1
    64,                         // bMaxPacketSize0 = 64
    (USB_VID & 0xFF) as u8,     // idVendor lo
    (USB_VID >> 8) as u8,       // idVendor hi
    (USB_PID & 0xFF) as u8,     // idProduct lo
    (USB_PID >> 8) as u8,       // idProduct hi
    0x00, 0x01,                 // bcdDevice = 1.00
    1,                          // iManufacturer
    2,                          // iProduct
    3,                          // iSerialNumber
    1,                          // bNumConfigurations
];

/// USB 2.0 High-Speed Configuration + Interface 0 + EP1 IN/OUT Descriptors (32 bytes).
pub const CONFIG_DESCRIPTOR: [u8; 32] = [
    // Configuration descriptor (9 B)
    9,                          // bLength
    0x02,                       // bDescriptorType = CONFIGURATION
    32, 0,                      // wTotalLength = 32
    1,                          // bNumInterfaces = 1
    1,                          // bConfigurationValue = 1
    0,                          // iConfiguration
    0x80,                       // bmAttributes = Bus Powered
    250,                        // bMaxPower = 500 mA
    // Interface 0 descriptor (9 B)
    9,                          // bLength
    0x04,                       // bDescriptorType = INTERFACE
    0,                          // bInterfaceNumber = 0
    0,                          // bAlternateSetting = 0
    2,                          // bNumEndpoints = 2
    0xFF,                       // bInterfaceClass = Vendor
    0x53,                       // bInterfaceSubClass = 'S'
    0x01,                       // bInterfaceProtocol = 1
    0,                          // iInterface
    // Endpoint 1 IN (0x81, Bulk, 512 B) (7 B)
    7,                          // bLength
    0x05,                       // bDescriptorType = ENDPOINT
    EP_RX_IN,                   // bEndpointAddress = 0x81
    0x02,                       // bmAttributes = Bulk
    (MAX_PACKET_SIZE & 0xFF) as u8,
    (MAX_PACKET_SIZE >> 8) as u8,
    0,                          // bInterval
    // Endpoint 1 OUT (0x01, Bulk, 512 B) (7 B)
    7,                          // bLength
    0x05,                       // bDescriptorType = ENDPOINT
    EP_TX_OUT,                  // bEndpointAddress = 0x01
    0x02,                       // bmAttributes = Bulk
    (MAX_PACKET_SIZE & 0xFF) as u8,
    (MAX_PACKET_SIZE >> 8) as u8,
    0,                          // bInterval
];

/// Encode an ASCII string into a USB UTF-16LE String Descriptor.
/// Returns the total encoded length in bytes (`2 + 2 * chars_written`).
pub fn encode_usb_string_desc(s: &str, out: &mut [u8]) -> usize {
    if out.len() < 2 {
        return 0;
    }
    let max_chars = ((out.len() - 2) / 2).min(126);
    let mut pos = 2;
    let mut count = 0;
    for ch in s.chars() {
        if count >= max_chars {
            break;
        }
        let code = ch as u32;
        let u = if code <= 0xFFFF { code as u16 } else { b'?' as u16 };
        out[pos] = (u & 0xFF) as u8;
        out[pos + 1] = (u >> 8) as u8;
        pos += 2;
        count += 1;
    }
    out[0] = pos as u8;
    out[1] = 0x03; // STRING descriptor
    pos
}

/// Wire protocol codec / validation errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProtoError {
    BufferTooSmall,
    BadMagic,
    UnknownRequest(u8),
    OutOfRange,
    InvalidValue,
}

/// Vendor EP0 `bRequest` opcodes (`bmRequestType` `0x40` OUT / `0xC0` IN).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum VendorReq {
    GetInfo = 0x01,
    SetFreq = 0x10,
    GetFreq = 0x11,
    SetSampleRate = 0x12,
    GetSampleRate = 0x13,
    SetBandwidth = 0x14,
    GetBandwidth = 0x15,
    SetGain = 0x16,
    GetGain = 0x17,
    SetAntenna = 0x18,
    GetAntenna = 0x19,
    SetAgc = 0x1A,
    GetAgc = 0x1B,
    SetDcOffset = 0x1C,
    StreamCtrl = 0x20,
    GetStats = 0x21,
    RffeRw = 0x30,
    RffeGetLast = 0x31,
    DspLoad = 0x40,
    DspBoot = 0x41,
    DspStatus = 0x42,
    RebootEdl = 0xFE,
    RebootStock = 0xFF,
}

impl VendorReq {
    pub const fn from_u8(v: u8) -> Result<Self, ProtoError> {
        match v {
            0x01 => Ok(Self::GetInfo),
            0x10 => Ok(Self::SetFreq),
            0x11 => Ok(Self::GetFreq),
            0x12 => Ok(Self::SetSampleRate),
            0x13 => Ok(Self::GetSampleRate),
            0x14 => Ok(Self::SetBandwidth),
            0x15 => Ok(Self::GetBandwidth),
            0x16 => Ok(Self::SetGain),
            0x17 => Ok(Self::GetGain),
            0x18 => Ok(Self::SetAntenna),
            0x19 => Ok(Self::GetAntenna),
            0x1A => Ok(Self::SetAgc),
            0x1B => Ok(Self::GetAgc),
            0x1C => Ok(Self::SetDcOffset),
            0x20 => Ok(Self::StreamCtrl),
            0x21 => Ok(Self::GetStats),
            0x30 => Ok(Self::RffeRw),
            0x31 => Ok(Self::RffeGetLast),
            0x40 => Ok(Self::DspLoad),
            0x41 => Ok(Self::DspBoot),
            0x42 => Ok(Self::DspStatus),
            0xFE => Ok(Self::RebootEdl),
            0xFF => Ok(Self::RebootStock),
            _ => Err(ProtoError::UnknownRequest(v)),
        }
    }

    pub const fn as_u8(self) -> u8 {
        self as u8
    }
}

/// Gain element selector (`SET_GAIN` / `GET_GAIN`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum GainElem {
    Overall = 0,
    Lna = 1,
    Vga = 2,
    Tia = 3,
    TxPa = 4,
}

impl GainElem {
    pub const fn from_u32(v: u32) -> Result<Self, ProtoError> {
        match v {
            0 => Ok(Self::Overall),
            1 => Ok(Self::Lna),
            2 => Ok(Self::Vga),
            3 => Ok(Self::Tia),
            4 => Ok(Self::TxPa),
            _ => Err(ProtoError::InvalidValue),
        }
    }

    /// Valid `(min_mdb, max_mdb)` range in millidecibels per `SDR_USB_PROTOCOL.md`.
    pub const fn range_mdb(self) -> (i32, i32) {
        match self {
            Self::Overall => (0, 78_000),
            Self::Lna => (0, 36_000),
            Self::Vga => (0, 30_000),
            Self::Tia => (0, 12_000),
            Self::TxPa => (-30_000, 23_000),
        }
    }
}

/// Antenna port selector (`SET_ANTENNA` / `GET_ANTENNA`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Antenna {
    RxMain = 0,
    RxAux = 1,
    TxMain = 2,
    Loopback = 3,
}

impl Antenna {
    pub const fn from_u32(v: u32) -> Result<Self, ProtoError> {
        match v {
            0 => Ok(Self::RxMain),
            1 => Ok(Self::RxAux),
            2 => Ok(Self::TxMain),
            3 => Ok(Self::Loopback),
            _ => Err(ProtoError::InvalidValue),
        }
    }
}

/// Streaming mode (`STREAM_CTRL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum StreamMode {
    Stop = 0,
    Rx = 1,
    Tx = 2,
    Duplex = 3,
}

impl StreamMode {
    pub const fn from_u32(v: u32) -> Result<Self, ProtoError> {
        match v {
            0 => Ok(Self::Stop),
            1 => Ok(Self::Rx),
            2 => Ok(Self::Tx),
            3 => Ok(Self::Duplex),
            _ => Err(ProtoError::InvalidValue),
        }
    }
}

/// Validate tuning frequency (`699..=2200 MHz`).
pub const fn validate_freq_hz(freq_hz: u64) -> Result<u64, ProtoError> {
    if freq_hz >= MIN_FREQ_HZ && freq_hz <= MAX_FREQ_HZ {
        Ok(freq_hz)
    } else {
        Err(ProtoError::OutOfRange)
    }
}

/// Snap or validate a sample rate against [`SUPPORTED_RATES`].
pub fn nearest_sample_rate(rate_hz: u32) -> u32 {
    let mut best = SUPPORTED_RATES[0];
    let mut best_diff = rate_hz.abs_diff(best);
    for &r in &SUPPORTED_RATES[1..] {
        let d = rate_hz.abs_diff(r);
        if d < best_diff {
            best = r;
            best_diff = d;
        }
    }
    best
}

/// Snap a bandwidth to the nearest entry in [`SUPPORTED_BANDWIDTHS`].
pub fn nearest_bandwidth(bw_hz: u32) -> u32 {
    let mut best = SUPPORTED_BANDWIDTHS[0];
    let mut best_diff = bw_hz.abs_diff(best);
    for &b in &SUPPORTED_BANDWIDTHS[1..] {
        let d = bw_hz.abs_diff(b);
        if d < best_diff {
            best = b;
            best_diff = d;
        }
    }
    best
}

/// `GET_INFO` (`0x01`) 32-byte response payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceInfo {
    pub magic: [u8; 4],
    pub ver: u16,
    pub hwid: u16,
    pub caps: u32,
    pub min_freq_khz: u32,
    pub max_freq_khz: u32,
    pub max_rate_hz: u32,
    pub dsp_status: u32,
    pub fw_rev: u32,
}

impl DeviceInfo {
    pub const BYTES: usize = 32;

    pub const fn default_bg95(caps: u32, dsp_status: u32, fw_rev: u32) -> Self {
        Self {
            magic: BSDR_MAGIC,
            ver: PROTOCOL_VER,
            hwid: HWID_MDM9205,
            caps,
            min_freq_khz: (MIN_FREQ_HZ / 1000) as u32,
            max_freq_khz: (MAX_FREQ_HZ / 1000) as u32,
            max_rate_hz: 15_360_000,
            dsp_status,
            fw_rev,
        }
    }

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&self.magic);
        out[4..6].copy_from_slice(&self.ver.to_le_bytes());
        out[6..8].copy_from_slice(&self.hwid.to_le_bytes());
        out[8..12].copy_from_slice(&self.caps.to_le_bytes());
        out[12..16].copy_from_slice(&self.min_freq_khz.to_le_bytes());
        out[16..20].copy_from_slice(&self.max_freq_khz.to_le_bytes());
        out[20..24].copy_from_slice(&self.max_rate_hz.to_le_bytes());
        out[24..28].copy_from_slice(&self.dsp_status.to_le_bytes());
        out[28..32].copy_from_slice(&self.fw_rev.to_le_bytes());
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        let magic = [buf[0], buf[1], buf[2], buf[3]];
        if magic != BSDR_MAGIC {
            return Err(ProtoError::BadMagic);
        }
        Ok(Self {
            magic,
            ver: u16::from_le_bytes([buf[4], buf[5]]),
            hwid: u16::from_le_bytes([buf[6], buf[7]]),
            caps: u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]),
            min_freq_khz: u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]),
            max_freq_khz: u32::from_le_bytes([buf[16], buf[17], buf[18], buf[19]]),
            max_rate_hz: u32::from_le_bytes([buf[20], buf[21], buf[22], buf[23]]),
            dsp_status: u32::from_le_bytes([buf[24], buf[25], buf[26], buf[27]]),
            fw_rev: u32::from_le_bytes([buf[28], buf[29], buf[30], buf[31]]),
        })
    }
}

/// `SET_GAIN` (`0x16`) 8-byte request payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetGainReq {
    pub elem: GainElem,
    pub gain_mdb: i32,
}

impl SetGainReq {
    pub const BYTES: usize = 8;

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&(self.elem as u32).to_le_bytes());
        out[4..8].copy_from_slice(&self.gain_mdb.to_le_bytes());
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        let elem = GainElem::from_u32(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]))?;
        let gain_mdb = i32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        Ok(Self { elem, gain_mdb })
    }
}

/// `STREAM_CTRL` (`0x20`) 8-byte request payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamCtrlReq {
    pub mode: StreamMode,
    pub flags: u32,
}

impl StreamCtrlReq {
    pub const BYTES: usize = 8;

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&(self.mode as u32).to_le_bytes());
        out[4..8].copy_from_slice(&self.flags.to_le_bytes());
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        let mode = StreamMode::from_u32(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]))?;
        let flags = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        Ok(Self { mode, flags })
    }
}

/// `GET_STATS` (`0x21`) 24-byte response payload.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StreamStats {
    pub rx_frames: u32,
    pub rx_drops: u32,
    pub tx_frames: u32,
    pub tx_underruns: u32,
    pub rffe_ops: u32,
    pub dsp_heartbeat: u32,
}

impl StreamStats {
    pub const BYTES: usize = 24;

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&self.rx_frames.to_le_bytes());
        out[4..8].copy_from_slice(&self.rx_drops.to_le_bytes());
        out[8..12].copy_from_slice(&self.tx_frames.to_le_bytes());
        out[12..16].copy_from_slice(&self.tx_underruns.to_le_bytes());
        out[16..20].copy_from_slice(&self.rffe_ops.to_le_bytes());
        out[20..24].copy_from_slice(&self.dsp_heartbeat.to_le_bytes());
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        Ok(Self {
            rx_frames: u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]),
            rx_drops: u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]),
            tx_frames: u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]),
            tx_underruns: u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]),
            rffe_ops: u32::from_le_bytes([buf[16], buf[17], buf[18], buf[19]]),
            dsp_heartbeat: u32::from_le_bytes([buf[20], buf[21], buf[22], buf[23]]),
        })
    }
}

/// `RFFE_RW` (`0x30`) 4-byte payload (`wValue = bus<<8|usid`, `wIndex = addr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RffeRwReq {
    pub val: u8,
    pub is_read: bool,
}

impl RffeRwReq {
    pub const BYTES: usize = 4;

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0] = self.val;
        out[1] = if self.is_read { 1 } else { 0 };
        out[2] = 0;
        out[3] = 0;
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        Ok(Self {
            val: buf[0],
            is_read: buf[1] != 0,
        })
    }
}

/// `RFFE_GET_LAST` (`0x31`) 4-byte response payload.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RffeLastResp {
    pub val: u8,
    pub status: u8,
}

impl RffeLastResp {
    pub const BYTES: usize = 4;

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0] = self.val;
        out[1] = self.status;
        out[2] = 0;
        out[3] = 0;
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        Ok(Self {
            val: buf[0],
            status: buf[1],
        })
    }
}

/// `REQ_DSP_BOOT` (`0x41`) 8-byte OUT payload (`<II`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DspBootReq {
    pub entry_pa: u32,
    pub flags: u32,
}

impl DspBootReq {
    pub const BYTES: usize = 8;

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&self.entry_pa.to_le_bytes());
        out[4..8].copy_from_slice(&self.flags.to_le_bytes());
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        Ok(Self {
            entry_pa: u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]),
            flags: u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]),
        })
    }
}

/// `REQ_DSP_STATUS` (`0x42`) 16-byte IN response payload (`<IIII`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DspStatusResp {
    pub state: u32,
    pub entry_pa: u32,
    pub loaded_bytes: u32,
    pub dsp_heartbeat: u32,
}

impl DspStatusResp {
    pub const BYTES: usize = 16;

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&self.state.to_le_bytes());
        out[4..8].copy_from_slice(&self.entry_pa.to_le_bytes());
        out[8..12].copy_from_slice(&self.loaded_bytes.to_le_bytes());
        out[12..16].copy_from_slice(&self.dsp_heartbeat.to_le_bytes());
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        Ok(Self {
            state: u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]),
            entry_pa: u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]),
            loaded_bytes: u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]),
            dsp_heartbeat: u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]),
        })
    }
}

/// 16-byte framed Bulk I/Q header (`"BQI1"`) prepended when `STREAM_FLAG_FRAMED_HDR` is set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bg95IqFrameHdr {
    pub magic: [u8; 4],
    pub flags: u16,
    pub n_pairs: u16,
    pub seq: u32,
    pub vstmr_ts: u32,
}

impl Bg95IqFrameHdr {
    pub const BYTES: usize = FRAME_HDR_BYTES;

    pub const fn new(flags: u16, n_pairs: u16, seq: u32, vstmr_ts: u32) -> Self {
        Self {
            magic: BQI1_MAGIC,
            flags,
            n_pairs,
            seq,
            vstmr_ts,
        }
    }

    /// Total frame size in bytes (16-byte header + `n_pairs * 4` bytes of LE CS16).
    pub const fn total_bytes(&self) -> usize {
        Self::BYTES + (self.n_pairs as usize) * 4
    }

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, ProtoError> {
        if out.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        out[0..4].copy_from_slice(&self.magic);
        out[4..6].copy_from_slice(&self.flags.to_le_bytes());
        out[6..8].copy_from_slice(&self.n_pairs.to_le_bytes());
        out[8..12].copy_from_slice(&self.seq.to_le_bytes());
        out[12..16].copy_from_slice(&self.vstmr_ts.to_le_bytes());
        Ok(Self::BYTES)
    }

    pub fn decode(buf: &[u8]) -> Result<Self, ProtoError> {
        if buf.len() < Self::BYTES {
            return Err(ProtoError::BufferTooSmall);
        }
        let magic = [buf[0], buf[1], buf[2], buf[3]];
        if magic != BQI1_MAGIC {
            return Err(ProtoError::BadMagic);
        }
        Ok(Self {
            magic,
            flags: u16::from_le_bytes([buf[4], buf[5]]),
            n_pairs: u16::from_le_bytes([buf[6], buf[7]]),
            seq: u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]),
            vstmr_ts: u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]),
        })
    }
}

/// Shared SMEM SDR Control + Ring IPC layout between Cortex-A7 and Hexagon DSP.
///
/// Sits at `SMEM + 0x25C00` (256 bytes), immediately before the `IQRN` ring at
/// `SMEM + 0x25D10` (well below the `0x4C000` DSP alias boundary).
pub mod smem_ipc {
    /// SMEM physical base (`0x81E5_2000`).
    pub const SMEM_PA: usize = 0x81E5_2000;
    /// SMEM A7 virtual base (`0x0198_0000`).
    pub const SMEM_A7_VA: usize = 0x0198_0000;
    /// SMEM DSP QuRT virtual base (`0xEC50_0000`).
    pub const SMEM_DSP_VA: usize = 0xEC50_0000;

    /// Control block offset inside SMEM (`0x25C00`, 256 bytes before `IQRN` at `0x25D10`).
    pub const SMEM_SDR_CTRL_OFF: usize = 0x0002_5C00;
    pub const SMEM_SDR_CTRL_PA: usize = SMEM_PA + SMEM_SDR_CTRL_OFF;
    pub const SMEM_SDR_CTRL_A7_VA: usize = SMEM_A7_VA + SMEM_SDR_CTRL_OFF;
    pub const SMEM_SDR_CTRL_DSP_VA: usize = SMEM_DSP_VA + SMEM_SDR_CTRL_OFF;

    /// Volatile EDL OCIMEM IPC base (`0x0862_1000..0x0862_8FFF`, 32 KiB inside 164 KiB OCIMEM).
    /// - `SdrSmemCtrl` (`"SDRC"`) sits at `0x0862_1000` (offset `0x0000`)
    /// - `IQRN` ring header sits at `0x0862_1110` (offset `0x0110`)
    /// - `IQRN` ring data (28 KiB) sits at `0x0862_1210..0x0862_820F`
    pub const OCIMEM_IPC_BASE: usize = 0x0862_1000;
    pub const OCIMEM_SDR_CTRL_PA: usize = OCIMEM_IPC_BASE;
    pub const OCIMEM_IQRN_OFF: usize = 0x0110;
    pub const OCIMEM_IQRN_PA: usize = OCIMEM_IPC_BASE + OCIMEM_IQRN_OFF;
    pub const OCIMEM_IQRN_DATA_OFF: usize = 0x0210;
    pub const OCIMEM_IQRN_DATA_SIZE: usize = 0x7000;

    /// Magic word `"SDRC"` in little-endian (`0x4352_4453`).
    pub const SDR_CTRL_MAGIC: u32 = u32::from_le_bytes(*b"SDRC");
    pub const SDR_CTRL_VERSION: u32 = 1;

    /// Shared A7 (writer of desired config + `cmd_seq`) <-> DSP (writer of
    /// `ack_seq`, status, stats, heartbeat) control block in uncached SMEM.
    #[repr(C)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct SdrSmemCtrl {
        pub magic: u32,
        pub version: u32,
        /// Incremented by A7 after updating any desired radio parameter.
        pub cmd_seq: u32,
        /// Updated by DSP to `cmd_seq` after applying parameters to SDR105/RXFE.
        pub ack_seq: u32,
        pub rx_freq_hz: u64,
        pub tx_freq_hz: u64,
        pub rx_rate_hz: u32,
        pub tx_rate_hz: u32,
        pub rx_bw_hz: u32,
        pub tx_bw_hz: u32,
        pub rx_gain_mdb: i32,
        pub lna_gain_mdb: i32,
        pub vga_gain_mdb: i32,
        pub tia_gain_mdb: i32,
        pub tx_gain_mdb: i32,
        pub rx_ant: u32,
        pub tx_ant: u32,
        pub agc_enable: u32,
        pub dc_offset_enable: u32,
        pub stream_mode: u32,
        pub stream_flags: u32,
        /// Raw RFFE debug peek/poke handshake.
        pub rffe_req_seq: u32,
        pub rffe_ack_seq: u32,
        pub rffe_bus_usid: u32,
        pub rffe_addr: u32,
        pub rffe_val_rw: u32,
        pub rffe_resp_val_status: u32,
        /// Live DSP telemetry.
        pub dsp_status: u32,
        pub dsp_heartbeat: u32,
        pub rffe_ops: u32,
        pub rx_frames: u32,
        pub rx_drops: u32,
        pub tx_frames: u32,
        pub tx_underruns: u32,
    }

    impl SdrSmemCtrl {
        pub const fn default_init() -> Self {
            Self {
                magic: SDR_CTRL_MAGIC,
                version: SDR_CTRL_VERSION,
                cmd_seq: 0,
                ack_seq: 0,
                rx_freq_hz: 915_000_000,
                tx_freq_hz: 915_000_000,
                rx_rate_hz: 1_920_000,
                tx_rate_hz: 1_920_000,
                rx_bw_hz: 1_400_000,
                tx_bw_hz: 1_400_000,
                rx_gain_mdb: 30_000,
                lna_gain_mdb: 18_000,
                vga_gain_mdb: 12_000,
                tia_gain_mdb: 0,
                tx_gain_mdb: 0,
                rx_ant: 0,
                tx_ant: 2,
                agc_enable: 0,
                dc_offset_enable: 1,
                stream_mode: 0,
                stream_flags: super::STREAM_FLAG_FRAMED_HDR,
                rffe_req_seq: 0,
                rffe_ack_seq: 0,
                rffe_bus_usid: 0,
                rffe_addr: 0,
                rffe_val_rw: 0,
                rffe_resp_val_status: 0,
                dsp_status: 0,
                dsp_heartbeat: 0,
                rffe_ops: 0,
                rx_frames: 0,
                rx_drops: 0,
                tx_frames: 0,
                tx_underruns: 0,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn descriptors_match_frozen_usb_contract() {
        assert_eq!(DEVICE_DESCRIPTOR.len(), 18);
        assert_eq!(
            u16::from_le_bytes([DEVICE_DESCRIPTOR[8], DEVICE_DESCRIPTOR[9]]),
            0x2C7C
        );
        assert_eq!(
            u16::from_le_bytes([DEVICE_DESCRIPTOR[10], DEVICE_DESCRIPTOR[11]]),
            0x0795
        );
        assert_eq!(CONFIG_DESCRIPTOR.len(), 32);
        assert_eq!(CONFIG_DESCRIPTOR[2], 32); // wTotalLength
        assert_eq!(CONFIG_DESCRIPTOR[14], 0xFF); // Vendor class
        assert_eq!(CONFIG_DESCRIPTOR[15], 0x53); // 'S'
        assert_eq!(CONFIG_DESCRIPTOR[20], 0x81); // EP1 IN
        assert_eq!(CONFIG_DESCRIPTOR[27], 0x01); // EP1 OUT
        assert_eq!(MAX_CS16_PAIRS_PER_USB_PKT, 124);

        let mut str_buf = [0u8; 64];
        let n = encode_usb_string_desc(STRING_SERIAL, &mut str_buf);
        assert_eq!(n, 2 + 2 * STRING_SERIAL.len());
        assert_eq!(str_buf[0], n as u8);
        assert_eq!(str_buf[1], 0x03);
        assert_eq!(str_buf[2], b'B');
        assert_eq!(str_buf[3], 0);
    }

    #[test]
    fn control_and_frame_codecs_roundtrip() {
        let info = DeviceInfo::default_bg95(CAP_RX | CAP_TX | CAP_CS16 | CAP_TEST_TONE, 1, 0x0100);
        let mut buf = [0u8; 32];
        assert_eq!(info.encode(&mut buf), Ok(32));
        assert_eq!(&buf[0..4], b"BSDR");
        assert_eq!(DeviceInfo::decode(&buf), Ok(info));

        let g = SetGainReq {
            elem: GainElem::Lna,
            gain_mdb: 24_000,
        };
        let mut gbuf = [0u8; 8];
        assert_eq!(g.encode(&mut gbuf), Ok(8));
        assert_eq!(SetGainReq::decode(&gbuf), Ok(g));

        let sc = StreamCtrlReq {
            mode: StreamMode::Rx,
            flags: STREAM_FLAG_FRAMED_HDR | STREAM_FLAG_TEST_TONE,
        };
        let mut sbuf = [0u8; 8];
        assert_eq!(sc.encode(&mut sbuf), Ok(8));
        assert_eq!(StreamCtrlReq::decode(&sbuf), Ok(sc));

        let st = StreamStats {
            rx_frames: 100,
            rx_drops: 1,
            tx_frames: 50,
            tx_underruns: 0,
            rffe_ops: 12,
            dsp_heartbeat: 42,
        };
        let mut stbuf = [0u8; 24];
        assert_eq!(st.encode(&mut stbuf), Ok(24));
        assert_eq!(StreamStats::decode(&stbuf), Ok(st));

        let hdr = Bg95IqFrameHdr::new(IQ_FLAG_TEST_TONE, 124, 99, 0x1234_5678);
        let mut hbuf = [0u8; 16];
        assert_eq!(hdr.encode(&mut hbuf), Ok(16));
        assert_eq!(&hbuf[0..4], b"BQI1");
        assert_eq!(hdr.total_bytes(), 512);
        assert_eq!(Bg95IqFrameHdr::decode(&hbuf), Ok(hdr));
    }

    #[test]
    fn smem_ctrl_fits_cleanly_before_iqrn_ring() {
        let ctrl_size = core::mem::size_of::<smem_ipc::SdrSmemCtrl>();
        assert!(ctrl_size <= 0x110, "SdrSmemCtrl ({ctrl_size} B) must fit before IQRN at +0x25D10");
        assert_eq!(smem_ipc::SMEM_SDR_CTRL_PA, 0x81E7_7C00);
        assert_eq!(smem_ipc::SMEM_SDR_CTRL_A7_VA, 0x019A_5C00);
        assert_eq!(smem_ipc::SMEM_SDR_CTRL_DSP_VA, 0xEC52_5C00);
        assert_eq!(smem_ipc::OCIMEM_SDR_CTRL_PA, 0x0862_1000);
        assert_eq!(smem_ipc::OCIMEM_IQRN_PA, 0x0862_1110);
        assert!(ctrl_size <= smem_ipc::OCIMEM_IQRN_OFF);
    }

    #[test]
    fn edl_dsp_and_reboot_codecs_roundtrip() {
        assert_eq!(VendorReq::from_u8(0x40), Ok(VendorReq::DspLoad));
        assert_eq!(VendorReq::from_u8(0x41), Ok(VendorReq::DspBoot));
        assert_eq!(VendorReq::from_u8(0x42), Ok(VendorReq::DspStatus));
        assert_eq!(VendorReq::from_u8(0xFE), Ok(VendorReq::RebootEdl));
        assert_eq!(VendorReq::from_u8(0xFF), Ok(VendorReq::RebootStock));

        let breq = DspBootReq {
            entry_pa: DSP_OCIMEM_BASE as u32,
            flags: DSP_BOOT_FLAG_HW_RESET,
        };
        let mut bbuf = [0u8; 8];
        assert_eq!(breq.encode(&mut bbuf), Ok(8));
        assert_eq!(DspBootReq::decode(&bbuf), Ok(breq));

        let st = DspStatusResp {
            state: DSP_STATE_RUNNING,
            entry_pa: 0x0862_0000,
            loaded_bytes: 2048,
            dsp_heartbeat: 77,
        };
        let mut sbuf = [0u8; 16];
        assert_eq!(st.encode(&mut sbuf), Ok(16));
        assert_eq!(DspStatusResp::decode(&sbuf), Ok(st));
    }
}
