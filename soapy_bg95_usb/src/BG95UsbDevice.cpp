#include "BG95UsbDevice.hpp"
#include "LibusbTransport.hpp"
#include "Musb1Transport.hpp"

#include <SoapySDR/Constants.h>
#include <SoapySDR/Errors.h>
#include <SoapySDR/Formats.h>
#include <SoapySDR/Logger.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace bg95usb {

namespace {

constexpr unsigned int kCtrlTimeoutMs = 2000u;

const std::vector<double> kSampleRates = {
    240000.0, 480000.0, 960000.0, 1920000.0, 3840000.0, 7680000.0, 10240000.0, 12288000.0, 15360000.0
};

const std::vector<double> kBandwidths = {
    200000.0, 1400000.0, 3000000.0, 5000000.0, 10000000.0, 15000000.0, 20000000.0
};

bool parseBoolSetting(const std::string &v) {
    if (v == "1" || v == "true" || v == "TRUE" || v == "yes" || v == "on") return true;
    if (v == "0" || v == "false" || v == "FALSE" || v == "no" || v == "off") return false;
    throw std::runtime_error("bg95usb: invalid boolean value '" + v + "'");
}

uint16_t parseDelayMs(const std::string &v) {
    if (v.empty() || v == "true" || v == "TRUE" || v == "yes" || v == "on") {
        return 100u;
    }
    if (v == "now") {
        return 0u;
    }
    size_t idx = 0;
    unsigned long parsed = 0;
    try {
        parsed = std::stoul(v, &idx, 0);
    } catch (...) {
        throw std::runtime_error("bg95usb: invalid reboot delay_ms '" + v + "'");
    }
    if (idx != v.size() || parsed > 0xFFFFul) {
        throw std::runtime_error("bg95usb: reboot delay_ms out of range (0..65535): '" + v + "'");
    }
    return static_cast<uint16_t>(parsed);
}

inline int16_t floatToI16(float x) {
    if (!std::isfinite(x)) {
        if (std::isnan(x)) return 0;
        return x > 0.0f ? 32767 : -32768;
    }
    double scaled = static_cast<double>(x) * 32767.0;
    long r = std::lround(scaled);
    if (r > 32767) return 32767;
    if (r < -32768) return -32768;
    return static_cast<int16_t>(r);
}

std::string formatHex32(uint32_t v) {
    char b[16];
    std::snprintf(b, sizeof(b), "0x%08X", v);
    return b;
}

std::string formatHex16(uint16_t v) {
    char b[16];
    std::snprintf(b, sizeof(b), "0x%04X", v);
    return b;
}

std::string formatCaps(uint32_t caps) {
    std::ostringstream oss;
    oss << formatHex32(caps) << " (";
    bool first = true;
    auto add = [&](uint32_t bit, const char *name) {
        if (caps & bit) {
            if (!first) oss << "|";
            oss << name;
            first = false;
        }
    };
    add(kCapRx, "RX");
    add(kCapTx, "TX");
    add(kCapCs16, "CS16");
    add(kCapDspSmem, "DSP_SMEM");
    add(kCapTestTone, "TEST_TONE");
    add(kCapLoopback, "LOOPBACK");
    if (first) oss << "NONE";
    oss << ")";
    return oss.str();
}

} // namespace

// ---- Static Helpers ------------------------------------------------------

bool BG95UsbSdr::queryDeviceInfo(UsbTransport &tr, Bg95DeviceInfo &outInfo) {
    uint8_t buf[32]{};
    int rc = tr.controlTransfer(kBmReqVendorIn, kReqGetInfo, 0, 0,
                                buf, sizeof(buf), kCtrlTimeoutMs);
    if (rc < 32) return false;
    return Bg95DeviceInfo::decode(buf, static_cast<size_t>(rc), outInfo);
}

uint16_t BG95UsbSdr::dirToCh(int direction) {
    if (direction == SOAPY_SDR_RX) return kChRx;
    if (direction == SOAPY_SDR_TX) return kChTx;
    throw std::runtime_error("bg95usb: invalid direction");
}

void BG95UsbSdr::checkChannel(int direction, size_t channel) {
    (void)dirToCh(direction);
    if (channel != 0) {
        throw std::runtime_error("bg95usb: invalid channel " + std::to_string(channel));
    }
}

uint32_t BG95UsbSdr::gainNameToId(int direction, const std::string &name) {
    if (direction == SOAPY_SDR_RX) {
        if (name == "LNA") return kGainLna;
        if (name == "VGA") return kGainVga;
        if (name == "TIA") return kGainTia;
        if (name == "OVERALL" || name.empty()) return kGainOverall;
    } else if (direction == SOAPY_SDR_TX) {
        if (name == "TX_PA") return kGainTxPa;
        if (name == "OVERALL" || name.empty()) return kGainOverall;
    }
    throw std::runtime_error("bg95usb: unknown gain element '" + name + "'");
}

uint32_t BG95UsbSdr::antennaNameToId(int direction, const std::string &name) {
    if (direction == SOAPY_SDR_RX) {
        if (name == "RX_MAIN")  return kAntRxMain;
        if (name == "RX_AUX")   return kAntRxAux;
        if (name == "LOOPBACK") return kAntLoopback;
    } else if (direction == SOAPY_SDR_TX) {
        if (name == "TX_MAIN")  return kAntTxMain;
        if (name == "LOOPBACK") return kAntLoopback;
    }
    throw std::runtime_error("bg95usb: unknown antenna '" + name + "'");
}

std::string BG95UsbSdr::antennaIdToName(uint32_t id) {
    switch (id) {
    case kAntRxMain:   return "RX_MAIN";
    case kAntRxAux:    return "RX_AUX";
    case kAntTxMain:   return "TX_MAIN";
    case kAntLoopback: return "LOOPBACK";
    default:           return "UNKNOWN";
    }
}

// ---- Lifecycle -----------------------------------------------------------

BG95UsbSdr::BG95UsbSdr(const SoapySDR::Kwargs &args) {
    auto itMusb = args.find("musb");
    if (itMusb != args.end() && !itMusb->second.empty()) {
        transport_ = std::make_unique<Musb1Transport>(itMusb->second);
    } else {
        std::string serial = args.count("serial") ? args.at("serial") : "";
        std::string addr   = args.count("addr") ? args.at("addr") : "";
        transport_ = std::make_unique<LibusbTransport>(serial, addr);
    }

    if (!queryDeviceInfo(*transport_, devInfo_)) {
        throw std::runtime_error("bg95usb: REQ_GET_INFO failed or invalid BSDR magic");
    }

    // Read initial sample rates (best-effort)
    try {
        cachedRxRate_ = getSampleRate(SOAPY_SDR_RX, 0);
        cachedTxRate_ = getSampleRate(SOAPY_SDR_TX, 0);
    } catch (...) {
        // Keep defaults if device hasn't initialized TX rate yet
    }

    if (args.count("test_tone")) {
        testTone_ = parseBoolSetting(args.at("test_tone"));
    }
    if (args.count("loopback")) {
        loopback_ = parseBoolSetting(args.at("loopback"));
    }
    if (args.count("framed")) {
        framedDefault_ = parseBoolSetting(args.at("framed"));
    }
}

BG95UsbSdr::~BG95UsbSdr() {
    try {
        std::lock_guard<std::mutex> lk(stateMtx_);
        if (rxActive_ || txActive_) {
            rxActive_ = false;
            txActive_ = false;
            try { applyStreamCtrlLocked(); } catch (...) {}
        }
        if (transport_) {
            transport_->stopAsyncBulkIn();
        }
        delete rxStream_;
        rxStream_ = nullptr;
        delete txStream_;
        txStream_ = nullptr;
    } catch (...) {
        // Never throw from destructor
    }
}

// ---- Low-level EP0 Vendor Control Wrappers -------------------------------

void BG95UsbSdr::ctrlOut(uint8_t req, uint16_t wValue, uint16_t wIndex,
                         const uint8_t *payload, uint16_t len) const {
    int rc = transport_->controlTransfer(kBmReqVendorOut, req, wValue, wIndex,
                                         const_cast<uint8_t *>(payload), len,
                                         kCtrlTimeoutMs);
    if (rc < 0) {
        char buf[96];
        std::snprintf(buf, sizeof(buf),
                      "bg95usb: EP0 OUT req=0x%02X failed (rc=%d)", req, rc);
        throw std::runtime_error(buf);
    }
}

void BG95UsbSdr::ctrlIn(uint8_t req, uint16_t wValue, uint16_t wIndex,
                        uint8_t *payload, uint16_t len) const {
    int rc = transport_->controlTransfer(kBmReqVendorIn, req, wValue, wIndex,
                                         payload, len, kCtrlTimeoutMs);
    if (rc < static_cast<int>(len)) {
        char buf[96];
        std::snprintf(buf, sizeof(buf),
                      "bg95usb: EP0 IN req=0x%02X failed (rc=%d, expected=%u)",
                      req, rc, static_cast<unsigned>(len));
        throw std::runtime_error(buf);
    }
}

void BG95UsbSdr::applyStreamCtrlLocked() {
    uint32_t mode = kStreamStop;
    if (rxActive_ && txActive_)      mode = kStreamDuplex;
    else if (rxActive_)              mode = kStreamRx;
    else if (txActive_)              mode = kStreamTx;

    bool framed = framedDefault_;
    if (rxActive_ && rxStream_)      framed = rxStream_->framed;
    else if (txActive_ && txStream_) framed = txStream_->framed;

    uint32_t flags = 0;
    if (framed)    flags |= kStreamFlagFramedHdr;
    if (testTone_) flags |= kStreamFlagTestTone;
    if (loopback_) flags |= kStreamFlagLoopback;

    uint8_t pay[8];
    putLe32(pay + 0, mode);
    putLe32(pay + 4, flags);
    ctrlOut(kReqStreamCtrl, 0, 0, pay, sizeof(pay));
}

// ---- Identification API --------------------------------------------------

std::string BG95UsbSdr::getDriverKey() const {
    return "bg95usb";
}

std::string BG95UsbSdr::getHardwareKey() const {
    return "MDM9205-SDR105";
}

SoapySDR::Kwargs BG95UsbSdr::getHardwareInfo() const {
    UsbDeviceDesc u = transport_->deviceDesc();
    SoapySDR::Kwargs info;
    info["hwid"]         = formatHex16(devInfo_.hwid);
    info["proto_ver"]    = std::to_string(devInfo_.version);
    info["fw_rev"]       = formatHex32(devInfo_.fwRev);
    info["caps"]         = formatCaps(devInfo_.caps);
    info["dsp_status"]   = formatHex32(devInfo_.dspStatus);
    info["min_freq_khz"] = std::to_string(devInfo_.minFreqKhz);
    info["max_freq_khz"] = std::to_string(devInfo_.maxFreqKhz);
    info["max_rate_hz"]  = std::to_string(devInfo_.maxRateHz);
    info["transport"]    = u.transport;
    info["address"]      = u.address;
    if (!u.manufacturer.empty()) info["manufacturer"] = u.manufacturer;
    if (!u.product.empty())      info["product"]      = u.product;
    if (!u.serial.empty())       info["serial"]       = u.serial;
    return info;
}

// ---- Channels API --------------------------------------------------------

size_t BG95UsbSdr::getNumChannels(const int direction) const {
    if (direction == SOAPY_SDR_RX || direction == SOAPY_SDR_TX) return 1;
    return 0;
}

SoapySDR::Kwargs BG95UsbSdr::getChannelInfo(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    SoapySDR::Kwargs info;
    info["chip"] = "SDR105";
    info["direction"] = (direction == SOAPY_SDR_RX) ? "RX" : "TX";
    return info;
}

bool BG95UsbSdr::getFullDuplex(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    return true;
}

// ---- Stream API ----------------------------------------------------------

std::vector<std::string> BG95UsbSdr::getStreamFormats(const int direction,
                                                      const size_t channel) const {
    checkChannel(direction, channel);
    return {SOAPY_SDR_CS16, SOAPY_SDR_CF32};
}

std::string BG95UsbSdr::getNativeStreamFormat(const int direction,
                                              const size_t channel,
                                              double &fullScale) const {
    checkChannel(direction, channel);
    fullScale = 32768.0;
    return SOAPY_SDR_CS16;
}

SoapySDR::ArgInfoList BG95UsbSdr::getStreamArgsInfo(const int direction,
                                                    const size_t channel) const {
    checkChannel(direction, channel);
    SoapySDR::ArgInfo framedArg;
    framedArg.key = "framed";
    framedArg.value = framedDefault_ ? "1" : "0";
    framedArg.name = "BQI1 Framed Header";
    framedArg.description = "Use 16-byte BQI1 frame headers with seq & 19.2 MHz VSTMR timestamp";
    framedArg.type = SoapySDR::ArgInfo::BOOL;
    return {framedArg};
}

SoapySDR::Stream *BG95UsbSdr::setupStream(const int direction,
                                          const std::string &format,
                                          const std::vector<size_t> &channels,
                                          const SoapySDR::Kwargs &args) {
    if (!channels.empty() && (channels.size() != 1 || channels[0] != 0)) {
        throw std::runtime_error("bg95usb: only channel 0 is supported");
    }
    checkChannel(direction, 0);

    StreamFormat fmt;
    if (format == SOAPY_SDR_CS16)      fmt = StreamFormat::CS16;
    else if (format == SOAPY_SDR_CF32) fmt = StreamFormat::CF32;
    else throw std::runtime_error("bg95usb: unsupported stream format '" + format + "'");

    std::lock_guard<std::mutex> lk(stateMtx_);
    if (direction == SOAPY_SDR_RX && rxStream_ != nullptr) {
        throw std::runtime_error("bg95usb: RX stream already open");
    }
    if (direction == SOAPY_SDR_TX && txStream_ != nullptr) {
        throw std::runtime_error("bg95usb: TX stream already open");
    }

    auto *s = new Bg95Stream();
    s->direction = direction;
    s->format    = fmt;
    s->framed    = args.count("framed") ? parseBoolSetting(args.at("framed")) : framedDefault_;

    if (direction == SOAPY_SDR_RX) rxStream_ = s;
    else                           txStream_ = s;

    return reinterpret_cast<SoapySDR::Stream *>(s);
}

void BG95UsbSdr::closeStream(SoapySDR::Stream *stream) {
    if (!stream) return;
    auto *s = reinterpret_cast<Bg95Stream *>(stream);
    std::lock_guard<std::mutex> lk(stateMtx_);
    if (s->active) {
        s->active = false;
        if (s->direction == SOAPY_SDR_RX) rxActive_ = false;
        else                              txActive_ = false;
        try { applyStreamCtrlLocked(); } catch (...) {}
        if (s->direction == SOAPY_SDR_RX) {
            transport_->stopAsyncBulkIn();
        }
    }
    if (s == rxStream_) rxStream_ = nullptr;
    if (s == txStream_) txStream_ = nullptr;
    delete s;
}

size_t BG95UsbSdr::getStreamMTU(SoapySDR::Stream *stream) const {
    if (!stream) return kIqMaxPairsPerHs;
    auto *s = reinterpret_cast<Bg95Stream *>(stream);
    return s->framed ? kIqMaxPairsPerHs : (kUsbMaxPacketHs / 4u);
}

int BG95UsbSdr::activateStream(SoapySDR::Stream *stream,
                               const int /*flags*/,
                               const long long /*timeNs*/,
                               const size_t /*numElems*/) {
    if (!stream) return SOAPY_SDR_STREAM_ERROR;
    auto *s = reinterpret_cast<Bg95Stream *>(stream);
    std::lock_guard<std::mutex> lk(stateMtx_);
    s->active = true;
    s->hasLastSeq = false;
    s->rxPending.clear();
    s->rawResidue.clear();
    s->rawResidueOff = 0;
    if (s->rawResidue.capacity() < 131072u) {
        s->rawResidue.reserve(131072u);
    }
    bool startedAsync = false;
    if (s->direction == SOAPY_SDR_RX) {
        transport_->flushBulkIn();
        rxActive_ = true;
        if (!loopback_) {
            transport_->startAsyncBulkIn();
            startedAsync = true;
        }
    } else {
        txActive_ = true;
    }
    try {
        applyStreamCtrlLocked();
    } catch (const std::exception &e) {
        if (startedAsync) {
            transport_->stopAsyncBulkIn();
        }
        s->active = false;
        if (s->direction == SOAPY_SDR_RX) rxActive_ = false;
        else                              txActive_ = false;
        SoapySDR::logf(SOAPY_SDR_ERROR, "bg95usb activateStream: %s", e.what());
        return SOAPY_SDR_STREAM_ERROR;
    }
    return 0;
}

int BG95UsbSdr::deactivateStream(SoapySDR::Stream *stream,
                                 const int /*flags*/,
                                 const long long /*timeNs*/) {
    if (!stream) return SOAPY_SDR_STREAM_ERROR;
    auto *s = reinterpret_cast<Bg95Stream *>(stream);
    std::lock_guard<std::mutex> lk(stateMtx_);
    s->active = false;
    if (s->direction == SOAPY_SDR_RX) rxActive_ = false;
    else                              txActive_ = false;
    int rc = 0;
    try {
        applyStreamCtrlLocked();
    } catch (const std::exception &e) {
        SoapySDR::logf(SOAPY_SDR_ERROR, "bg95usb deactivateStream: %s", e.what());
        rc = SOAPY_SDR_STREAM_ERROR;
    }
    if (s->direction == SOAPY_SDR_RX) {
        transport_->stopAsyncBulkIn();
        transport_->flushBulkIn();
        s->rxPending.clear();
        s->rawResidue.clear();
        s->rawResidueOff = 0;
    }
    return rc;
}

long long BG95UsbSdr::extendVstmrNs(Bg95Stream &s, uint32_t vstmr32) {
    if (s.hasLastSeq && vstmr32 < s.lastVstmr && (s.lastVstmr - vstmr32) > 0x80000000u) {
        s.vstmrHigh += (1ULL << 32);
    }
    s.lastVstmr = vstmr32;
    return vstmrTicksToNs(s.vstmrHigh | static_cast<uint64_t>(vstmr32));
}

int BG95UsbSdr::readStream(SoapySDR::Stream *stream,
                           void *const *buffs,
                           const size_t numElems,
                           int &flags,
                           long long &timeNs,
                           const long timeoutUs) {
    if (!stream || !buffs || !buffs[0]) return SOAPY_SDR_STREAM_ERROR;
    auto *s = reinterpret_cast<Bg95Stream *>(stream);
    if (s->direction != SOAPY_SDR_RX || !s->active) return SOAPY_SDR_STREAM_ERROR;
    if (numElems == 0) {
        flags = 0;
        timeNs = 0;
        return 0;
    }

    const bool onePacket = (flags & SOAPY_SDR_ONE_PACKET) != 0;
    flags = 0;
    timeNs = 0;

    double rxRate = 1920000.0;
    {
        std::lock_guard<std::mutex> lk(stateMtx_);
        rxRate = cachedRxRate_ > 0.0 ? cachedRxRate_ : 1920000.0;
    }

    auto deadline = std::chrono::steady_clock::now() +
                    std::chrono::microseconds(std::max<long>(0, timeoutUs));

    auto writePairsFromI16 = [&](const int16_t *srcIq, size_t countPairs, size_t dstOffsetPairs) {
        if (s->format == StreamFormat::CS16) {
            auto *dst = static_cast<int16_t *>(buffs[0]) + dstOffsetPairs * 2;
            std::memcpy(dst, srcIq, countPairs * 4u);
        } else {
            auto *dst = static_cast<float *>(buffs[0]) + dstOffsetPairs * 2;
            constexpr float kInvScale = 1.0f / 32768.0f;
            for (size_t i = 0; i < countPairs * 2; ++i) {
                dst[i] = static_cast<float>(srcIq[i]) * kInvScale;
            }
        }
    };

    auto writePairsFromLeBytes = [&](const uint8_t *srcBytes, size_t countPairs, size_t dstOffsetPairs) {
        if (s->format == StreamFormat::CS16) {
            auto *dst = static_cast<int16_t *>(buffs[0]) + dstOffsetPairs * 2;
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
            std::memcpy(dst, srcBytes, countPairs * 4u);
#else
            for (size_t i = 0; i < countPairs * 2; ++i) {
                dst[i] = getLeI16(srcBytes + i * 2u);
            }
#endif
        } else {
            auto *dst = static_cast<float *>(buffs[0]) + dstOffsetPairs * 2;
            constexpr float kInvScale = 1.0f / 32768.0f;
            for (size_t i = 0; i < countPairs * 2; ++i) {
                dst[i] = static_cast<float>(getLeI16(srcBytes + i * 2u)) * kInvScale;
            }
        }
    };

    auto writeCs8PairsFromBytes = [&](const uint8_t *srcBytes, size_t countPairs, size_t dstOffsetPairs) {
        if (s->format == StreamFormat::CS16) {
            auto *dst = static_cast<int16_t *>(buffs[0]) + dstOffsetPairs * 2;
            for (size_t i = 0; i < countPairs * 2; ++i) {
                dst[i] = static_cast<int16_t>(static_cast<int8_t>(srcBytes[i])) << 3;
            }
        } else {
            auto *dst = static_cast<float *>(buffs[0]) + dstOffsetPairs * 2;
            constexpr float kScaleCs8 = 8.0f / 32768.0f;
            for (size_t i = 0; i < countPairs * 2; ++i) {
                dst[i] = static_cast<float>(static_cast<int8_t>(srcBytes[i])) * kScaleCs8;
            }
        }
    };

    auto compactResidue = [&]() {
        if (s->rawResidueOff >= s->rawResidue.size()) {
            s->rawResidue.clear();
            s->rawResidueOff = 0;
        } else if (s->rawResidueOff >= 32768u) {
            size_t rem = s->rawResidue.size() - s->rawResidueOff;
            std::memmove(s->rawResidue.data(), s->rawResidue.data() + s->rawResidueOff, rem);
            s->rawResidue.resize(rem);
            s->rawResidueOff = 0;
        }
    };

    constexpr size_t kBulkReadChunk = 65536u;

    if (!s->framed) {
        // Raw CS16 mode (zero-allocation direct decode from residue buffer)
        size_t copiedPairs = 0;

        while (copiedPairs < numElems) {
            size_t availBytes = s->rawResidue.size() - s->rawResidueOff;
            size_t availPairs = availBytes / 4u;
            if (availPairs > 0) {
                size_t takePairs = std::min(availPairs, numElems - copiedPairs);
                writePairsFromLeBytes(s->rawResidue.data() + s->rawResidueOff, takePairs, copiedPairs);
                copiedPairs += takePairs;
                s->rawResidueOff += takePairs * 4u;
                compactResidue();
                if (copiedPairs == numElems || onePacket) break;
            }

            auto now = std::chrono::steady_clock::now();
            if (copiedPairs > 0 && now >= deadline) break;
            unsigned int waitMs = 0;
            if (now < deadline) {
                auto remUs = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
                waitMs = static_cast<unsigned int>(std::max<long long>(1, (remUs + 999) / 1000));
            }
            compactResidue();
            size_t needBytes = (numElems - copiedPairs) * 4u;
            size_t reqBytes = std::min<size_t>(kBulkReadChunk, std::max<size_t>(kUsbMaxPacketHs, needBytes));
            size_t oldSize = s->rawResidue.size();
            s->rawResidue.resize(oldSize + reqBytes);
            size_t got = 0;
            int rc = transport_->bulkRead(s->rawResidue.data() + oldSize, reqBytes, got,
                                          copiedPairs > 0 ? std::min(waitMs, 5u) : waitMs);
            s->rawResidue.resize(oldSize + got);
            if (rc == kTrTimeout) {
                return copiedPairs > 0 ? static_cast<int>(copiedPairs) : SOAPY_SDR_TIMEOUT;
            }
            if (rc != kTrOk) {
                return copiedPairs > 0 ? static_cast<int>(copiedPairs) : SOAPY_SDR_STREAM_ERROR;
            }
        }
        return static_cast<int>(copiedPairs);
    }

    // Framed "BQI1" mode: zero-allocation fast path directly from rawResidue -> buffs[0]
    size_t outPairs = 0;
    bool setFirstMeta = false;

    while (outPairs < numElems) {
        // 1. Drain any single straddling remainder frame stashed in rxPending first.
        while (!s->rxPending.empty() && outPairs < numElems) {
            RxPendingFrame &pf = s->rxPending.front();
            if (pf.overflow && outPairs > 0) {
                return static_cast<int>(outPairs);
            }

            size_t totalPairs = pf.iq.size() / 2u;
            size_t availPairs = totalPairs - pf.pairOffset;
            if (availPairs == 0) {
                s->rxPending.pop_front();
                continue;
            }

            if (!setFirstMeta) {
                if (pf.hasTime) {
                    flags |= SOAPY_SDR_HAS_TIME;
                    long long offsetNs = static_cast<long long>(
                        std::llround(static_cast<double>(pf.pairOffset) * 1e9 / rxRate));
                    timeNs = pf.baseTimeNs + offsetNs;
                }
                if (pf.overflow) {
                    flags |= SOAPY_SDR_END_ABRUPT;
                }
                setFirstMeta = true;
            }

            size_t takePairs = std::min(availPairs, numElems - outPairs);
            writePairsFromI16(pf.iq.data() + pf.pairOffset * 2u, takePairs, outPairs);
            outPairs += takePairs;
            pf.pairOffset += takePairs;

            bool finishedFrame = (pf.pairOffset >= totalPairs);
            bool frameOverflow = pf.overflow;
            if (finishedFrame) {
                s->rxPending.pop_front();
            }
            if (frameOverflow || onePacket) {
                return static_cast<int>(outPairs);
            }
        }

        if (outPairs >= numElems) break;

        // 2. Fast-path parse complete BQI1 frames directly from rawResidue into buffs[0].
        bool parsedAny = false;
        const uint8_t *data = s->rawResidue.data();
        const size_t totalLen = s->rawResidue.size();
        size_t off = s->rawResidueOff;

        while (outPairs < numElems && off + kIqFrameHdrSize <= totalLen) {
            Bg95IqFrameHdr hdr;
            if (!Bg95IqFrameHdr::decode(data + off, totalLen - off, hdr)) {
                ++off;
                continue;
            }
            if (hdr.nPairs == 0 || hdr.nPairs > 4096u) {
                ++off;
                continue;
            }
            bool isCs8 = (hdr.flags & kIqFlagCs8) != 0;
            size_t bytesPerPair = isCs8 ? 2u : 4u;
            size_t frameBytes = kIqFrameHdrSize + static_cast<size_t>(hdr.nPairs) * bytesPerPair;
            if (off + frameBytes > totalLen) {
                break; // Incomplete trailing frame; retain in rawResidue
            }

            bool seqGap = s->hasLastSeq && (hdr.seq != s->lastSeq + 1u);
            bool overflow = ((hdr.flags & kIqFlagOverflow) != 0) || seqGap;
            // Do not merge across an overflow boundary if we already collected prior samples:
            // leave `off` at this frame so the next readStream() reports END_ABRUPT cleanly.
            if (overflow && outPairs > 0) {
                s->rawResidueOff = off;
                compactResidue();
                return static_cast<int>(outPairs);
            }

            long long tNs = extendVstmrNs(*s, hdr.vstmrTs);
            s->lastSeq = hdr.seq;
            s->hasLastSeq = true;

            if (!setFirstMeta) {
                flags |= SOAPY_SDR_HAS_TIME;
                timeNs = tNs;
                if (overflow) {
                    flags |= SOAPY_SDR_END_ABRUPT;
                }
                setFirstMeta = true;
            }

            const uint8_t *iqBytes = data + off + kIqFrameHdrSize;
            size_t nPairs = static_cast<size_t>(hdr.nPairs);
            size_t room = numElems - outPairs;
            size_t takePairs = std::min(nPairs, room);

            if (isCs8) {
                writeCs8PairsFromBytes(iqBytes, takePairs, outPairs);
            } else {
                writePairsFromLeBytes(iqBytes, takePairs, outPairs);
            }
            outPairs += takePairs;
            off += frameBytes;
            parsedAny = true;

            if (takePairs < nPairs) {
                // Only stash the straddling tail of this single frame (at most once per call)
                RxPendingFrame pf;
                pf.baseTimeNs = tNs;
                pf.hasTime    = true;
                pf.overflow   = overflow;
                pf.pairOffset = takePairs;
                pf.iq.resize(nPairs * 2u);
                if (isCs8) {
                    for (size_t i = takePairs * 2u; i < nPairs * 2u; ++i) {
                        pf.iq[i] = static_cast<int16_t>(static_cast<int8_t>(iqBytes[i])) << 3;
                    }
                } else {
                    for (size_t i = takePairs * 2u; i < nPairs * 2u; ++i) {
                        pf.iq[i] = getLeI16(iqBytes + i * 2u);
                    }
                }
                s->rxPending.push_back(std::move(pf));
                s->rawResidueOff = off;
                compactResidue();
                return static_cast<int>(outPairs);
            }

            if (overflow || onePacket) {
                s->rawResidueOff = off;
                compactResidue();
                return static_cast<int>(outPairs);
            }
        }

        s->rawResidueOff = off;
        compactResidue();

        if (outPairs >= numElems) break;

        if (!parsedAny && (s->rawResidue.size() - s->rawResidueOff) > 65536u) {
            s->rawResidue.clear();
            s->rawResidueOff = 0;
            if (outPairs == 0) return SOAPY_SDR_CORRUPTION;
            break;
        }

        // 3. Fetch next bulk chunk straight into rawResidue (up to 64 KiB per lock).
        auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return outPairs > 0 ? static_cast<int>(outPairs) : SOAPY_SDR_TIMEOUT;
        }
        auto remUs = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
        unsigned int waitMs = static_cast<unsigned int>(std::max<long long>(1, (remUs + 999) / 1000));
        if (outPairs > 0) {
            waitMs = std::min(waitMs, 5u);
        }

        size_t oldSize = s->rawResidue.size();
        s->rawResidue.resize(oldSize + kBulkReadChunk);
        size_t got = 0;
        int rc = transport_->bulkRead(s->rawResidue.data() + oldSize, kBulkReadChunk, got, waitMs);
        s->rawResidue.resize(oldSize + got);
        if (rc == kTrTimeout) {
            return outPairs > 0 ? static_cast<int>(outPairs) : SOAPY_SDR_TIMEOUT;
        }
        if (rc != kTrOk) {
            return outPairs > 0 ? static_cast<int>(outPairs) : SOAPY_SDR_STREAM_ERROR;
        }
        if (got == 0) continue;
    }

    return static_cast<int>(outPairs);
}

int BG95UsbSdr::writeStream(SoapySDR::Stream *stream,
                            const void *const *buffs,
                            const size_t numElems,
                            int &flags,
                            const long long timeNs,
                            const long timeoutUs) {
    if (!stream || !buffs || !buffs[0]) return SOAPY_SDR_STREAM_ERROR;
    auto *s = reinterpret_cast<Bg95Stream *>(stream);
    if (s->direction != SOAPY_SDR_TX || !s->active) return SOAPY_SDR_STREAM_ERROR;
    if (numElems == 0) return 0;

    double txRate = 1920000.0;
    {
        std::lock_guard<std::mutex> lk(stateMtx_);
        txRate = cachedTxRate_ > 0.0 ? cachedTxRate_ : 1920000.0;
    }

    const unsigned int waitMs = static_cast<unsigned int>(
        std::max<long>(1, (timeoutUs + 999) / 1000));
    const bool hasTime = (flags & SOAPY_SDR_HAS_TIME) != 0;
    const bool endBurst = (flags & SOAPY_SDR_END_BURST) != 0;
    const size_t maxPairsPerPkt = s->framed ? kIqMaxPairsPerHs : (kUsbMaxPacketHs / 4u);

    // Batch up to 16 KiB (32 x 512 B HS packets = 4 x 4096 B DWC3 OUT TRBs) per
    // bulkWrite() syscall to sustain full 7.68 MSps (30.72 MB/s) continuous TX!
    constexpr size_t kTxBatchMaxBytes = 32u * kUsbMaxPacketHs;
    uint8_t batch[kTxBatchMaxBytes];
    size_t sentPairs = 0;

    while (sentPairs < numElems) {
        size_t batchBytes = 0;
        size_t batchPairs = 0;

        if (!s->framed) {
            // Raw CS16 fast path: pack up to 4096 pairs (16 KiB) in one bulkWrite.
            size_t maxPairs = kTxBatchMaxBytes / 4u;
            batchPairs = std::min(numElems - sentPairs, maxPairs);
            if (s->format == StreamFormat::CS16) {
                const auto *src = static_cast<const int16_t *>(buffs[0]) + sentPairs * 2u;
                for (size_t i = 0; i < batchPairs * 2u; ++i) {
                    putLeI16(batch + i * 2u, src[i]);
                }
            } else {
                const auto *src = static_cast<const float *>(buffs[0]) + sentPairs * 2u;
                for (size_t i = 0; i < batchPairs * 2u; ++i) {
                    putLeI16(batch + i * 2u, floatToI16(src[i]));
                }
            }
            batchBytes = batchPairs * 4u;
        } else {
            // Framed "BQI1" path: pack up to 32 x 512 B frames per bulkWrite.
            while (sentPairs + batchPairs < numElems &&
                   batchBytes + kUsbMaxPacketHs <= kTxBatchMaxBytes) {
                size_t curIdx = sentPairs + batchPairs;
                size_t chunkPairs = std::min(numElems - curIdx, maxPairsPerPkt);
                uint8_t *pkt = batch + batchBytes;

                Bg95IqFrameHdr hdr;
                hdr.flags = (endBurst && (curIdx + chunkPairs == numElems)) ? kIqFlagTxBurst : 0u;
                if (hasTime) hdr.flags |= kIqFlagTxBurst;
                hdr.nPairs = static_cast<uint16_t>(chunkPairs);
                hdr.seq = s->txSeq++;
                if (hasTime) {
                    long long chunkNs = timeNs + static_cast<long long>(
                        std::llround(static_cast<double>(curIdx) * 1e9 / txRate));
                    hdr.vstmrTs = nsToVstmrTicks(chunkNs);
                } else {
                    hdr.vstmrTs = 0;
                }
                hdr.encode(pkt);

                size_t off = kIqFrameHdrSize;
                if (s->format == StreamFormat::CS16) {
                    const auto *src = static_cast<const int16_t *>(buffs[0]) + curIdx * 2u;
                    for (size_t i = 0; i < chunkPairs * 2u; ++i) {
                        putLeI16(pkt + off + i * 2u, src[i]);
                    }
                } else {
                    const auto *src = static_cast<const float *>(buffs[0]) + curIdx * 2u;
                    for (size_t i = 0; i < chunkPairs * 2u; ++i) {
                        putLeI16(pkt + off + i * 2u, floatToI16(src[i]));
                    }
                }

                size_t pktLen = off + chunkPairs * 4u;
                if (curIdx + chunkPairs < numElems && pktLen < kUsbMaxPacketHs) {
                    std::memset(pkt + pktLen, 0, kUsbMaxPacketHs - pktLen);
                    pktLen = kUsbMaxPacketHs;
                }
                batchBytes += pktLen;
                batchPairs += chunkPairs;
            }
        }

        size_t written = 0;
        int rc = transport_->bulkWrite(batch, batchBytes, written, waitMs);
        if (rc != kTrOk) {
            if (sentPairs > 0) return static_cast<int>(sentPairs);
            return (rc == kTrTimeout) ? SOAPY_SDR_TIMEOUT : SOAPY_SDR_STREAM_ERROR;
        }
        sentPairs += batchPairs;
    }

    return static_cast<int>(sentPairs);
}

// ---- Antenna API ---------------------------------------------------------

std::vector<std::string> BG95UsbSdr::listAntennas(const int direction,
                                                  const size_t channel) const {
    checkChannel(direction, channel);
    if (direction == SOAPY_SDR_RX) return {"RX_MAIN", "RX_AUX", "LOOPBACK"};
    return {"TX_MAIN", "LOOPBACK"};
}

void BG95UsbSdr::setAntenna(const int direction, const size_t channel,
                            const std::string &name) {
    checkChannel(direction, channel);
    uint32_t antId = antennaNameToId(direction, name);
    uint8_t pay[4];
    putLe32(pay, antId);
    ctrlOut(kReqSetAntenna, 0, dirToCh(direction), pay, sizeof(pay));
}

std::string BG95UsbSdr::getAntenna(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    uint8_t pay[4]{};
    ctrlIn(kReqGetAntenna, 0, dirToCh(direction), pay, sizeof(pay));
    return antennaIdToName(getLe32(pay));
}

// ---- DC Offset API -------------------------------------------------------

bool BG95UsbSdr::hasDCOffsetMode(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    return direction == SOAPY_SDR_RX;
}

void BG95UsbSdr::setDCOffsetMode(const int direction, const size_t channel,
                                 const bool automatic) {
    checkChannel(direction, channel);
    uint8_t pay[4];
    putLe32(pay, automatic ? 1u : 0u);
    ctrlOut(kReqSetDcOffset, 0, dirToCh(direction), pay, sizeof(pay));
    if (direction == SOAPY_SDR_RX) {
        std::lock_guard<std::mutex> lk(stateMtx_);
        dcOffsetAutoRx_ = automatic;
    }
}

bool BG95UsbSdr::getDCOffsetMode(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    if (direction != SOAPY_SDR_RX) return false;
    std::lock_guard<std::mutex> lk(stateMtx_);
    return dcOffsetAutoRx_;
}

// ---- Gain API ------------------------------------------------------------

std::vector<std::string> BG95UsbSdr::listGains(const int direction,
                                               const size_t channel) const {
    checkChannel(direction, channel);
    if (direction == SOAPY_SDR_RX) return {"LNA", "VGA", "TIA"};
    return {"TX_PA"};
}

bool BG95UsbSdr::hasGainMode(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    return direction == SOAPY_SDR_RX;
}

void BG95UsbSdr::setGainMode(const int direction, const size_t channel,
                             const bool automatic) {
    checkChannel(direction, channel);
    uint8_t pay[4];
    putLe32(pay, automatic ? 1u : 0u);
    ctrlOut(kReqSetAgc, 0, dirToCh(direction), pay, sizeof(pay));
}

bool BG95UsbSdr::getGainMode(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    if (direction != SOAPY_SDR_RX) return false;
    uint8_t pay[4]{};
    ctrlIn(kReqGetAgc, 0, dirToCh(direction), pay, sizeof(pay));
    return getLe32(pay) != 0;
}

void BG95UsbSdr::setGain(const int direction, const size_t channel, const double value) {
    checkChannel(direction, channel);
    uint32_t elem = (direction == SOAPY_SDR_TX) ? kGainTxPa : kGainOverall;
    int32_t mdb = static_cast<int32_t>(std::llround(value * 1000.0));
    uint8_t pay[8];
    putLe32(pay + 0, elem);
    putLeI32(pay + 4, mdb);
    ctrlOut(kReqSetGain, static_cast<uint16_t>(elem), dirToCh(direction), pay, sizeof(pay));
}

void BG95UsbSdr::setGain(const int direction, const size_t channel,
                         const std::string &name, const double value) {
    checkChannel(direction, channel);
    uint32_t elem = gainNameToId(direction, name);
    int32_t mdb = static_cast<int32_t>(std::llround(value * 1000.0));
    uint8_t pay[8];
    putLe32(pay + 0, elem);
    putLeI32(pay + 4, mdb);
    ctrlOut(kReqSetGain, static_cast<uint16_t>(elem), dirToCh(direction), pay, sizeof(pay));
}

double BG95UsbSdr::getGain(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    uint32_t elem = (direction == SOAPY_SDR_TX) ? kGainTxPa : kGainOverall;
    uint8_t pay[4]{};
    ctrlIn(kReqGetGain, static_cast<uint16_t>(elem), dirToCh(direction), pay, sizeof(pay));
    return static_cast<double>(getLeI32(pay)) / 1000.0;
}

double BG95UsbSdr::getGain(const int direction, const size_t channel,
                           const std::string &name) const {
    checkChannel(direction, channel);
    uint32_t elem = gainNameToId(direction, name);
    uint8_t pay[4]{};
    ctrlIn(kReqGetGain, static_cast<uint16_t>(elem), dirToCh(direction), pay, sizeof(pay));
    return static_cast<double>(getLeI32(pay)) / 1000.0;
}

SoapySDR::Range BG95UsbSdr::getGainRange(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    if (direction == SOAPY_SDR_RX) return SoapySDR::Range(0.0, 78.0, 1.0);
    return SoapySDR::Range(0.0, 60.0, 1.0);
}

SoapySDR::Range BG95UsbSdr::getGainRange(const int direction, const size_t channel,
                                         const std::string &name) const {
    checkChannel(direction, channel);
    if (direction == SOAPY_SDR_RX) {
        if (name == "LNA") return SoapySDR::Range(0.0, 36.0, 1.0);
        if (name == "VGA") return SoapySDR::Range(0.0, 30.0, 1.0);
        if (name == "TIA") return SoapySDR::Range(0.0, 12.0, 1.0);
    } else if (direction == SOAPY_SDR_TX) {
        if (name == "TX_PA") return SoapySDR::Range(0.0, 60.0, 1.0);
    }
    throw std::runtime_error("bg95usb: unknown gain element '" + name + "'");
}

// ---- Frequency API -------------------------------------------------------

void BG95UsbSdr::setFrequency(const int direction, const size_t channel,
                              const double frequency, const SoapySDR::Kwargs &/*args*/) {
    checkChannel(direction, channel);
    if (frequency < 0.0) {
        throw std::runtime_error("bg95usb: negative frequency");
    }
    uint64_t hz = static_cast<uint64_t>(std::llround(frequency));
    uint8_t pay[8];
    putLe64(pay, hz);
    ctrlOut(kReqSetFreq, 0, dirToCh(direction), pay, sizeof(pay));
}

void BG95UsbSdr::setFrequency(const int direction, const size_t channel,
                              const std::string &name, const double frequency,
                              const SoapySDR::Kwargs &args) {
    if (name != "RF") {
        throw std::runtime_error("bg95usb: unknown frequency component '" + name + "'");
    }
    setFrequency(direction, channel, frequency, args);
}

double BG95UsbSdr::getFrequency(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    uint8_t pay[8]{};
    ctrlIn(kReqGetFreq, 0, dirToCh(direction), pay, sizeof(pay));
    return static_cast<double>(getLe64(pay));
}

double BG95UsbSdr::getFrequency(const int direction, const size_t channel,
                                const std::string &name) const {
    if (name != "RF") {
        throw std::runtime_error("bg95usb: unknown frequency component '" + name + "'");
    }
    return getFrequency(direction, channel);
}

std::vector<std::string> BG95UsbSdr::listFrequencies(const int direction,
                                                     const size_t channel) const {
    checkChannel(direction, channel);
    return {"RF"};
}

SoapySDR::RangeList BG95UsbSdr::getFrequencyRange(const int direction,
                                                  const size_t channel) const {
    checkChannel(direction, channel);
    double minHz = devInfo_.minFreqKhz ? static_cast<double>(devInfo_.minFreqKhz) * 1e3 : 430e6;
    double maxHz = devInfo_.maxFreqKhz ? static_cast<double>(devInfo_.maxFreqKhz) * 1e3 : 2300e6;
    return {SoapySDR::Range(minHz, maxHz)};
}

SoapySDR::RangeList BG95UsbSdr::getFrequencyRange(const int direction,
                                                  const size_t channel,
                                                  const std::string &name) const {
    if (name != "RF") {
        throw std::runtime_error("bg95usb: unknown frequency component '" + name + "'");
    }
    return getFrequencyRange(direction, channel);
}

// ---- Sample Rate API -----------------------------------------------------

void BG95UsbSdr::setSampleRate(const int direction, const size_t channel,
                               const double rate) {
    checkChannel(direction, channel);
    if (rate <= 0.0) throw std::runtime_error("bg95usb: non-positive sample rate");
    uint32_t hz = static_cast<uint32_t>(std::llround(rate));
    uint8_t pay[4];
    putLe32(pay, hz);
    ctrlOut(kReqSetSampleRate, 0, dirToCh(direction), pay, sizeof(pay));

    std::lock_guard<std::mutex> lk(stateMtx_);
    if (direction == SOAPY_SDR_RX) cachedRxRate_ = static_cast<double>(hz);
    else                           cachedTxRate_ = static_cast<double>(hz);
}

double BG95UsbSdr::getSampleRate(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    uint8_t pay[4]{};
    ctrlIn(kReqGetSampleRate, 0, dirToCh(direction), pay, sizeof(pay));
    return static_cast<double>(getLe32(pay));
}

std::vector<double> BG95UsbSdr::listSampleRates(const int direction,
                                                const size_t channel) const {
    checkChannel(direction, channel);
    if (direction == SOAPY_SDR_TX) {
        return {1920000.0, 3840000.0, 7680000.0};
    }
    return kSampleRates;
}

SoapySDR::RangeList BG95UsbSdr::getSampleRateRange(const int direction,
                                                   const size_t channel) const {
    checkChannel(direction, channel);
    const auto rates = listSampleRates(direction, channel);
    SoapySDR::RangeList out;
    out.reserve(rates.size());
    for (double r : rates) {
        out.emplace_back(r, r);
    }
    return out;
}

// ---- Bandwidth API -------------------------------------------------------

void BG95UsbSdr::setBandwidth(const int direction, const size_t channel,
                              const double bw) {
    checkChannel(direction, channel);
    if (bw <= 0.0) throw std::runtime_error("bg95usb: non-positive bandwidth");
    uint32_t hz = static_cast<uint32_t>(std::llround(bw));
    uint8_t pay[4];
    putLe32(pay, hz);
    ctrlOut(kReqSetBandwidth, 0, dirToCh(direction), pay, sizeof(pay));
}

double BG95UsbSdr::getBandwidth(const int direction, const size_t channel) const {
    checkChannel(direction, channel);
    uint8_t pay[4]{};
    ctrlIn(kReqGetBandwidth, 0, dirToCh(direction), pay, sizeof(pay));
    return static_cast<double>(getLe32(pay));
}

std::vector<double> BG95UsbSdr::listBandwidths(const int direction,
                                               const size_t channel) const {
    checkChannel(direction, channel);
    return kBandwidths;
}

SoapySDR::RangeList BG95UsbSdr::getBandwidthRange(const int direction,
                                                  const size_t channel) const {
    checkChannel(direction, channel);
    SoapySDR::RangeList out;
    out.reserve(kBandwidths.size());
    for (double b : kBandwidths) {
        out.emplace_back(b, b);
    }
    return out;
}

// ---- Register API (Direct MIPI RFFE Bus 0/1/2) ---------------------------

std::vector<std::string> BG95UsbSdr::listRegisterInterfaces() const {
    return {"RFFE"};
}

void BG95UsbSdr::writeRegister(const std::string &name,
                               const unsigned addr,
                               const unsigned value) {
    if (name != "RFFE") {
        throw std::runtime_error("bg95usb: unknown register interface '" + name + "'");
    }
    uint8_t bus  = static_cast<uint8_t>((addr >> 20) & 0x0Fu);
    uint8_t usid = static_cast<uint8_t>((addr >> 16) & 0x0Fu);
    uint16_t reg = static_cast<uint16_t>(addr & 0xFFFFu);
    uint16_t wValue = static_cast<uint16_t>((static_cast<uint16_t>(bus) << 8) | usid);
    uint8_t pay[4] = {static_cast<uint8_t>(value & 0xFFu), 0u, 0u, 0u};
    ctrlOut(kReqRffeRw, wValue, reg, pay, sizeof(pay));

    uint8_t resp[4]{};
    ctrlIn(kReqRffeGetLast, 0u, 0u, resp, sizeof(resp));
    if (resp[1] != 0u) {
        char msg[128];
        std::snprintf(msg, sizeof(msg),
                      "bg95usb: RFFE write bus=%u usid=0x%X reg=0x%04X failed (status=%u)",
                      bus, usid, reg, resp[1]);
        throw std::runtime_error(msg);
    }
}

unsigned BG95UsbSdr::readRegister(const std::string &name,
                                  const unsigned addr) const {
    if (name != "RFFE") {
        throw std::runtime_error("bg95usb: unknown register interface '" + name + "'");
    }
    uint8_t bus  = static_cast<uint8_t>((addr >> 20) & 0x0Fu);
    uint8_t usid = static_cast<uint8_t>((addr >> 16) & 0x0Fu);
    uint16_t reg = static_cast<uint16_t>(addr & 0xFFFFu);
    uint16_t wValue = static_cast<uint16_t>((static_cast<uint16_t>(bus) << 8) | usid);
    uint8_t pay[4] = {0u, 1u, 0u, 0u}; // is_read = 1
    ctrlOut(kReqRffeRw, wValue, reg, pay, sizeof(pay));

    uint8_t resp[4]{};
    ctrlIn(kReqRffeGetLast, 0u, 0u, resp, sizeof(resp));
    if (resp[1] != 0u) {
        char msg[128];
        std::snprintf(msg, sizeof(msg),
                      "bg95usb: RFFE read bus=%u usid=0x%X reg=0x%04X failed (status=%u)",
                      bus, usid, reg, resp[1]);
        throw std::runtime_error(msg);
    }
    return static_cast<unsigned>(resp[0]);
}

// ---- Settings API --------------------------------------------------------

SoapySDR::ArgInfoList BG95UsbSdr::getSettingInfo() const {
    SoapySDR::ArgInfoList list;

    {
        SoapySDR::ArgInfo a;
        a.key = "rf_mode";
        a.value = "live_rx";
        a.name = "RF Signal Source Mode";
        a.description = "Select signal source: live_rx, test_tone, or loopback";
        a.type = SoapySDR::ArgInfo::STRING;
        a.options = {"live_rx", "test_tone", "loopback"};
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "rf_rails";
        a.value = "off";
        a.name = "PME9205 Cold-EDL RF Rails";
        a.description = "Write 'on' to power PME9205 RF rails (SMPS2/LDO5/LDO3/LDO6/CLK4) and wake SDR105/IOTFE RX-only (TX PA strictly OFF)";
        a.type = SoapySDR::ArgInfo::STRING;
        a.options = {"off", "on"};
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "dsp_load";
        a.value = "";
        a.name = "Load Volatile Hexagon DSP";
        a.description = "Write path to bg95_dsp_edl.bin to load into OCIMEM (0x08620000) and boot QDSP6v67";
        a.type = SoapySDR::ArgInfo::STRING;
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "stats";
        a.value = "";
        a.name = "Device Stats";
        a.description = "Read-only JSON telemetry from REQ_GET_STATS (rx_frames, rx_drops, tx_frames, tx_underruns, rffe_ops, dsp_heartbeat)";
        a.type = SoapySDR::ArgInfo::STRING;
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "test_tone";
        a.value = "0";
        a.name = "NCO Test Tone";
        a.description = "Enable firmware NCO test-tone generator (STREAM_CTRL flag bit1)";
        a.type = SoapySDR::ArgInfo::BOOL;
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "loopback";
        a.value = "0";
        a.name = "Digital Loopback";
        a.description = "Enable TX->RX digital loopback (STREAM_CTRL flag bit2)";
        a.type = SoapySDR::ArgInfo::BOOL;
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "framed";
        a.value = "1";
        a.name = "BQI1 Framed Header";
        a.description = "Default BQI1 frame header mode for streams (STREAM_CTRL flag bit0)";
        a.type = SoapySDR::ArgInfo::BOOL;
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "dsp_status";
        a.value = "";
        a.name = "DSP Status";
        a.description = "Read-only JSON telemetry from REQ_DSP_STATUS (state, entry_pa, loaded_bytes, dsp_heartbeat)";
        a.type = SoapySDR::ArgInfo::STRING;
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "reboot";
        a.value = "stock";
        a.name = "Reboot Target";
        a.description = "Write 'stock' (cold boot NAND firmware) or 'edl' (warm reset to 05c6:9008)";
        a.type = SoapySDR::ArgInfo::STRING;
        a.options = {"stock", "edl"};
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "reboot_edl";
        a.value = "100";
        a.name = "Reboot to EDL";
        a.description = "Write delay_ms (0..65535) to send REQ_REBOOT_EDL (0xFE) and warm-reset into 05c6:9008";
        a.type = SoapySDR::ArgInfo::STRING;
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "reboot_stock";
        a.value = "100";
        a.name = "Reboot to Stock Firmware";
        a.description = "Write delay_ms (0..65535) to send REQ_REBOOT_STOCK (0xFF) and cold-boot stock flash firmware";
        a.type = SoapySDR::ArgInfo::STRING;
        list.push_back(a);
    }
    return list;
}

void BG95UsbSdr::writeSetting(const std::string &key, const std::string &value) {
    if (key == "rf_mode") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        bool wasLoopback = loopback_;
        if (value == "test_tone") {
            testTone_ = true;
            loopback_ = false;
        } else if (value == "loopback") {
            testTone_ = false;
            loopback_ = true;
        } else if (value == "live_rx") {
            testTone_ = false;
            loopback_ = false;
        } else {
            throw std::runtime_error("bg95usb: invalid rf_mode '" + value + "' (expected live_rx, test_tone, loopback)");
        }
        if (rxActive_ && loopback_ && !wasLoopback) {
            transport_->stopAsyncBulkIn();
        } else if (rxActive_ && !loopback_ && wasLoopback) {
            transport_->startAsyncBulkIn();
        }
        if (rxActive_ || txActive_) applyStreamCtrlLocked();
        return;
    }
    if (key == "rf_rails") {
        bool wantOn = parseBoolSetting(value);
        if (wantOn) {
            uint8_t bootPay[8];
            putLe32(bootPay + 0, kDspOcimemBase);
            putLe32(bootPay + 4, kDspBootFlagRfRails);
            ctrlOut(kReqDspBoot, 0u, 0u, bootPay, sizeof(bootPay));
            std::lock_guard<std::mutex> lk(stateMtx_);
            rfRailsOn_ = true;
        }
        return;
    }
    if (key == "dsp_load") {
        loadAndBootDsp(value, kDspOcimemBase, kDspBootFlagHwReset | kDspBootFlagRfRails);
        std::lock_guard<std::mutex> lk(stateMtx_);
        rfRailsOn_ = true;
        return;
    }
    if (key == "test_tone") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        testTone_ = parseBoolSetting(value);
        if (rxActive_ || txActive_) applyStreamCtrlLocked();
        return;
    }
    if (key == "loopback") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        bool wasLoopback = loopback_;
        loopback_ = parseBoolSetting(value);
        if (rxActive_ && loopback_ && !wasLoopback) {
            transport_->stopAsyncBulkIn();
        } else if (rxActive_ && !loopback_ && wasLoopback) {
            transport_->startAsyncBulkIn();
        }
        if (rxActive_ || txActive_) applyStreamCtrlLocked();
        return;
    }
    if (key == "framed") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        framedDefault_ = parseBoolSetting(value);
        if (rxStream_) rxStream_->framed = framedDefault_;
        if (txStream_) txStream_->framed = framedDefault_;
        if (rxActive_ || txActive_) applyStreamCtrlLocked();
        return;
    }
    if (key == "reboot") {
        if (value == "stock") {
            rebootStock(100u);
            return;
        }
        if (value == "edl") {
            rebootEdl(100u);
            return;
        }
        throw std::runtime_error("bg95usb: invalid reboot target '" + value + "' (expected stock or edl)");
    }
    if (key == "reboot_edl") {
        rebootEdl(parseDelayMs(value));
        return;
    }
    if (key == "reboot_stock") {
        rebootStock(parseDelayMs(value));
        return;
    }
    throw std::runtime_error("bg95usb: unknown writable setting '" + key + "'");
}

std::string BG95UsbSdr::readSetting(const std::string &key) const {
    if (key == "rf_mode") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        if (loopback_) return "loopback";
        if (testTone_) return "test_tone";
        return "live_rx";
    }
    if (key == "rf_rails") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        return rfRailsOn_ ? "on" : "off";
    }
    if (key == "stats") {
        uint8_t raw[24]{};
        ctrlIn(kReqGetStats, 0, 0, raw, sizeof(raw));
        Bg95Stats st;
        Bg95Stats::decode(raw, sizeof(raw), st);
        std::ostringstream oss;
        oss << "{\"rx_frames\":" << st.rxFrames
            << ",\"rx_drops\":" << st.rxDrops
            << ",\"tx_frames\":" << st.txFrames
            << ",\"tx_underruns\":" << st.txUnderruns
            << ",\"rffe_ops\":" << st.rffeOps
            << ",\"dsp_heartbeat\":" << st.dspHeartbeat << "}";
        return oss.str();
    }
    if (key == "dsp_status") {
        Bg95DspStatus st = queryDspStatus();
        std::ostringstream oss;
        oss << "{\"state\":" << st.state
            << ",\"entry_pa\":" << st.entryPa
            << ",\"loaded_bytes\":" << st.loadedBytes
            << ",\"dsp_heartbeat\":" << st.dspHeartbeat << "}";
        return oss.str();
    }
    if (key == "test_tone") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        return testTone_ ? "1" : "0";
    }
    if (key == "loopback") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        return loopback_ ? "1" : "0";
    }
    if (key == "framed") {
        std::lock_guard<std::mutex> lk(stateMtx_);
        return framedDefault_ ? "1" : "0";
    }
    throw std::runtime_error("bg95usb: unknown setting '" + key + "'");
}

// ---- Volatile RAM-Boot DSP & Reboot Helpers ------------------------------

void BG95UsbSdr::loadAndBootDsp(const std::string &binPath,
                                uint32_t entryPa,
                                uint32_t flags) {
    std::ifstream ifs(binPath, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        throw std::runtime_error("bg95usb: cannot open DSP binary '" + binPath + "'");
    }
    std::streamsize sz = ifs.tellg();
    if (sz <= 0) {
        throw std::runtime_error("bg95usb: DSP binary '" + binPath + "' is empty");
    }
    std::vector<uint8_t> data(static_cast<size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    if (!ifs.read(reinterpret_cast<char *>(data.data()), sz)) {
        throw std::runtime_error("bg95usb: failed reading DSP binary '" + binPath + "'");
    }

    if (entryPa == 0u) {
        entryPa = kDspOcimemBase;
    }

    uint8_t targetMem = kDspMemOcimem;
    uint32_t baseOffset = 0u;
    if (entryPa >= kDspDdrBase) {
        targetMem = kDspMemDdr;
        baseOffset = entryPa - kDspDdrBase;
    } else if (entryPa >= kDspOcimemBase && entryPa < (kDspOcimemBase + 0x01000000u)) {
        targetMem = kDspMemOcimem;
        baseOffset = entryPa - kDspOcimemBase;
    }

    if (static_cast<uint64_t>(baseOffset) + data.size() > 0x01000000ULL) {
        throw std::runtime_error("bg95usb: DSP image exceeds 24-bit REQ_DSP_LOAD window");
    }

    SoapySDR::logf(SOAPY_SDR_INFO,
                   "bg95usb: loading DSP image '%s' (%zu bytes) to %s (entry_pa=0x%08X, flags=0x%08X)",
                   binPath.c_str(), data.size(),
                   (targetMem == kDspMemDdr) ? "DDR" : "OCIMEM",
                   entryPa, flags);

    size_t pos = 0;
    while (pos < data.size()) {
        size_t chunk = std::min(kDspLoadMaxChunk, data.size() - pos);
        uint32_t off = baseOffset + static_cast<uint32_t>(pos);
        uint16_t wValue = static_cast<uint16_t>(off & 0xFFFFu);
        uint16_t wIndex = static_cast<uint16_t>((static_cast<uint16_t>(targetMem) << 8) |
                                                ((off >> 16) & 0xFFu));
        ctrlOut(kReqDspLoad, wValue, wIndex, data.data() + pos, static_cast<uint16_t>(chunk));
        pos += chunk;
    }

    uint8_t bootPay[8];
    putLe32(bootPay + 0, entryPa);
    putLe32(bootPay + 4, flags);
    ctrlOut(kReqDspBoot, 0u, 0u, bootPay, sizeof(bootPay));

    SoapySDR::logf(SOAPY_SDR_INFO,
                   "bg95usb: DSP boot command issued (entry_pa=0x%08X)", entryPa);
}

Bg95DspStatus BG95UsbSdr::queryDspStatus() const {
    uint8_t raw[16]{};
    ctrlIn(kReqDspStatus, 0u, 0u, raw, sizeof(raw));
    Bg95DspStatus st;
    Bg95DspStatus::decode(raw, sizeof(raw), st);
    return st;
}

void BG95UsbSdr::rebootEdl(uint16_t delayMs) {
    SoapySDR::logf(SOAPY_SDR_INFO, "bg95usb: issuing REQ_REBOOT_EDL (delay_ms=%u)",
                   static_cast<unsigned>(delayMs));
    ctrlOut(kReqRebootEdl, delayMs, 0u, nullptr, 0u);
}

void BG95UsbSdr::rebootStock(uint16_t delayMs) {
    SoapySDR::logf(SOAPY_SDR_INFO, "bg95usb: issuing REQ_REBOOT_STOCK (delay_ms=%u)",
                   static_cast<unsigned>(delayMs));
    ctrlOut(kReqRebootStock, delayMs, 0u, nullptr, 0u);
}

} // namespace bg95usb
