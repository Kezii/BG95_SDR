#include "BG95UsbDevice.hpp"
#include "EdlSaharaLoader.hpp"
#include "LibusbTransport.hpp"
#include "Musb1Transport.hpp"

#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Registry.hpp>

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

uint32_t parseU32Kwarg(const SoapySDR::Kwargs &args, const std::string &key, uint32_t defaultVal) {
    auto it = args.find(key);
    if (it == args.end() || it->second.empty()) return defaultVal;
    size_t idx = 0;
    unsigned long val = 0;
    try {
        val = std::stoul(it->second, &idx, 0);
    } catch (...) {
        throw std::runtime_error("bg95usb: invalid uint32 value for '" + key + "': " + it->second);
    }
    if (idx != it->second.size() || val > 0xFFFFFFFFul) {
        throw std::runtime_error("bg95usb: uint32 out of range for '" + key + "': " + it->second);
    }
    return static_cast<uint32_t>(val);
}

SoapySDR::KwargsList findBG95Usb(const SoapySDR::Kwargs &args) {
    SoapySDR::KwargsList results;

    auto itDrv = args.find("driver");
    if (itDrv != args.end() && itDrv->second != "bg95usb") {
        return results;
    }

    // Direct MUSB1 QEMU socket discovery when `musb=...` is specified
    auto itMusb = args.find("musb");
    if (itMusb != args.end() && !itMusb->second.empty()) {
        try {
            bg95usb::Musb1Transport tr(itMusb->second, 2000);
            bg95usb::Bg95DeviceInfo info;
            if (!bg95usb::BG95UsbSdr::queryDeviceInfo(tr, info)) {
                SoapySDR::logf(SOAPY_SDR_WARNING,
                               "bg95usb: MUSB1 peer %s did not return valid BSDR info",
                               itMusb->second.c_str());
                return results;
            }
            bg95usb::UsbDeviceDesc u = tr.deviceDesc();
            SoapySDR::Kwargs kw;
            kw["driver"]    = "bg95usb";
            kw["musb"]      = itMusb->second;
            kw["transport"] = "musb1";
            if (!u.serial.empty()) kw["serial"] = u.serial;
            char hwidBuf[16];
            std::snprintf(hwidBuf, sizeof(hwidBuf), "0x%04X", info.hwid);
            kw["hwid"] = hwidBuf;
            kw["label"] = "BG95SDR [MUSB1 " + itMusb->second +
                          (u.serial.empty() ? "]" : " #" + u.serial + "]");
            results.push_back(std::move(kw));
        } catch (const std::exception &e) {
            SoapySDR::logf(SOAPY_SDR_WARNING, "bg95usb: MUSB1 probe failed: %s", e.what());
        }
        return results;
    }

    // Real USB / usbip discovery via libusb-1.0:
    // Discovers 2c7c:0795 (bg95sdr), 2c7c:0700 (stock_bg95), and 05c6:9008 (edl).
    return bg95usb::EdlSaharaLoader::discoverDevices(args);
}

SoapySDR::Device *makeBG95Usb(const SoapySDR::Kwargs &args) {
    SoapySDR::Kwargs effectiveArgs = args;

    std::string newAddr;
    bool autoBooted = bg95usb::EdlSaharaLoader::ensureOpenSdrReady(args, &newAddr);
    if (autoBooted) {
        // After EDL/Sahara RAM boot, the USB bus address and serial belong to the newly
        // enumerated 2c7c:0795 BG95SDR device rather than the pre-reboot 2c7c:0700 / 05c6:9008.
        effectiveArgs.erase("serial");
        if (!newAddr.empty()) {
            effectiveArgs["addr"] = newAddr;
        } else {
            effectiveArgs.erase("addr");
        }
    }

    auto dev = std::make_unique<bg95usb::BG95UsbSdr>(effectiveArgs);

    // Optional automatic DSP RAM load & boot if `dsp_fw` kwarg or `BG95_SDR_DSP_BIN` env is set
    std::string dspBin;
    auto itDsp = effectiveArgs.find("dsp_fw");
    if (itDsp != effectiveArgs.end()) {
        if (itDsp->second != "0" && itDsp->second != "none") {
            dspBin = itDsp->second;
        }
    } else {
        const char *envDsp = std::getenv("BG95_SDR_DSP_BIN");
        if (envDsp && envDsp[0] != '\0') {
            dspBin = envDsp;
        }
    }

    if (!dspBin.empty()) {
        uint32_t entryPa = parseU32Kwarg(effectiveArgs, "dsp_entry", bg95usb::kDspOcimemBase);
        uint32_t flags   = parseU32Kwarg(effectiveArgs, "dsp_flags", 0u);
        dev->loadAndBootDsp(dspBin, entryPa, flags);
    }

    return dev.release();
}

static SoapySDR::Registry registerBG95Usb("bg95usb", &findBG95Usb, &makeBG95Usb,
                                          SOAPY_SDR_ABI_VERSION);

} // namespace
