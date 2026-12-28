#pragma once

#include <SoapySDR/Types.hpp>

#include <cstdint>
#include <string>

namespace bg95usb {

class EdlSaharaLoader {
public:
    // Scan libusb for all BG95-M3 states:
    //   2c7c:0795 -> usb_state="bg95sdr"
    //   2c7c:0700 -> usb_state="stock_bg95"
    //   05c6:9008 -> usb_state="edl"
    static SoapySDR::KwargsList discoverDevices(const SoapySDR::Kwargs &args = SoapySDR::Kwargs());

    // Send frozen 7-byte HDLC DIAG command (4B 65 01 00 54 0F 7E) on stock BG95-M3 IF0 DIAG tty
    // and verify the matching 7-byte ACK. Zero flash writes; warm-resets into 05c6:9008 EDL.
    static bool triggerSoftwareEdl(const std::string &diagTtyPath,
                                   unsigned int timeoutMs = 3000u,
                                   std::string *errOut = nullptr);

    // Upload volatile ELF image into RAM over Qualcomm Sahara v2 MODE_IMAGE_TX via POSIX tty
    // (raw 115200 8N1, non-blocking select() I/O). Handles both 32-bit (0x03) and 64-bit (0x12)
    // READ_DATA commands. Zero flash writes!
    static bool uploadSaharaImage(const std::string &edlTtyPath,
                                  const std::string &elfPath,
                                  unsigned int timeoutMs = 15000u,
                                  std::string *errOut = nullptr);

    // Libusb-1.0 fallback for Sahara v2 MODE_IMAGE_TX when 05c6:9008 has no serial tty bound.
    static bool uploadSaharaImageLibusb(const std::string &elfPath,
                                        unsigned int timeoutMs = 15000u,
                                        std::string *errOut = nullptr);

    // Resolve firmware ELF path: args["fw"] -> getenv("BG95_SDR_EDL_ELF") ->
    // default relative to plugin .so (../../packaging/out/bg95_a7_edl.elf via dladdr()).
    static std::string resolveFirmwarePath(const SoapySDR::Kwargs &args = SoapySDR::Kwargs());

    // Locate IF0 DIAG tty for stock BG95-M3 (2c7c:0700) without opening unrelated ttys.
    static std::string findDiagTty();

    // Locate IF0 EDL tty for Qualcomm QUSB_BULK (05c6:9008) without opening unrelated ttys.
    static std::string findEdlTty();

    // Orchestrate full automatic transition to 2c7c:0795 BG95SDR:
    //   - musb=... present          -> bypass (returns false)
    //   - 2c7c:0795 already present -> returns false
    //   - auto_boot == "0"          -> returns false
    //   - 2c7c:0700 -> DIAG EDL -> poll 05c6:9008 (up to 12 s) -> Sahara RAM upload ->
    //     poll 2c7c:0795 (up to 10 s) -> returns true (and sets newOpenSdrAddrOut if provided).
    //   - 05c6:9008 -> Sahara RAM upload -> poll 2c7c:0795 (up to 10 s) -> returns true.
    static bool ensureOpenSdrReady(const SoapySDR::Kwargs &args,
                                   std::string *newOpenSdrAddrOut = nullptr);
};

} // namespace bg95usb
