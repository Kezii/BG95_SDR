#include "EdlSaharaLoader.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

void printUsage(const char *argv0) {
    std::cerr
        << "Usage: " << argv0 << " [options]\n"
        << "  --find                 List discovered BG95-M3 USB devices (2c7c:0795, 2c7c:0700, 05c6:9008)\n"
        << "  --diag-tty <path>      Send 7-byte HDLC DIAG EDL trigger (4B 65 01 00 54 0F 7E) and verify ACK\n"
        << "  --edl-tty <path>       Upload ELF image into RAM via Sahara v2 MODE_IMAGE_TX on <path>\n"
        << "  --fw <path>            Firmware ELF path (default: BG95_SDR_EDL_ELF or ../../packaging/out/bg95_a7_edl.elf)\n"
        << "  --timeout-ms <ms>      I/O timeout in milliseconds (default: 3000 DIAG / 15000 Sahara)\n"
        << "  --auto                 Run full automatic BG95SDR EDL/Sahara transition\n"
        << "  -h, --help             Show this help\n";
}

} // namespace

int main(int argc, char **argv) {
    bool doFind = false;
    bool doAuto = false;
    std::string diagTty;
    std::string edlTty;
    std::string fwPath;
    unsigned int timeoutMs = 0u;

    for (int i = 1; i < argc; ++i) {
        std::string a(argv[i]);
        if (a == "-h" || a == "--help") {
            printUsage(argv[0]);
            return 0;
        } else if (a == "--find") {
            doFind = true;
        } else if (a == "--auto") {
            doAuto = true;
        } else if (a == "--diag-tty" && i + 1 < argc) {
            diagTty = argv[++i];
        } else if (a == "--edl-tty" && i + 1 < argc) {
            edlTty = argv[++i];
        } else if (a == "--fw" && i + 1 < argc) {
            fwPath = argv[++i];
        } else if (a == "--timeout-ms" && i + 1 < argc) {
            timeoutMs = static_cast<unsigned int>(std::strtoul(argv[++i], nullptr, 0));
        } else {
            std::cerr << "Unknown or incomplete argument: " << a << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    if (!doFind && !doAuto && diagTty.empty() && edlTty.empty()) {
        printUsage(argv[0]);
        return 2;
    }

    if (doFind) {
        auto devs = bg95usb::EdlSaharaLoader::discoverDevices();
        if (devs.empty()) {
            std::cout << "No BG95-M3 devices found (2c7c:0795 / 2c7c:0700 / 05c6:9008)\n";
        } else {
            for (size_t i = 0; i < devs.size(); ++i) {
                std::cout << "[" << i << "] " << devs[i]["label"]
                          << " state=" << devs[i]["usb_state"]
                          << " addr=" << devs[i]["addr"];
                if (devs[i].count("serial")) {
                    std::cout << " serial=" << devs[i]["serial"];
                }
                std::cout << "\n";
            }
        }
        if (!doAuto && diagTty.empty() && edlTty.empty()) {
            return 0;
        }
    }

    if (doAuto) {
        try {
            SoapySDR::Kwargs kw;
            if (!fwPath.empty())  kw["fw"] = fwPath;
            if (!diagTty.empty()) kw["diag_tty"] = diagTty;
            if (!edlTty.empty())  kw["edl_tty"] = edlTty;
            std::string addr;
            bool booted = bg95usb::EdlSaharaLoader::ensureOpenSdrReady(kw, &addr);
            std::cout << (booted ? "Auto-booted BG95SDR" : "BG95SDR ready")
                      << (addr.empty() ? "" : (" at USB " + addr)) << "\n";
            return 0;
        } catch (const std::exception &e) {
            std::cerr << "[ERROR] " << e.what() << "\n";
            return 1;
        }
    }

    // Direct PTY / tty operations (zero USB polling)
    if (!diagTty.empty()) {
        std::string err;
        unsigned int tmo = (timeoutMs > 0u) ? timeoutMs : 3000u;
        if (!bg95usb::EdlSaharaLoader::triggerSoftwareEdl(diagTty, tmo, &err)) {
            std::cerr << "[ERROR] triggerSoftwareEdl failed: " << err << "\n";
            return 1;
        }
        std::cout << "[OK] DIAG software EDL triggered on " << diagTty << "\n";
    }

    if (!edlTty.empty()) {
        SoapySDR::Kwargs kw;
        if (!fwPath.empty()) kw["fw"] = fwPath;
        std::string resolvedFw = bg95usb::EdlSaharaLoader::resolveFirmwarePath(kw);
        std::string err;
        unsigned int tmo = (timeoutMs > 0u) ? timeoutMs : 15000u;
        if (!bg95usb::EdlSaharaLoader::uploadSaharaImage(edlTty, resolvedFw, tmo, &err)) {
            std::cerr << "[ERROR] uploadSaharaImage failed: " << err << "\n";
            return 1;
        }
        std::cout << "[OK] Sahara v2 RAM image uploaded (" << resolvedFw << ") on " << edlTty << "\n";
    }

    return 0;
}
