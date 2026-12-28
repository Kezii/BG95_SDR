#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "EdlSaharaLoader.hpp"
#include "Bg95UsbProtocol.hpp"

#include <SoapySDR/Logger.hpp>

#include <libusb-1.0/libusb.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <sys/select.h>
#include <sys/stat.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace bg95usb {

namespace {

// Static data symbol inside this shared object for dladdr() without -Wpedantic function-pointer cast.
const int kModuleAnchor = 0;

// Frozen 7-byte HDLC DIAG command for BG95-M3 software EDL (05c6:9008)
constexpr uint8_t kDiagEdlCmd[7] = {0x4Bu, 0x65u, 0x01u, 0x00u, 0x54u, 0x0Fu, 0x7Eu};

// Qualcomm Sahara v2 command IDs
constexpr uint32_t kSaharaHello        = 0x01u;
constexpr uint32_t kSaharaHelloResp    = 0x02u;
constexpr uint32_t kSaharaReadData     = 0x03u;
constexpr uint32_t kSaharaEndImageTx   = 0x04u;
constexpr uint32_t kSaharaDone         = 0x05u;
constexpr uint32_t kSaharaDoneResp     = 0x06u;
constexpr uint32_t kSahara64ReadData   = 0x12u;

constexpr uint32_t kSaharaModeImageTx  = 0x00u;
constexpr uint32_t kSaharaStatusOk     = 0x00u;

using Clock = std::chrono::steady_clock;

void setErr(std::string *errOut, const std::string &msg) {
    if (errOut) *errOut = msg;
}

std::string toLower(std::string s) {
    for (char &c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

std::string trimWs(const std::string &s) {
    size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    size_t e = s.size();
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}

bool readSmallFile(const std::string &path, std::string &out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return false;
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out = trimWs(oss.str());
    return true;
}

std::string readUsbStringDesc(libusb_device_handle *h, uint8_t idx) {
    if (!h || idx == 0) return {};
    unsigned char buf[256];
    int rc = libusb_get_string_descriptor_ascii(h, idx, buf, sizeof(buf) - 1);
    if (rc <= 0) return {};
    buf[rc] = '\0';
    return std::string(reinterpret_cast<char *>(buf), static_cast<size_t>(rc));
}

std::string readUsbSysfsSerial(uint8_t wantBus, uint8_t wantDev) {
    DIR *dir = ::opendir("/sys/bus/usb/devices");
    if (!dir) return {};

    std::string result;
    while (struct dirent *de = ::readdir(dir)) {
        if (de->d_name[0] == '.') continue;
        std::string base = std::string("/sys/bus/usb/devices/") + de->d_name;
        std::string busStr, devStr;
        if (!readSmallFile(base + "/busnum", busStr) ||
            !readSmallFile(base + "/devnum", devStr)) {
            continue;
        }
        unsigned long b = std::strtoul(busStr.c_str(), nullptr, 10);
        unsigned long d = std::strtoul(devStr.c_str(), nullptr, 10);
        if (b == static_cast<unsigned long>(wantBus) &&
            d == static_cast<unsigned long>(wantDev)) {
            (void)readSmallFile(base + "/serial", result);
            break;
        }
    }
    ::closedir(dir);
    return result;
}

bool parseAutoBootEnabled(const SoapySDR::Kwargs &args) {
    auto it = args.find("auto_boot");
    if (it == args.end()) return true;
    std::string v = toLower(trimWs(it->second));
    if (v == "0" || v == "false" || v == "no" || v == "off") return false;
    return true;
}

bool findUsbDeviceAddr(uint16_t vid, uint16_t pid,
                       const std::string &serialFilter,
                       const std::string &addrFilter,
                       std::string *matchedAddrOut = nullptr) {
    libusb_context *ctx = nullptr;
    if (libusb_init(&ctx) != LIBUSB_SUCCESS || !ctx) return false;

    bool found = false;
    libusb_device **list = nullptr;
    ssize_t cnt = libusb_get_device_list(ctx, &list);
    for (ssize_t i = 0; i < cnt; ++i) {
        libusb_device *dev = list[i];
        libusb_device_descriptor d{};
        if (libusb_get_device_descriptor(dev, &d) != LIBUSB_SUCCESS) continue;
        if (d.idVendor != vid || d.idProduct != pid) continue;

        uint8_t busNum = libusb_get_bus_number(dev);
        uint8_t devAddr = libusb_get_device_address(dev);
        char addrBuf[32];
        std::snprintf(addrBuf, sizeof(addrBuf), "%u:%u",
                      static_cast<unsigned>(busNum),
                      static_cast<unsigned>(devAddr));
        std::string addr(addrBuf);
        if (!addrFilter.empty() && addrFilter != addr) continue;

        if (!serialFilter.empty()) {
            // Prefer passive sysfs serial lookup: never call libusb_open() on stock 2c7c:0700
            // or EDL 05c6:9008 (owned by kernel option/qcserial drivers and prone to USB L2
            // suspend/resume faults if probed via raw usbfs GET_DESCRIPTOR).
            std::string ser = readUsbSysfsSerial(busNum, devAddr);
            if (ser.empty() && vid == kUsbVid && pid == kUsbPid) {
                libusb_device_handle *h = nullptr;
                if (libusb_open(dev, &h) == LIBUSB_SUCCESS && h) {
                    ser = readUsbStringDesc(h, d.iSerialNumber);
                    libusb_close(h);
                }
            }
            if (ser != serialFilter) continue;
        }

        if (matchedAddrOut) *matchedAddrOut = addr;
        found = true;
        break;
    }

    if (list) libusb_free_device_list(list, 1);
    libusb_exit(ctx);
    return found;
}

// RAII file descriptor guard
struct FdGuard {
    int fd = -1;
    explicit FdGuard(int f) : fd(f) {}
    ~FdGuard() {
        if (fd >= 0) ::close(fd);
    }
    FdGuard(const FdGuard &) = delete;
    FdGuard &operator=(const FdGuard &) = delete;
};

bool configureRawTty(int fd, bool flushInput, std::string *errOut) {
    if (!::isatty(fd)) {
        return true;
    }
    struct termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        setErr(errOut, std::string("tcgetattr failed: ") + std::strerror(errno));
        return false;
    }
    ::cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | CSTOPB | PARENB | CSIZE);
    tio.c_cflag |= CS8;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, B115200);
    ::cfsetospeed(&tio, B115200);
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        setErr(errOut, std::string("tcsetattr failed: ") + std::strerror(errno));
        return false;
    }
    if (flushInput) {
        ::tcflush(fd, TCIOFLUSH);
    }
    return true;
}

bool fdWriteAll(int fd, const uint8_t *buf, size_t len, Clock::time_point deadline,
                std::string *errOut) {
    size_t sent = 0;
    while (sent < len) {
        auto now = Clock::now();
        if (now >= deadline) {
            setErr(errOut, "tty write timed out");
            return false;
        }
        auto remUs = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
        struct timeval tv{};
        tv.tv_sec  = static_cast<time_t>(remUs / 1000000LL);
        tv.tv_usec = static_cast<suseconds_t>(remUs % 1000000LL);

        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        int rc = ::select(fd + 1, nullptr, &wfds, nullptr, &tv);
        if (rc < 0) {
            if (errno == EINTR) continue;
            setErr(errOut, std::string("tty select(write) failed: ") + std::strerror(errno));
            return false;
        }
        if (rc == 0) {
            setErr(errOut, "tty write timed out");
            return false;
        }

        ssize_t n = ::write(fd, buf + sent, len - sent);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            setErr(errOut, std::string("tty write failed: ") + std::strerror(errno));
            return false;
        }
        if (n == 0) {
            setErr(errOut, "tty write returned 0");
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return true;
}

bool fdReadExact(int fd, uint8_t *buf, size_t len, Clock::time_point deadline,
                 std::string *errOut) {
    size_t got = 0;
    while (got < len) {
        auto now = Clock::now();
        if (now >= deadline) {
            setErr(errOut, "tty read timed out");
            return false;
        }
        auto remUs = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
        struct timeval tv{};
        tv.tv_sec  = static_cast<time_t>(remUs / 1000000LL);
        tv.tv_usec = static_cast<suseconds_t>(remUs % 1000000LL);

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd, &rfds);
        int rc = ::select(fd + 1, &rfds, nullptr, nullptr, &tv);
        if (rc < 0) {
            if (errno == EINTR) continue;
            setErr(errOut, std::string("tty select(read) failed: ") + std::strerror(errno));
            return false;
        }
        if (rc == 0) {
            setErr(errOut, "tty read timed out");
            return false;
        }

        ssize_t n = ::read(fd, buf + got, len - got);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            setErr(errOut, std::string("tty read failed: ") + std::strerror(errno));
            return false;
        }
        if (n == 0) {
            setErr(errOut, "tty EOF while reading");
            return false;
        }
        got += static_cast<size_t>(n);
    }
    return true;
}

// Unified Sahara byte-stream I/O abstraction (POSIX tty or libusb bulk)
class SaharaIo {
public:
    virtual ~SaharaIo() = default;
    virtual bool readExact(uint8_t *buf, size_t len, Clock::time_point deadline,
                           std::string *errOut) = 0;
    virtual bool writeAll(const uint8_t *buf, size_t len, Clock::time_point deadline,
                          std::string *errOut) = 0;
};

class PosixTtySaharaIo final : public SaharaIo {
public:
    explicit PosixTtySaharaIo(int fd) : fd_(fd) {}
    bool readExact(uint8_t *buf, size_t len, Clock::time_point deadline,
                   std::string *errOut) override {
        return fdReadExact(fd_, buf, len, deadline, errOut);
    }
    bool writeAll(const uint8_t *buf, size_t len, Clock::time_point deadline,
                  std::string *errOut) override {
        return fdWriteAll(fd_, buf, len, deadline, errOut);
    }
private:
    int fd_;
};

class LibusbSaharaIo final : public SaharaIo {
public:
    LibusbSaharaIo(libusb_device_handle *h, uint8_t epIn, uint8_t epOut)
        : handle_(h), epIn_(epIn), epOut_(epOut) {}

    bool readExact(uint8_t *buf, size_t len, Clock::time_point deadline,
                   std::string *errOut) override {
        size_t outPos = 0;
        while (outPos < len) {
            if (!rxBuf_.empty()) {
                size_t take = std::min(len - outPos, rxBuf_.size());
                std::memcpy(buf + outPos, rxBuf_.data(), take);
                rxBuf_.erase(rxBuf_.begin(), rxBuf_.begin() + static_cast<ptrdiff_t>(take));
                outPos += take;
                if (outPos == len) return true;
            }
            auto now = Clock::now();
            if (now >= deadline) {
                setErr(errOut, "libusb Sahara bulk IN timed out");
                return false;
            }
            auto remMs = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
            unsigned int timeout = static_cast<unsigned int>(std::max<long long>(1, remMs));
            uint8_t tmp[4096];
            int transferred = 0;
            int rc = libusb_bulk_transfer(handle_, epIn_, tmp, sizeof(tmp), &transferred, timeout);
            if (transferred > 0) {
                rxBuf_.insert(rxBuf_.end(), tmp, tmp + transferred);
            }
            if (rc != LIBUSB_SUCCESS && !(rc == LIBUSB_ERROR_TIMEOUT && transferred > 0)) {
                setErr(errOut, std::string("libusb Sahara bulk IN failed: ") +
                               libusb_strerror(static_cast<libusb_error>(rc)));
                return false;
            }
        }
        return true;
    }

    bool writeAll(const uint8_t *buf, size_t len, Clock::time_point deadline,
                  std::string *errOut) override {
        size_t sent = 0;
        while (sent < len) {
            auto now = Clock::now();
            if (now >= deadline) {
                setErr(errOut, "libusb Sahara bulk OUT timed out");
                return false;
            }
            auto remMs = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
            unsigned int timeout = static_cast<unsigned int>(std::max<long long>(1, remMs));
            int chunk = static_cast<int>(std::min<size_t>(len - sent, 16384u));
            int transferred = 0;
            int rc = libusb_bulk_transfer(handle_, epOut_,
                                          const_cast<uint8_t *>(buf + sent),
                                          chunk, &transferred, timeout);
            if (transferred > 0) {
                sent += static_cast<size_t>(transferred);
            }
            if (rc != LIBUSB_SUCCESS) {
                setErr(errOut, std::string("libusb Sahara bulk OUT failed: ") +
                               libusb_strerror(static_cast<libusb_error>(rc)));
                return false;
            }
        }
        return true;
    }

private:
    libusb_device_handle *handle_;
    uint8_t               epIn_;
    uint8_t               epOut_;
    std::vector<uint8_t>  rxBuf_;
};

bool loadFileBytes(const std::string &path, std::vector<uint8_t> &out, std::string *errOut) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        setErr(errOut, "cannot open firmware image '" + path + "'");
        return false;
    }
    std::streamsize sz = ifs.tellg();
    if (sz <= 0) {
        setErr(errOut, "firmware image '" + path + "' is empty");
        return false;
    }
    out.resize(static_cast<size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    if (!ifs.read(reinterpret_cast<char *>(out.data()), sz)) {
        setErr(errOut, "failed reading firmware image '" + path + "'");
        return false;
    }
    return true;
}

// Frozen Qualcomm Sahara v2 MODE_IMAGE_TX RAM upload state machine (zero flash writes)
bool runSaharaProtocol(SaharaIo &io,
                       const std::vector<uint8_t> &elfData,
                       unsigned int timeoutMs,
                       std::string *errOut) {
    auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);

    // 1. Read 48-byte SAHARA_HELLO
    uint8_t hello[48]{};
    if (!io.readExact(hello, sizeof(hello), deadline, errOut)) {
        return false;
    }
    uint32_t helloCmd = getLe32(hello + 0);
    uint32_t helloLen = getLe32(hello + 4);
    if (helloCmd != kSaharaHello || helloLen != 48u) {
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "unexpected Sahara HELLO header: cmd=0x%08X len=%u (expected 0x01 / 48)",
                      helloCmd, helloLen);
        setErr(errOut, buf);
        return false;
    }

    uint32_t devVer    = getLe32(hello + 8);
    uint32_t devVerMin = getLe32(hello + 12);
    uint32_t devMode   = getLe32(hello + 20);
    SoapySDR::logf(SOAPY_SDR_INFO,
                   "bg95usb/sahara: HELLO ver=%u ver_min=%u mode=%u (ELF %zu bytes)",
                   devVer, devVerMin, devMode, elfData.size());

    // 2. Send 48-byte SAHARA_HELLO_RESP (MODE_IMAGE_TX = 0)
    uint8_t helloResp[48]{};
    uint32_t respVer = (devVer > 0u) ? std::min<uint32_t>(devVer, 2u) : 2u;
    putLe32(helloResp + 0,  kSaharaHelloResp);
    putLe32(helloResp + 4,  48u);
    putLe32(helloResp + 8,  respVer);
    putLe32(helloResp + 12, 1u); // ver_min = 1
    putLe32(helloResp + 16, kSaharaStatusOk);
    putLe32(helloResp + 20, kSaharaModeImageTx);
    // Remaining 6 x u32 are already zeroed

    if (!io.writeAll(helloResp, sizeof(helloResp), deadline, errOut)) {
        return false;
    }

    // 3. Service SAHARA_READ_DATA / SAHARA_64_READ_DATA until SAHARA_END_IMAGE_TX
    size_t totalBytesSent = 0;
    size_t chunkCount = 0;

    while (true) {
        uint8_t hdr[8]{};
        if (!io.readExact(hdr, sizeof(hdr), deadline, errOut)) {
            return false;
        }
        uint32_t cmd    = getLe32(hdr + 0);
        uint32_t pktLen = getLe32(hdr + 4);
        if (pktLen < 8u || pktLen > 4096u) {
            char buf[96];
            std::snprintf(buf, sizeof(buf),
                          "invalid Sahara packet length %u for cmd=0x%08X", pktLen, cmd);
            setErr(errOut, buf);
            return false;
        }

        std::vector<uint8_t> body(pktLen - 8u);
        if (!body.empty() && !io.readExact(body.data(), body.size(), deadline, errOut)) {
            return false;
        }

        if (cmd == kSaharaReadData) {
            if (body.size() < 12u) {
                setErr(errOut, "truncated SAHARA_READ_DATA packet");
                return false;
            }
            uint32_t imgId   = getLe32(body.data() + 0);
            uint32_t offset  = getLe32(body.data() + 4);
            uint32_t dataLen = getLe32(body.data() + 8);
            SoapySDR::logf(SOAPY_SDR_DEBUG,
                           "bg95usb/sahara: READ_DATA img=%u off=0x%06X len=0x%X",
                           imgId, offset, dataLen);
            uint64_t endPos  = static_cast<uint64_t>(offset) + static_cast<uint64_t>(dataLen);
            if (endPos > elfData.size()) {
                char buf[128];
                std::snprintf(buf, sizeof(buf),
                              "SAHARA_READ_DATA out of bounds: off=%u len=%u > elf=%zu",
                              offset, dataLen, elfData.size());
                setErr(errOut, buf);
                return false;
            }
            if (dataLen > 0u) {
                if (!io.writeAll(elfData.data() + offset, dataLen, deadline, errOut)) {
                    return false;
                }
                totalBytesSent += dataLen;
                ++chunkCount;
            }
        } else if (cmd == kSahara64ReadData) {
            if (body.size() < 24u) {
                setErr(errOut, "truncated SAHARA_64_READ_DATA packet");
                return false;
            }
            uint64_t offset  = getLe64(body.data() + 8);
            uint64_t dataLen = getLe64(body.data() + 16);
            if (offset > elfData.size() || dataLen > (elfData.size() - offset)) {
                char buf[160];
                std::snprintf(buf, sizeof(buf),
                              "SAHARA_64_READ_DATA out of bounds: off=%llu len=%llu > elf=%zu",
                              static_cast<unsigned long long>(offset),
                              static_cast<unsigned long long>(dataLen),
                              elfData.size());
                setErr(errOut, buf);
                return false;
            }
            if (dataLen > 0u) {
                if (!io.writeAll(elfData.data() + static_cast<size_t>(offset),
                                 static_cast<size_t>(dataLen), deadline, errOut)) {
                    return false;
                }
                totalBytesSent += static_cast<size_t>(dataLen);
                ++chunkCount;
            }
        } else if (cmd == kSaharaEndImageTx) {
            if (body.size() < 8u) {
                setErr(errOut, "truncated SAHARA_END_IMAGE_TX packet");
                return false;
            }
            uint32_t imageId = getLe32(body.data() + 0);
            uint32_t status  = getLe32(body.data() + 4);
            if (status != kSaharaStatusOk) {
                char buf[160];
                std::snprintf(buf, sizeof(buf),
                              "SAHARA_END_IMAGE_TX error: image_id=%u status=0x%08X (after %zu chunks / %zu bytes)",
                              imageId, status, chunkCount, totalBytesSent);
                setErr(errOut, buf);
                return false;
            }

            // 4. Send 8-byte SAHARA_DONE
            uint8_t donePkt[8];
            putLe32(donePkt + 0, kSaharaDone);
            putLe32(donePkt + 4, 8u);
            if (!io.writeAll(donePkt, sizeof(donePkt), deadline, errOut)) {
                return false;
            }

            // 5. Read SAHARA_DONE_RESP (0x06)
            uint8_t doneRespHdr[8]{};
            if (!io.readExact(doneRespHdr, sizeof(doneRespHdr), deadline, errOut)) {
                return false;
            }
            uint32_t doneCmd = getLe32(doneRespHdr + 0);
            uint32_t doneLen = getLe32(doneRespHdr + 4);
            if (doneCmd != kSaharaDoneResp || doneLen < 8u || doneLen > 4096u) {
                char buf[128];
                std::snprintf(buf, sizeof(buf),
                              "unexpected SAHARA_DONE_RESP: cmd=0x%08X len=%u", doneCmd, doneLen);
                setErr(errOut, buf);
                return false;
            }
            if (doneLen > 8u) {
                std::vector<uint8_t> doneBody(doneLen - 8u);
                if (!io.readExact(doneBody.data(), doneBody.size(), deadline, errOut)) {
                    return false;
                }
            }

            SoapySDR::logf(SOAPY_SDR_INFO,
                           "bg95usb/sahara: RAM image upload complete (%zu bytes in %zu chunks, image_id=%u)",
                           totalBytesSent, chunkCount, imageId);
            return true;
        } else {
            char buf[96];
            std::snprintf(buf, sizeof(buf), "unexpected Sahara command 0x%08X (len=%u)", cmd, pktLen);
            setErr(errOut, buf);
            return false;
        }
    }
}

std::string resolveSymlink(const std::string &path) {
    char buf[PATH_MAX];
    if (::realpath(path.c_str(), buf) != nullptr) {
        return std::string(buf);
    }
    return path;
}

// Match /dev/serial/by-id entries first (non-invasive, no tty opened)
std::string findTtyById(const std::vector<std::string> &nameTokens,
                        const std::string &ifaceToken) {
    DIR *dir = ::opendir("/dev/serial/by-id");
    if (!dir) return {};

    std::vector<std::string> entries;
    while (struct dirent *de = ::readdir(dir)) {
        if (de->d_name[0] == '.') continue;
        entries.emplace_back(de->d_name);
    }
    ::closedir(dir);
    std::sort(entries.begin(), entries.end());

    for (const auto &name : entries) {
        std::string low = toLower(name);
        if (!ifaceToken.empty() && low.find(ifaceToken) == std::string::npos) continue;
        bool matched = false;
        for (const auto &tok : nameTokens) {
            if (low.find(tok) != std::string::npos) {
                matched = true;
                break;
            }
        }
        if (matched) {
            return resolveSymlink("/dev/serial/by-id/" + name);
        }
    }
    return {};
}

// Inspect /sys/class/tty/ttyUSB* metadata (non-invasive, never opens /dev/ttyUSB*)
std::string findTtyBySysfs(const std::string &wantVidHex,
                           const std::string &wantPidHex,
                           const std::string &wantIfNum) {
    DIR *dir = ::opendir("/sys/class/tty");
    if (!dir) return {};

    std::vector<std::string> ttys;
    while (struct dirent *de = ::readdir(dir)) {
        std::string name(de->d_name);
        if (name.rfind("ttyUSB", 0) == 0) {
            ttys.push_back(std::move(name));
        }
    }
    ::closedir(dir);
    std::sort(ttys.begin(), ttys.end());

    for (const auto &tty : ttys) {
        std::string devPath = resolveSymlink("/sys/class/tty/" + tty + "/device");
        // Walk up up to 4 parent directories looking for bInterfaceNumber & idVendor/idProduct
        std::string cur = devPath;
        std::string ifNum, vid, pid;
        for (int depth = 0; depth < 5 && !cur.empty(); ++depth) {
            std::string tmp;
            if (ifNum.empty() && readSmallFile(cur + "/bInterfaceNumber", tmp)) {
                ifNum = toLower(tmp);
            }
            if (vid.empty() && readSmallFile(cur + "/idVendor", tmp)) {
                vid = toLower(tmp);
            }
            if (pid.empty() && readSmallFile(cur + "/idProduct", tmp)) {
                pid = toLower(tmp);
            }
            if (!ifNum.empty() && !vid.empty() && !pid.empty()) break;
            size_t slash = cur.rfind('/');
            if (slash == std::string::npos || slash == 0) break;
            cur.resize(slash);
        }
        if (vid == wantVidHex && pid == wantPidHex &&
            (wantIfNum.empty() || ifNum == wantIfNum)) {
            return "/dev/" + tty;
        }
    }
    return {};
}

} // namespace

// ---- Public API ----------------------------------------------------------

SoapySDR::KwargsList EdlSaharaLoader::discoverDevices(const SoapySDR::Kwargs &args) {
    SoapySDR::KwargsList results;
    std::string serialFilter = args.count("serial") ? args.at("serial") : "";
    std::string addrFilter   = args.count("addr") ? args.at("addr") : "";

    libusb_context *ctx = nullptr;
    if (libusb_init(&ctx) != LIBUSB_SUCCESS || !ctx) {
        return results;
    }

    libusb_device **list = nullptr;
    ssize_t cnt = libusb_get_device_list(ctx, &list);
    for (ssize_t i = 0; i < cnt; ++i) {
        libusb_device *dev = list[i];
        libusb_device_descriptor d{};
        if (libusb_get_device_descriptor(dev, &d) != LIBUSB_SUCCESS) continue;

        std::string state;
        if (d.idVendor == kUsbVid && d.idProduct == kUsbPid) {
            state = "bg95sdr";
        } else if (d.idVendor == kUsbVidQuectel && d.idProduct == kUsbPidStockBg95) {
            state = "stock_bg95";
        } else if (d.idVendor == kUsbVidQualcomm && d.idProduct == kUsbPidEdl) {
            state = "edl";
        } else {
            continue;
        }

        uint8_t busNum = libusb_get_bus_number(dev);
        uint8_t devAddr = libusb_get_device_address(dev);
        char addrBuf[32];
        std::snprintf(addrBuf, sizeof(addrBuf), "%u:%u",
                      static_cast<unsigned>(busNum),
                      static_cast<unsigned>(devAddr));
        std::string addr(addrBuf);
        if (!addrFilter.empty() && addrFilter != addr) continue;

        // Passive sysfs serial lookup first: NEVER call libusb_open() on stock 2c7c:0700 or
        // EDL 05c6:9008 during discovery (avoids waking/wedging suspended stock BG95-M3 USB).
        std::string serial = readUsbSysfsSerial(busNum, devAddr);
        if (serial.empty() && state == "bg95sdr") {
            libusb_device_handle *h = nullptr;
            if (libusb_open(dev, &h) == LIBUSB_SUCCESS && h) {
                serial = readUsbStringDesc(h, d.iSerialNumber);
                libusb_close(h);
            }
        }
        if (!serialFilter.empty() && serial != serialFilter) continue;

        SoapySDR::Kwargs kw;
        kw["driver"]    = "bg95usb";
        kw["transport"] = "libusb";
        kw["addr"]      = addr;
        kw["usb_state"] = state;
        kw["auto_boot"] = "1";
        if (!serial.empty()) kw["serial"] = serial;

        if (state == "bg95sdr") {
            kw["label"] = "BG95SDR (ready 2c7c:0795) [USB " + addr +
                          (serial.empty() ? "]" : " #" + serial + "]");
        } else if (state == "stock_bg95") {
            kw["label"] = "BG95SDR (stock 2c7c:0700, auto-EDL RAM boot) [USB " + addr +
                          (serial.empty() ? "]" : " #" + serial + "]");
        } else {
            kw["label"] = "BG95SDR (EDL 05c6:9008) [USB " + addr +
                          (serial.empty() ? "]" : " #" + serial + "]");
        }
        results.push_back(std::move(kw));
    }

    if (list) libusb_free_device_list(list, 1);
    libusb_exit(ctx);
    return results;
}

bool EdlSaharaLoader::triggerSoftwareEdl(const std::string &diagTtyPath,
                                         unsigned int timeoutMs,
                                         std::string *errOut) {
    if (diagTtyPath.empty()) {
        setErr(errOut, "empty DIAG tty path");
        return false;
    }

    int rawFd = ::open(diagTtyPath.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (rawFd < 0) {
        setErr(errOut, "failed to open DIAG tty '" + diagTtyPath + "': " + std::strerror(errno));
        return false;
    }
    FdGuard guard(rawFd);

    if (!configureRawTty(guard.fd, true, errOut)) {
        return false;
    }

    auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    if (!fdWriteAll(guard.fd, kDiagEdlCmd, sizeof(kDiagEdlCmd), deadline, errOut)) {
        return false;
    }

    // Read response bytes until we observe the exact 7-byte ACK subsequence
    std::vector<uint8_t> rx;
    rx.reserve(64);
    while (true) {
        auto now = Clock::now();
        if (now >= deadline) {
            setErr(errOut, "timed out waiting for DIAG EDL ACK on '" + diagTtyPath + "'");
            return false;
        }
        auto remUs = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
        struct timeval tv{};
        tv.tv_sec  = static_cast<time_t>(remUs / 1000000LL);
        tv.tv_usec = static_cast<suseconds_t>(remUs % 1000000LL);

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(guard.fd, &rfds);
        int rc = ::select(guard.fd + 1, &rfds, nullptr, nullptr, &tv);
        if (rc < 0) {
            if (errno == EINTR) continue;
            setErr(errOut, std::string("select(DIAG read) failed: ") + std::strerror(errno));
            return false;
        }
        if (rc == 0) {
            setErr(errOut, "timed out waiting for DIAG EDL ACK on '" + diagTtyPath + "'");
            return false;
        }

        uint8_t buf[128];
        ssize_t n = ::read(guard.fd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            setErr(errOut, std::string("DIAG tty read failed: ") + std::strerror(errno));
            return false;
        }
        if (n == 0) {
            setErr(errOut, "DIAG tty closed before EDL ACK");
            return false;
        }
        rx.insert(rx.end(), buf, buf + n);

        auto it = std::search(rx.begin(), rx.end(),
                              std::begin(kDiagEdlCmd), std::end(kDiagEdlCmd));
        if (it != rx.end()) {
            SoapySDR::logf(SOAPY_SDR_INFO,
                           "bg95usb/edl: DIAG software EDL ACK received on %s",
                           diagTtyPath.c_str());
            return true;
        }
        if (rx.size() > 4096u) {
            rx.erase(rx.begin(), rx.end() - 16);
        }
    }
}

bool EdlSaharaLoader::uploadSaharaImage(const std::string &edlTtyPath,
                                        const std::string &elfPath,
                                        unsigned int timeoutMs,
                                        std::string *errOut) {
    if (edlTtyPath.empty()) {
        setErr(errOut, "empty EDL tty path");
        return false;
    }

    std::vector<uint8_t> elfData;
    if (!loadFileBytes(elfPath, elfData, errOut)) {
        return false;
    }

    // Retry briefly on EACCES/ENOENT/EBUSY while udev applies group/mode rules to freshly bound ttyUSB*
    int rawFd = -1;
    auto openDeadline = Clock::now() + std::chrono::milliseconds(2000);
    while (true) {
        rawFd = ::open(edlTtyPath.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (rawFd >= 0) break;
        if ((errno == EACCES || errno == ENOENT || errno == EBUSY) &&
            Clock::now() < openDeadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        setErr(errOut, "failed to open EDL tty '" + edlTtyPath + "': " + std::strerror(errno));
        return false;
    }
    FdGuard guard(rawFd);

    // Do NOT flush input: PBL may already have queued SAHARA_HELLO upon open.
    if (!configureRawTty(guard.fd, false, errOut)) {
        return false;
    }

    PosixTtySaharaIo io(guard.fd);
    return runSaharaProtocol(io, elfData, timeoutMs, errOut);
}

bool EdlSaharaLoader::uploadSaharaImageLibusb(const std::string &elfPath,
                                              unsigned int timeoutMs,
                                              std::string *errOut) {
    std::vector<uint8_t> elfData;
    if (!loadFileBytes(elfPath, elfData, errOut)) {
        return false;
    }

    libusb_context *ctx = nullptr;
    int rc = libusb_init(&ctx);
    if (rc != LIBUSB_SUCCESS || !ctx) {
        setErr(errOut, std::string("libusb_init failed: ") +
                       libusb_strerror(static_cast<libusb_error>(rc)));
        return false;
    }

    libusb_device_handle *handle = nullptr;
    uint8_t epIn = 0x81u;
    uint8_t epOut = 0x01u;
    bool sawAccessDenied = false;

    libusb_device **list = nullptr;
    ssize_t cnt = libusb_get_device_list(ctx, &list);
    for (ssize_t i = 0; i < cnt; ++i) {
        libusb_device *dev = list[i];
        libusb_device_descriptor d{};
        if (libusb_get_device_descriptor(dev, &d) != LIBUSB_SUCCESS) continue;
        if (d.idVendor != kUsbVidQualcomm || d.idProduct != kUsbPidEdl) continue;

        rc = libusb_open(dev, &handle);
        if (rc != LIBUSB_SUCCESS || !handle) {
            if (rc == LIBUSB_ERROR_ACCESS) sawAccessDenied = true;
            handle = nullptr;
            continue;
        }

        // Inspect interface 0 bulk endpoints
        libusb_config_descriptor *cfg = nullptr;
        if (libusb_get_active_config_descriptor(dev, &cfg) == LIBUSB_SUCCESS && cfg) {
            if (cfg->bNumInterfaces > 0 && cfg->interface[0].num_altsetting > 0) {
                const auto &alt = cfg->interface[0].altsetting[0];
                for (uint8_t e = 0; e < alt.bNumEndpoints; ++e) {
                    const auto &ep = alt.endpoint[e];
                    if ((ep.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) == LIBUSB_TRANSFER_TYPE_BULK) {
                        if (ep.bEndpointAddress & LIBUSB_ENDPOINT_IN) epIn = ep.bEndpointAddress;
                        else                                          epOut = ep.bEndpointAddress;
                    }
                }
            }
            libusb_free_config_descriptor(cfg);
        }
        break;
    }
    if (list) libusb_free_device_list(list, 1);

    if (!handle) {
        libusb_exit(ctx);
        if (sawAccessDenied) {
            setErr(errOut,
                   "permission denied opening EDL 05c6:9008 via libusb (LIBUSB_ERROR_ACCESS). "
                   "Ensure uucp group access to /dev/ttyUSB* or install bg95-sdr-fw/99-bg95sdr.rules");
        } else {
            setErr(errOut, "no 05c6:9008 EDL device found via libusb");
        }
        return false;
    }

    (void)libusb_set_auto_detach_kernel_driver(handle, 1);
    rc = libusb_claim_interface(handle, 0);
    if (rc != LIBUSB_SUCCESS) {
        libusb_close(handle);
        libusb_exit(ctx);
        setErr(errOut, std::string("libusb_claim_interface(0) on 05c6:9008 failed: ") +
                       libusb_strerror(static_cast<libusb_error>(rc)));
        return false;
    }

    LibusbSaharaIo io(handle, epIn, epOut);
    bool ok = runSaharaProtocol(io, elfData, timeoutMs, errOut);

    (void)libusb_release_interface(handle, 0);
    libusb_close(handle);
    libusb_exit(ctx);
    return ok;
}

std::string EdlSaharaLoader::resolveFirmwarePath(const SoapySDR::Kwargs &args) {
    auto it = args.find("fw");
    if (it != args.end() && !it->second.empty()) {
        return it->second;
    }
    const char *envPath = std::getenv("BG95_SDR_EDL_ELF");
    if (envPath && envPath[0] != '\0') {
        return std::string(envPath);
    }

    std::vector<std::string> candidates;
    Dl_info dlInfo{};
    if (::dladdr(&kModuleAnchor, &dlInfo) != 0 && dlInfo.dli_fname && dlInfo.dli_fname[0] != '\0') {
        std::string soPath = resolveSymlink(dlInfo.dli_fname);
        size_t slash = soPath.rfind('/');
        if (slash != std::string::npos) {
            std::string soDir = soPath.substr(0, slash);
            candidates.push_back(soDir + "/../../packaging/out/bg95_a7_edl.elf");
            candidates.push_back(soDir + "/../packaging/out/bg95_a7_edl.elf");
            candidates.push_back(soDir + "/bg95_a7_edl.elf");
        }
    }
    candidates.push_back("/usr/share/bg95sdr/bg95_a7_edl.elf");
    candidates.push_back("/usr/local/share/bg95sdr/bg95_a7_edl.elf");
    candidates.push_back("packaging/out/bg95_a7_edl.elf");

    for (const auto &cand : candidates) {
        if (::access(cand.c_str(), R_OK) == 0) {
            return resolveSymlink(cand);
        }
    }
    return "/usr/share/bg95sdr/bg95_a7_edl.elf";
}

std::string EdlSaharaLoader::findDiagTty() {
    std::string tty = findTtyById({"quectel", "bg95", "2c7c"}, "if00");
    if (!tty.empty()) return tty;
    return findTtyBySysfs("2c7c", "0700", "00");
}

std::string EdlSaharaLoader::findEdlTty() {
    std::string tty = findTtyById({"qusb_bulk", "qhsusb_bulk", "qualcomm"}, "if00");
    if (!tty.empty()) return tty;
    return findTtyBySysfs("05c6", "9008", "00");
}

bool EdlSaharaLoader::ensureOpenSdrReady(const SoapySDR::Kwargs &args,
                                         std::string *newOpenSdrAddrOut) {
    // Direct MUSB1 QEMU socket bypasses USB EDL/Sahara auto-boot
    auto itMusb = args.find("musb");
    if (itMusb != args.end() && !itMusb->second.empty()) {
        return false;
    }

    std::string serialFilter = args.count("serial") ? args.at("serial") : "";
    std::string addrFilter   = args.count("addr") ? args.at("addr") : "";
    std::string stateHint    = args.count("usb_state") ? args.at("usb_state") : "";

    // If the requested 2c7c:0795 BG95SDR device is already enumerated, nothing to do!
    std::string existingOpenSdrAddr;
    if (stateHint != "stock_bg95" && stateHint != "edl" &&
        findUsbDeviceAddr(kUsbVid, kUsbPid, serialFilter, addrFilter, &existingOpenSdrAddr)) {
        if (newOpenSdrAddrOut) *newOpenSdrAddrOut = existingOpenSdrAddr;
        return false;
    }

    if (!parseAutoBootEnabled(args)) {
        return false;
    }

    bool hasEdl   = findUsbDeviceAddr(kUsbVidQualcomm, kUsbPidEdl, "", "");
    bool hasStock = findUsbDeviceAddr(kUsbVidQuectel, kUsbPidStockBg95, "", "");

    // Allow explicit PTY/tty override via diag_tty / edl_tty kwargs even without USB bus entries
    std::string explicitDiag = args.count("diag_tty") ? args.at("diag_tty") : "";
    std::string explicitEdl  = args.count("edl_tty") ? args.at("edl_tty") : "";

    if (!hasEdl && !hasStock && explicitDiag.empty() && explicitEdl.empty()) {
        return false;
    }

    // Verify firmware ELF exists BEFORE triggering EDL reset on a stock modem!
    std::string fwPath = resolveFirmwarePath(args);
    if (::access(fwPath.c_str(), R_OK) != 0) {
        throw std::runtime_error(
            "bg95usb/autoload: cannot read volatile EDL firmware ELF '" + fwPath +
            "' (pass fw=/path/to/bg95_a7_edl.elf or set BG95_SDR_EDL_ELF)");
    }

    // Step 1: If stock BG95-M3 (2c7c:0700) is present and not yet in EDL, trigger software EDL
    if (!hasEdl && (hasStock || !explicitDiag.empty())) {
        std::string diagTty = !explicitDiag.empty() ? explicitDiag : findDiagTty();
        if (diagTty.empty()) {
            throw std::runtime_error(
                "bg95usb/autoload: stock BG95-M3 (2c7c:0700) detected, but no IF0 DIAG tty "
                "found (/dev/serial/by-id/*Quectel*if00* or sysfs 2c7c:0700 if00)");
        }

        SoapySDR::logf(SOAPY_SDR_INFO,
                       "bg95usb/autoload: triggering software EDL on stock BG95-M3 (%s)",
                       diagTty.c_str());
        std::string err;
        if (!triggerSoftwareEdl(diagTty, 3000u, &err)) {
            throw std::runtime_error("bg95usb/autoload: software EDL trigger failed: " + err);
        }

        // Poll up to 12 s for 05c6:9008 to appear (and give tty a moment to bind)
        if (explicitEdl.empty()) {
            auto edlDeadline = Clock::now() + std::chrono::seconds(12);
            Clock::time_point usbSeenAt{};
            bool sawEdlUsb = false;
            while (Clock::now() < edlDeadline) {
                std::string candidateTty = findEdlTty();
                if (!candidateTty.empty() && ::access(candidateTty.c_str(), R_OK | W_OK) == 0) {
                    hasEdl = true;
                    break;
                }
                if (findUsbDeviceAddr(kUsbVidQualcomm, kUsbPidEdl, "", "")) {
                    if (!sawEdlUsb) {
                        sawEdlUsb = true;
                        usbSeenAt = Clock::now();
                    } else if (Clock::now() - usbSeenAt >= std::chrono::seconds(2)) {
                        // USB 05c6:9008 present for 2 s without tty driver -> proceed with libusb fallback
                        hasEdl = true;
                        break;
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
            }
            if (!hasEdl) {
                throw std::runtime_error(
                    "bg95usb/autoload: timed out (12 s) waiting for EDL device 05c6:9008 after DIAG reset");
            }
        }
    }

    // Step 2: Upload volatile ELF into RAM via Sahara v2 MODE_IMAGE_TX (zero flash writes)
    std::string edlTty = !explicitEdl.empty() ? explicitEdl : findEdlTty();
    std::string saharaErr;
    bool uploaded = false;
    if (!edlTty.empty()) {
        SoapySDR::logf(SOAPY_SDR_INFO,
                       "bg95usb/autoload: uploading volatile RAM firmware '%s' via Sahara tty %s",
                       fwPath.c_str(), edlTty.c_str());
        uploaded = uploadSaharaImage(edlTty, fwPath, 15000u, &saharaErr);
    } else {
        SoapySDR::logf(SOAPY_SDR_INFO,
                       "bg95usb/autoload: uploading volatile RAM firmware '%s' via Sahara libusb fallback",
                       fwPath.c_str());
        uploaded = uploadSaharaImageLibusb(fwPath, 15000u, &saharaErr);
    }

    if (!uploaded) {
        throw std::runtime_error("bg95usb/autoload: Sahara RAM upload failed: " + saharaErr);
    }

    // Step 3: Poll up to 10 s for 2c7c:0795 (BG95SDR) to enumerate on USB and pass udev permissions
    auto usbDeadline = Clock::now() + std::chrono::seconds(10);
    std::string newAddr;
    while (Clock::now() < usbDeadline) {
        if (findUsbDeviceAddr(kUsbVid, kUsbPid, "", "", &newAddr)) {
            // Give udev up to 2 s to apply 99-bg95sdr.rules on /dev/bus/usb/BBB/DDD
            unsigned int busNum = 0, devNum = 0;
            if (std::sscanf(newAddr.c_str(), "%u:%u", &busNum, &devNum) == 2) {
                char devNode[64];
                std::snprintf(devNode, sizeof(devNode), "/dev/bus/usb/%03u/%03u", busNum, devNum);
                auto permDeadline = Clock::now() + std::chrono::seconds(2);
                while (::access(devNode, R_OK | W_OK) != 0 && Clock::now() < permDeadline) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            }
            SoapySDR::logf(SOAPY_SDR_INFO,
                           "bg95usb/autoload: BG95SDR (2c7c:0795) enumerated at USB %s",
                           newAddr.c_str());
            if (newOpenSdrAddrOut) *newOpenSdrAddrOut = newAddr;
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
    }

    throw std::runtime_error(
        "bg95usb/autoload: Sahara upload succeeded, but timed out (10 s) waiting for 2c7c:0795 BG95SDR");
}

} // namespace bg95usb
