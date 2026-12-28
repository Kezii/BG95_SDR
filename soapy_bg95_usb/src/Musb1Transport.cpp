#include "Musb1Transport.hpp"
#include "Bg95UsbProtocol.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>

#include <fcntl.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace bg95usb {

namespace {

constexpr size_t kMaxBulkInQueueFrames = 4096u;

bool parseEndpoint(const std::string &spec, bool &isUnix,
                   std::string &hostOrPath, std::string &port) {
    if (spec.empty()) return false;
    if (spec.rfind("unix://", 0) == 0) {
        isUnix = true;
        hostOrPath = spec.substr(7);
        return !hostOrPath.empty();
    }
    if (spec.rfind("unix:", 0) == 0) {
        isUnix = true;
        hostOrPath = spec.substr(5);
        return !hostOrPath.empty();
    }
    if (spec[0] == '/' || spec.rfind("./", 0) == 0 || spec.rfind("../", 0) == 0) {
        isUnix = true;
        hostOrPath = spec;
        return true;
    }

    isUnix = false;
    std::string raw = (spec.rfind("tcp://", 0) == 0) ? spec.substr(6) : spec;
    if (raw.empty()) return false;
    if (raw[0] == '[') {
        auto end = raw.find(']');
        if (end == std::string::npos || end + 2 > raw.size() || raw[end + 1] != ':') {
            return false;
        }
        hostOrPath = raw.substr(1, end - 1);
        port = raw.substr(end + 2);
        return !hostOrPath.empty() && !port.empty();
    }
    auto colon = raw.rfind(':');
    if (colon == std::string::npos || colon == 0 || colon + 1 >= raw.size()) {
        return false;
    }
    hostOrPath = raw.substr(0, colon);
    port = raw.substr(colon + 1);
    return true;
}

int waitConnect(int fd, unsigned int timeoutMs) {
    struct pollfd p{};
    p.fd = fd;
    p.events = POLLOUT;
    int rc = ::poll(&p, 1, static_cast<int>(timeoutMs));
    if (rc <= 0) return -1;
    int err = 0;
    socklen_t elen = sizeof(err);
    if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &elen) != 0 || err != 0) {
        errno = err;
        return -1;
    }
    return 0;
}

} // namespace

int Musb1Transport::connectEndpoint(const std::string &endpoint,
                                    unsigned int timeoutMs) {
    bool isUnix = false;
    std::string hostOrPath;
    std::string port;
    if (!parseEndpoint(endpoint, isUnix, hostOrPath, port)) {
        throw std::runtime_error("bg95usb/musb1: invalid endpoint '" + endpoint + "'");
    }

    if (isUnix) {
        struct sockaddr_un addr{};
        if (hostOrPath.size() >= sizeof(addr.sun_path)) {
            throw std::runtime_error("bg95usb/musb1: AF_UNIX path too long");
        }
        int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if (fd < 0) {
            throw std::runtime_error("bg95usb/musb1: socket(AF_UNIX) failed");
        }
        int fl = ::fcntl(fd, F_GETFL, 0);
        if (fl >= 0) ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        addr.sun_family = AF_UNIX;
        std::memcpy(addr.sun_path, hostOrPath.c_str(), hostOrPath.size() + 1);
        int rc = ::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr));
        if (rc != 0 && errno == EINPROGRESS) {
            rc = waitConnect(fd, timeoutMs);
        }
        if (rc != 0) {
            int saved = errno;
            ::close(fd);
            throw std::runtime_error("bg95usb/musb1: connect(" + hostOrPath +
                                     ") failed: " + std::strerror(saved));
        }
        return fd;
    }

    struct addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = nullptr;
    int gai = ::getaddrinfo(hostOrPath.c_str(), port.c_str(), &hints, &res);
    if (gai != 0) {
        throw std::runtime_error("bg95usb/musb1: resolve " + hostOrPath + ":" +
                                 port + " failed: " + gai_strerror(gai));
    }

    int fd = -1;
    int lastErr = 0;
    for (auto *ai = res; ai != nullptr; ai = ai->ai_next) {
        fd = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (fd < 0) {
            lastErr = errno;
            continue;
        }
        int one = 1;
        (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        int fl = ::fcntl(fd, F_GETFL, 0);
        if (fl >= 0) ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);

        int rc = ::connect(fd, ai->ai_addr, ai->ai_addrlen);
        if (rc != 0 && errno == EINPROGRESS) {
            rc = waitConnect(fd, timeoutMs);
        }
        if (rc == 0) break;
        lastErr = errno;
        ::close(fd);
        fd = -1;
    }
    ::freeaddrinfo(res);

    if (fd < 0) {
        throw std::runtime_error("bg95usb/musb1: connect(" + endpoint +
                                 ") failed: " + std::strerror(lastErr));
    }
    return fd;
}

std::string Musb1Transport::decodeUsbStringDesc(const uint8_t *buf, size_t len) {
    if (!buf || len < 2 || buf[1] != 0x03u) return {};
    size_t descLen = std::min<size_t>(len, buf[0]);
    std::string out;
    out.reserve((descLen - 2) / 2);
    for (size_t i = 2; i + 1 < descLen; i += 2) {
        uint16_t ch = getLe16(buf + i);
        if (ch == 0) break;
        out.push_back(ch < 128 ? static_cast<char>(ch) : '?');
    }
    return out;
}

Musb1Transport::Musb1Transport(const std::string &endpoint,
                               unsigned int connectTimeoutMs)
    : endpoint_(endpoint) {
    fd_ = connectEndpoint(endpoint, connectTimeoutMs);
    desc_.transport = "musb1";
    desc_.address   = endpoint;

    readerThread_ = std::thread(&Musb1Transport::readerLoop, this);

    try {
        // Greet peer with MUSB1_MSG_HELLO and wait briefly for peer HELLO.
        uint8_t helloPay[12]{};
        putLe16(helloPay + 0, kUsbVid);
        putLe16(helloPay + 2, kUsbPid);
        helloPay[4] = 1u; // num_ifaces
        helloPay[7] = 1u; // host ready
        (void)sendFrame(kMusb1MsgHello, kMusb1IfaceCtrl, 0, helloPay, sizeof(helloPay));
        {
            std::unique_lock<std::mutex> lk(qMtx_);
            helloCv_.wait_for(lk, std::chrono::milliseconds(500), [this] {
                return !helloQ_.empty() || disconnected_.load() || stop_.load();
            });
            helloQ_.clear();
        }

        enumerateUsb2();
    } catch (...) {
        stop_.store(true);
        if (fd_ >= 0) ::shutdown(fd_, SHUT_RDWR);
        if (readerThread_.joinable()) readerThread_.join();
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        throw;
    }
}

Musb1Transport::~Musb1Transport() {
    stop_.store(true);
    if (fd_ >= 0) {
        ::shutdown(fd_, SHUT_RDWR);
    }
    if (readerThread_.joinable()) {
        readerThread_.join();
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool Musb1Transport::sendFrame(uint8_t msgType, uint8_t iface, uint8_t flags,
                               const uint8_t *payload, size_t payloadLen) {
    if (payloadLen > kMusb1MaxPayload) return false;
    if (disconnected_.load() || fd_ < 0) return false;

    uint8_t hdr[kMusb1HdrSize];
    hdr[0] = 'M';
    hdr[1] = 'U';
    hdr[2] = 'S';
    hdr[3] = 'B';
    hdr[4] = kMusb1Version;
    hdr[5] = msgType;
    hdr[6] = iface;
    hdr[7] = flags;
    putLe32(hdr + 8, ++txSeq_);
    putLe32(hdr + 12, static_cast<uint32_t>(payloadLen));

    std::vector<uint8_t> pkt;
    pkt.reserve(kMusb1HdrSize + payloadLen);
    pkt.insert(pkt.end(), hdr, hdr + kMusb1HdrSize);
    if (payloadLen > 0 && payload) {
        pkt.insert(pkt.end(), payload, payload + payloadLen);
    }

    std::lock_guard<std::mutex> lk(txMtx_);
    size_t off = 0;
    while (off < pkt.size() && !stop_.load()) {
        ssize_t n = ::send(fd_, pkt.data() + off, pkt.size() - off, MSG_NOSIGNAL);
        if (n > 0) {
            off += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd p{};
            p.fd = fd_;
            p.events = POLLOUT;
            int pr = ::poll(&p, 1, 1000);
            if (pr > 0 && !(p.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                continue;
            }
        }
        disconnected_.store(true);
        helloCv_.notify_all();
        ep0Cv_.notify_all();
        pongCv_.notify_all();
        bulkCv_.notify_all();
        return false;
    }
    return off == pkt.size();
}

void Musb1Transport::dispatchFrame(Frame &&f) {
    switch (f.msgType) {
    case kMusb1MsgHello: {
        std::lock_guard<std::mutex> lk(qMtx_);
        helloQ_.push_back(std::move(f));
        helloCv_.notify_all();
        break;
    }
    case kMusb1MsgEp0Data: {
        std::lock_guard<std::mutex> lk(qMtx_);
        ep0Q_.push_back(std::move(f));
        ep0Cv_.notify_all();
        break;
    }
    case kMusb1MsgPong: {
        std::lock_guard<std::mutex> lk(qMtx_);
        pongQ_.push_back(std::move(f));
        pongCv_.notify_all();
        break;
    }
    case kMusb1MsgPing: {
        (void)sendFrame(kMusb1MsgPong, kMusb1IfaceCtrl, 0,
                        f.payload.data(), f.payload.size());
        break;
    }
    case kMusb1MsgBulkIn: {
        if (f.iface == kMusb1Iface0 && !f.payload.empty()) {
            std::lock_guard<std::mutex> lk(qMtx_);
            if (bulkInQ_.size() >= kMaxBulkInQueueFrames) {
                bulkInQ_.pop_front();
                bulkInDrops_.fetch_add(1u);
            }
            bulkInQ_.push_back(std::move(f.payload));
            bulkCv_.notify_all();
        }
        break;
    }
    case kMusb1MsgBusEvent:
    default:
        break;
    }
}

void Musb1Transport::readerLoop() {
    std::vector<uint8_t> rxBuf;
    rxBuf.reserve(65536);
    uint8_t tmp[16384];

    while (!stop_.load()) {
        struct pollfd p{};
        p.fd = fd_;
        p.events = POLLIN;
        int pr = ::poll(&p, 1, 100);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pr == 0) continue;

        if (p.revents & (POLLERR | POLLNVAL)) break;

        ssize_t n = ::recv(fd_, tmp, sizeof(tmp), 0);
        if (n == 0) break;
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            break;
        }

        rxBuf.insert(rxBuf.end(), tmp, tmp + n);

        // Parse as many complete MUSB1 frames as possible
        for (;;) {
            // Resync to "MUSB" magic
            size_t sync = 0;
            while (sync + 4 <= rxBuf.size() &&
                   !(rxBuf[sync] == 'M' && rxBuf[sync + 1] == 'U' &&
                     rxBuf[sync + 2] == 'S' && rxBuf[sync + 3] == 'B')) {
                ++sync;
            }
            if (sync > 0) {
                rxBuf.erase(rxBuf.begin(), rxBuf.begin() + static_cast<ptrdiff_t>(sync));
            }
            if (rxBuf.size() < kMusb1HdrSize) break;

            uint8_t ver = rxBuf[4];
            uint32_t plen = getLe32(rxBuf.data() + 12);
            if (ver != kMusb1Version || plen > kMusb1MaxPayload) {
                rxBuf.erase(rxBuf.begin());
                continue;
            }
            if (rxBuf.size() < kMusb1HdrSize + plen) break;

            Frame f;
            f.msgType = rxBuf[5];
            f.iface   = rxBuf[6];
            f.flags   = rxBuf[7];
            f.seq     = getLe32(rxBuf.data() + 8);
            f.payload.assign(rxBuf.begin() + kMusb1HdrSize,
                             rxBuf.begin() + static_cast<ptrdiff_t>(kMusb1HdrSize + plen));
            rxBuf.erase(rxBuf.begin(),
                        rxBuf.begin() + static_cast<ptrdiff_t>(kMusb1HdrSize + plen));

            dispatchFrame(std::move(f));
        }
    }

    disconnected_.store(true);
    helloCv_.notify_all();
    ep0Cv_.notify_all();
    pongCv_.notify_all();
    bulkCv_.notify_all();
}

bool Musb1Transport::syncPing(unsigned int timeoutMs) {
    uint32_t token = pingToken_.fetch_add(1u);
    uint8_t pay[4];
    putLe32(pay, token);

    {
        std::lock_guard<std::mutex> lk(qMtx_);
        pongQ_.clear();
    }
    if (!sendFrame(kMusb1MsgPing, kMusb1IfaceCtrl, 0, pay, sizeof(pay))) {
        return false;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    std::unique_lock<std::mutex> lk(qMtx_);
    while (!stop_.load() && !disconnected_.load()) {
        while (!pongQ_.empty()) {
            auto f = std::move(pongQ_.front());
            pongQ_.pop_front();
            if (f.payload.size() >= 4 && getLe32(f.payload.data()) == token) {
                return true;
            }
        }
        if (pongCv_.wait_until(lk, deadline) == std::cv_status::timeout) {
            return false;
        }
    }
    return false;
}

int Musb1Transport::controlTransfer(uint8_t bmRequestType,
                                    uint8_t bRequest,
                                    uint16_t wValue,
                                    uint16_t wIndex,
                                    uint8_t *data,
                                    uint16_t wLength,
                                    unsigned int timeoutMs) {
    std::lock_guard<std::mutex> ep0Lk(ep0Mtx_);
    if (disconnected_.load()) return kTrDisconnected;

    const bool isIn = (bmRequestType & 0x80u) != 0;
    uint8_t setup[8];
    setup[0] = bmRequestType;
    setup[1] = bRequest;
    putLe16(setup + 2, wValue);
    putLe16(setup + 4, wIndex);
    putLe16(setup + 6, wLength);

    {
        std::lock_guard<std::mutex> lk(qMtx_);
        ep0Q_.clear();
    }

    if (isIn) {
        if (!sendFrame(kMusb1MsgEp0Setup, kMusb1IfaceCtrl, 0, setup, sizeof(setup))) {
            return kTrDisconnected;
        }
        if (wLength == 0) {
            return syncPing(timeoutMs) ? 0 : kTrTimeout;
        }

        std::vector<uint8_t> collected;
        collected.reserve(wLength);
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        std::unique_lock<std::mutex> lk(qMtx_);
        while (collected.size() < wLength && !stop_.load() && !disconnected_.load()) {
            if (ep0Q_.empty()) {
                if (ep0Cv_.wait_until(lk, deadline) == std::cv_status::timeout) {
                    break;
                }
                continue;
            }
            Frame f = std::move(ep0Q_.front());
            ep0Q_.pop_front();
            collected.insert(collected.end(), f.payload.begin(), f.payload.end());

            // Short packet or ZLP terminates USB control IN transfer
            bool isShort = (f.flags & kMusb1FlagZlp) != 0 || f.payload.size() < 64u;
            // String descriptors report exact bLength in byte 0
            bool strDone = (bRequest == 0x06u && (wValue >> 8) == 0x03u &&
                            collected.size() >= 2u && collected.size() >= collected[0]);
            if (isShort || strDone) break;
        }

        if (collected.empty()) {
            return disconnected_.load() ? kTrDisconnected : kTrTimeout;
        }
        size_t copyLen = std::min<size_t>(collected.size(), wLength);
        if (data && copyLen > 0) {
            std::memcpy(data, collected.data(), copyLen);
        }
        return static_cast<int>(copyLen);
    }

    // Control OUT: pack 8-byte SETUP + optional OUT data in one MUSB1_MSG_EP0_SETUP
    // (handled atomically by QEMU mdm9205_usb_host_bridge.c and mock server).
    std::vector<uint8_t> pkt(setup, setup + sizeof(setup));
    if (wLength > 0 && data) {
        pkt.insert(pkt.end(), data, data + wLength);
    }
    if (!sendFrame(kMusb1MsgEp0Setup, kMusb1IfaceCtrl, 0, pkt.data(), pkt.size())) {
        return kTrDisconnected;
    }

    // Use MUSB1_MSG_PING/PONG barrier so OUT control transfers are synchronous
    // even when QEMU bridge does not emit a 0-byte EP0_DATA status ZLP.
    if (!syncPing(timeoutMs)) {
        return disconnected_.load() ? kTrDisconnected : kTrTimeout;
    }

    // Drain any optional 0-byte EP0_DATA ACK a mock server might have sent.
    {
        std::lock_guard<std::mutex> lk(qMtx_);
        ep0Q_.clear();
    }
    return static_cast<int>(wLength);
}

void Musb1Transport::enumerateUsb2() {
    // 1) GET_DESCRIPTOR(Device, 18 B)
    uint8_t devDesc[18]{};
    int rc = controlTransfer(0x80u, 0x06u, 0x0100u, 0x0000u, devDesc, sizeof(devDesc), 2000);
    if (rc < 18 || devDesc[1] != 0x01u) {
        throw std::runtime_error("bg95usb/musb1: EP0 GET_DESCRIPTOR(DEVICE) failed (rc=" +
                                 std::to_string(rc) + ")");
    }

    desc_.vid = getLe16(devDesc + 8);
    desc_.pid = getLe16(devDesc + 10);
    if (desc_.vid != kUsbVid || desc_.pid != kUsbPid) {
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "bg95usb/musb1: unexpected USB VID:PID %04x:%04x (expected %04x:%04x)",
                      desc_.vid, desc_.pid, kUsbVid, kUsbPid);
        throw std::runtime_error(buf);
    }

    const uint8_t iManuf  = devDesc[14];
    const uint8_t iProd   = devDesc[15];
    const uint8_t iSerial = devDesc[16];

    auto fetchString = [this](uint8_t idx) -> std::string {
        if (idx == 0) return {};
        uint8_t sbuf[255]{};
        int n = controlTransfer(0x80u, 0x06u, static_cast<uint16_t>(0x0300u | idx),
                                0x0409u, sbuf, sizeof(sbuf), 1000);
        if (n < 2) return {};
        return decodeUsbStringDesc(sbuf, static_cast<size_t>(n));
    };

    desc_.manufacturer = fetchString(iManuf);
    desc_.product      = fetchString(iProd);
    desc_.serial       = fetchString(iSerial);

    // 2) SET_ADDRESS(1)
    rc = controlTransfer(0x00u, 0x05u, 0x0001u, 0x0000u, nullptr, 0, 2000);
    if (rc < 0) {
        throw std::runtime_error("bg95usb/musb1: EP0 SET_ADDRESS(1) failed");
    }

    // 3) GET_DESCRIPTOR(Configuration, 9 B) + full config descriptor (best-effort)
    uint8_t cfgHdr[9]{};
    rc = controlTransfer(0x80u, 0x06u, 0x0200u, 0x0000u, cfgHdr, sizeof(cfgHdr), 2000);
    if (rc >= 9 && cfgHdr[1] == 0x02u) {
        uint16_t totalLen = getLe16(cfgHdr + 2);
        if (totalLen >= 9 && totalLen <= 1024) {
            std::vector<uint8_t> cfgFull(totalLen);
            (void)controlTransfer(0x80u, 0x06u, 0x0200u, 0x0000u,
                                  cfgFull.data(), totalLen, 2000);
        }
    }

    // 4) SET_CONFIGURATION(1)
    rc = controlTransfer(0x00u, 0x09u, 0x0001u, 0x0000u, nullptr, 0, 2000);
    if (rc < 0) {
        throw std::runtime_error("bg95usb/musb1: EP0 SET_CONFIGURATION(1) failed");
    }
}

int Musb1Transport::bulkRead(uint8_t *buf,
                             size_t maxLen,
                             size_t &actualLen,
                             unsigned int timeoutMs) {
    actualLen = 0;
    if (!buf || maxLen == 0) return kTrInvalid;

    std::unique_lock<std::mutex> lk(qMtx_);

    // Serve any leftover bytes from a previous oversized frame first
    if (bulkInPartialOff_ < bulkInPartial_.size()) {
        size_t avail = bulkInPartial_.size() - bulkInPartialOff_;
        size_t take = std::min(avail, maxLen);
        std::memcpy(buf, bulkInPartial_.data() + bulkInPartialOff_, take);
        bulkInPartialOff_ += take;
        if (bulkInPartialOff_ >= bulkInPartial_.size()) {
            bulkInPartial_.clear();
            bulkInPartialOff_ = 0;
        }
        actualLen = take;
        return kTrOk;
    }

    if (bulkInQ_.empty()) {
        if (disconnected_.load()) return kTrDisconnected;
        if (timeoutMs == 0) return kTrTimeout;
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        bool ready = bulkCv_.wait_until(lk, deadline, [this] {
            return !bulkInQ_.empty() || disconnected_.load() || stop_.load();
        });
        if (!ready) return kTrTimeout;
        if (bulkInQ_.empty()) return kTrDisconnected;
    }

    std::vector<uint8_t> frame = std::move(bulkInQ_.front());
    bulkInQ_.pop_front();

    size_t take = std::min(frame.size(), maxLen);
    std::memcpy(buf, frame.data(), take);
    actualLen = take;

    if (take < frame.size()) {
        bulkInPartial_ = std::move(frame);
        bulkInPartialOff_ = take;
    }
    return kTrOk;
}

int Musb1Transport::bulkWrite(const uint8_t *buf,
                              size_t len,
                              size_t &actualLen,
                              unsigned int /*timeoutMs*/) {
    actualLen = 0;
    if (!buf || len == 0) return kTrInvalid;
    if (disconnected_.load()) return kTrDisconnected;

    size_t off = 0;
    while (off < len) {
        size_t chunk = std::min<size_t>(len - off, kMusb1MaxPayload);
        if (!sendFrame(kMusb1MsgBulkOut, kMusb1Iface0, 0, buf + off, chunk)) {
            return kTrDisconnected;
        }
        off += chunk;
        actualLen = off;
    }
    return kTrOk;
}

void Musb1Transport::flushBulkIn() {
    std::lock_guard<std::mutex> lk(qMtx_);
    bulkInQ_.clear();
    bulkInPartial_.clear();
    bulkInPartialOff_ = 0;
}

} // namespace bg95usb
