#pragma once

#include "Transport.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace bg95usb {

// MUSB1 Wire Protocol constants (mirrors sim/a7/machine/mdm9205_usb_host_bridge.h)
constexpr size_t   kMusb1HdrSize      = 16u;
constexpr uint8_t  kMusb1Version      = 1u;
constexpr uint32_t kMusb1MaxPayload   = 65536u;
constexpr uint8_t  kMusb1IfaceCtrl    = 0xFFu;
constexpr uint8_t  kMusb1Iface0       = 0u;

constexpr uint8_t  kMusb1MsgHello     = 0x01u;
constexpr uint8_t  kMusb1MsgBusEvent  = 0x02u;
constexpr uint8_t  kMusb1MsgEp0Setup  = 0x03u;
constexpr uint8_t  kMusb1MsgEp0Data   = 0x04u;
constexpr uint8_t  kMusb1MsgBulkOut   = 0x05u;
constexpr uint8_t  kMusb1MsgBulkIn    = 0x06u;
constexpr uint8_t  kMusb1MsgIntrIn    = 0x07u;
constexpr uint8_t  kMusb1MsgPing      = 0x0Au;
constexpr uint8_t  kMusb1MsgPong      = 0x0Bu;

constexpr uint8_t  kMusb1FlagZlp      = 1u << 0;

class Musb1Transport final : public UsbTransport {
public:
    explicit Musb1Transport(const std::string &endpoint,
                            unsigned int connectTimeoutMs = 3000);
    ~Musb1Transport() override;

    Musb1Transport(const Musb1Transport &) = delete;
    Musb1Transport &operator=(const Musb1Transport &) = delete;

    int controlTransfer(uint8_t bmRequestType,
                        uint8_t bRequest,
                        uint16_t wValue,
                        uint16_t wIndex,
                        uint8_t *data,
                        uint16_t wLength,
                        unsigned int timeoutMs) override;

    int bulkRead(uint8_t *buf,
                 size_t maxLen,
                 size_t &actualLen,
                 unsigned int timeoutMs) override;

    int bulkWrite(const uint8_t *buf,
                  size_t len,
                  size_t &actualLen,
                  unsigned int timeoutMs) override;

    void flushBulkIn() override;

    UsbDeviceDesc deviceDesc() const override { return desc_; }
    std::string transportName() const override { return "musb1"; }

    uint64_t bulkInDroppedFrames() const { return bulkInDrops_.load(); }

private:
    struct Frame {
        uint8_t              msgType = 0;
        uint8_t              iface   = 0;
        uint8_t              flags   = 0;
        uint32_t             seq     = 0;
        std::vector<uint8_t> payload;
    };

    static int connectEndpoint(const std::string &endpoint, unsigned int timeoutMs);
    static std::string decodeUsbStringDesc(const uint8_t *buf, size_t len);

    bool sendFrame(uint8_t msgType, uint8_t iface, uint8_t flags,
                   const uint8_t *payload, size_t payloadLen);
    void readerLoop();
    void dispatchFrame(Frame &&f);
    void enumerateUsb2();
    bool syncPing(unsigned int timeoutMs);

    int                   fd_ = -1;
    std::string           endpoint_;
    UsbDeviceDesc         desc_;

    std::atomic<bool>     stop_{false};
    std::atomic<bool>     disconnected_{false};
    std::atomic<uint32_t> txSeq_{0};
    std::atomic<uint32_t> pingToken_{1};
    std::atomic<uint64_t> bulkInDrops_{0};

    std::mutex            txMtx_;
    std::mutex            ep0Mtx_;

    std::mutex            qMtx_;
    std::condition_variable helloCv_;
    std::condition_variable ep0Cv_;
    std::condition_variable pongCv_;
    std::condition_variable bulkCv_;

    std::deque<Frame>     helloQ_;
    std::deque<Frame>     ep0Q_;
    std::deque<Frame>     pongQ_;
    std::deque<std::vector<uint8_t>> bulkInQ_;
    std::vector<uint8_t>  bulkInPartial_;
    size_t                bulkInPartialOff_ = 0;

    std::thread           readerThread_;
};

} // namespace bg95usb
