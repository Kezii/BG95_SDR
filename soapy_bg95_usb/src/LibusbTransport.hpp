#pragma once

#include "Transport.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <libusb-1.0/libusb.h>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace bg95usb {

class LibusbTransport final : public UsbTransport {
public:
    // Enumerate all connected BG95SDR USB devices (2c7c:0795).
    static std::vector<UsbDeviceDesc> enumerate(const std::string &serialFilter = "",
                                                const std::string &addrFilter = "");

    explicit LibusbTransport(const std::string &serialFilter = "",
                             const std::string &addrFilter = "");
    ~LibusbTransport() override;

    LibusbTransport(const LibusbTransport &) = delete;
    LibusbTransport &operator=(const LibusbTransport &) = delete;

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

    void startAsyncBulkIn() override;
    void stopAsyncBulkIn() override;

    UsbDeviceDesc deviceDesc() const override { return desc_; }
    std::string transportName() const override { return "libusb"; }

    uint64_t asyncRingOverrunBytes() const;

private:
    static constexpr size_t kAsyncNumTransfers  = 16u;
    static constexpr size_t kAsyncTransferBytes = 16384u; // 16 KiB (32 x 512 B HS packets)
    static constexpr size_t kAsyncRingCapacity  = 4u * 1024u * 1024u; // 4 MiB circular ring

    struct AsyncTransferSlot {
        LibusbTransport     *owner           = nullptr;
        libusb_transfer     *xfer            = nullptr;
        std::vector<uint8_t> buf;
        bool                 inFlight        = false;
        bool                 cancelRequested = false;
    };

    static int mapLibusbErr(int rc);
    static std::string readStringDesc(libusb_device_handle *h, uint8_t idx);
    static void LIBUSB_CALL onBulkInComplete(libusb_transfer *xfer);

    void handleBulkInComplete(AsyncTransferSlot &slot, libusb_transfer *xfer);
    void asyncEventLoop();
    void cancelAllInFlightLocked();
    size_t submitAllIdleLocked(int &firstErr);

    void ringPushLocked(const uint8_t *src, size_t len);
    size_t ringPopLocked(uint8_t *dst, size_t maxLen);

    libusb_context       *ctx_     = nullptr;
    libusb_device_handle *handle_  = nullptr;
    bool                  claimed_ = false;
    UsbDeviceDesc         desc_;
    std::mutex            ctrlMtx_;
    std::mutex            bulkInMtx_;
    std::mutex            bulkOutMtx_;

    // Asynchronous Bulk IN streaming state
    std::mutex            asyncLifecycleMtx_;
    bool                  asyncStarted_ = false;
    std::thread           eventThread_;

    std::mutex            xferMtx_;
    std::vector<AsyncTransferSlot> asyncSlots_;
    size_t                inFlightCount_     = 0;
    bool                  asyncStopping_     = false;
    bool                  rearmingStall_     = false;
    bool                  stallClearPending_ = false;
    bool                  fatalError_        = false;
    std::atomic<bool>     receivedGoodPacket_{false};

    mutable std::mutex      ringMtx_;
    std::condition_variable ringCv_;
    bool                    asyncActive_      = false;
    int                     asyncError_       = kTrOk;
    std::vector<uint8_t>    ringBuf_;
    size_t                  ringHead_         = 0;
    size_t                  ringTail_         = 0;
    size_t                  ringSize_         = 0;
    uint64_t                ringOverrunBytes_ = 0;
};

} // namespace bg95usb
