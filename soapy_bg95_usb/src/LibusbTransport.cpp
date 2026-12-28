#include "LibusbTransport.hpp"
#include "Bg95UsbProtocol.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <sys/time.h>
#include <thread>

namespace bg95usb {

int LibusbTransport::mapLibusbErr(int rc) {
    switch (rc) {
    case LIBUSB_SUCCESS:           return kTrOk;
    case LIBUSB_ERROR_TIMEOUT:     return kTrTimeout;
    case LIBUSB_ERROR_NO_DEVICE:   return kTrDisconnected;
    case LIBUSB_ERROR_PIPE:        return kTrPipe;
    case LIBUSB_ERROR_INVALID_PARAM: return kTrInvalid;
    default:                       return kTrIo;
    }
}

std::string LibusbTransport::readStringDesc(libusb_device_handle *h, uint8_t idx) {
    if (!h || idx == 0) return {};
    unsigned char buf[256];
    int rc = libusb_get_string_descriptor_ascii(h, idx, buf, sizeof(buf) - 1);
    if (rc <= 0) return {};
    buf[rc] = '\0';
    return std::string(reinterpret_cast<char *>(buf), static_cast<size_t>(rc));
}

std::vector<UsbDeviceDesc> LibusbTransport::enumerate(const std::string &serialFilter,
                                                      const std::string &addrFilter) {
    std::vector<UsbDeviceDesc> results;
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
        if (d.idVendor != kUsbVid || d.idProduct != kUsbPid) continue;

        char addrBuf[32];
        std::snprintf(addrBuf, sizeof(addrBuf), "%u:%u",
                      static_cast<unsigned>(libusb_get_bus_number(dev)),
                      static_cast<unsigned>(libusb_get_device_address(dev)));
        std::string addr(addrBuf);
        if (!addrFilter.empty() && addrFilter != addr) continue;

        UsbDeviceDesc info;
        info.vid       = d.idVendor;
        info.pid       = d.idProduct;
        info.transport = "libusb";
        info.address   = addr;

        libusb_device_handle *h = nullptr;
        if (libusb_open(dev, &h) == LIBUSB_SUCCESS && h) {
            info.manufacturer = readStringDesc(h, d.iManufacturer);
            info.product      = readStringDesc(h, d.iProduct);
            info.serial       = readStringDesc(h, d.iSerialNumber);
            libusb_close(h);
        }

        if (!serialFilter.empty() && info.serial != serialFilter) continue;
        results.push_back(std::move(info));
    }

    if (list) libusb_free_device_list(list, 1);
    libusb_exit(ctx);
    return results;
}

LibusbTransport::LibusbTransport(const std::string &serialFilter,
                                 const std::string &addrFilter) {
    int rc = libusb_init(&ctx_);
    if (rc != LIBUSB_SUCCESS || !ctx_) {
        throw std::runtime_error(std::string("bg95usb/libusb: libusb_init failed: ") +
                                 libusb_strerror(static_cast<libusb_error>(rc)));
    }

    libusb_device **list = nullptr;
    ssize_t cnt = libusb_get_device_list(ctx_, &list);
    if (cnt < 0) {
        libusb_exit(ctx_);
        ctx_ = nullptr;
        throw std::runtime_error("bg95usb/libusb: libusb_get_device_list failed");
    }

    bool sawAccessDenied = false;
    std::string accessDeniedAddr;

    for (ssize_t i = 0; i < cnt; ++i) {
        libusb_device *dev = list[i];
        libusb_device_descriptor d{};
        if (libusb_get_device_descriptor(dev, &d) != LIBUSB_SUCCESS) continue;
        if (d.idVendor != kUsbVid || d.idProduct != kUsbPid) continue;

        char addrBuf[32];
        std::snprintf(addrBuf, sizeof(addrBuf), "%u:%u",
                      static_cast<unsigned>(libusb_get_bus_number(dev)),
                      static_cast<unsigned>(libusb_get_device_address(dev)));
        std::string addr(addrBuf);
        if (!addrFilter.empty() && addrFilter != addr) continue;

        libusb_device_handle *h = nullptr;
        rc = libusb_open(dev, &h);
        // After a fresh EDL->BG95SDR USB re-enumeration, systemd-udevd may take
        // a few tens of milliseconds to apply 99-bg95sdr.rules permissions.
        for (int attempt = 0; attempt < 10 && rc == LIBUSB_ERROR_ACCESS; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            rc = libusb_open(dev, &h);
        }
        if (rc != LIBUSB_SUCCESS || !h) {
            if (rc == LIBUSB_ERROR_ACCESS) {
                sawAccessDenied = true;
                accessDeniedAddr = addr;
            }
            continue;
        }

        std::string serial = readStringDesc(h, d.iSerialNumber);
        if (!serialFilter.empty() && serial != serialFilter) {
            libusb_close(h);
            continue;
        }

        desc_.vid          = d.idVendor;
        desc_.pid          = d.idProduct;
        desc_.manufacturer = readStringDesc(h, d.iManufacturer);
        desc_.product      = readStringDesc(h, d.iProduct);
        desc_.serial       = serial;
        desc_.transport    = "libusb";
        desc_.address      = addr;
        handle_            = h;
        break;
    }

    libusb_free_device_list(list, 1);

    if (!handle_) {
        libusb_exit(ctx_);
        ctx_ = nullptr;
        if (sawAccessDenied) {
            throw std::runtime_error(
                "bg95usb/libusb: permission denied opening 2c7c:0795 at USB " +
                accessDeniedAddr +
                " (LIBUSB_ERROR_ACCESS). Install udev rules:\n"
                "  sudo cp bg95-sdr-fw/99-bg95sdr.rules /etc/udev/rules.d/ && "
                "sudo udevadm control --reload-rules && sudo udevadm trigger");
        }
        throw std::runtime_error("bg95usb/libusb: no matching 2c7c:0795 device found");
    }

    (void)libusb_set_auto_detach_kernel_driver(handle_, 1);
    rc = libusb_claim_interface(handle_, static_cast<int>(kUsbInterface));
    if (rc != LIBUSB_SUCCESS) {
        libusb_close(handle_);
        handle_ = nullptr;
        libusb_exit(ctx_);
        ctx_ = nullptr;
        throw std::runtime_error(std::string("bg95usb/libusb: claim_interface(0) failed: ") +
                                 libusb_strerror(static_cast<libusb_error>(rc)));
    }
    claimed_ = true;
}

LibusbTransport::~LibusbTransport() {
    stopAsyncBulkIn();
    if (handle_) {
        if (claimed_) {
            (void)libusb_release_interface(handle_, static_cast<int>(kUsbInterface));
        }
        libusb_close(handle_);
        handle_ = nullptr;
    }
    if (ctx_) {
        libusb_exit(ctx_);
        ctx_ = nullptr;
    }
}

uint64_t LibusbTransport::asyncRingOverrunBytes() const {
    std::lock_guard<std::mutex> rlk(ringMtx_);
    return ringOverrunBytes_;
}

void LibusbTransport::ringPushLocked(const uint8_t *src, size_t len) {
    const size_t cap = ringBuf_.size();
    if (cap == 0 || !src || len == 0) return;

    if (len >= cap) {
        size_t skip = len - cap;
        ringOverrunBytes_ += skip + ringSize_;
        src += skip;
        len = cap;
        ringHead_ = 0;
        ringTail_ = 0;
        ringSize_ = 0;
    } else if (len > cap - ringSize_) {
        size_t drop = len - (cap - ringSize_);
        ringHead_ = (ringHead_ + drop) % cap;
        ringSize_ -= drop;
        ringOverrunBytes_ += drop;
    }

    size_t first = std::min(len, cap - ringTail_);
    std::memcpy(ringBuf_.data() + ringTail_, src, first);
    if (len > first) {
        std::memcpy(ringBuf_.data(), src + first, len - first);
    }
    ringTail_ = (ringTail_ + len) % cap;
    ringSize_ += len;
}

size_t LibusbTransport::ringPopLocked(uint8_t *dst, size_t maxLen) {
    const size_t cap = ringBuf_.size();
    if (cap == 0 || !dst || maxLen == 0 || ringSize_ == 0) return 0;

    size_t take = std::min(maxLen, ringSize_);
    size_t first = std::min(take, cap - ringHead_);
    std::memcpy(dst, ringBuf_.data() + ringHead_, first);
    if (take > first) {
        std::memcpy(dst + first, ringBuf_.data(), take - first);
    }
    ringHead_ = (ringHead_ + take) % cap;
    ringSize_ -= take;
    return take;
}

void LibusbTransport::cancelAllInFlightLocked() {
    for (auto &slot : asyncSlots_) {
        if (slot.inFlight && slot.xfer && !slot.cancelRequested) {
            slot.cancelRequested = true;
            int rc = libusb_cancel_transfer(slot.xfer);
            if (rc != LIBUSB_SUCCESS && rc != LIBUSB_ERROR_NOT_FOUND) {
                // Transfer already completing or device disconnected; callback will still run.
            }
        }
    }
}

size_t LibusbTransport::submitAllIdleLocked(int &firstErr) {
    firstErr = kTrOk;
    size_t submitted = 0;
    for (auto &slot : asyncSlots_) {
        if (slot.inFlight || !slot.xfer) continue;
        slot.cancelRequested = false;
        int rc = libusb_submit_transfer(slot.xfer);
        if (rc == LIBUSB_SUCCESS) {
            slot.inFlight = true;
            ++inFlightCount_;
            ++submitted;
        } else if (firstErr == kTrOk) {
            firstErr = mapLibusbErr(rc);
        }
    }
    return submitted;
}

void LIBUSB_CALL LibusbTransport::onBulkInComplete(libusb_transfer *xfer) {
    if (!xfer || !xfer->user_data) return;
    auto *slot = static_cast<AsyncTransferSlot *>(xfer->user_data);
    if (!slot->owner) return;
    slot->owner->handleBulkInComplete(*slot, xfer);
}

void LibusbTransport::handleBulkInComplete(AsyncTransferSlot &slot,
                                           libusb_transfer *xfer) {
    const libusb_transfer_status status = xfer->status;
    const int actualLen = xfer->actual_length;

    if (actualLen > 0 &&
        (status == LIBUSB_TRANSFER_COMPLETED || status == LIBUSB_TRANSFER_TIMED_OUT)) {
        {
            std::lock_guard<std::mutex> rlk(ringMtx_);
            if (asyncActive_) {
                ringPushLocked(xfer->buffer, static_cast<size_t>(actualLen));
            }
        }
        ringCv_.notify_one();
        receivedGoodPacket_.store(true, std::memory_order_relaxed);
    }

    int reportErr = kTrOk;

    {
        std::lock_guard<std::mutex> xlk(xferMtx_);
        if (status == LIBUSB_TRANSFER_COMPLETED || status == LIBUSB_TRANSFER_TIMED_OUT) {
            if (!asyncStopping_ && !rearmingStall_ && !fatalError_) {
                slot.cancelRequested = false;
                int rc = libusb_submit_transfer(xfer);
                if (rc == LIBUSB_SUCCESS) {
                    return;
                }
                slot.inFlight = false;
                if (inFlightCount_ > 0) --inFlightCount_;
                fatalError_ = true;
                reportErr = mapLibusbErr(rc);
            } else {
                slot.inFlight = false;
                if (inFlightCount_ > 0) --inFlightCount_;
            }
        } else if (status == LIBUSB_TRANSFER_STALL) {
            slot.inFlight = false;
            if (inFlightCount_ > 0) --inFlightCount_;
            if (!asyncStopping_ && !fatalError_) {
                stallClearPending_ = true;
            }
        } else if (status == LIBUSB_TRANSFER_CANCELLED) {
            slot.inFlight = false;
            if (inFlightCount_ > 0) --inFlightCount_;
        } else {
            // LIBUSB_TRANSFER_NO_DEVICE, LIBUSB_TRANSFER_ERROR, LIBUSB_TRANSFER_OVERFLOW
            slot.inFlight = false;
            if (inFlightCount_ > 0) --inFlightCount_;
            if (!asyncStopping_ && !fatalError_) {
                fatalError_ = true;
                reportErr = (status == LIBUSB_TRANSFER_NO_DEVICE) ? kTrDisconnected : kTrIo;
            }
        }
    }

    if (reportErr != kTrOk) {
        {
            std::lock_guard<std::mutex> rlk(ringMtx_);
            if (asyncError_ == kTrOk) {
                asyncError_ = reportErr;
            }
        }
        ringCv_.notify_all();
    }
}

void LibusbTransport::asyncEventLoop() {
    constexpr int kMaxConsecutiveStalls = 8;
    int consecutiveStalls = 0;

    while (true) {
        bool stopping = false;
        bool needStallClear = false;
        bool fatal = false;
        size_t inFlight = 0;

        {
            std::lock_guard<std::mutex> xlk(xferMtx_);
            stopping = asyncStopping_;
            fatal = fatalError_;
            inFlight = inFlightCount_;
            if (!stopping && !fatal && stallClearPending_) {
                needStallClear = true;
                stallClearPending_ = false;
                rearmingStall_ = true;
                cancelAllInFlightLocked();
            }
        }

        if (needStallClear) {
            // Drain all remaining in-flight URBs before calling synchronous libusb_clear_halt()
            while (true) {
                size_t rem = 0;
                {
                    std::lock_guard<std::mutex> xlk(xferMtx_);
                    rem = inFlightCount_;
                }
                if (rem == 0) break;
                struct timeval tv{0, 20000};
                int rc = libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
                if (rc < 0 && rc != LIBUSB_ERROR_INTERRUPTED) {
                    break;
                }
            }

            bool abortRecovery = false;
            {
                std::lock_guard<std::mutex> xlk(xferMtx_);
                abortRecovery = asyncStopping_ || fatalError_;
            }
            if (abortRecovery) {
                break;
            }

            ++consecutiveStalls;
            int clearRc = libusb_clear_halt(handle_, kEpBulkIn);
            if (clearRc != LIBUSB_SUCCESS || consecutiveStalls > kMaxConsecutiveStalls) {
                int mapped = (clearRc != LIBUSB_SUCCESS) ? mapLibusbErr(clearRc) : kTrPipe;
                {
                    std::lock_guard<std::mutex> xlk(xferMtx_);
                    fatalError_ = true;
                    rearmingStall_ = false;
                }
                {
                    std::lock_guard<std::mutex> rlk(ringMtx_);
                    if (asyncError_ == kTrOk) asyncError_ = mapped;
                }
                ringCv_.notify_all();
                break;
            }

            if (consecutiveStalls > 1) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }

            int firstErr = kTrOk;
            size_t submitted = 0;
            {
                std::lock_guard<std::mutex> xlk(xferMtx_);
                rearmingStall_ = false;
                if (!asyncStopping_ && !fatalError_) {
                    submitted = submitAllIdleLocked(firstErr);
                    if (submitted == 0) {
                        fatalError_ = true;
                    }
                }
            }
            if (submitted == 0) {
                if (firstErr != kTrOk) {
                    std::lock_guard<std::mutex> rlk(ringMtx_);
                    if (asyncError_ == kTrOk) asyncError_ = firstErr;
                }
                ringCv_.notify_all();
                break;
            }
            continue;
        }

        if (stopping || fatal) {
            if (inFlight == 0) {
                break;
            }
            {
                std::lock_guard<std::mutex> xlk(xferMtx_);
                cancelAllInFlightLocked();
            }
        }

        struct timeval tv{0, 20000}; // 20 ms wakeup interval
        int rc = libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
        if (rc < 0 && rc != LIBUSB_ERROR_INTERRUPTED) {
            {
                std::lock_guard<std::mutex> xlk(xferMtx_);
                fatalError_ = true;
                cancelAllInFlightLocked();
            }
            {
                std::lock_guard<std::mutex> rlk(ringMtx_);
                if (asyncError_ == kTrOk) asyncError_ = mapLibusbErr(rc);
            }
            ringCv_.notify_all();
            break;
        }

        if (receivedGoodPacket_.exchange(false, std::memory_order_relaxed)) {
            consecutiveStalls = 0;
        }
    }
}

void LibusbTransport::startAsyncBulkIn() {
    std::lock_guard<std::mutex> lifeLk(asyncLifecycleMtx_);
    if (asyncStarted_ || !ctx_ || !handle_) {
        return;
    }

    // Serialize with any in-flight synchronous bulkRead()/flushBulkIn()
    std::lock_guard<std::mutex> syncLk(bulkInMtx_);

    // Prepare 4 MiB circular byte ring buffer
    {
        std::lock_guard<std::mutex> rlk(ringMtx_);
        if (ringBuf_.size() != kAsyncRingCapacity) {
            ringBuf_.resize(kAsyncRingCapacity);
        }
        ringHead_ = 0;
        ringTail_ = 0;
        ringSize_ = 0;
        ringOverrunBytes_ = 0;
        asyncError_ = kTrOk;
        asyncActive_ = true;
    }

    // Allocate 16 x 16 KiB Bulk IN libusb transfers
    asyncSlots_.clear();
    asyncSlots_.resize(kAsyncNumTransfers);

    bool allocFailed = false;
    for (size_t i = 0; i < kAsyncNumTransfers; ++i) {
        auto &slot = asyncSlots_[i];
        slot.owner = this;
        slot.buf.resize(kAsyncTransferBytes);
        slot.xfer = libusb_alloc_transfer(0);
        if (!slot.xfer) {
            allocFailed = true;
            break;
        }
        libusb_fill_bulk_transfer(slot.xfer,
                                  handle_,
                                  kEpBulkIn,
                                  slot.buf.data(),
                                  static_cast<int>(slot.buf.size()),
                                  &LibusbTransport::onBulkInComplete,
                                  &slot,
                                  0u); // 0 = no timeout; cancelled explicitly on stopAsyncBulkIn()
    }

    int firstErr = kTrOk;
    size_t submitted = 0;
    if (!allocFailed) {
        std::lock_guard<std::mutex> xlk(xferMtx_);
        inFlightCount_ = 0;
        asyncStopping_ = false;
        rearmingStall_ = false;
        stallClearPending_ = false;
        fatalError_ = false;
        receivedGoodPacket_.store(false, std::memory_order_relaxed);
        submitted = submitAllIdleLocked(firstErr);
    }

    if (allocFailed || submitted == 0) {
        std::fprintf(stderr,
                     "bg95usb/libusb: startAsyncBulkIn failed (allocFailed=%d, err=%d), "
                     "falling back to synchronous bulkRead\n",
                     allocFailed ? 1 : 0, firstErr);
        for (auto &slot : asyncSlots_) {
            if (slot.xfer) {
                libusb_free_transfer(slot.xfer);
                slot.xfer = nullptr;
            }
            slot.buf.clear();
        }
        asyncSlots_.clear();
        {
            std::lock_guard<std::mutex> rlk(ringMtx_);
            asyncActive_ = false;
            asyncError_ = kTrOk;
        }
        ringCv_.notify_all();
        return;
    }

    asyncStarted_ = true;
    eventThread_ = std::thread(&LibusbTransport::asyncEventLoop, this);
}

void LibusbTransport::stopAsyncBulkIn() {
    std::lock_guard<std::mutex> lifeLk(asyncLifecycleMtx_);
    if (!asyncStarted_) {
        return;
    }

    // Wake any consumer waiting in bulkRead() immediately
    {
        std::lock_guard<std::mutex> rlk(ringMtx_);
        asyncActive_ = false;
    }
    ringCv_.notify_all();

    // Prevent resubmission and cancel every in-flight Bulk IN URB
    {
        std::lock_guard<std::mutex> xlk(xferMtx_);
        asyncStopping_ = true;
        cancelAllInFlightLocked();
    }

    // Wait for all cancellation callbacks to complete and worker thread to exit
    if (eventThread_.joinable()) {
        eventThread_.join();
    }

    // Free all transfers and URB buffers cleanly
    for (auto &slot : asyncSlots_) {
        if (slot.xfer) {
            libusb_free_transfer(slot.xfer);
            slot.xfer = nullptr;
        }
        slot.buf.clear();
        slot.buf.shrink_to_fit();
        slot.inFlight = false;
        slot.cancelRequested = false;
    }
    asyncSlots_.clear();

    {
        std::lock_guard<std::mutex> xlk(xferMtx_);
        inFlightCount_ = 0;
        asyncStopping_ = false;
        rearmingStall_ = false;
        stallClearPending_ = false;
        fatalError_ = false;
    }

    {
        std::lock_guard<std::mutex> rlk(ringMtx_);
        ringHead_ = 0;
        ringTail_ = 0;
        ringSize_ = 0;
        asyncError_ = kTrOk;
    }

    asyncStarted_ = false;
}

int LibusbTransport::controlTransfer(uint8_t bmRequestType,
                                     uint8_t bRequest,
                                     uint16_t wValue,
                                     uint16_t wIndex,
                                     uint8_t *data,
                                     uint16_t wLength,
                                     unsigned int timeoutMs) {
    std::lock_guard<std::mutex> lk(ctrlMtx_);
    if (!handle_) return kTrDisconnected;
    int rc = libusb_control_transfer(handle_, bmRequestType, bRequest,
                                     wValue, wIndex, data, wLength, timeoutMs);
    if (rc < 0) return mapLibusbErr(rc);
    return rc;
}

int LibusbTransport::bulkRead(uint8_t *buf,
                              size_t maxLen,
                              size_t &actualLen,
                              unsigned int timeoutMs) {
    actualLen = 0;
    if (!buf || maxLen == 0) return kTrInvalid;

    for (;;) {
        // Async streaming fast path: drain from the 4 MiB circular byte ring buffer
        {
            std::unique_lock<std::mutex> rlk(ringMtx_);
            if (asyncActive_) {
                if (ringSize_ == 0) {
                    if (asyncError_ != kTrOk) {
                        return asyncError_;
                    }
                    if (timeoutMs == 0) {
                        return kTrTimeout;
                    }
                    auto deadline = std::chrono::steady_clock::now() +
                                    std::chrono::milliseconds(timeoutMs);
                    ringCv_.wait_until(rlk, deadline, [this] {
                        return ringSize_ > 0 || !asyncActive_ || asyncError_ != kTrOk;
                    });
                }
                if (ringSize_ > 0) {
                    actualLen = ringPopLocked(buf, maxLen);
                    return kTrOk;
                }
                if (asyncError_ != kTrOk) {
                    return asyncError_;
                }
                return kTrTimeout;
            }
        }

        // Synchronous fallback path (loopback or standalone bulkRead)
        std::lock_guard<std::mutex> lk(bulkInMtx_);
        {
            std::lock_guard<std::mutex> rlk(ringMtx_);
            if (asyncActive_) {
                continue; // startAsyncBulkIn() activated concurrently; retry on async path
            }
        }
        if (!handle_) return kTrDisconnected;
        int transferred = 0;
        int rc = libusb_bulk_transfer(handle_, kEpBulkIn, buf,
                                      static_cast<int>(maxLen),
                                      &transferred, timeoutMs);
        if (rc == LIBUSB_ERROR_PIPE) {
            (void)libusb_clear_halt(handle_, kEpBulkIn);
            transferred = 0;
            rc = libusb_bulk_transfer(handle_, kEpBulkIn, buf,
                                      static_cast<int>(maxLen),
                                      &transferred, timeoutMs);
        }
        if (transferred > 0) {
            actualLen = static_cast<size_t>(transferred);
        }
        if (rc == LIBUSB_SUCCESS) return kTrOk;
        if (rc == LIBUSB_ERROR_TIMEOUT && actualLen > 0) return kTrOk;
        return mapLibusbErr(rc);
    }
}

int LibusbTransport::bulkWrite(const uint8_t *buf,
                               size_t len,
                               size_t &actualLen,
                               unsigned int timeoutMs) {
    std::lock_guard<std::mutex> lk(bulkOutMtx_);
    actualLen = 0;
    if (!handle_) return kTrDisconnected;
    if (!buf || len == 0) return kTrInvalid;
    int transferred = 0;
    int rc = libusb_bulk_transfer(handle_, kEpBulkOut,
                                  const_cast<uint8_t *>(buf),
                                  static_cast<int>(len),
                                  &transferred, timeoutMs);
    if (rc == LIBUSB_ERROR_PIPE) {
        (void)libusb_clear_halt(handle_, kEpBulkOut);
        transferred = 0;
        rc = libusb_bulk_transfer(handle_, kEpBulkOut,
                                  const_cast<uint8_t *>(buf),
                                  static_cast<int>(len),
                                  &transferred, timeoutMs);
    }
    if (transferred > 0) {
        actualLen = static_cast<size_t>(transferred);
    }
    if (rc == LIBUSB_SUCCESS) return kTrOk;
    return mapLibusbErr(rc);
}

void LibusbTransport::flushBulkIn() {
    {
        std::lock_guard<std::mutex> rlk(ringMtx_);
        if (asyncActive_) {
            ringHead_ = 0;
            ringTail_ = 0;
            ringSize_ = 0;
            return;
        }
    }
    std::lock_guard<std::mutex> lk(bulkInMtx_);
    {
        std::lock_guard<std::mutex> rlk(ringMtx_);
        if (asyncActive_) {
            ringHead_ = 0;
            ringTail_ = 0;
            ringSize_ = 0;
            return;
        }
    }
    if (!handle_) return;
    uint8_t discard[4096];
    for (int i = 0; i < 32; ++i) {
        int transferred = 0;
        int rc = libusb_bulk_transfer(handle_, kEpBulkIn, discard,
                                      static_cast<int>(sizeof(discard)),
                                      &transferred, 5u);
        if (rc == LIBUSB_ERROR_PIPE) {
            (void)libusb_clear_halt(handle_, kEpBulkIn);
            break;
        }
        if (rc != LIBUSB_SUCCESS || transferred <= 0) {
            break;
        }
    }
}

} // namespace bg95usb
