#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace bg95usb {

enum TransportError : int {
    kTrOk           = 0,
    kTrTimeout      = -110,
    kTrIo           = -5,
    kTrDisconnected = -19,
    kTrPipe         = -32,
    kTrInvalid      = -22,
};

struct UsbDeviceDesc {
    uint16_t vid = 0;
    uint16_t pid = 0;
    std::string manufacturer;
    std::string product;
    std::string serial;
    std::string transport; // "libusb" or "musb1"
    std::string address;   // "bus:addr" or "tcp://..." / "unix://..."
};

class UsbTransport {
public:
    virtual ~UsbTransport() = default;

    // Synchronous USB EP0 control transfer.
    // Returns number of data bytes transferred (>= 0), or negative TransportError.
    virtual int controlTransfer(uint8_t bmRequestType,
                                uint8_t bRequest,
                                uint16_t wValue,
                                uint16_t wIndex,
                                uint8_t *data,
                                uint16_t wLength,
                                unsigned int timeoutMs) = 0;

    // Bulk IN (EP 0x81). Returns kTrOk on success (with actualLen >= 0),
    // kTrTimeout on timeout (actualLen may still be > 0 if partial),
    // or another negative TransportError.
    virtual int bulkRead(uint8_t *buf,
                         size_t maxLen,
                         size_t &actualLen,
                         unsigned int timeoutMs) = 0;

    // Bulk OUT (EP 0x01). Returns kTrOk on success or negative TransportError.
    virtual int bulkWrite(const uint8_t *buf,
                          size_t len,
                          size_t &actualLen,
                          unsigned int timeoutMs) = 0;

    // Drain any buffered bulk IN packets (e.g. on stream start/stop).
    virtual void flushBulkIn() {}

    // Optional asynchronous Bulk IN streaming lifecycle (no-op for transports
    // that already pump Bulk IN asynchronously, such as Musb1Transport).
    virtual void startAsyncBulkIn() {}
    virtual void stopAsyncBulkIn() {}

    virtual UsbDeviceDesc deviceDesc() const = 0;
    virtual std::string transportName() const = 0;
};

} // namespace bg95usb
