#pragma once

#include "Bg95UsbProtocol.hpp"
#include "Transport.hpp"

#include <SoapySDR/Device.hpp>

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace bg95usb {

class BG95UsbSdr final : public SoapySDR::Device {
public:
    explicit BG95UsbSdr(const SoapySDR::Kwargs &args);
    ~BG95UsbSdr() override;

    // ---- Identification API ----------------------------------------------
    std::string getDriverKey() const override;
    std::string getHardwareKey() const override;
    SoapySDR::Kwargs getHardwareInfo() const override;

    // ---- Channels API ----------------------------------------------------
    size_t getNumChannels(const int direction) const override;
    SoapySDR::Kwargs getChannelInfo(const int direction, const size_t channel) const override;
    bool getFullDuplex(const int direction, const size_t channel) const override;

    // ---- Stream API ------------------------------------------------------
    std::vector<std::string> getStreamFormats(const int direction, const size_t channel) const override;
    std::string getNativeStreamFormat(const int direction, const size_t channel, double &fullScale) const override;
    SoapySDR::ArgInfoList getStreamArgsInfo(const int direction, const size_t channel) const override;

    SoapySDR::Stream *setupStream(const int direction,
                                  const std::string &format,
                                  const std::vector<size_t> &channels = std::vector<size_t>(),
                                  const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    void closeStream(SoapySDR::Stream *stream) override;
    size_t getStreamMTU(SoapySDR::Stream *stream) const override;
    int activateStream(SoapySDR::Stream *stream,
                       const int flags = 0,
                       const long long timeNs = 0,
                       const size_t numElems = 0) override;
    int deactivateStream(SoapySDR::Stream *stream,
                         const int flags = 0,
                         const long long timeNs = 0) override;
    int readStream(SoapySDR::Stream *stream,
                   void *const *buffs,
                   const size_t numElems,
                   int &flags,
                   long long &timeNs,
                   const long timeoutUs = 100000) override;
    int writeStream(SoapySDR::Stream *stream,
                    const void *const *buffs,
                    const size_t numElems,
                    int &flags,
                    const long long timeNs = 0,
                    const long timeoutUs = 100000) override;

    // ---- Antenna API -----------------------------------------------------
    std::vector<std::string> listAntennas(const int direction, const size_t channel) const override;
    void setAntenna(const int direction, const size_t channel, const std::string &name) override;
    std::string getAntenna(const int direction, const size_t channel) const override;

    // ---- DC Offset API ---------------------------------------------------
    bool hasDCOffsetMode(const int direction, const size_t channel) const override;
    void setDCOffsetMode(const int direction, const size_t channel, const bool automatic) override;
    bool getDCOffsetMode(const int direction, const size_t channel) const override;

    // ---- Gain API --------------------------------------------------------
    std::vector<std::string> listGains(const int direction, const size_t channel) const override;
    bool hasGainMode(const int direction, const size_t channel) const override;
    void setGainMode(const int direction, const size_t channel, const bool automatic) override;
    bool getGainMode(const int direction, const size_t channel) const override;
    void setGain(const int direction, const size_t channel, const double value) override;
    void setGain(const int direction, const size_t channel, const std::string &name, const double value) override;
    double getGain(const int direction, const size_t channel) const override;
    double getGain(const int direction, const size_t channel, const std::string &name) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel, const std::string &name) const override;

    // ---- Frequency API ---------------------------------------------------
    void setFrequency(const int direction, const size_t channel, const double frequency,
                      const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    void setFrequency(const int direction, const size_t channel, const std::string &name,
                      const double frequency, const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    double getFrequency(const int direction, const size_t channel) const override;
    double getFrequency(const int direction, const size_t channel, const std::string &name) const override;
    std::vector<std::string> listFrequencies(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel, const std::string &name) const override;

    // ---- Sample Rate API -------------------------------------------------
    void setSampleRate(const int direction, const size_t channel, const double rate) override;
    double getSampleRate(const int direction, const size_t channel) const override;
    std::vector<double> listSampleRates(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getSampleRateRange(const int direction, const size_t channel) const override;

    // ---- Bandwidth API ---------------------------------------------------
    void setBandwidth(const int direction, const size_t channel, const double bw) override;
    double getBandwidth(const int direction, const size_t channel) const override;
    std::vector<double> listBandwidths(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getBandwidthRange(const int direction, const size_t channel) const override;

    // ---- Register API (Direct MIPI RFFE Bus 0/1/2) -----------------------
    std::vector<std::string> listRegisterInterfaces() const override;
    void writeRegister(const std::string &name, const unsigned addr, const unsigned value) override;
    unsigned readRegister(const std::string &name, const unsigned addr) const override;

    // ---- Settings API ----------------------------------------------------
    SoapySDR::ArgInfoList getSettingInfo() const override;
    void writeSetting(const std::string &key, const std::string &value) override;
    std::string readSetting(const std::string &key) const override;

    // ---- Volatile RAM-Boot DSP & Reboot Helpers --------------------------
    void loadAndBootDsp(const std::string &binPath,
                        uint32_t entryPa = kDspOcimemBase,
                        uint32_t flags = 0u);
    Bg95DspStatus queryDspStatus() const;
    void rebootEdl(uint16_t delayMs = 100u);
    void rebootStock(uint16_t delayMs = 100u);

    // Helper for Registration::find
    static bool queryDeviceInfo(UsbTransport &tr, Bg95DeviceInfo &outInfo);

private:
    enum class StreamFormat { CS16, CF32 };

    struct RxPendingFrame {
        std::vector<int16_t> iq; // interleaved I, Q
        size_t   pairOffset = 0;
        long long baseTimeNs = 0;
        bool     hasTime    = false;
        bool     overflow   = false;
    };

    struct Bg95Stream {
        int          direction   = SOAPY_SDR_RX;
        StreamFormat format      = StreamFormat::CS16;
        bool         framed      = true;
        bool         active      = false;
        bool         hasLastSeq  = false;
        uint32_t     lastSeq     = 0;
        uint32_t     lastVstmr   = 0;
        uint64_t     vstmrHigh   = 0;
        uint32_t     txSeq       = 0;
        std::deque<RxPendingFrame> rxPending;
        std::vector<uint8_t> rawResidue;
        size_t               rawResidueOff = 0;
    };

    static uint16_t dirToCh(int direction);
    static void checkChannel(int direction, size_t channel);
    static uint32_t gainNameToId(int direction, const std::string &name);
    static uint32_t antennaNameToId(int direction, const std::string &name);
    static std::string antennaIdToName(uint32_t id);

    void ctrlOut(uint8_t req, uint16_t wValue, uint16_t wIndex,
                 const uint8_t *payload, uint16_t len) const;
    void ctrlIn(uint8_t req, uint16_t wValue, uint16_t wIndex,
                uint8_t *payload, uint16_t len) const;
    void applyStreamCtrlLocked();
    long long extendVstmrNs(Bg95Stream &s, uint32_t vstmr32);

    std::unique_ptr<UsbTransport> transport_;
    Bg95DeviceInfo                devInfo_;

    mutable std::mutex            stateMtx_;
    bool                          dcOffsetAutoRx_ = true;
    bool                          testTone_       = false;
    bool                          loopback_       = false;
    bool                          rfRailsOn_      = false;
    bool                          framedDefault_  = true;
    double                        cachedRxRate_   = 1920000.0;
    double                        cachedTxRate_   = 1920000.0;
    bool                          rxActive_       = false;
    bool                          txActive_       = false;
    Bg95Stream                   *rxStream_       = nullptr;
    Bg95Stream                   *txStream_       = nullptr;
};

} // namespace bg95usb
