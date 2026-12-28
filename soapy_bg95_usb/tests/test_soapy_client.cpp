#include <SoapySDR/Constants.h>
#include <SoapySDR/Device.hpp>
#include <SoapySDR/Errors.h>
#include <SoapySDR/Formats.h>

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace {

int gFailures = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::cerr << "[FAIL] " << (msg) << " (" << #cond << ")\n";         \
            ++gFailures;                                                       \
        } else {                                                               \
            std::cout << "[PASS] " << (msg) << "\n";                           \
        }                                                                      \
    } while (0)

// Compute normalized DFT magnitude at bin k/N (frequency = normFreq * fs)
double dftToneSnrDb(const std::vector<std::complex<double>> &x, double normFreq,
                    double &peakMagOut) {
    const size_t N = x.size();
    const double twoPi = 2.0 * M_PI;
    std::complex<double> sig(0.0, 0.0);
    double totalPower = 0.0;
    for (size_t n = 0; n < N; ++n) {
        double angle = -twoPi * normFreq * static_cast<double>(n);
        sig += x[n] * std::complex<double>(std::cos(angle), std::sin(angle));
        totalPower += std::norm(x[n]);
    }
    double sigMag = std::abs(sig) / static_cast<double>(N);
    peakMagOut = sigMag;
    double sigPower = sigMag * sigMag;
    double avgTotalPower = totalPower / static_cast<double>(N);
    double noisePower = std::max(1e-12, avgTotalPower - sigPower);
    return 10.0 * std::log10(sigPower / noisePower);
}

} // namespace

int main(int argc, char **argv) {
    std::string argsStr = "driver=bg95usb";
    bool liveFw = false;
    for (int i = 1; i < argc; ++i) {
        std::string a(argv[i]);
        if (a == "--live-fw") {
            liveFw = true;
        } else {
            argsStr = a;
        }
    }
    std::cout << "=== SoapySDR BG95-USB C++ E2E Client Test ===\n";
    std::cout << "Args: " << argsStr << (liveFw ? " [live-fw]" : " [mock]") << "\n";

    SoapySDR::Device *dev = nullptr;
    try {
        dev = SoapySDR::Device::make(argsStr);
    } catch (const std::exception &e) {
        std::cerr << "[FATAL] Device::make failed: " << e.what() << "\n";
        return 2;
    }

    // 1. Identification & Hardware Info
    CHECK(dev->getDriverKey() == "bg95usb", "getDriverKey == bg95usb");
    CHECK(dev->getHardwareKey() == "MDM9205-SDR105", "getHardwareKey == MDM9205-SDR105");
    auto hw = dev->getHardwareInfo();
    CHECK(hw.count("hwid") && hw.at("hwid") == "0x021B", "getHardwareInfo hwid == 0x021B");
    CHECK(hw.count("fw_rev") && !hw.at("fw_rev").empty(), "getHardwareInfo has fw_rev");
    CHECK(hw.count("caps") && hw.at("caps").find("TEST_TONE") != std::string::npos,
          "getHardwareInfo caps includes TEST_TONE");
    CHECK(dev->getNumChannels(SOAPY_SDR_RX) == 1, "getNumChannels(RX) == 1");
    CHECK(dev->getNumChannels(SOAPY_SDR_TX) == 1, "getNumChannels(TX) == 1");
    CHECK(dev->getFullDuplex(SOAPY_SDR_RX, 0), "getFullDuplex(RX, 0) == true");
    CHECK(dev->getFullDuplex(SOAPY_SDR_TX, 0), "getFullDuplex(TX, 0) == true");

    // 2. Frequency control (RX & TX)
    dev->setFrequency(SOAPY_SDR_RX, 0, 915.0e6);
    CHECK(std::abs(dev->getFrequency(SOAPY_SDR_RX, 0) - 915.0e6) < 1.0, "RX set/getFrequency 915 MHz");
    dev->setFrequency(SOAPY_SDR_TX, 0, 1842.5e6);
    CHECK(std::abs(dev->getFrequency(SOAPY_SDR_TX, 0) - 1842.5e6) < 1.0, "TX set/getFrequency 1842.5 MHz");

    // 3. Sample Rate & Bandwidth
    auto rates = dev->listSampleRates(SOAPY_SDR_RX, 0);
    CHECK(rates.size() == 9 && rates.front() == 240e3 && rates.back() == 15.36e6,
          "listSampleRates has 9 rates 240k..15.36M");
    dev->setSampleRate(SOAPY_SDR_RX, 0, 1.92e6);
    CHECK(std::abs(dev->getSampleRate(SOAPY_SDR_RX, 0) - 1.92e6) < 1.0, "RX set/getSampleRate 1.92 Msps");
    dev->setSampleRate(SOAPY_SDR_TX, 0, 1.92e6);
    CHECK(std::abs(dev->getSampleRate(SOAPY_SDR_TX, 0) - 1.92e6) < 1.0, "TX set/getSampleRate 1.92 Msps");

    auto bws = dev->listBandwidths(SOAPY_SDR_RX, 0);
    CHECK(bws.size() == 7 && bws.front() == 200e3 && bws.back() == 20e6,
          "listBandwidths has 7 BWs 200k..20M");
    dev->setBandwidth(SOAPY_SDR_RX, 0, 5.0e6);
    CHECK(std::abs(dev->getBandwidth(SOAPY_SDR_RX, 0) - 5.0e6) < 1.0, "RX set/getBandwidth 5 MHz");
    dev->setBandwidth(SOAPY_SDR_TX, 0, 10.0e6);
    CHECK(std::abs(dev->getBandwidth(SOAPY_SDR_TX, 0) - 10.0e6) < 1.0, "TX set/getBandwidth 10 MHz");

    // 4. Gains (LNA, VGA, TIA, TX_PA, AGC)
    auto rxGains = dev->listGains(SOAPY_SDR_RX, 0);
    CHECK(rxGains.size() == 3 && rxGains[0] == "LNA" && rxGains[1] == "VGA" && rxGains[2] == "TIA",
          "listGains(RX) == [LNA, VGA, TIA]");
    auto txGains = dev->listGains(SOAPY_SDR_TX, 0);
    CHECK(txGains.size() == 1 && txGains[0] == "TX_PA", "listGains(TX) == [TX_PA]");

    dev->setGainMode(SOAPY_SDR_RX, 0, false);
    CHECK(!dev->getGainMode(SOAPY_SDR_RX, 0), "RX AGC manual mode");
    dev->setGain(SOAPY_SDR_RX, 0, "LNA", 24.0);
    dev->setGain(SOAPY_SDR_RX, 0, "VGA", 18.5);
    dev->setGain(SOAPY_SDR_RX, 0, "TIA", 6.0);
    CHECK(std::abs(dev->getGain(SOAPY_SDR_RX, 0, "LNA") - 24.0) < 0.01, "RX LNA gain == 24 dB");
    CHECK(std::abs(dev->getGain(SOAPY_SDR_RX, 0, "VGA") - 18.5) < 0.01, "RX VGA gain == 18.5 dB");
    CHECK(std::abs(dev->getGain(SOAPY_SDR_RX, 0, "TIA") - 6.0) < 0.01, "RX TIA gain == 6 dB");
    dev->setGain(SOAPY_SDR_TX, 0, "TX_PA", -5.5);
    CHECK(std::abs(dev->getGain(SOAPY_SDR_TX, 0, "TX_PA") - (-5.5)) < 0.01, "TX_PA gain == -5.5 dBm");
    dev->setGainMode(SOAPY_SDR_RX, 0, true);
    CHECK(dev->getGainMode(SOAPY_SDR_RX, 0), "RX AGC auto mode");

    // 5. Antennas & DC Offset
    dev->setAntenna(SOAPY_SDR_RX, 0, "RX_AUX");
    CHECK(dev->getAntenna(SOAPY_SDR_RX, 0) == "RX_AUX", "RX antenna == RX_AUX");
    dev->setAntenna(SOAPY_SDR_RX, 0, "RX_MAIN");
    CHECK(dev->getAntenna(SOAPY_SDR_RX, 0) == "RX_MAIN", "RX antenna == RX_MAIN");
    dev->setAntenna(SOAPY_SDR_TX, 0, "TX_MAIN");
    CHECK(dev->getAntenna(SOAPY_SDR_TX, 0) == "TX_MAIN", "TX antenna == TX_MAIN");

    CHECK(dev->hasDCOffsetMode(SOAPY_SDR_RX, 0), "hasDCOffsetMode(RX) == true");
    dev->setDCOffsetMode(SOAPY_SDR_RX, 0, false);
    CHECK(!dev->getDCOffsetMode(SOAPY_SDR_RX, 0), "set/getDCOffsetMode false");
    dev->setDCOffsetMode(SOAPY_SDR_RX, 0, true);
    CHECK(dev->getDCOffsetMode(SOAPY_SDR_RX, 0), "set/getDCOffsetMode true");

    // 6. RX CS16 Streaming (NCO Test Tone + Timestamp + Overflow Flag Verification)
    dev->writeSetting("loopback", "0");
    dev->writeSetting("test_tone", "1");
    {
        auto *rx = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16);
        CHECK(rx != nullptr, "setupStream(RX, CS16)");
        CHECK(dev->getStreamMTU(rx) == 124, "getStreamMTU(framed) == 124");
        CHECK(dev->activateStream(rx) == 0, "activateStream(RX, CS16)");

        // Read 2048 CS16 samples (crosses >16 frames, including injected overflow on seq==15)
        std::vector<int16_t> buf(2048 * 2);
        size_t total = 0;
        bool sawHasTime = false;
        bool sawOverflow = false;
        bool tsMonotonic = true;
        long long prevTimeNs = -1;

        while (total < 2048) {
            void *buffs[1] = {buf.data() + total * 2};
            int flags = 0;
            long long timeNs = 0;
            int n = dev->readStream(rx, buffs, 2048 - total, flags, timeNs, 500000);
            if (n <= 0) {
                std::cerr << "CS16 readStream returned " << n << "\n";
                break;
            }
            if (flags & SOAPY_SDR_HAS_TIME) {
                sawHasTime = true;
                if (prevTimeNs >= 0 && timeNs <= prevTimeNs) tsMonotonic = false;
                prevTimeNs = timeNs;
            }
            if (flags & SOAPY_SDR_END_ABRUPT) {
                sawOverflow = true;
            }
            total += static_cast<size_t>(n);
        }

        CHECK(total == 2048, "CS16 readStream received 2048 samples");
        CHECK(sawHasTime && tsMonotonic, "CS16 SOAPY_SDR_HAS_TIME & monotonic timestamps");
        if (!liveFw) {
            CHECK(sawOverflow, "CS16 detected BQI1 overflow flag (SOAPY_SDR_END_ABRUPT)");
        } else {
            CHECK(!sawOverflow, "CS16 zero frame drops/overflows on live firmware");
        }

        // Verify NCO tone at f = fs/16 (normalized freq = 1/16 = 0.0625)
        std::vector<std::complex<double>> cx(1024);
        for (size_t i = 0; i < 1024; ++i) {
            cx[i] = std::complex<double>(buf[2 * i], buf[2 * i + 1]);
        }
        double peakMag = 0.0;
        double snrDb = dftToneSnrDb(cx, 1.0 / 16.0, peakMag);
        std::cout << "  CS16 tone @ fs/16: mag=" << peakMag << " LSB, SNR=" << snrDb << " dB\n";
        if (!liveFw) {
            CHECK(peakMag > 19500.0 && peakMag < 20500.0 && snrDb > 60.0,
                  "CS16 NCO tone magnitude (~20000 LSB) & SNR (>60 dB)");
        } else {
            CHECK(peakMag > 4000.0 && peakMag < 32768.0 && snrDb > 60.0,
                  "CS16 live gain-scaled NCO tone magnitude & SNR (>60 dB)");
        }

        CHECK(dev->deactivateStream(rx) == 0, "deactivateStream(RX, CS16)");
        dev->closeStream(rx);
    }

    // 7. RX CF32 Streaming (automatic CS16 -> CF32 conversion)
    {
        auto *rx = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32);
        CHECK(rx != nullptr, "setupStream(RX, CF32)");
        CHECK(dev->activateStream(rx) == 0, "activateStream(RX, CF32)");

        std::vector<float> buf(1024 * 2);
        size_t total = 0;
        bool sawHasTime = false;
        while (total < 1024) {
            void *buffs[1] = {buf.data() + total * 2};
            int flags = 0;
            long long timeNs = 0;
            int n = dev->readStream(rx, buffs, 1024 - total, flags, timeNs, 500000);
            if (n <= 0) break;
            if (flags & SOAPY_SDR_HAS_TIME) sawHasTime = true;
            total += static_cast<size_t>(n);
        }

        CHECK(total == 1024 && sawHasTime, "CF32 readStream received 1024 samples with HAS_TIME");
        std::vector<std::complex<double>> cx(1024);
        for (size_t i = 0; i < 1024; ++i) {
            cx[i] = std::complex<double>(buf[2 * i], buf[2 * i + 1]);
        }
        double peakMag = 0.0;
        double snrDb = dftToneSnrDb(cx, 1.0 / 16.0, peakMag);
        double expectedAmp = 20000.0 / 32768.0; // ~0.61035
        std::cout << "  CF32 tone @ fs/16: mag=" << peakMag << " FS, SNR=" << snrDb << " dB\n";
        if (!liveFw) {
            CHECK(std::abs(peakMag - expectedAmp) < 0.01 && snrDb > 60.0,
                  "CF32 NCO tone magnitude (~0.610 FS) & SNR (>60 dB)");
        } else {
            CHECK(peakMag > 0.12 && peakMag < 1.0 && snrDb > 60.0,
                  "CF32 live gain-scaled NCO tone magnitude & SNR (>60 dB)");
        }

        CHECK(dev->deactivateStream(rx) == 0, "deactivateStream(RX, CF32)");
        dev->closeStream(rx);
    }

    // 8. TX writeStream (CS16 & CF32) + Full-Duplex Digital Loopback Verification
    dev->writeSetting("test_tone", "0");
    dev->writeSetting("loopback", "1");
    {
        auto *rx = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16);
        auto *tx = dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CF32);
        CHECK(rx != nullptr && tx != nullptr, "setupStream(DUPLEX RX=CS16, TX=CF32)");
        CHECK(dev->activateStream(rx) == 0, "activateStream(RX loopback)");
        CHECK(dev->activateStream(tx) == 0, "activateStream(TX loopback)");

        const size_t N = 248; // exactly 2 BQI1 frames (2 * 124 pairs)
        std::vector<float> txBuf(N * 2);
        for (size_t i = 0; i < N; ++i) {
            double phi = 2.0 * M_PI * (3.0 / 32.0) * static_cast<double>(i);
            txBuf[2 * i]     = static_cast<float>(0.5 * std::cos(phi));
            txBuf[2 * i + 1] = static_cast<float>(0.5 * std::sin(phi));
        }

        const void *txBuffs[1] = {txBuf.data()};
        int txFlags = SOAPY_SDR_HAS_TIME | SOAPY_SDR_END_BURST;
        int sent = dev->writeStream(tx, txBuffs, N, txFlags, 123456789LL, 500000);
        CHECK(sent == static_cast<int>(N), "writeStream(CF32) sent 248 samples");

        std::vector<int16_t> rxBuf(N * 2);
        size_t gotTotal = 0;
        while (gotTotal < N) {
            void *rxBuffs[1] = {rxBuf.data() + gotTotal * 2};
            int rxFlags = 0;
            long long rxTime = 0;
            int n = dev->readStream(rx, rxBuffs, N - gotTotal, rxFlags, rxTime, 500000);
            if (n <= 0) break;
            gotTotal += static_cast<size_t>(n);
        }
        CHECK(gotTotal == N, "loopback readStream(CS16) received all 248 TX samples");

        int maxErr = 0;
        for (size_t i = 0; i < N * 2; ++i) {
            int expected = static_cast<int>(std::lround(txBuf[i] * 32767.0));
            int err = std::abs(static_cast<int>(rxBuf[i]) - expected);
            if (err > maxErr) maxErr = err;
        }
        std::cout << "  TX(CF32)->RX(CS16) loopback max sample error: " << maxErr << " LSB\n";
        CHECK(maxErr <= 1, "TX->RX loopback bit-accurate within 1 LSB");

        CHECK(dev->deactivateStream(tx) == 0, "deactivateStream(TX)");
        CHECK(dev->deactivateStream(rx) == 0, "deactivateStream(RX)");
        dev->closeStream(tx);
        dev->closeStream(rx);
    }

    // 9. Stats setting
    std::string stats = dev->readSetting("stats");
    std::cout << "  readSetting(\"stats\") = " << stats << "\n";
    CHECK(stats.find("\"rx_frames\":") != std::string::npos &&
          stats.find("\"tx_frames\":") != std::string::npos &&
          stats.find("\"dsp_heartbeat\":") != std::string::npos,
          "readSetting(\"stats\") returns valid JSON telemetry");

    SoapySDR::Device::unmake(dev);

    if (gFailures == 0) {
        std::cout << "=== ALL C++ E2E CHECKS PASSED ===\n";
        return 0;
    }
    std::cerr << "=== " << gFailures << " CHECK(S) FAILED ===\n";
    return 1;
}
