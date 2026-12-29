#!/usr/bin/env python3
"""
BG95SDR + USRP B210 / RTL-SDR Dual-SDR Cross-Check & Full RX<->TX Regression Suite.

Tests EVERYTHING end-to-end so neither RX nor TX can silently regress:
  1. Reference SDR auto-detection (prefers USRP B210 over USB 3 via Python `uhd`,
     falls back to RTL-SDR via `librtlsdr.so`).
  2. Active B210 TX -> BG95SDR RX verification (when using B210):
     - Multi-band RX sweep (433.92 / 750 / 868.5 / 915 / 1575.42 / 1842.5 / 2140 MHz)
     - RX gain monotonicity sweep (10 -> 30 -> 50 -> 70 dB)
     - Full RX sample-rate sweep (0.24 / 0.96 / 1.92 / 3.84 / 7.68 / 12.288 MSps)
     - 1843.2 MHz (96x 19.2 MHz internal XO landmark at 1842.5 MHz +700 kHz)
  3. BG95SDR TX -> Reference RX live verification (Mode A PA-OFF safe posture):
     - Native TX CW rates 1.92 / 3.84 / 7.68 MSps (SNR, LO suppression, IRR, throughput)
     - Multi-band TX CW (750 / 868 / 915 / 1842.5 / 2140 MHz)
     - Two-Tone (+200/+350 kHz IMD3 @ 1.92 MSps)
     - Framed WBFM 1 kHz short-packet continuity (N=4096 CF32 -> SINAD >= 55 dB, 0 glitches)
     - TX Underrun Auto-Mute Watchdog (stops feeding -> HW auto-mutes carrier within 200 ms)
     - Post-TX strict OFF check (tx_act=0, tx_pa=0, no LO leakage)
  4. Repeated RX -> TX -> RX loop cycles verifying zero RX sensitivity degradation
     and strict TX teardown after every cycle.

Usage:
  python3 tools/bg95_rx_tx_regression.py [--ref auto|b210|rtlsdr] [--cycles 2]
"""

import argparse
import ctypes
import os
import sys
import threading
import time
import numpy as np
from scipy.signal import firwin, lfilter


def load_soapysdr(plugin_dir=None):
    if plugin_dir and os.path.isdir(plugin_dir):
        os.environ["SOAPY_SDR_ROOT"] = "/nonexistent"
        os.environ["SOAPY_SDR_PLUGIN_PATH"] = os.path.abspath(plugin_dir)
    import SoapySDR
    return SoapySDR


def compute_psd(iq, rate_hz, nfft=8192):
    w = np.hanning(nfft)
    wn = float(np.sum(w) ** 2)
    acc = np.zeros(nfft, dtype=np.float64)
    step = nfft // 2
    segs = max(1, (len(iq) - nfft) // step)
    for k in range(segs):
        seg = iq[k * step : k * step + nfft] * w
        acc += (np.abs(np.fft.fftshift(np.fft.fft(seg))) ** 2) / wn
    psd = 10.0 * np.log10(acc / segs + 1e-20)
    freqs = np.fft.fftshift(np.fft.fftfreq(nfft, 1.0 / rate_hz))
    return freqs, psd, float(np.median(psd))


def peak_near(freqs, psd, target_hz, half_win_hz):
    m = np.abs(freqs - target_hz) <= half_win_hz
    idxs = np.where(m)[0]
    if len(idxs) == 0:
        return 0.0, -200.0
    k = idxs[int(np.argmax(psd[idxs]))]
    return float(freqs[k]), float(psd[k])


class B210Ref:
    """USRP B210 bidirectional RF reference backend via Python UHD."""

    has_tx = True

    def __init__(self, rate_hz=2_400_000, channel=0, rx_ant="TX/RX", tx_ant="TX/RX"):
        import uhd

        self.uhd = uhd
        self.rate_hz = float(rate_hz)
        self.channel = channel
        self.rx_ant = rx_ant
        self.tx_ant = tx_ant
        self.usrp = uhd.usrp.MultiUSRP("type=b200")
        self.usrp.set_master_clock_rate(38_400_000.0)
        self.usrp.set_rx_rate(self.rate_hz, self.channel)
        self.usrp.set_tx_rate(self.rate_hz, self.channel)
        self.usrp.set_rx_antenna(self.rx_ant, self.channel)
        self.usrp.set_tx_antenna(self.tx_ant, self.channel)
        self._tx_stop = None
        self._tx_thread = None

    def close(self):
        self.stop_tx()
        self.usrp = None

    def capture_iq(self, freq_hz, gain_db=35.0, n_samp=262144):
        self.stop_tx()
        self.usrp.set_rx_antenna(self.rx_ant, self.channel)
        self.usrp.set_rx_freq(self.uhd.libpyuhd.types.tune_request(float(freq_hz)), self.channel)
        self.usrp.set_rx_gain(float(gain_db), self.channel)
        time.sleep(0.04)

        sa = self.uhd.usrp.StreamArgs("fc32", "sc16")
        sa.channels = [self.channel]
        st = self.usrp.get_rx_stream(sa)
        # Flush initial transient samples, then capture n_samp cleanly
        total = n_samp + 16384
        cmd = self.uhd.types.StreamCMD(self.uhd.types.StreamMode.num_done)
        cmd.num_samps = total
        cmd.stream_now = True
        st.issue_stream_cmd(cmd)
        out = np.zeros((1, total), dtype=np.complex64)
        md = self.uhd.types.RXMetadata()
        got = 0
        chunk = np.zeros((1, 16384), dtype=np.complex64)
        t_end = time.time() + 3.0
        while got < total and time.time() < t_end:
            want = min(16384, total - got)
            n = st.recv(chunk[:, :want], md, 0.5)
            if n > 0:
                out[0, got : got + n] = chunk[0, :n]
                got += n
        del st
        if got < n_samp:
            raise RuntimeError(f"B210 RX short read: got {got}/{total}")
        return out[0, got - n_samp : got].copy()

    def capture_psd(self, freq_hz, gain_db=35.0, n_samp=262144, nfft=16384):
        iq = self.capture_iq(freq_hz, gain_db=gain_db, n_samp=n_samp)
        iq -= np.mean(iq)
        return compute_psd(iq, self.rate_hz, nfft)

    def start_tx_tone(self, freq_hz, offset_hz=250e3, gain_db=52.0):
        self.stop_tx()
        self.usrp.set_tx_antenna(self.tx_ant, self.channel)
        self.usrp.set_tx_freq(self.uhd.libpyuhd.types.tune_request(float(freq_hz)), self.channel)
        self.usrp.set_tx_gain(float(gain_db), self.channel)
        time.sleep(0.03)

        N = 16384
        t = np.arange(N, dtype=np.float64) / self.rate_hz
        fq = round(offset_hz * N / self.rate_hz) * self.rate_hz / N
        wave = (0.5 * np.exp(1j * 2.0 * np.pi * fq * t)).astype(np.complex64).reshape(1, N)

        sa = self.uhd.usrp.StreamArgs("fc32", "sc16")
        sa.channels = [self.channel]
        st = self.usrp.get_tx_stream(sa)
        stop_ev = threading.Event()
        self._tx_stop = stop_ev

        def tx_loop():
            md = self.uhd.types.TXMetadata()
            md.start_of_burst = True
            md.end_of_burst = False
            while not stop_ev.is_set():
                st.send(wave, md, 0.5)
                md.start_of_burst = False
            md.end_of_burst = True
            st.send(np.zeros((1, 64), dtype=np.complex64), md, 0.2)

        th = threading.Thread(target=tx_loop, daemon=True)
        self._tx_thread = th
        th.start()
        time.sleep(0.08)

    def stop_tx(self):
        if self._tx_stop is not None:
            self._tx_stop.set()
            if self._tx_thread is not None:
                self._tx_thread.join(timeout=1.5)
            self._tx_stop = None
            self._tx_thread = None
            time.sleep(0.02)


class RtlSdr:
    """RTL-SDR RX-only reference backend via librtlsdr.so."""

    has_tx = False

    def __init__(self, rate_hz=2_400_000):
        self.lib = ctypes.CDLL("librtlsdr.so")
        self.dev = ctypes.c_void_p()
        rc = self.lib.rtlsdr_open(ctypes.byref(self.dev), 0)
        if rc != 0:
            raise RuntimeError(f"rtlsdr_open failed (rc={rc})")
        self.rate_hz = rate_hz
        self.lib.rtlsdr_set_sample_rate(self.dev, int(rate_hz))
        self.lib.rtlsdr_set_tuner_gain_mode(self.dev, 1)

    def close(self):
        if self.dev:
            self.lib.rtlsdr_close(self.dev)
            self.dev = None

    def capture_iq(self, freq_hz, gain_db=25.0, n_samp=262144):
        self.lib.rtlsdr_set_center_freq(self.dev, int(freq_hz))
        self.lib.rtlsdr_set_tuner_gain(self.dev, int(round(gain_db * 10)))
        time.sleep(0.05)
        self.lib.rtlsdr_reset_buffer(self.dev)
        flush = (ctypes.c_uint8 * 65536)()
        n_read = ctypes.c_int(0)
        self.lib.rtlsdr_read_sync(self.dev, flush, len(flush), ctypes.byref(n_read))
        buf = (ctypes.c_uint8 * (n_samp * 2))()
        rc = self.lib.rtlsdr_read_sync(self.dev, buf, len(buf), ctypes.byref(n_read))
        if rc != 0:
            raise RuntimeError(f"rtlsdr_read_sync failed (rc={rc})")
        u = np.ctypeslib.as_array(buf).astype(np.float32)
        return ((u[0::2] - 127.5) + 1j * (u[1::2] - 127.5)) / 127.5

    def capture_psd(self, freq_hz, gain_db=25.0, n_samp=262144, nfft=16384):
        iq = self.capture_iq(freq_hz, gain_db=gain_db, n_samp=n_samp)
        iq -= np.mean(iq)
        return compute_psd(iq, self.rate_hz, nfft)


def open_reference_sdr(kind):
    if kind in ("auto", "b210"):
        try:
            ref = B210Ref(2_400_000)
            print("[REF] Using USRP B210 (bidirectional TX+RX reference over USB 3)")
            return ref
        except Exception as e:
            if kind == "b210":
                raise
            print(f"[REF] B210 unavailable ({e}); falling back to RTL-SDR")
    ref = RtlSdr(2_400_000)
    print("[REF] Using RTL-SDR (RX-only reference)")
    return ref


def bg95_rx_capture(SoapySDR, sdr, freq_hz, rate_hz, gain_db, n_reads=6):
    RX = SoapySDR.SOAPY_SDR_RX
    CS16 = SoapySDR.SOAPY_SDR_CS16
    sdr.setFrequency(RX, 0, float(freq_hz))
    sdr.setSampleRate(RX, 0, float(rate_hz))
    sdr.setGain(RX, 0, float(gain_db))
    st = sdr.setupStream(RX, CS16, [0])
    sdr.activateStream(st)
    # Use smaller read chunk for low sample rates so captures stay fast
    chunk_n = 8192 if rate_hz < 1_000_000 else 65536
    buf = np.empty(chunk_n * 2, dtype=np.int16)
    got_total = 0
    errs = 0
    chunks = []
    t0 = time.time()
    try:
        for _ in range(n_reads):
            sr = sdr.readStream(st, [buf], chunk_n, timeoutUs=500000)
            if sr.ret > 0:
                got_total += sr.ret
                chunks.append(buf[: sr.ret * 2].copy())
            else:
                errs += 1
    finally:
        dt = max(1e-6, time.time() - t0)
        sdr.deactivateStream(st)
        sdr.closeStream(st)
    if not chunks:
        return None, None, -200.0, 0.0, errs
    # Drop first read (settling transient) when we have multiple chunks and enough samples
    use = np.concatenate(chunks[1:]) if len(chunks) > 2 else np.concatenate(chunks)
    if len(use) < 8192:
        use = np.concatenate(chunks)
    if len(use) < 4096:
        return None, None, -200.0, 0.0, errs
    a = use.astype(np.float32) / 32768.0
    iq = a[0::2] + 1j * a[1::2]
    iq -= np.mean(iq)
    nfft = 2048 if len(iq) < 8192 else (4096 if len(iq) < 16384 else 8192)
    freqs, psd, nf = compute_psd(iq, rate_hz, nfft=nfft)
    return freqs, psd, nf, (got_total / dt) / 1e6, errs


def discover_off_air_signals(ref):
    print("\n=== [1] Reference Off-Air Signal Discovery ===")
    candidates = [
        ("868/869 ISM", 868_500_000, 40.0 if ref.has_tx else 35.0),
        ("935 GSM900", 935_000_000, 40.0 if ref.has_tx else 35.0),
        ("945 GSM900", 945_000_000, 40.0 if ref.has_tx else 35.0),
    ]
    found = []
    for name, f_hz, g_db in candidates:
        freqs, psd, nf = ref.capture_psd(f_hz, gain_db=g_db, n_samp=131072, nfft=8192)
        mask = np.abs(freqs) <= 800e3
        sub = np.where(mask)[0]
        k = sub[int(np.argmax(psd[sub]))]
        pk_off = float(freqs[k])
        pk_db = float(psd[k])
        snr = pk_db - nf
        print(
            f"  REF {name:12s} @ {f_hz/1e6:7.3f}M: NF={nf:6.1f} "
            f"peak={pk_off/1e3:+6.1f}kHz ({(f_hz+pk_off)/1e6:8.3f}M) SNR={snr:5.1f}dB"
        )
        if snr >= 22.0:
            found.append((name, f_hz, pk_off, snr))
    return found


def check_b210_active_rx(SoapySDR, sdr, b210, tag):
    """Bidirectional active test: B210 transmits known CW tones across bands, rates, and gains -> BG95 RX."""
    print(f"\n=== [ACTIVE B210 TX -> BG95 RX CHECK: {tag}] ===")
    failures = []
    metrics = {}

    # A. Multi-band RX sweep across full 430..2300 MHz silicon coverage (div=6, div=4, div=2)
    rx_bands = [
        ("UHF 433.92M", 433_920_000, 58.0, 55.0, 18.0),
        ("LTE B28 750M", 750_000_000, 50.0, 50.0, 25.0),
        ("ISM 868.5M", 868_500_000, 50.0, 50.0, 25.0),
        ("ISM 915.0M", 915_000_000, 50.0, 50.0, 25.0),
        ("L1 1575.42M", 1_575_420_000, 58.0, 55.0, 20.0),
        ("LTE B3 1842.5M", 1_842_500_000, 66.0, 55.0, 22.0),
        ("LTE B1 2140.0M", 2_140_000_000, 68.0, 55.0, 22.0),
    ]
    tone_off = 250e3
    for label, f_hz, b210_tx_gain, bg95_rx_gain, min_snr in rx_bands:
        b210.start_tx_tone(f_hz, offset_hz=tone_off, gain_db=b210_tx_gain)
        try:
            freqs, psd, nf, msps, errs = bg95_rx_capture(
                SoapySDR, sdr, f_hz, 1_920_000, bg95_rx_gain, n_reads=5
            )
        finally:
            b210.stop_tx()
        if freqs is None:
            failures.append(f"{tag}: B210->BG95 RX {label} failed (errs={errs})")
            continue
        bf, bp = peak_near(freqs, psd, tone_off, 45e3)
        snr = bp - nf
        metrics[label] = (bf, snr, bp, nf)
        ok = (snr >= min_snr) and (abs(bf - tone_off) <= 45e3) and (errs == 0)
        print(
            f"  [{'PASS' if ok else 'FAIL'}] B210->BG95 RX {label:14s}: "
            f"pk={bf/1e3:+6.1f}kHz P={bp:6.1f}dBFS NF={nf:6.1f} SNR={snr:5.1f}dB ({msps:.2f}MSps)"
        )
        if not ok:
            failures.append(
                f"{tag}: B210->BG95 RX {label} failed (pk={bf/1e3:+.1f}k, SNR={snr:.1f}dB < {min_snr}dB)"
            )

    # B. RX Gain Linearity Sweep @ 915 MHz (10 -> 30 -> 50 -> 70 dB)
    b210.start_tx_tone(915_000_000, offset_hz=tone_off, gain_db=46.0)
    gain_pts = []
    try:
        for g_db in [10.0, 30.0, 50.0, 70.0]:
            freqs, psd, nf, _, errs = bg95_rx_capture(
                SoapySDR, sdr, 915_000_000, 1_920_000, g_db, n_reads=4
            )
            _, bp = peak_near(freqs, psd, tone_off, 40e3) if freqs is not None else (0.0, -200.0)
            gain_pts.append((g_db, bp, bp - nf, errs))
    finally:
        b210.stop_tx()
    delta_gain = gain_pts[-1][1] - gain_pts[0][1]
    monotonic = all(gain_pts[i + 1][1] >= gain_pts[i][1] - 1.5 for i in range(len(gain_pts) - 1))
    ok_g = monotonic and (delta_gain >= 22.0) and all(p[3] == 0 for p in gain_pts)
    g_str = " -> ".join(f"{int(g)}dB:{p:.1f}" for g, p, _, _ in gain_pts)
    print(f"  [{'PASS' if ok_g else 'FAIL'}] BG95 RX Gain Sweep @915M: {g_str} dBFS (span={delta_gain:+.1f}dB)")
    if not ok_g:
        failures.append(f"{tag}: RX gain sweep failed ({g_str}, span={delta_gain:+.1f}dB)")

    # C. Full RX Sample-Rate Sweep (0.24 / 0.96 / 1.92 / 3.84 / 7.68 / 12.288 MSps) with active B210 tone
    rate_cases = [
        (240_000, 60e3, 0.20, 4),
        (960_000, 200e3, 0.85, 5),
        (1_920_000, 250e3, 1.75, 5),
        (3_840_000, 400e3, 3.40, 6),
        (7_680_000, 600e3, 6.80, 8),
        (12_288_000, 600e3, 11.2, 8),
    ]
    for r_hz, off_hz, min_msps, nr in rate_cases:
        b210.start_tx_tone(915_000_000, offset_hz=off_hz, gain_db=50.0)
        try:
            freqs, psd, nf, msps, errs = bg95_rx_capture(
                SoapySDR, sdr, 915_000_000, r_hz, 50.0, n_reads=nr
            )
        finally:
            b210.stop_tx()
        bf, bp = peak_near(freqs, psd, off_hz, 40e3) if freqs is not None else (0.0, -200.0)
        snr = bp - nf
        ok = (freqs is not None) and (msps >= min_msps) and (snr >= 25.0) and (errs == 0)
        print(
            f"  [{'PASS' if ok else 'FAIL'}] BG95 RX Rate {r_hz/1e6:6.3f}M: "
            f"{msps:5.2f}MSps err={errs} | pk={bf/1e3:+6.1f}kHz SNR={snr:5.1f}dB"
        )
        if not ok:
            failures.append(
                f"{tag}: BG95 RX rate {r_hz/1e6:.3f}M failed ({msps:.2f}MSps, SNR={snr:.1f}dB, err={errs})"
            )

    return failures, metrics


def check_bg95_rx(SoapySDR, sdr, ref_signals, tag):
    print(f"\n=== [RX BASELINE / XO CHECK: {tag}] ===")
    failures = []
    metrics = {}

    # A. Mandatory internal 96xXO landmark (1843.200 MHz -> +700.0 kHz @ 1842.5 MHz)
    freqs, psd, nf, msps, errs = bg95_rx_capture(SoapySDR, sdr, 1842_500_000, 1_920_000, 70.0)
    if freqs is None:
        failures.append(f"{tag}: 1842.5M RX capture failed (errs={errs})")
    else:
        xo_f, xo_p = peak_near(freqs, psd, 700e3, 35e3)
        xo_snr = xo_p - nf
        metrics["1842.5M_XO"] = (xo_f, xo_snr, nf)
        ok = (xo_snr >= 20.0) and (abs(xo_f - 700e3) <= 25e3) and (errs == 0)
        status = "PASS" if ok else "FAIL"
        print(
            f"  [{status}] 1842.5M 96xXO @1.92M ({msps:.2f}MSps): "
            f"pk={xo_f/1e3:+6.1f}kHz SNR={xo_snr:5.1f}dB NF={nf:6.1f}"
        )
        if not ok:
            failures.append(
                f"{tag}: 1842.5M 96xXO missing/weak (pk={xo_f/1e3:+.1f}k, SNR={xo_snr:.1f}dB)"
            )

    # B. Cross-check every strong off-air carrier seen by reference SDR
    for name, f_hz, ref_off, _ in ref_signals:
        freqs, psd, nf, msps, errs = bg95_rx_capture(SoapySDR, sdr, f_hz, 1_920_000, 60.0)
        if freqs is None:
            failures.append(f"{tag}: {name} RX failed")
            continue
        bf, bp = peak_near(freqs, psd, ref_off, 80e3)
        bsnr = bp - nf
        metrics[name] = (bf, bsnr, nf)
        ok = (bsnr >= 12.0) and (errs == 0)
        status = "PASS" if ok else "FAIL"
        print(
            f"  [{status}] {name:12s} @1.92M (REF {ref_off/1e3:+6.1f}k): "
            f"BG95 pk={bf/1e3:+6.1f}kHz SNR={bsnr:5.1f}dB NF={nf:6.1f}"
        )
        if not ok:
            failures.append(f"{tag}: {name} off-air carrier missing (SNR={bsnr:.1f}dB)")

    # C. High-rate RX check (7.68 MSps CS16 + 12.288 MSps CS8)
    for r_hz, min_msps in [(7_680_000, 7.2), (12_288_000, 11.5)]:
        freqs, psd, nf, msps, errs = bg95_rx_capture(
            SoapySDR, sdr, 1842_500_000, r_hz, 70.0, n_reads=8
        )
        xo_f, xo_p = peak_near(freqs, psd, 700e3, 40e3) if freqs is not None else (0.0, -200.0)
        xo_snr = xo_p - nf
        ok = (freqs is not None) and (msps >= min_msps) and (xo_snr >= 18.0) and (errs == 0)
        status = "PASS" if ok else "FAIL"
        print(
            f"  [{status}] High-rate RX {r_hz/1e6:6.3f}M: "
            f"{msps:5.2f}MSps err={errs} | 96xXO@{xo_f/1e3:+6.1f}k SNR={xo_snr:5.1f}dB"
        )
        if not ok:
            failures.append(
                f"{tag}: RX {r_hz/1e6:.3f}M failed ({msps:.2f}MSps, XO SNR={xo_snr:.1f}dB)"
            )

    return failures, metrics


def check_bg95_tx(SoapySDR, sdr, ref, tag, full_bands=False):
    print(f"\n=== [BG95 TX -> REF RX CHECK: {tag}] ===")
    TX = SoapySDR.SOAPY_SDR_TX
    CS16 = SoapySDR.SOAPY_SDR_CS16
    failures = []
    ref_tx_rx_gain = 18.0 if ref.has_tx else 0.0

    def run_tx_wave(freq_hz, rate_hz, iq_c64, gain_db=40.0, rx_gain_db=None):
        if rx_gain_db is None:
            rx_gain_db = ref_tx_rx_gain
        sdr.setFrequency(TX, 0, float(freq_hz))
        sdr.setSampleRate(TX, 0, float(rate_hz))
        sdr.setGain(TX, 0, float(gain_db))  # Mode A PA-OFF (safe, clean linear driver)
        st = sdr.setupStream(TX, CS16, [0], {"framed": "false"})
        sdr.activateStream(st)
        N = len(iq_c64)
        buf = np.empty(N * 2, dtype=np.int16)
        buf[0::2] = np.clip(np.round(iq_c64.real * 16384), -32767, 32767).astype(np.int16)
        buf[1::2] = np.clip(np.round(iq_c64.imag * 16384), -32767, 32767).astype(np.int16)
        stop_ev = threading.Event()
        sent = [0]
        errs = [0]
        t_start = [None]
        t_end = [None]

        def tx_worker():
            while not stop_ev.is_set():
                sr = sdr.writeStream(st, [buf], N, timeoutUs=500000)
                if sr.ret > 0:
                    now = time.time()
                    if t_start[0] is None:
                        t_start[0] = now
                    else:
                        sent[0] += sr.ret
                        t_end[0] = now
                else:
                    errs[0] += 1

        th = threading.Thread(target=tx_worker, daemon=True)
        th.start()
        try:
            time.sleep(0.25)
            freqs, psd, nf = ref.capture_psd(freq_hz, gain_db=rx_gain_db)
            time.sleep(0.20)
        finally:
            stop_ev.set()
            th.join(timeout=1.5)
            dt = max(1e-6, (t_end[0] or time.time()) - (t_start[0] or time.time()))
            sdr.deactivateStream(st)
            sdr.closeStream(st)
        return freqs, psd, nf, (sent[0] / dt) / 1e6, errs[0]

    N = 16384
    # 1. Native TX CW across 1.92 / 3.84 / 7.68 MSps @ 915 MHz
    for r_hz, off_hz, min_msps in [
        (1_920_000, 175e3, 1.85),
        (3_840_000, 400e3, 3.65),
        (7_680_000, 700e3, 6.50),
    ]:
        t = np.arange(N) / r_hz
        fq = round(off_hz * N / r_hz) * r_hz / N
        freqs, psd, nf, msps, errs = run_tx_wave(
            915_000_000, r_hz, np.exp(1j * 2 * np.pi * fq * t)
        )
        pf, pp = peak_near(freqs, psd, off_hz + 15e3, 25e3)
        _, plo = peak_near(freqs, psd, 15e3, 20e3)
        _, pimg = peak_near(freqs, psd, -off_hz + 15e3, 25e3)
        snr = pp - nf
        lo_dbc = plo - pp
        irr = pp - pimg
        ok = (
            (msps >= min_msps)
            and (snr >= 50.0)
            and (lo_dbc <= -28.0)
            and (irr >= 35.0)
            and (errs == 0)
        )
        status = "PASS" if ok else "FAIL"
        print(
            f"  [{status}] TX CW +{off_hz/1e3:.0f}k @{r_hz/1e6:.2f}M: "
            f"{msps:5.2f}MSps err={errs} | pk={pf/1e3:+6.1f}k SNR={snr:4.1f}dB "
            f"LO={lo_dbc:+5.1f}dBc IRR={irr:4.1f}dB"
        )
        if not ok:
            failures.append(
                f"{tag}: TX CW @{r_hz/1e6:.2f}M failed "
                f"({msps:.2f}MSps, SNR={snr:.1f}dB, LO={lo_dbc:.1f}, IRR={irr:.1f})"
            )

    # 1b. Multi-band TX CW verification (LB B28/ISM + MB B3/B1 UL) when B210 is reference
    if full_bands and ref.has_tx:
        t = np.arange(N) / 1_920_000
        fq = round(200e3 * N / 1_920_000) * 1_920_000 / N
        cw_200k = np.exp(1j * 2 * np.pi * fq * t)
        for label, f_hz, tx_g, rx_g, min_snr, min_irr in [
            ("B28 750M", 750_000_000, 40.0, 12.0, 42.0, 35.0),
            ("ISM 868M", 868_000_000, 40.0, 10.0, 48.0, 35.0),
            ("B3 1750M", 1_750_000_000, 40.0, 52.0, 18.0, 15.0),
            ("B3 1842.5M", 1_842_500_000, 40.0, 52.0, 18.0, 15.0),
            ("B1 1950M", 1_950_000_000, 40.0, 52.0, 18.0, 15.0),
        ]:
            freqs, psd, nf, msps, errs = run_tx_wave(
                f_hz, 1_920_000, cw_200k, gain_db=tx_g, rx_gain_db=rx_g
            )
            xo_shift = f_hz * 15.8e-6
            pf, pp = peak_near(freqs, psd, 200e3 + xo_shift, 35e3)
            _, plo = peak_near(freqs, psd, xo_shift, 30e3)
            _, pimg = peak_near(freqs, psd, -200e3 + xo_shift, 35e3)
            snr = pp - nf
            lo_dbc = plo - pp
            irr = pp - pimg
            ok = (snr >= min_snr) and (irr >= min_irr) and (errs == 0)
            print(
                f"  [{'PASS' if ok else 'FAIL'}] TX Band {label:10s} @1.92M: "
                f"pk={pf/1e3:+6.1f}k SNR={snr:4.1f}dB LO={lo_dbc:+5.1f}dBc IRR={irr:4.1f}dB"
            )
            if not ok:
                failures.append(
                    f"{tag}: TX Band {label} failed (SNR={snr:.1f}dB, IRR={irr:.1f}dB)"
                )

    # 2. Two-Tone IMD3 @ 1.92 MSps
    t = np.arange(N) / 1_920_000
    fa = round(200e3 * N / 1_920_000) * 1_920_000 / N
    fb = round(350e3 * N / 1_920_000) * 1_920_000 / N
    two = 0.5 * (np.exp(1j * 2 * np.pi * fa * t) + np.exp(1j * 2 * np.pi * fb * t))
    freqs, psd, nf, msps, errs = run_tx_wave(915_000_000, 1_920_000, two)
    _, pa = peak_near(freqs, psd, 215e3, 20e3)
    _, pb = peak_near(freqs, psd, 365e3, 20e3)
    _, pim_l = peak_near(freqs, psd, 65e3, 20e3)
    _, pim_h = peak_near(freqs, psd, 515e3, 20e3)
    imd3 = max(pim_l - pa, pim_h - pb)
    ok = (pa - nf >= 45.0) and (pb - nf >= 45.0) and (imd3 <= -32.0) and (errs == 0)
    status = "PASS" if ok else "FAIL"
    print(
        f"  [{status}] TX Two-Tone @1.92M: {msps:5.2f}MSps | "
        f"f1={pa:.1f} f2={pb:.1f} IMD3={imd3:+.1f}dBc"
    )
    if not ok:
        failures.append(f"{tag}: TX Two-Tone failed (IMD3={imd3:.1f}dBc)")

    # 3. Framed WBFM 1 kHz short-packet continuity check (N=4096 -> 32 B short tail)
    # Precompute 192,000 samples (exact 100 cycles of 1 kHz @ 1.92 MSps) to avoid GIL jitter.
    tt_fm = np.arange(192_000, dtype=np.float64) / 1_920_000.0
    wave_fm = (0.7 * np.exp(1j * 75.0 * np.sin(2.0 * np.pi * 1000.0 * tt_fm))).astype(np.complex64)
    wave_fm2 = np.concatenate([wave_fm, wave_fm])

    sdr.setFrequency(TX, 0, 915_000_000.0)
    sdr.setSampleRate(TX, 0, 1_920_000.0)
    sdr.setGain(TX, 0, 40.0)
    st_fm = sdr.setupStream(TX, SoapySDR.SOAPY_SDR_CF32, [0], {"framed": "true"})
    sdr.activateStream(st_fm)
    stop_fm = threading.Event()

    def fm_worker():
        off = 0
        chunk_n = 4096
        while not stop_fm.is_set():
            b = np.ascontiguousarray(wave_fm2[off : off + chunk_n])
            off = (off + chunk_n) % 192_000
            sdr.writeStream(st_fm, [b], chunk_n, timeoutUs=500000)

    th_fm = threading.Thread(target=fm_worker, daemon=True)
    th_fm.start()
    try:
        time.sleep(0.35)
        iq_fm = ref.capture_iq(
            914_700_000, gain_db=20.0 if ref.has_tx else 9.0, n_samp=491520
        )
    finally:
        stop_fm.set()
        th_fm.join(timeout=1.5)
        sdr.deactivateStream(st_fm)
        sdr.closeStream(st_fm)
    n_fm = np.arange(len(iq_fm), dtype=np.float64)
    bb_fm = iq_fm * np.exp(-1j * 2.0 * np.pi * 300e3 / ref.rate_hz * n_fm).astype(np.complex64)
    ch_fm = lfilter(firwin(129, 140e3 / (ref.rate_hz / 2.0)), 1.0, bb_fm)[200::10]
    inst_f = np.angle(ch_fm[1:] * np.conj(ch_fm[:-1])) * (240_000.0 / (2.0 * np.pi))
    f_ac = (inst_f - np.median(inst_f))[500:]
    glitches_fm = int(np.sum(np.abs(np.diff(f_ac)) > 20000.0))
    aud_fm = lfilter(firwin(101, 16e3 / 120_000.0), 1.0, f_ac)[200::5]
    na_fm = 1 << int(np.floor(np.log2(len(aud_fm))))
    af_fm = np.fft.rfftfreq(na_fm, 1.0 / 48_000.0)
    ap_fm = (
        np.abs(np.fft.rfft((aud_fm[:na_fm] - np.mean(aud_fm[:na_fm])) * np.hanning(na_fm))) ** 2
        + 1e-24
    )
    sinad_fm = 10.0 * np.log10(
        np.sum(ap_fm[np.abs(af_fm - 1000.0) <= 60.0])
        / (
            np.sum(
                ap_fm[(af_fm >= 50.0) & (af_fm <= 15_000.0) & (np.abs(af_fm - 1000.0) > 60.0)]
            )
            + 1e-24
        )
    )
    ok_fm = (sinad_fm >= 55.0) and (glitches_fm == 0)
    print(
        f"  [{'PASS' if ok_fm else 'FAIL'}] TX Framed WBFM 1kHz (N=4096 short-pkt): "
        f"SINAD={sinad_fm:4.1f}dB glitches={glitches_fm}"
    )
    if not ok_fm:
        failures.append(
            f"{tag}: TX Framed WBFM short-packet check failed "
            f"(SINAD={sinad_fm:.1f}dB, glitches={glitches_fm})"
        )

    # 4. TX Underrun Auto-Mute Watchdog check (feed briefly, then starve stream without closing)
    if full_bands:
        sdr.setFrequency(TX, 0, 915_000_000.0)
        sdr.setSampleRate(TX, 0, 1_920_000.0)
        sdr.setGain(TX, 0, 40.0)
        st_wd = sdr.setupStream(TX, CS16, [0], {"framed": "false"})
        sdr.activateStream(st_wd)
        try:
            t = np.arange(8192) / 1_920_000.0
            iq_w = np.exp(1j * 2 * np.pi * 175e3 * t)
            bw = np.empty(8192 * 2, dtype=np.int16)
            bw[0::2] = np.round(iq_w.real * 16384).astype(np.int16)
            bw[1::2] = np.round(iq_w.imag * 16384).astype(np.int16)
            for _ in range(4):
                sdr.writeStream(st_wd, [bw], 8192, timeoutUs=500000)
            # Stop feeding without deactivating -> 200 ms watchdog MUST mute TX + LO!
            time.sleep(0.50)
            info_wd = dict(sdr.getHardwareInfo())
            dsp_wd = int(info_wd.get("dsp_status", "0"), 16)
            wd_act = (dsp_wd >> 26) & 1
            freqs_wd, psd_wd, nf_wd = ref.capture_psd(
                915_000_000, gain_db=45.0 if ref.has_tx else 20.0
            )
            _, p_wd = peak_near(freqs_wd, psd_wd, 15e3, 30e3)
            wd_snr = p_wd - nf_wd
            ok_wd = (wd_act == 0) and (wd_snr < 12.0)
            print(
                f"  [{'PASS' if ok_wd else 'FAIL'}] TX Underrun Watchdog (500ms starve): "
                f"tx_act={wd_act} REF_915M_LO_SNR={wd_snr:.1f}dB"
            )
            if not ok_wd:
                failures.append(
                    f"{tag}: TX watchdog failed to auto-mute (tx_act={wd_act}, LO_SNR={wd_snr:.1f}dB)"
                )
        finally:
            sdr.deactivateStream(st_wd)
            sdr.closeStream(st_wd)

    # 5. Verify TX strictly OFF after teardown
    time.sleep(0.05)
    info = dict(sdr.getHardwareInfo())
    dsp_st = int(info.get("dsp_status", "0"), 16)
    tx_act = (dsp_st >> 26) & 1
    tx_pa = (dsp_st >> 28) & 1
    freqs_off, psd_off, nf_off = ref.capture_psd(
        915_000_000, gain_db=45.0 if ref.has_tx else 20.0
    )
    _, p_lo_off = peak_near(freqs_off, psd_off, 15e3, 25e3)
    off_snr = p_lo_off - nf_off
    ok_off = (tx_act == 0) and (tx_pa == 0) and (off_snr < 12.0)
    print(
        f"  [{'PASS' if ok_off else 'FAIL'}] Post-TX OFF check: "
        f"tx_act={tx_act} tx_pa={tx_pa} REF_915M_LO_SNR={off_snr:.1f}dB"
    )
    if not ok_off:
        failures.append(
            f"{tag}: Post-TX teardown leaked RF (tx_act={tx_act}, tx_pa={tx_pa}, LO_SNR={off_snr:.1f}dB)"
        )

    return failures


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--ref",
        choices=["auto", "b210", "rtlsdr"],
        default="auto",
        help="Reference SDR backend (default: auto = B210 if present, else RTL-SDR)",
    )
    ap.add_argument("--cycles", type=int, default=2, help="Number of TX->RX regression cycles")
    ap.add_argument(
        "--plugin-dir",
        default="soapy_bg95_usb/build",
        help="Optional path to locally built libbg95UsbSdrSupport.so",
    )
    args = ap.parse_args()

    SoapySDR = load_soapysdr(args.plugin_dir)
    ref = open_reference_sdr(args.ref)
    sdr = SoapySDR.Device({"driver": "bg95usb"})
    all_failures = []
    try:
        hw_info = dict(sdr.getHardwareInfo())
        print(
            f"[DUT] {sdr.getHardwareKey()} hwid={hw_info.get('hwid')} "
            f"dsp_status={hw_info.get('dsp_status')} caps={hw_info.get('caps')}"
        )

        ref_signals = discover_off_air_signals(ref)
        if not ref_signals:
            print("  [INFO] No strong off-air signals >22dB found; using B210 active tones + 96xXO landmark.")

        f0, base_metrics = check_bg95_rx(SoapySDR, sdr, ref_signals, "PRE-TX BASELINE")
        all_failures.extend(f0)

        base_active = {}
        if ref.has_tx:
            fa, base_active = check_b210_active_rx(SoapySDR, sdr, ref, "PRE-TX ACTIVE")
            all_failures.extend(fa)

        for cyc in range(1, args.cycles + 1):
            all_failures.extend(
                check_bg95_tx(SoapySDR, sdr, ref, f"CYCLE {cyc}", full_bands=(cyc == 1))
            )
            fc, m_post = check_bg95_rx(SoapySDR, sdr, ref_signals, f"POST-TX CYCLE {cyc}")
            all_failures.extend(fc)
            if "1842.5M_XO" in base_metrics and "1842.5M_XO" in m_post:
                d_snr = m_post["1842.5M_XO"][1] - base_metrics["1842.5M_XO"][1]
                if d_snr < -4.0:
                    all_failures.append(
                        f"CYCLE {cyc}: 1842.5M XO SNR degraded by {d_snr:+.1f} dB after TX!"
                    )
            if ref.has_tx:
                # Quick post-TX active B210 -> BG95 RX recovery verification at 915M & 1842.5M
                print(f"\n=== [POST-TX ACTIVE RX RECOVERY: CYCLE {cyc}] ===")
                for lbl, f_hz, tx_g, rx_g, min_snr in [
                    ("ISM 915.0M", 915_000_000, 50.0, 50.0, 25.0),
                    ("LTE B3 1842.5M", 1_842_500_000, 66.0, 55.0, 22.0),
                ]:
                    ref.start_tx_tone(f_hz, offset_hz=250e3, gain_db=tx_g)
                    try:
                        freqs, psd, nf, _, errs = bg95_rx_capture(
                            SoapySDR, sdr, f_hz, 1_920_000, rx_g, n_reads=5
                        )
                    finally:
                        ref.stop_tx()
                    bf, bp = peak_near(freqs, psd, 250e3, 45e3) if freqs is not None else (0.0, -200.0)
                    snr = bp - nf
                    d_snr = snr - base_active[lbl][1] if lbl in base_active else 0.0
                    ok = (snr >= min_snr) and (d_snr >= -5.0) and (errs == 0)
                    print(
                        f"  [{'PASS' if ok else 'FAIL'}] Post-TX B210->BG95 {lbl:14s}: "
                        f"pk={bf/1e3:+6.1f}kHz SNR={snr:5.1f}dB (delta={d_snr:+.1f}dB)"
                    )
                    if not ok:
                        all_failures.append(
                            f"CYCLE {cyc}: Post-TX active RX {lbl} failed (SNR={snr:.1f}dB, delta={d_snr:+.1f}dB)"
                        )
    finally:
        ref.close()
        del sdr

    print("\n" + "=" * 72)
    if not all_failures:
        print(f"RESULT: ALL PASS ({args.cycles} full RX <-> TX <-> RX cross-check cycles!)")
        return 0
    else:
        print(f"RESULT: FAIL ({len(all_failures)} failure(s)):")
        for f in all_failures:
            print("  -", f)
        return 1


if __name__ == "__main__":
    sys.exit(main())
