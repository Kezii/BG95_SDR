#!/usr/bin/env python3
"""
BG95SDR + RTL-SDR Dual-SDR Cross-Check & RX<->TX Loop Regression Suite.

Tests EVERYTHING end-to-end so neither RX nor TX can silently regress:
  1. Off-air signal discovery on RTL-SDR (finds live RF signals on the antennas).
  2. BG95SDR RX baseline cross-check against RTL-SDR off-air carriers + 1843.2 MHz
     (96x 19.2 MHz internal XO landmark at 1842.5 MHz +700 kHz) + high-rate RX
     (1.92 / 7.68 / 12.288 MSps).
  3. BG95SDR TX -> RTL-SDR RX live verification (915 MHz ISM, Mode A PA-OFF):
     - Arbitrary CW (+175 kHz), Two-Tone (+200/+350 kHz IMD3),
     - Native TX rates 1.92 / 3.84 / 7.68 MSps via SoapySDR::writeStream().
  4. Repeated RX -> TX -> RX loop (default 2 cycles) verifying:
     - RX recovers EVERY off-air carrier and 1843.2 MHz (+700 kHz) with zero loss,
     - TX stays strictly OFF after every teardown (tx_act=0, tx_pa=0, 0x8A00=0).

Usage:
  python3 tools/bg95_rx_tx_regression.py [--cycles 2] [--plugin-dir soapy_bg95_usb/build]
"""

import argparse
import ctypes
import os
import struct
import sys
import threading
import time
import numpy as np
import usb.core


def load_soapysdr(plugin_dir=None):
    if plugin_dir and os.path.isdir(plugin_dir):
        os.environ["SOAPY_SDR_ROOT"] = "/nonexistent"
        os.environ["SOAPY_SDR_PLUGIN_PATH"] = os.path.abspath(plugin_dir)
    import SoapySDR
    return SoapySDR


class RtlSdr:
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


def bg95_rx_capture(SoapySDR, sdr, freq_hz, rate_hz, gain_db, n_reads=6):
    RX = SoapySDR.SOAPY_SDR_RX
    CS16 = SoapySDR.SOAPY_SDR_CS16
    sdr.setFrequency(RX, 0, float(freq_hz))
    sdr.setSampleRate(RX, 0, float(rate_hz))
    sdr.setGain(RX, 0, float(gain_db))
    st = sdr.setupStream(RX, CS16, [0])
    sdr.activateStream(st)
    buf = np.empty(65536 * 2, dtype=np.int16)
    got_total = 0
    errs = 0
    last = None
    t0 = time.time()
    try:
        for _ in range(n_reads):
            sr = sdr.readStream(st, [buf], 65536, timeoutUs=500000)
            if sr.ret > 0:
                got_total += sr.ret
                last = buf[: sr.ret * 2].copy()
            else:
                errs += 1
    finally:
        dt = max(1e-6, time.time() - t0)
        sdr.deactivateStream(st)
        sdr.closeStream(st)
    if last is None or len(last) < 16384:
        return None, None, -200.0, 0.0, errs
    a = last.astype(np.float32) / 32768.0
    iq = a[0::2] + 1j * a[1::2]
    iq -= np.mean(iq)
    freqs, psd, nf = compute_psd(iq, rate_hz, nfft=8192)
    return freqs, psd, nf, (got_total / dt) / 1e6, errs


def peak_near(freqs, psd, target_hz, half_win_hz):
    m = np.abs(freqs - target_hz) <= half_win_hz
    idxs = np.where(m)[0]
    if len(idxs) == 0:
        return 0.0, -200.0
    k = idxs[int(np.argmax(psd[idxs]))]
    return float(freqs[k]), float(psd[k])


def discover_off_air_signals(rtl):
    print("\n=== [1] RTL-SDR Off-Air Reference Signal Discovery ===")
    candidates = [
        ("868/869 ISM", 868_500_000, 35.0),
        ("935 GSM900", 935_000_000, 35.0),
        ("945 GSM900", 945_000_000, 35.0),
    ]
    found = []
    for name, f_hz, g_db in candidates:
        freqs, psd, nf = rtl.capture_psd(f_hz, gain_db=g_db, n_samp=131072, nfft=8192)
        # Stay inside +-800 kHz so it fits cleanly inside BG95 1.92 MSps passband
        mask = np.abs(freqs) <= 800e3
        sub = np.where(mask)[0]
        k = sub[int(np.argmax(psd[sub]))]
        pk_off = float(freqs[k])
        pk_db = float(psd[k])
        snr = pk_db - nf
        print(f"  RTL {name:12s} @ {f_hz/1e6:7.3f}M: NF={nf:6.1f} peak={pk_off/1e3:+6.1f}kHz ({(f_hz+pk_off)/1e6:8.3f}M) SNR={snr:5.1f}dB")
        if snr >= 22.0:
            found.append((name, f_hz, pk_off, snr))
    return found


def check_bg95_rx(SoapySDR, sdr, ref_signals, tag):
    print(f"\n=== [RX CHECK: {tag}] ===")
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
        print(f"  [{status}] 1842.5M 96xXO @1.92M ({msps:.2f}MSps): pk={xo_f/1e3:+6.1f}kHz SNR={xo_snr:5.1f}dB NF={nf:6.1f}")
        if not ok:
            failures.append(f"{tag}: 1842.5M 96xXO missing/weak (pk={xo_f/1e3:+.1f}k, SNR={xo_snr:.1f}dB)")

    # B. Cross-check every strong off-air carrier seen by RTL-SDR
    for name, f_hz, rtl_off, rtl_snr in ref_signals:
        freqs, psd, nf, msps, errs = bg95_rx_capture(SoapySDR, sdr, f_hz, 1_920_000, 60.0)
        if freqs is None:
            failures.append(f"{tag}: {name} RX failed")
            continue
        # Allow +-80 kHz tolerance (RTL-SDR crystal + BG95 +16.4ppm XO + live GSM/ISM burst drift)
        bf, bp = peak_near(freqs, psd, rtl_off, 80e3)
        bsnr = bp - nf
        metrics[name] = (bf, bsnr, nf)
        ok = (bsnr >= 12.0) and (errs == 0)
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] {name:12s} @1.92M (RTL {rtl_off/1e3:+6.1f}k): BG95 pk={bf/1e3:+6.1f}kHz SNR={bsnr:5.1f}dB NF={nf:6.1f}")
        if not ok:
            failures.append(f"{tag}: {name} off-air carrier missing (SNR={bsnr:.1f}dB)")

    # C. High-rate RX check (7.68 MSps CS16 + 12.288 MSps CS8)
    for r_hz, min_msps in [(7_680_000, 7.2), (12_288_000, 11.5)]:
        freqs, psd, nf, msps, errs = bg95_rx_capture(SoapySDR, sdr, 1842_500_000, r_hz, 70.0, n_reads=8)
        xo_f, xo_p = peak_near(freqs, psd, 700e3, 40e3) if freqs is not None else (0.0, -200.0)
        xo_snr = xo_p - nf
        ok = (freqs is not None) and (msps >= min_msps) and (xo_snr >= 18.0) and (errs == 0)
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] High-rate RX {r_hz/1e6:6.3f}M: {msps:5.2f}MSps err={errs} | 96xXO@{xo_f/1e3:+6.1f}k SNR={xo_snr:5.1f}dB")
        if not ok:
            failures.append(f"{tag}: RX {r_hz/1e6:.3f}M failed ({msps:.2f}MSps, XO SNR={xo_snr:.1f}dB)")

    return failures, metrics


def check_bg95_tx(SoapySDR, sdr, rtl, tag):
    print(f"\n=== [TX -> RTL-SDR CHECK: {tag}] ===")
    TX = SoapySDR.SOAPY_SDR_TX
    CS16 = SoapySDR.SOAPY_SDR_CS16
    failures = []

    def run_tx_wave(label, rate_hz, iq_c64, rtl_gain_db=0.0):
        sdr.setFrequency(TX, 0, 915_000_000.0)
        sdr.setSampleRate(TX, 0, float(rate_hz))
        sdr.setGain(TX, 0, 40.0)  # Mode A PA-OFF (safe, +60 dB SNR!)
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
        def tx_worker():
            while not stop_ev.is_set():
                sr = sdr.writeStream(st, [buf], N, timeoutUs=500000)
                if sr.ret > 0:
                    if t_start[0] is None:
                        t_start[0] = time.time()
                    else:
                        sent[0] += sr.ret
                else:
                    errs[0] += 1
        th = threading.Thread(target=tx_worker, daemon=True)
        th.start()
        try:
            time.sleep(0.25)
            freqs, psd, nf = rtl.capture_psd(915_000_000, gain_db=rtl_gain_db)
            time.sleep(0.25)
        finally:
            stop_ev.set()
            th.join(timeout=1.5)
            dt = max(1e-6, time.time() - (t_start[0] or time.time()))
            sdr.deactivateStream(st)
            sdr.closeStream(st)
        return freqs, psd, nf, (sent[0] / dt) / 1e6, errs[0]

    N = 16384
    # 1. CW across 1.92 / 3.84 / 7.68 MSps (7.68M shares USB 2.0 HS bus with RTL-SDR during capture)
    for r_hz, off_hz, min_msps in [(1_920_000, 175e3, 1.85), (3_840_000, 400e3, 3.65), (7_680_000, 700e3, 6.90)]:
        t = np.arange(N) / r_hz
        fq = round(off_hz * N / r_hz) * r_hz / N
        freqs, psd, nf, msps, errs = run_tx_wave(f"CW {r_hz/1e6:.2f}M", r_hz, np.exp(1j * 2 * np.pi * fq * t))
        pf, pp = peak_near(freqs, psd, off_hz + 15e3, 20e3)
        _, plo = peak_near(freqs, psd, 15e3, 15e3)
        _, pimg = peak_near(freqs, psd, -off_hz + 15e3, 20e3)
        snr = pp - nf
        lo_dbc = plo - pp
        irr = pp - pimg
        ok = (msps >= min_msps) and (snr >= 50.0) and (lo_dbc <= -28.0) and (irr >= 35.0) and (errs == 0)
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] TX CW +{off_hz/1e3:.0f}k @{r_hz/1e6:.2f}M: {msps:5.2f}MSps err={errs} | pk={pf/1e3:+6.1f}k SNR={snr:4.1f}dB LO={lo_dbc:+5.1f}dBc IRR={irr:4.1f}dB")
        if not ok:
            failures.append(f"{tag}: TX CW @{r_hz/1e6:.2f}M failed ({msps:.2f}MSps, SNR={snr:.1f}dB, LO={lo_dbc:.1f}, IRR={irr:.1f})")

    # 2. Two-Tone IMD3 @ 1.92 MSps
    t = np.arange(N) / 1_920_000
    fa = round(200e3 * N / 1_920_000) * 1_920_000 / N
    fb = round(350e3 * N / 1_920_000) * 1_920_000 / N
    two = 0.5 * (np.exp(1j * 2 * np.pi * fa * t) + np.exp(1j * 2 * np.pi * fb * t))
    freqs, psd, nf, msps, errs = run_tx_wave("Two-Tone", 1_920_000, two)
    _, pa = peak_near(freqs, psd, 215e3, 15e3)
    _, pb = peak_near(freqs, psd, 365e3, 15e3)
    _, pim_l = peak_near(freqs, psd, 65e3, 15e3)
    _, pim_h = peak_near(freqs, psd, 515e3, 15e3)
    imd3 = max(pim_l - pa, pim_h - pb)
    ok = (pa - nf >= 45.0) and (pb - nf >= 45.0) and (imd3 <= -32.0) and (errs == 0)
    status = "PASS" if ok else "FAIL"
    print(f"  [{status}] TX Two-Tone @1.92M: {msps:5.2f}MSps | f1={pa:.1f} f2={pb:.1f} IMD3={imd3:+.1f}dBc")
    if not ok:
        failures.append(f"{tag}: TX Two-Tone failed (IMD3={imd3:.1f}dBc)")

    # 2b. Framed WBFM 1 kHz short-packet continuity check (N=4096 -> 32 B short tail, guards TRB_CTRL_CSP)
    from scipy.signal import firwin, lfilter
    sdr.setFrequency(TX, 0, 867_200_000.0)
    sdr.setSampleRate(TX, 0, 1_920_000.0)
    sdr.setGain(TX, 0, 30.0)
    st_fm = sdr.setupStream(TX, SoapySDR.SOAPY_SDR_CF32, [0], {"framed": "true"})
    sdr.activateStream(st_fm)
    stop_fm = threading.Event()
    def fm_worker():
        sidx = 0
        chunk_n = 4096
        while not stop_fm.is_set():
            tt = (np.arange(chunk_n, dtype=np.float64) + sidx) / 1_920_000.0
            sidx += chunk_n
            phi = 75.0 * np.sin(2.0 * np.pi * 1000.0 * tt)
            b = (0.7 * np.exp(1j * phi)).astype(np.complex64)
            sdr.writeStream(st_fm, [b], chunk_n, timeoutUs=500000)
    th_fm = threading.Thread(target=fm_worker, daemon=True)
    th_fm.start()
    try:
        time.sleep(0.35)
        iq_fm = rtl.capture_iq(866_900_000, gain_db=9.0, n_samp=491520)
    finally:
        stop_fm.set()
        th_fm.join(timeout=1.5)
        sdr.deactivateStream(st_fm)
        sdr.closeStream(st_fm)
    n_fm = np.arange(len(iq_fm), dtype=np.float64)
    bb_fm = iq_fm * np.exp(-1j * 2.0 * np.pi * 300e3 / rtl.rate_hz * n_fm).astype(np.complex64)
    ch_fm = lfilter(firwin(129, 140e3 / (rtl.rate_hz / 2.0)), 1.0, bb_fm)[200::10]
    inst_f = np.angle(ch_fm[1:] * np.conj(ch_fm[:-1])) * (240_000.0 / (2.0 * np.pi))
    f_ac = (inst_f - np.median(inst_f))[500:]
    glitches_fm = int(np.sum(np.abs(np.diff(f_ac)) > 20000.0))
    aud_fm = lfilter(firwin(101, 16e3 / 120_000.0), 1.0, f_ac)[200::5]
    na_fm = 1 << int(np.floor(np.log2(len(aud_fm))))
    af_fm = np.fft.rfftfreq(na_fm, 1.0 / 48_000.0)
    ap_fm = np.abs(np.fft.rfft((aud_fm[:na_fm] - np.mean(aud_fm[:na_fm])) * np.hanning(na_fm))) ** 2 + 1e-24
    sinad_fm = 10.0 * np.log10(
        np.sum(ap_fm[np.abs(af_fm - 1000.0) <= 60.0])
        / (np.sum(ap_fm[(af_fm >= 50.0) & (af_fm <= 15_000.0) & (np.abs(af_fm - 1000.0) > 60.0)]) + 1e-24)
    )
    ok_fm = (sinad_fm >= 55.0) and (glitches_fm == 0)
    print(f"  [{'PASS' if ok_fm else 'FAIL'}] TX Framed WBFM 1kHz (N=4096 short-pkt): SINAD={sinad_fm:4.1f}dB glitches={glitches_fm}")
    if not ok_fm:
        failures.append(f"{tag}: TX Framed WBFM short-packet check failed (SINAD={sinad_fm:.1f}dB, glitches={glitches_fm})")

    # 3. Verify TX strictly OFF after teardown
    time.sleep(0.05)
    info = dict(sdr.getHardwareInfo())
    dsp_st = int(info.get("dsp_status", "0"), 16)
    tx_act = (dsp_st >> 26) & 1
    tx_pa = (dsp_st >> 28) & 1
    freqs_off, psd_off, nf_off = rtl.capture_psd(915_000_000, gain_db=20.0)
    _, p_lo_off = peak_near(freqs_off, psd_off, 15e3, 20e3)
    off_snr = p_lo_off - nf_off
    ok_off = (tx_act == 0) and (tx_pa == 0) and (off_snr < 12.0)
    print(f"  [{'PASS' if ok_off else 'FAIL'}] Post-TX OFF check: tx_act={tx_act} tx_pa={tx_pa} RTL_915M_LO_SNR={off_snr:.1f}dB")
    if not ok_off:
        failures.append(f"{tag}: Post-TX teardown leaked RF (tx_act={tx_act}, tx_pa={tx_pa}, LO_SNR={off_snr:.1f}dB)")

    return failures


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cycles", type=int, default=2, help="Number of TX->RX regression cycles")
    ap.add_argument("--plugin-dir", default="soapy_bg95_usb/build", help="Path to fresh libbg95UsbSdrSupport.so")
    args = ap.parse_args()

    SoapySDR = load_soapysdr(args.plugin_dir)
    rtl = RtlSdr(2_400_000)
    sdr = SoapySDR.Device({"driver": "bg95usb"})
    all_failures = []
    try:
        ref_signals = discover_off_air_signals(rtl)
        if not ref_signals:
            print("  [WARN] No strong off-air signals >18dB found on RTL-SDR; relying on 1843.2M 96xXO landmark.")

        f0, base_metrics = check_bg95_rx(SoapySDR, sdr, ref_signals, "PRE-TX BASELINE")
        all_failures.extend(f0)

        for cyc in range(1, args.cycles + 1):
            all_failures.extend(check_bg95_tx(SoapySDR, sdr, rtl, f"CYCLE {cyc}"))
            fc, m_post = check_bg95_rx(SoapySDR, sdr, ref_signals, f"POST-TX CYCLE {cyc}")
            all_failures.extend(fc)
            # Compare 1842.5M XO SNR delta vs baseline
            if "1842.5M_XO" in base_metrics and "1842.5M_XO" in m_post:
                d_snr = m_post["1842.5M_XO"][1] - base_metrics["1842.5M_XO"][1]
                if d_snr < -4.0:
                    all_failures.append(f"CYCLE {cyc}: 1842.5M XO SNR degraded by {d_snr:+.1f} dB after TX!")
    finally:
        rtl.close()
        del sdr

    print("\n" + "=" * 68)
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
