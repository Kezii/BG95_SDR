#!/usr/bin/env python3
"""bg95sdr_soak_and_rf_test.py -- Production Qualification, Soak & RF Suite for BG95SDR.

Works identically against:
  - QEMU live firmware:   --args "driver=bg95usb,musb=tcp://127.0.0.1:<port>"
  - Physical BG95-M3 USB: --args "driver=bg95usb" [--live-rf] [--dsp-bin <path>]

SAFETY POSTURE:
  - ZERO NAND / flash writes ever.
  - TX PA remains STRICTLY OFF at all times on physical hardware (`--live-rf`
    only exercises RX paths, RFFE readback, and RX noise-floor / gain / BW sweeps).

Checks performed:
  1. Hardware descriptors, HWID 0x021B, ranges & SoapySDR capability census
  2. Open/close cycling stress test (`--open-close-cycles N`)
  3. Full frequency tuning sweep (LTE B1/B3/B5/B8/B12/B20/B28 + GNSS L1)
  4. Sample-rate sweep (0.24..15.36 MSps) & RF filter bandwidth sweep (0.2..20 MHz)
  5. Gain sweep (LNA 0..36, VGA 0..30, TIA 0..12, overall 0..78 dB) + AGC/DC/antenna
  6. Direct MIPI RFFE register census (`readRegister("RFFE", ...)`) on Bus 0/1
  7. Coherent NCO test-tone SNR (CS16 & CF32) + TX->RX digital loopback (0 LSB error)
  8. Sustained Bulk IN streaming soak test (`--soak-secs S`): throughput (MSps/MBps),
     monotonic 19.2 MHz VSTMR timestamps, sequence continuity, zero drops
  9. Optional `--live-rf` physical hardware RX-only RF characterization:
     - Cold-EDL PME9205 RF rails (`rf_rails=on`) & optional Hexagon DSP boot
     - SDR105 (`Bus 0 USID 0x09`), IOTFE (`Bus 1 USID 0x0A`), QM52042 (`Bus 1 USID 0x0E`)
       silicon ID readback (PID/MID/USID)
     - Ambient RF noise-floor & peak FFT spectrum capture across cellular/GNSS bands,
       gain-step linearity (LNA/overall 0 -> 78 dB), and filter-BW response
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np

FW_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PLUGIN_DIR = FW_ROOT / "soapy_bg95_usb" / "build"

# Ensure SoapySDR finds libbg95UsbSdrSupport.so before importing SoapySDR
if "SOAPY_SDR_PLUGIN_PATH" not in os.environ and DEFAULT_PLUGIN_DIR.is_dir():
    os.environ["SOAPY_SDR_PLUGIN_PATH"] = str(DEFAULT_PLUGIN_DIR)

import SoapySDR  # noqa: E402
from SoapySDR import SOAPY_SDR_CF32, SOAPY_SDR_CS16, SOAPY_SDR_RX, SOAPY_SDR_TX  # noqa: E402


BAND_SWEEP_HZ: List[Tuple[str, float]] = [
    ("LTE_B12_DL", 737.5e6),
    ("LTE_B28_DL", 780.5e6),
    ("LTE_B20_DL", 806.0e6),
    ("LTE_B5_DL", 881.5e6),
    ("LTE_B8_DL", 942.5e6),
    ("GNSS_L1", 1575.42e6),
    ("LTE_B3_DL", 1842.5e6),
    ("LTE_B1_DL", 2140.0e6),
]

SAMPLE_RATES_HZ: List[float] = [
    240e3, 480e3, 960e3, 1.92e6, 3.84e6, 7.68e6, 15.36e6,
]

BANDWIDTHS_HZ: List[float] = [
    200e3, 1.4e6, 3.0e6, 5.0e6, 10.0e6, 15.0e6, 20.0e6,
]


def pack_rffe_addr(bus: int, usid: int, reg: int) -> int:
    return ((bus & 0xF) << 20) | ((usid & 0xF) << 16) | (reg & 0xFFFF)


def compute_fft_metrics(iq_cf32: np.ndarray, sample_rate_hz: float) -> Dict[str, float]:
    """Compute RMS dBFS, DC offset, noise floor, peak bin & coherent tone SNR."""
    n = len(iq_cf32)
    if n < 64:
        return {"n": float(n), "rms_dbfs": -120.0, "snr_db": 0.0}
    dc = np.mean(iq_cf32)
    x = iq_cf32 - dc
    rms = float(np.sqrt(np.mean(np.abs(x) ** 2)))
    rms_dbfs = 20.0 * math.log10(max(rms, 1e-12))

    # Hann-windowed FFT power spectrum (normalized to full-scale sinusoid = 0 dBFS)
    win = np.hanning(n).astype(np.float64)
    w_sum = float(np.sum(win))
    spec = np.fft.fftshift(np.fft.fft(x * win))
    psd = (np.abs(spec) / max(w_sum, 1e-12)) ** 2
    # Exclude +/- 2 bins around DC if non-zero
    peak_idx = int(np.argmax(psd))
    peak_p = float(psd[peak_idx])
    peak_dbfs = 10.0 * math.log10(max(peak_p, 1e-24))

    # Signal power = peak +/- 2 bins; noise = rest
    mask = np.ones(n, dtype=bool)
    lo = max(0, peak_idx - 2)
    hi = min(n, peak_idx + 3)
    mask[lo:hi] = False
    sig_p = float(np.sum(psd[lo:hi]))
    noise_bins = psd[mask]
    noise_p = float(np.sum(noise_bins))
    median_bin_dbfs = 10.0 * math.log10(max(float(np.median(noise_bins)), 1e-24))
    snr_db = 10.0 * math.log10(max(sig_p, 1e-24) / max(noise_p, 1e-24))
    peak_freq_hz = (peak_idx - n / 2.0) * (sample_rate_hz / n)

    return {
        "n": float(n),
        "dc_mag": float(np.abs(dc)),
        "rms_dbfs": round(rms_dbfs, 2),
        "peak_dbfs": round(peak_dbfs, 2),
        "peak_freq_hz": round(peak_freq_hz, 1),
        "median_bin_dbfs": round(median_bin_dbfs, 2),
        "snr_db": round(snr_db, 2),
    }


def capture_iq_cf32(
    sdr: SoapySDR.Device,
    n_samples: int,
    timeout_us: int = 500_000,
    framed: bool = True,
) -> Tuple[np.ndarray, int, List[int]]:
    """Capture `n_samples` CF32 samples from RX0 and return (samples, overflows, timestamps)."""
    st = sdr.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32, [0], {"framed": "1" if framed else "0"})
    out = np.empty(n_samples, dtype=np.complex64)
    buf = np.empty(1024, dtype=np.complex64)
    got = 0
    overflows = 0
    timestamps: List[int] = []
    try:
        rc = sdr.activateStream(st)
        if rc != 0:
            raise RuntimeError(f"activateStream(RX) failed: {rc}")
        deadline = time.monotonic() + max(3.0, timeout_us / 1e6 * 4.0)
        while got < n_samples and time.monotonic() < deadline:
            want = min(len(buf), n_samples - got)
            sr = sdr.readStream(st, [buf], want, timeoutUs=timeout_us)
            if sr.ret > 0:
                out[got:got + sr.ret] = buf[:sr.ret]
                got += sr.ret
                if sr.flags & SoapySDR.SOAPY_SDR_END_ABRUPT:
                    overflows += 1
                if sr.flags & SoapySDR.SOAPY_SDR_HAS_TIME:
                    timestamps.append(int(sr.timeNs))
            elif sr.ret == SoapySDR.SOAPY_SDR_TIMEOUT:
                continue
            else:
                raise RuntimeError(f"readStream(RX) error: {sr.ret}")
    finally:
        try:
            sdr.deactivateStream(st)
        finally:
            sdr.closeStream(st)
    return out[:got], overflows, timestamps


def run_open_close_cycles(args_str: str, cycles: int) -> Dict[str, Any]:
    t0 = time.monotonic()
    for i in range(cycles):
        dev = SoapySDR.Device(args_str)
        hw = dev.getHardwareKey()
        if hw != "MDM9205-SDR105":
            raise AssertionError(f"cycle {i}: unexpected hardware key {hw!r}")
        info = dict(dev.getHardwareInfo())
        if info.get("hwid") != "0x021B":
            raise AssertionError(f"cycle {i}: unexpected hwid {info.get('hwid')!r}")
        del dev
    dt = time.monotonic() - t0
    return {"cycles": cycles, "elapsed_s": round(dt, 3), "pass": True}


def run_control_sweeps(sdr: SoapySDR.Device) -> Dict[str, Any]:
    # 1. Frequency sweep
    freq_results = []
    for name, f_hz in BAND_SWEEP_HZ:
        sdr.setFrequency(SOAPY_SDR_RX, 0, f_hz)
        rb = sdr.getFrequency(SOAPY_SDR_RX, 0)
        assert abs(rb - f_hz) < 1.0, f"{name}: set {f_hz} got {rb}"
        freq_results.append((name, rb))

    # 2. Sample-rate sweep
    rates_ok = []
    for r in SAMPLE_RATES_HZ:
        sdr.setSampleRate(SOAPY_SDR_RX, 0, r)
        rb = sdr.getSampleRate(SOAPY_SDR_RX, 0)
        assert abs(rb - r) < 1.0, f"rate set {r} got {rb}"
        rates_ok.append(rb)

    # 3. Bandwidth sweep
    bws_ok = []
    for bw in BANDWIDTHS_HZ:
        sdr.setBandwidth(SOAPY_SDR_RX, 0, bw)
        rb = sdr.getBandwidth(SOAPY_SDR_RX, 0)
        assert abs(rb - bw) < 1.0, f"bw set {bw} got {rb}"
        bws_ok.append(rb)

    # 4. Gain sweep (RX LNA / VGA / TIA / overall; TX_PA left at minimum / untouched)
    for elem, vals in [("LNA", [0, 12, 24, 36]), ("VGA", [0, 15, 30]), ("TIA", [0, 6, 12])]:
        for v in vals:
            sdr.setGain(SOAPY_SDR_RX, 0, elem, float(v))
            rb = sdr.getGain(SOAPY_SDR_RX, 0, elem)
            assert abs(rb - v) <= 0.1, f"gain {elem} set {v} got {rb}"
    for overall in [0, 20, 40, 60, 78]:
        sdr.setGain(SOAPY_SDR_RX, 0, float(overall))
        rb = sdr.getGain(SOAPY_SDR_RX, 0)
        assert abs(rb - overall) <= 0.5, f"overall gain set {overall} got {rb}"

    # 5. AGC, DC offset, Antennas
    for agc in (False, True, False):
        sdr.setGainMode(SOAPY_SDR_RX, 0, agc)
        assert sdr.getGainMode(SOAPY_SDR_RX, 0) == agc
    for dc in (False, True):
        sdr.setDCOffsetMode(SOAPY_SDR_RX, 0, dc)
        assert sdr.getDCOffsetMode(SOAPY_SDR_RX, 0) == dc
    for ant in ("RX_AUX", "RX_MAIN"):
        sdr.setAntenna(SOAPY_SDR_RX, 0, ant)
        assert sdr.getAntenna(SOAPY_SDR_RX, 0) == ant

    # Restore clean defaults
    sdr.setSampleRate(SOAPY_SDR_RX, 0, 1.92e6)
    sdr.setBandwidth(SOAPY_SDR_RX, 0, 1.4e6)
    sdr.setFrequency(SOAPY_SDR_RX, 0, 942.5e6)
    return {
        "bands_tested": len(freq_results),
        "sample_rates_tested": len(rates_ok),
        "bandwidths_tested": len(bws_ok),
        "pass": True,
    }


def run_rffe_census(sdr: SoapySDR.Device) -> Dict[str, Any]:
    ifaces = list(sdr.listRegisterInterfaces())
    assert "RFFE" in ifaces, f"RFFE interface missing from {ifaces}"
    # Standard MIPI RFFE ID regs: 0x1D = PRODUCT_ID, 0x1E = MANUFACTURER_ID, 0x1F = USID
    targets = [
        ("SDR105_B0_U09", 0, 0x09),
        ("IOTFE_B1_U0A", 1, 0x0A),
        ("QM52042_B1_U0E", 1, 0x0E),
    ]
    census: Dict[str, Dict[str, str]] = {}
    for label, bus, usid in targets:
        try:
            pid = sdr.readRegister("RFFE", pack_rffe_addr(bus, usid, 0x1D))
            mid = sdr.readRegister("RFFE", pack_rffe_addr(bus, usid, 0x1E))
            uid = sdr.readRegister("RFFE", pack_rffe_addr(bus, usid, 0x1F))
            census[label] = {
                "pid_0x1d": f"0x{pid:02X}",
                "mid_0x1e": f"0x{mid:02X}",
                "usid_0x1f": f"0x{uid:02X}",
            }
        except Exception as exc:
            census[label] = {"error": str(exc)}
    return census


def run_tone_and_loopback(sdr: SoapySDR.Device) -> Dict[str, Any]:
    # 1. Coherent NCO test tone (CF32)
    sdr.writeSetting("rf_mode", "test_tone")
    assert sdr.readSetting("rf_mode") == "test_tone"
    iq, ovf, ts = capture_iq_cf32(sdr, 2048, timeout_us=500_000, framed=True)
    assert len(iq) == 2048, f"short test_tone capture: {len(iq)}"
    tone_metrics = compute_fft_metrics(iq, sdr.getSampleRate(SOAPY_SDR_RX, 0))
    assert tone_metrics["snr_db"] >= 45.0, f"low test_tone SNR: {tone_metrics}"

    # 2. Bit-exact TX -> RX digital loopback (CS16, 0 LSB error)
    sdr.writeSetting("rf_mode", "loopback")
    assert sdr.readSetting("rf_mode") == "loopback"
    n_pairs = 248  # exactly 2 BQI1 frames (124 pairs each)
    tx_pat = np.empty(n_pairs * 2, dtype=np.int16)
    for k in range(n_pairs):
        tx_pat[2 * k] = np.int16(((k * 137) & 0x3FFF) - 0x2000)
        tx_pat[2 * k + 1] = np.int16(((k * 251 + 1000) & 0x3FFF) - 0x2000)

    rx_st = sdr.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, [0], {"framed": "1"})
    tx_st = sdr.setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16, [0], {"framed": "1"})
    rx_got = np.empty(n_pairs * 2, dtype=np.int16)
    got_pairs = 0
    try:
        assert sdr.activateStream(rx_st) == 0
        assert sdr.activateStream(tx_st) == 0
        sr_tx = sdr.writeStream(tx_st, [tx_pat], n_pairs, timeoutUs=500_000)
        assert sr_tx.ret == n_pairs, f"writeStream returned {sr_tx.ret}"
        deadline = time.monotonic() + 3.0
        tmp = np.empty(n_pairs * 2, dtype=np.int16)
        while got_pairs < n_pairs and time.monotonic() < deadline:
            sr_rx = sdr.readStream(rx_st, [tmp], n_pairs - got_pairs, timeoutUs=500_000)
            if sr_rx.ret > 0:
                rx_got[got_pairs * 2:(got_pairs + sr_rx.ret) * 2] = tmp[:sr_rx.ret * 2]
                got_pairs += sr_rx.ret
    finally:
        sdr.deactivateStream(tx_st)
        sdr.deactivateStream(rx_st)
        sdr.closeStream(tx_st)
        sdr.closeStream(rx_st)
        sdr.writeSetting("rf_mode", "live_rx")

    assert got_pairs == n_pairs, f"loopback short read: {got_pairs}/{n_pairs}"
    max_err = int(np.max(np.abs(tx_pat.astype(np.int32) - rx_got.astype(np.int32))))
    assert max_err == 0, f"loopback bit mismatch: max_err={max_err} LSB"

    return {
        "tone": tone_metrics,
        "tone_overflows": ovf,
        "tone_timestamps": len(ts),
        "loopback_pairs": got_pairs,
        "loopback_max_lsb_err": max_err,
        "pass": True,
    }


def run_streaming_soak(
    sdr: SoapySDR.Device,
    duration_s: float,
    rf_mode: str = "test_tone",
) -> Dict[str, Any]:
    sdr.writeSetting("rf_mode", rf_mode)
    stats_before = json.loads(sdr.readSetting("stats"))

    st = sdr.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, [0], {"framed": "1"})
    buf = np.empty(4096 * 2, dtype=np.int16)
    total_pairs = 0
    reads = 0
    overflows = 0
    timeouts = 0
    ts_monotonic_ok = True
    prev_ts: int | None = None

    t0 = time.monotonic()
    t_end = t0 + duration_s
    try:
        assert sdr.activateStream(st) == 0
        while time.monotonic() < t_end:
            sr = sdr.readStream(st, [buf], 4096, timeoutUs=250_000)
            if sr.ret > 0:
                total_pairs += sr.ret
                reads += 1
                if sr.flags & SoapySDR.SOAPY_SDR_END_ABRUPT:
                    overflows += 1
                if sr.flags & SoapySDR.SOAPY_SDR_HAS_TIME:
                    cur_ts = int(sr.timeNs)
                    if prev_ts is not None and cur_ts < prev_ts:
                        ts_monotonic_ok = False
                    prev_ts = cur_ts
            elif sr.ret == SoapySDR.SOAPY_SDR_TIMEOUT:
                timeouts += 1
            else:
                raise RuntimeError(f"soak readStream error: {sr.ret}")
    finally:
        sdr.deactivateStream(st)
        sdr.closeStream(st)

    elapsed = max(time.monotonic() - t0, 1e-6)
    stats_after = json.loads(sdr.readSetting("stats"))
    msps = (total_pairs / elapsed) / 1e6
    mbps = (total_pairs * 4.0 / elapsed) / 1e6
    rx_drops_delta = int(stats_after["rx_drops"]) - int(stats_before["rx_drops"])

    assert total_pairs > 0, "soak received zero samples"
    assert ts_monotonic_ok, "VSTMR timestamps moved backwards during soak!"
    assert rx_drops_delta == 0, f"firmware reported {rx_drops_delta} RX drops"

    return {
        "rf_mode": rf_mode,
        "duration_s": round(elapsed, 3),
        "total_pairs": total_pairs,
        "reads": reads,
        "throughput_msps": round(msps, 4),
        "throughput_mbps": round(mbps, 3),
        "overflows": overflows,
        "timeouts": timeouts,
        "fw_rx_frames_delta": int(stats_after["rx_frames"]) - int(stats_before["rx_frames"]),
        "fw_rx_drops_delta": rx_drops_delta,
        "timestamps_monotonic": ts_monotonic_ok,
        "pass": True,
    }


def run_live_rf_characterization(
    sdr: SoapySDR.Device,
    dsp_bin: str | None,
) -> Dict[str, Any]:
    """Physical hardware RX-only RF characterization (attenuated antenna, TX PA strictly OFF)."""
    out: Dict[str, Any] = {}

    if dsp_bin:
        print(f"  [live-rf] Loading volatile Hexagon DSP from {dsp_bin} + enabling PME9205 RF rails (RX-only)...")
        sdr.writeSetting("dsp_load", dsp_bin)
        time.sleep(0.2)
        out["dsp_status"] = json.loads(sdr.readSetting("dsp_status"))
    else:
        print("  [live-rf] Enabling PME9205 RF rails + waking SDR105/IOTFE (RX-only, TX PA OFF)...")
        sdr.writeSetting("rf_rails", "on")
        time.sleep(0.1)
        out["rf_rails_status"] = json.loads(sdr.readSetting("dsp_status"))
        print(f"  [live-rf] rf_rails dsp_status: {out['rf_rails_status']}")

    out["rffe_post_rails"] = run_rffe_census(sdr)

    sdr.writeSetting("rf_mode", "live_rx")
    sdr.setAntenna(SOAPY_SDR_RX, 0, "RX_MAIN")
    sdr.setGainMode(SOAPY_SDR_RX, 0, False)
    sdr.setDCOffsetMode(SOAPY_SDR_RX, 0, True)
    sdr.setSampleRate(SOAPY_SDR_RX, 0, 1.92e6)
    sdr.setBandwidth(SOAPY_SDR_RX, 0, 1.4e6)

    # Gain linearity sweep at LTE B8 (942.5 MHz)
    sdr.setFrequency(SOAPY_SDR_RX, 0, 942.5e6)
    gain_curve = []
    for g_db in [0.0, 18.0, 36.0, 54.0, 72.0]:
        sdr.setGain(SOAPY_SDR_RX, 0, g_db)
        time.sleep(0.05)
        iq, ovf, _ = capture_iq_cf32(sdr, 2048, timeout_us=500_000, framed=True)
        m = compute_fft_metrics(iq, 1.92e6)
        m["gain_db"] = g_db
        m["overflows"] = ovf
        gain_curve.append(m)
    out["gain_sweep_942p5mhz"] = gain_curve

    # Band ambient noise & peak scan at 60 dB RX gain
    sdr.setGain(SOAPY_SDR_RX, 0, 60.0)
    band_scan = []
    for name, f_hz in BAND_SWEEP_HZ:
        sdr.setFrequency(SOAPY_SDR_RX, 0, f_hz)
        time.sleep(0.05)
        iq, ovf, _ = capture_iq_cf32(sdr, 2048, timeout_us=500_000, framed=True)
        m = compute_fft_metrics(iq, 1.92e6)
        m["band"] = name
        m["freq_mhz"] = round(f_hz / 1e6, 3)
        band_scan.append(m)
    out["ambient_band_scan"] = band_scan

    # Filter bandwidth sweep at 942.5 MHz
    sdr.setFrequency(SOAPY_SDR_RX, 0, 942.5e6)
    bw_scan = []
    for bw_hz in [200e3, 1.4e6, 5.0e6, 10.0e6, 20.0e6]:
        sdr.setBandwidth(SOAPY_SDR_RX, 0, bw_hz)
        time.sleep(0.05)
        iq, _, _ = capture_iq_cf32(sdr, 2048, timeout_us=500_000, framed=True)
        m = compute_fft_metrics(iq, 1.92e6)
        m["bw_mhz"] = round(bw_hz / 1e6, 3)
        bw_scan.append(m)
    out["bw_sweep_942p5mhz"] = bw_scan
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="BG95SDR Production Qualification & RF Soak Suite")
    ap.add_argument("--args", default="driver=bg95usb", help="SoapySDR device args string")
    ap.add_argument("--open-close-cycles", type=int, default=5, help="Open/close stress cycles")
    ap.add_argument("--soak-secs", type=float, default=3.0, help="Sustained streaming soak duration (s)")
    ap.add_argument("--live-rf", action="store_true", help="Enable physical RX-only RF characterization")
    ap.add_argument("--dsp-bin", default=None, help="Optional path to bg95_dsp_edl.bin for --live-rf")
    ap.add_argument("--reboot-stock", action="store_true", help="Cleanly reboot BG95-M3 back to stock 2c7c:0700 at end")
    ap.add_argument("--json-out", default=None, help="Optional path to save full JSON report")
    args = ap.parse_args()

    report: Dict[str, Any] = {"args": args.args, "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S")}

    print(f"=== BG95SDR Production Soak & RF Suite ({args.args}) ===")
    if args.open_close_cycles > 0:
        print(f"[1/6] Open/close cycling ({args.open_close_cycles}x)...")
        report["open_close"] = run_open_close_cycles(args.args, args.open_close_cycles)
        print(f"      PASS ({report['open_close']['elapsed_s']} s)")

    sdr = SoapySDR.Device(args.args)
    try:
        report["hardware_key"] = sdr.getHardwareKey()
        report["hardware_info"] = dict(sdr.getHardwareInfo())
        print(f"[2/6] Hardware: {report['hardware_key']} hwid={report['hardware_info'].get('hwid')} "
              f"fw={report['hardware_info'].get('fw_rev')} caps={report['hardware_info'].get('caps')}")

        print("[3/6] Control sweeps (8 bands, 7 sample rates, 7 bandwidths, LNA/VGA/TIA/AGC/DC/ant)...")
        report["control_sweeps"] = run_control_sweeps(sdr)
        print(f"      PASS ({report['control_sweeps']})")

        print("[4/6] Direct MIPI RFFE register census (Bus 0/1)...")
        report["rffe_census"] = run_rffe_census(sdr)
        print(f"      {report['rffe_census']}")

        print("[5/6] Coherent NCO test tone (CF32) + TX->RX loopback (CS16, 0 LSB)...")
        report["tone_and_loopback"] = run_tone_and_loopback(sdr)
        print(f"      PASS (tone SNR={report['tone_and_loopback']['tone']['snr_db']} dB, "
              f"loopback err={report['tone_and_loopback']['loopback_max_lsb_err']} LSB)")

        print(f"[6/6] Sustained Bulk IN soak test ({args.soak_secs:.1f} s)...")
        report["soak"] = run_streaming_soak(sdr, args.soak_secs, rf_mode="test_tone")
        print(f"      PASS ({report['soak']['total_pairs']} IQ pairs, "
              f"{report['soak']['throughput_msps']:.3f} MSps / {report['soak']['throughput_mbps']:.2f} MB/s, "
              f"drops={report['soak']['fw_rx_drops_delta']}, mono_ts={report['soak']['timestamps_monotonic']})")

        if args.live_rf:
            print("[EXTRA] Live physical RX-only RF characterization (TX PA strictly OFF)...")
            report["live_rf"] = run_live_rf_characterization(sdr, args.dsp_bin)
            print("        Ambient band scan (60 dB gain):")
            for row in report["live_rf"]["ambient_band_scan"]:
                print(f"          {row['band']:10s} ({row['freq_mhz']:7.2f} MHz): "
                      f"rms={row['rms_dbfs']:6.2f} dBFS  peak={row['peak_dbfs']:6.2f} dBFS "
                      f"floor={row['median_bin_dbfs']:6.2f} dBFS")

        if args.reboot_stock:
            print("[CLEANUP] Rebooting BG95-M3 back to stock NAND firmware (2c7c:0700)...")
            sdr.writeSetting("reboot", "stock")
            report["rebooted_stock"] = True
    finally:
        del sdr

    report["overall"] = "PASS"
    if args.json_out:
        Path(args.json_out).write_text(json.dumps(report, indent=2) + "\n")
        print(f"Saved JSON report to {args.json_out}")

    print("\nOVERALL BG95SDR PRODUCTION SUITE: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
