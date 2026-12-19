#!/usr/bin/env python3
"""
Compute Overlapping Allan Deviation (ADEV) and Modified Allan Deviation (MDEV)
from WWVB receiver serial logs (F303, F411, F429, ESP32), saving both a
human-readable summary (.txt) and full curve table (.csv) for each log file.

Usage:
    python3 analyze_wwvb_mdev.py f303_overnight.log [f411.log ...]
"""

import argparse
import csv
import re
import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

CARRIER_HZ = 60000.0
CARRIER_LOCK_STATES = {"SYNC_LOCK", "EXT_HOLD"}

LINE_RE = re.compile(
    r"SEQ=(?P<seq>\d+)\s+"
    r"BIN=(?P<bin>\d+)\s+"
    r"SNR=(?P<snr>-?\d+(?:\.\d+)?)dB\s+"
    r"PHI=(?P<phi>-?\d+(?:\.\d+)?)deg\s+"
    r"LOCK=(?P<lock>[01])\s+"
    r"STATE=(?P<state>\S+)\s+"
    r".*?\bNCO=(?P<nco>-?\d+(?:\.\d+)?)"
)


def parse_log(filepath: Path):
    rows = []
    max_nco_decimals = 0
    with filepath.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = LINE_RE.search(line)
            if m:
                nco_str = m.group("nco")
                if "." in nco_str:
                    max_nco_decimals = max(max_nco_decimals, len(nco_str.split(".", 1)[1]))
                rows.append({
                    "seq": int(m.group("seq")),
                    "bin": int(m.group("bin")),
                    "snr": float(m.group("snr")),
                    "phi": float(m.group("phi")),
                    "lock": int(m.group("lock")),
                    "state": m.group("state"),
                    "nco": float(nco_str),
                })
    return rows, max_nco_decimals


def longest_contiguous_sync(rows, allowed_states=None):
    """Return longest contiguous 1-second segment where SEQ increments by 1."""
    if allowed_states is None:
        allowed_states = CARRIER_LOCK_STATES
    best_seg = []
    cur_seg = []

    for r in rows:
        valid = (r["state"] in allowed_states) if allowed_states else (r["lock"] == 1)
        if not valid:
            if len(cur_seg) > len(best_seg):
                best_seg = cur_seg
            cur_seg = []
            continue

        if not cur_seg or r["seq"] == cur_seg[-1]["seq"] + 1:
            cur_seg.append(r)
        else:
            if len(cur_seg) > len(best_seg):
                best_seg = cur_seg
            cur_seg = [r]

    if len(cur_seg) > len(best_seg):
        best_seg = cur_seg
    return best_seg


def bpsk_phi_rms_deg(phi_deg: np.ndarray) -> float:
    """Compute RMS carrier phase jitter (deg) modulo 180 deg for BPSK polarity ambiguity."""
    rad2 = np.deg2rad(2.0 * phi_deg)
    mean_phi_deg = 0.5 * np.rad2deg(np.arctan2(np.mean(np.sin(rad2)), np.mean(np.cos(rad2))))
    diff = ((phi_deg - mean_phi_deg + 90.0) % 180.0) - 90.0
    return float(np.sqrt(np.mean(diff ** 2)))


def adev_and_mdev(y: np.ndarray, tau0: float = 1.0):
    """
    Compute Overlapping ADEV and Modified ADEV (MDEV) from fractional frequency y[k]
    sampled at interval tau0 (NIST SP 1065 Eqs. 11 & 14).
    """
    N = len(y)
    x = np.concatenate(([0.0], np.cumsum(y) * tau0))

    max_m = N // 3
    if max_m < 1:
        return np.array([]), np.array([]), np.array([])

    m_vals = np.unique(np.geomspace(1, max_m, num=50).astype(int))
    taus = m_vals * tau0
    adev = np.zeros_like(taus, dtype=float)
    mdev = np.zeros_like(taus, dtype=float)

    for idx, m in enumerate(m_vals):
        d2 = x[2 * m:] - 2.0 * x[m:-m] + x[:-2 * m]
        adev[idx] = np.sqrt(np.mean(d2 ** 2) / (2.0 * (m * tau0) ** 2))

        csum = np.concatenate(([0.0], np.cumsum(d2)))
        inner_sum = csum[m:] - csum[:-m]
        mdev[idx] = np.sqrt(np.mean(inner_sum ** 2) / (2.0 * (m ** 4) * (tau0 ** 2)))

    return taus, adev, mdev


def main():
    parser = argparse.ArgumentParser(
        description="Compute Overlapping ADEV and MDEV from WWVB receiver serial logs."
    )
    parser.add_argument("logs", nargs="+", help="One or more receiver serial log files")
    parser.add_argument(
        "--sync-only",
        action="store_true",
        help="Restrict contiguous run to STATE=SYNC_LOCK only (exclude EXT_HOLD)",
    )
    parser.add_argument(
        "--no-plot",
        action="store_true",
        help="Skip displaying interactive matplotlib window",
    )
    args = parser.parse_args()

    allowed_states = {"SYNC_LOCK"} if args.sync_only else CARRIER_LOCK_STATES
    fig = ax_dev = ax_nco = None
    if not args.no_plot:
        fig, (ax_dev, ax_nco) = plt.subplots(2, 1, figsize=(10, 8), constrained_layout=True)

    plotted = False
    for arg in args.logs:
        path = Path(arg)
        rows, nco_decimals = parse_log(path)
        if not rows:
            print(f"[{path.name}] No valid SEQ= lines parsed.")
            continue

        total_secs = len(rows)
        sync_secs = sum(1 for r in rows if r["state"] == "SYNC_LOCK")
        ext_secs = sum(1 for r in rows if r["state"] == "EXT_HOLD")
        fade_hold_secs = sum(1 for r in rows if r["state"] == "HOLD")
        carrier_secs = sync_secs + ext_secs
        lock_secs = sum(1 for r in rows if r["lock"] == 1)

        seg = longest_contiguous_sync(rows, allowed_states=allowed_states)
        if len(seg) < 10:
            print(f"[{path.name}] Too few contiguous carrier-locked samples ({len(seg)}).")
            continue

        nco = np.array([r["nco"] for r in seg], dtype=float)
        snr = np.array([r["snr"] for r in seg], dtype=float)
        phi = np.array([r["phi"] for r in seg], dtype=float)
        bins = np.array([r["bin"] for r in seg], dtype=int)
        seq = np.array([r["seq"] for r in seg], dtype=int)
        y = nco / CARRIER_HZ

        taus, adev, mdev = adev_and_mdev(y, tau0=1.0)

        mean_nco = float(np.mean(nco))
        mean_ppm = (mean_nco / CARRIER_HZ) * 1e6
        uncomp_ms_hr = mean_ppm * 3.6  # 1 ppm = 3.6 ms/hr
        drift_ppb_hr = float(np.polyfit(np.arange(len(y)), y * 1e9, 1)[0] * 3600.0)
        residual_ms_hr = (drift_ppb_hr / 1000.0) * 3.6
        phi_rms = bpsk_phi_rms_deg(phi)
        nco_lsb_hz = 10.0 ** (-nco_decimals) if nco_decimals > 0 else 1.0
        nco_lsb_ppb = (nco_lsb_hz / CARRIER_HZ) * 1e9

        seg_mode = "SYNC_LOCK only" if args.sync_only else "SYNC_LOCK + EXT_HOLD"
        # Build summary report
        lines = [
            f"=== {path.name} ===",
            f"Total Parsed Seconds   : {total_secs} s ({total_secs/3600.0:.2f} hr)",
            f"SYNC_LOCK Coverage     : {sync_secs} s ({100.0*sync_secs/total_secs:.1f}%)",
            f"EXT_HOLD Coverage      : {ext_secs} s ({100.0*ext_secs/total_secs:.1f}%)",
            f"Signal-Fade HOLD       : {fade_hold_secs} s ({100.0*fade_hold_secs/total_secs:.1f}%)",
            f"Carrier-Locked (S+E)   : {carrier_secs} s ({100.0*carrier_secs/total_secs:.1f}%)",
            f"Total LOCK=1 Coverage  : {lock_secs} s ({100.0*lock_secs/total_secs:.1f}%)",
            f"Longest Contiguous Run : {len(seg)} s ({len(seg)/60.0:.1f} min, {seg_mode}, SEQ {seq[0]}..{seq[-1]})",
            f"BIN Range (min..max)   : {np.min(bins)} .. {np.max(bins)}",
            f"Mean NCO Offset        : {mean_nco:+.5f} Hz ({mean_ppm:+.2f} ppm -> {uncomp_ms_hr:+.1f} ms/hr uncompensated)",
            f"NCO Quantization LSB   : {nco_lsb_hz:.5g} Hz ({nco_lsb_ppb:.2f} ppb/LSB)",
            f"Linear Drift Rate      : {drift_ppb_hr:+.2f} ppb/hr ({residual_ms_hr:+.3f} ms/hr^2)",
            f"SNR (min/med/max)      : {np.min(snr):.1f} / {np.median(snr):.1f} / {np.max(snr):.1f} dB",
            f"PHI RMS Jitter (mod180): {phi_rms:.2f} deg",
            "Note: NCO is the Costas PLL integrator (Kp=0.004, Ki=1e-5 @ 100 Hz, poles ~2.6s & ~61s); tau < 30s is PLL-filtered.",
            "",
            f"{'Tau (s)':>8} | {'ADEV':>12} | {'MDEV':>12}",
            "-" * 38,
        ]
        for t_target in [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000]:
            if t_target <= taus[-1]:
                i = int(np.argmin(np.abs(taus - t_target)))
                lines.append(f"{taus[i]:8.0f} | {adev[i]:12.3e} | {mdev[i]:12.3e}")

        summary_text = "\n".join(lines) + "\n"
        print("\n" + summary_text)

        # Save summary .txt and full curve .csv
        summary_path = path.with_name(f"{path.stem}_mdev_summary.txt")
        csv_path = path.with_name(f"{path.stem}_mdev_results.csv")

        summary_path.write_text(summary_text, encoding="utf-8")
        with csv_path.open("w", newline="", encoding="utf-8") as cf:
            writer = csv.writer(cf)
            writer.writerow(["tau_s", "adev", "mdev"])
            for t, a, md in zip(taus, adev, mdev):
                writer.writerow([f"{t:.0f}", f"{a:.6e}", f"{md:.6e}"])

        print(f"Saved: {summary_path.name} and {csv_path.name}")

        if not args.no_plot:
            ax_dev.loglog(taus, mdev, "-", linewidth=2, label=f"{path.stem} MDEV")
            ax_dev.loglog(taus, adev, "--", alpha=0.65, label=f"{path.stem} ADEV")

            t_hrs = (seq - seq[0]) / 3600.0
            ax_nco.plot(t_hrs, nco, linewidth=1.2, label=f"{path.stem} NCO (Hz)")
            plotted = True

    if not args.no_plot and plotted:
        ax_dev.axvspan(1, 30, color="gray", alpha=0.10, label="Costas PLL-filtered (τ < 30 s)")
        ax_dev.set_title("WWVB Receiver Allan Deviation (ADEV) & Modified Allan Deviation (MDEV)")
        ax_dev.set_xlabel("Averaging Time τ (seconds)")
        ax_dev.set_ylabel("Fractional Frequency Stability σ_y(τ)")
        ax_dev.grid(True, which="both", alpha=0.35)
        ax_dev.legend()

        ax_nco.set_title("Tracked NCO Carrier Frequency Offset Over Time")
        ax_nco.set_xlabel("Elapsed Time (hours)")
        ax_nco.set_ylabel("NCO Offset (Hz)")
        ax_nco.grid(True, alpha=0.35)
        ax_nco.legend()

        plt.show()


if __name__ == "__main__":
    main()

