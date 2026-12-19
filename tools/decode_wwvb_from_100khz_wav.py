import sys
import numpy as np
from scipy.io import wavfile
from scipy.signal import firwin, lfilter
from datetime import datetime, timedelta, timezone

WWVB_SYNC_13 = np.array(tuple(int(c) for c in "1001000111101"), dtype=np.int32)
PAR_SCRAMBLE_MASK = 0x0A
TOC_SCRAMBLE_MASK = 0x0355AAD5
DST_SCRAMBLE_MASK = 0x0D

kGen = (
    0x00B3E375,
    0x0167C6EA,
    0x02CF8DD4,
    0x012CF8DD,
    0x0259F1BA,
)


def compute_hamming_parity(toc26):
    par = 0
    for i in range(5):
        if bin(toc26 & tuple(kGen).__getitem__(i)).count("1") % 2 == 1:
            par |= 1 << i
    return par


def hamming31_decode_nist(rx_par, toc26):
    syn = rx_par ^ compute_hamming_parity(toc26)
    if syn == 0:
        return toc26, "OK (0 errors)"
    for p in range(5):
        if syn == (1 << p):
            return toc26, f"CORRECTED (parity bit P{p})"
    for b in range(26):
        col = 0
        for r in range(5):
            if (tuple(kGen).__getitem__(r) >> b) & 1:
                col |= 1 << r
        if syn == col:
            return toc26 ^ (1 << b), f"CORRECTED (TOC bit {b})"
    return toc26, f"UNCORRECTABLE (syndrome=0x{syn:02X})"


def decode_wwvb_wav(filepath, tuned_center_hz=100000.0, target_hz=60000.0):
    fs, data = wavfile.read(filepath)
    if data.ndim != 2 or data.shape.__getitem__(1) != 2:
        raise ValueError("Expected stereo (I/Q) WAV file.")

    iq = data[:, 0].astype(np.float64) + 1j * data[:, 1].astype(np.float64)
    iq /= np.max(np.abs(iq)) + 1e-12

    # 1. Frequency shift 60 kHz WWVB down to 0 Hz baseband
    f_offset = target_hz - tuned_center_hz
    t = np.arange(len(iq)) / fs
    bb = iq * np.exp(-1j * 2.0 * np.pi * f_offset * t)

    # 2. Low-pass filter (150 Hz cutoff) and decimate to 100 Hz (10 ms bins)
    decim = int(round(fs / 100.0))
    taps = firwin(numtaps=2001, cutoff=150.0, fs=fs)
    bb_filt = lfilter(taps, 1.0, bb)
    iq_100hz = bb_filt[::decim]

    # 3. Find exact sub-second boundary (0..99) using energy80 (0.20..1.00s) - 4*energy20 (0.00..0.20s)
    best_offset = 0
    best_score = -1e30
    for off in range(100):
        n_sec = (len(iq_100hz) - off) // 100
        if n_sec < 10:
            continue
        blocks = iq_100hz[off : off + n_sec * 100].reshape(n_sec, 100)
        dip20 = blocks[:, 0:20].sum(axis=1)
        box80 = blocks[:, 20:100].sum(axis=1)
        score = np.sum(np.abs(box80) ** 2) - 4.0 * np.sum(np.abs(dip20) ** 2)
        if score > best_score:
            best_score = score
            best_offset = off

    aligned = iq_100hz[best_offset:]
    n_sec = len(aligned) // 100
    blocks = aligned[: n_sec * 100].reshape(n_sec, 100)
    symbols = blocks[:, 20:100].sum(axis=1)

    # 4. Unbiased complex lag-1 autocorrelation for residual frequency offset
    sq = symbols ** 2
    delta_f = np.angle(np.sum(sq[1:] * np.conj(sq[:-1]))) / (4.0 * np.pi)

    n = np.arange(len(symbols))
    symbols_corr = symbols * np.exp(-1j * 2.0 * np.pi * delta_f * n)

    carrier_angle = 0.5 * np.angle(np.sum(symbols_corr ** 2))
    proj = symbols_corr * np.exp(-1j * carrier_angle)

    sig_power = np.mean(np.real(proj) ** 2)
    noise_power = np.mean(np.imag(proj) ** 2) + 1e-12
    snr_db = 10.0 * np.log10(sig_power / noise_power)

    raw_bits = (np.real(proj) < 0).astype(np.int32)

    print(f"File: {filepath} | Sample Rate: {fs} Hz | Tuned Center: {tuned_center_hz:.0f} Hz")
    print(f"WWVB (60 kHz) boundary: {best_offset * 10} ms | Residual freq offset: {delta_f:+.6f} Hz")

    # 5. Find 60-second frame alignment using frames with >= 11/13 sync matches
    best_sec_offset = 0
    best_polarity = 1
    best_sync_score = -1

    for sec_off in range(min(60, max(1, len(raw_bits) - 60))):
        for pol in (1, -1):
            bits = raw_bits if pol == 1 else (1 - raw_bits)
            score = 0
            for m_start in range(sec_off, len(bits) - 59, 60):
                sm = int(np.sum(bits[m_start : m_start + 13] == WWVB_SYNC_13))
                if sm >= 11:
                    score += sm
            if score > best_sync_score:
                best_sync_score = score
                best_sec_offset = sec_off
                best_polarity = pol

    bits = raw_bits if best_polarity == 1 else (1 - raw_bits)

    print(
        f"\n=== DECODED 60-SECOND WWVB FRAMES "
        f"(Aligned to second {best_sec_offset}, polarity={best_polarity}) ==="
    )

    epoch = datetime(2000, 1, 1, 0, 0, tzinfo=timezone.utc)

    for m_start in range(best_sec_offset, len(bits) - 59, 60):
        frame = bits[m_start : m_start + 60]
        sync_matches = int(np.sum(frame[0:13] == WWVB_SYNC_13))

        par_scr = 0
        for b in frame[13:18]:
            par_scr = (par_scr << 1) | int(b)
        rx_par = par_scr ^ PAR_SCRAMBLE_MASK

        toc_bits = tuple(int(frame.item(i)) for i in range(18, 47) if i not in (19, 29, 39))
        toc_scr = 0
        for b in toc_bits:
            toc_scr = (toc_scr << 1) | b
        toc_raw = (toc_scr ^ TOC_SCRAMBLE_MASK) & 0x03FFFFFF

        toc_corr, ecc_status = hamming31_decode_nist(rx_par, toc_raw)

        if sync_matches < 11 or ecc_status.startswith("UNCORRECTABLE"):
            print(
                f"Sec {m_start:3d}..{m_start+59:3d} | SNR={snr_db:+5.1f} dB | "
                f"[EXTENDED / NON-TOC FRAME (:10-:15 / :40-:45) | Sync={sync_matches:2d}/13]"
            )
            continue

        dst_bits = tuple(int(frame.item(i)) for i in (47, 48, 50, 51, 52))
        dst_scr = 0
        for b in dst_bits:
            dst_scr = (dst_scr << 1) | b
        dst_val = dst_scr ^ DST_SCRAMBLE_MASK

        dt = epoch + timedelta(minutes=int(toc_corr))

        print(
            f"Sec {m_start:3d}..{m_start+59:3d} | SNR={snr_db:+5.1f} dB | "
            f"Sync={sync_matches:2d}/13 | {dt.strftime('%Y-%m-%d %H:%MZ')} | "
            f"TOC={toc_corr} | DST=0x{dst_val:02X} | ECC: {ecc_status}"
        )


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python3 decode_wwvb_from_100khz_wav.py <iq_wav_file>")
        sys.exit(1)
    decode_wwvb_wav(sys.argv.__getitem__(1))

