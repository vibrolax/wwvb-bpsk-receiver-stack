# Sample I/Q Captures & Local Test Data

Verified live 4-MCU receiver logs and ADEV/MDEV tables are tracked directly in [`tools/logs/`](../logs/) (reproducible with `python3 tools/analyze_wwvb_mdev.py tools/logs/*.log`).

Place large local captures here for offline testing with the scripts in `tools/`:

- **100 kHz stereo I/Q WAV captures** (`*.wav`) — because raw wideband SDR I/Q recordings are hundreds of MB each, reference captures are hosted separately (e.g., GitHub Release assets) rather than tracked in Git. Download them into this directory and decode offline with:
  ```bash
  python3 tools/decode_wwvb_from_100khz_wav.py tools/data/<iq_file>.wav
  ```
