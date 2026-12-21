"""Makes a recording's audio.wav audible on any speaker: cuts the rumble below
--highpass Hz, then raises the level so the loudest peak reaches --peak dBFS
(or by a fixed --gain-db). Writes audio_enhanced.wav next to the original,
which is left unchanged.

    uv run Software/conversion/enhance_audio.py recordings/<dir>             # one recording
    uv run Software/conversion/enhance_audio.py recordings/*/ --gain-db 30   # several, fixed gain

The Nano sends the microphones' top 16 bits with no gain, so speech arrives
around -55 to -75 dBFS: far too quiet for laptop speakers.
"""
from __future__ import annotations

import argparse
import os
import wave

import numpy as np
from scipy.signal import butter, sosfiltfilt


def enhance(src: str, dst: str, highpass_hz: float, peak_dbfs: float, gain_db: float | None) -> None:
    with wave.open(src, "rb") as w:
        ch, rate, width = w.getnchannels(), w.getframerate(), w.getsampwidth()
        if width != 2:
            raise SystemExit(f"{src}: expected 16-bit samples, got {8 * width}-bit")
        x = np.frombuffer(w.readframes(w.getnframes()), "<i2").reshape(-1, ch).astype(np.float64)
    if len(x) < 64:
        raise SystemExit(f"{src}: too short to filter")

    x -= x.mean(axis=0)
    if highpass_hz > 0:
        sos = butter(4, highpass_hz, btype="highpass", fs=rate, output="sos")
        x = sosfiltfilt(sos, x, axis=0)  # zero-phase: no delay against the video

    peak = np.abs(x).max()
    if gain_db is None:
        gain_db = peak_dbfs - 20 * np.log10(max(peak, 1e-9) / 32768)
    y = x * 10 ** (gain_db / 20)
    clipped = np.mean(np.abs(y) > 32767)
    y = np.clip(np.round(y), -32768, 32767).astype("<i2")

    with wave.open(dst, "wb") as w:
        w.setnchannels(ch)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(y.tobytes())

    rms = np.sqrt(np.mean(y.astype(np.float64) ** 2))
    print(f"{dst}: +{gain_db:.1f} dB, high-pass {highpass_hz:g} Hz, now rms "
          f"{20 * np.log10(max(rms, 1e-9) / 32768):.1f} dBFS" + (f", {clipped:.3%} clipped" if clipped else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recordings", nargs="+", help="recording folders (or audio.wav files)")
    ap.add_argument("--highpass", type=float, default=80.0, help="cut below this many Hz; 0 turns it off")
    ap.add_argument("--peak", type=float, default=-1.0, help="loudest peak after the boost, in dBFS")
    ap.add_argument("--gain-db", type=float, help="fixed boost instead of --peak")
    args = ap.parse_args()
    for path in args.recordings:
        src = os.path.join(path, "audio.wav") if os.path.isdir(path) else path
        if not os.path.exists(src):
            print(f"{src}: not found, skipped")
            continue
        enhance(src, os.path.join(os.path.dirname(src), "audio_enhanced.wav"), args.highpass, args.peak, args.gain_db)


if __name__ == "__main__":
    main()
