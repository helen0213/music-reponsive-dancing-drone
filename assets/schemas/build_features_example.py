"""Build assets/schemas/features.example.json (deterministic, no audio)."""
import json
import math
import sys

import numpy as np
from scipy.signal import medfilt

SR, HOP = 22050, 512
STEP = max(1, int(round((SR / HOP) / 20.0)))  # same decimation as analyze._decimate
DURATION = 36.5

# --- beats: exact grids whose gaps are exact in 4 decimals -----------------
beats = []
beats += [round(0.6 + 0.6 * k, 4) for k in range(16)]  # A  verse   100 bpm: 0.6 .. 9.6
beats += [round(10.8 + 1.2 * k, 4) for k in range(7)]  # B  breakdown 50 bpm (half time): 10.8 .. 18.0
beats += [round(18.6 + 0.6 * k, 4) for k in range(21)]  # C  chorus  100 bpm: 18.6 .. 30.6
# A' outro 150 bpm: 31.2 .. 36.0. Not 160 bpm: its 4-beat slot (4 x 0.375 s) is
# exactly limits.yaml's bounce min_duration_s (1.5 s), so +-10 ms beat jitter
# flipped the outro bounces between 4- and 8-beat stretches. 4 x 0.4 = 1.6 s.
beats += [round(31.2 + 0.4 * k, 4) for k in range(13)]
beats_a = np.array(beats)
assert np.all(np.diff(beats_a) > 0), "beats must be strictly increasing"

# --- sections (label = timbre cluster; <= 3 labels like analyze.MAX_LABELS) --
sections = [
    [0.0, 10.2, "A"],
    [10.2, 18.3, "B"],
    [18.3, 30.9, "C"],
    [30.9, DURATION, "A"],
]

# --- downbeats: every 4th beat, phase 0 -----------------------------------
downbeats = beats[0::4]

# --- tempo curve exactly like analyze() ------------------------------------
bpm = 60.0 / np.diff(beats_a)
size = min(5, len(bpm) if len(bpm) % 2 == 1 else len(bpm) - 1)
if size >= 3:
    bpm = medfilt(bpm, kernel_size=size)
tempo_curve = [[round(float(t), 4), round(float(b), 2)] for t, b in zip(beats_a[1:], bpm)]

# --- onsets: every beat, plus 8th-note off-beats in the busier parts --------
onsets = set(beats)
for b0, b1 in zip(beats[:-1], beats[1:]):
    mid = 0.5 * (b0 + b1)
    if 3.9 < mid < 10.2 or 23.7 < mid < 30.9:  # verse treble part, chorus treble part
        onsets.add(round(mid, 4))
onsets.add(0.0464)  # pickup hit before the first beat
onsets = sorted(onsets)

# --- frame grid like librosa.times_like + _decimate -------------------------
n_frames = 1 + int(DURATION * SR) // HOP
frame_t = np.arange(n_frames) * HOP / SR
t = frame_t[::STEP]


def ramp(x, x0, x1, v0, v1):
    """v0 before x0, v1 after x1, linear in between."""
    if x <= x0:
        return v0
    if x >= x1:
        return v1
    return v0 + (v1 - v0) * (x - x0) / (x1 - x0)


def piecewise(x, knots):
    """knots: [(t, v), ...] linear interpolation."""
    ks = np.array(knots, dtype=float)
    return float(np.interp(x, ks[:, 0], ks[:, 1]))


# energy envelope per section (before the beat pulse)
energy_knots = [
    (0.0, 0.10), (0.5, 0.45), (3.75, 0.55), (4.05, 0.62), (10.1, 0.66),  # A verse
    (10.3, 0.30), (13.65, 0.26), (13.95, 0.15), (18.2, 0.18),  # B breakdown (quiet)
    (18.4, 0.82), (23.55, 0.86), (23.85, 0.95), (30.8, 1.00),  # C chorus (loudest)
    (31.0, 0.70), (34.0, 0.60), (DURATION, 0.15),  # A' outro fades out
]
# spectral centroid (Hz): bass-heavy ~1200-1600, treble-heavy ~2700-3300
cent_knots = [
    (0.0, 1250), (3.75, 1450), (4.05, 2850), (10.1, 3000),  # A: bass, then treble
    # B: bass, then treble pads for 4.25 s starting between beats 12.0 and 13.2,
    # so a circle gets the 4-beat slot [13.2, 18.0] (accent 15.6); same treble
    # length as before, so the track's median centroid stays put
    (10.3, 1300), (12.45, 1400), (12.75, 2700), (17.0, 2800), (17.2, 1400),
    (18.4, 1500), (23.55, 1600), (23.85, 3100), (30.8, 3300),  # C: bass, then treble
    (31.0, 1400), (DURATION, 1200),  # A': bass
]

beats_np = np.array(beats)
rms_raw, cent = [], []
for x in t:
    prev = beats_np[beats_np <= x + 1e-9]
    since = x - prev[-1] if len(prev) else 10.0
    pulse = 0.78 + 0.22 * math.exp(-since / 0.12)  # decaying hit after each beat
    rms_raw.append(piecewise(x, energy_knots) * pulse)
    wiggle = 40.0 * math.sin(2 * math.pi * x / 1.7)  # slow timbre drift
    cent.append(piecewise(x, cent_knots) + wiggle)
rms_raw = np.array(rms_raw)
rms_v = rms_raw / rms_raw.max()

features = {
    "beats": beats,
    "downbeats": downbeats,
    "tempo_curve": tempo_curve,
    "onsets": onsets,
    "rms": [[round(float(a), 4), round(float(b), 4)] for a, b in zip(t, rms_v)],
    "centroid": [[round(float(a), 4), round(float(b), 4)] for a, b in zip(t, cent)],
    "sections": sections,
}


def dump(obj, width=100):
    """Valid JSON: one key per line, list items wrapped to ~width chars."""
    lines = ["{"]
    keys = list(obj)
    for i, k in enumerate(keys):
        items = [json.dumps(v, separators=(", ", ": ")) for v in obj[k]]
        lines.append(f'  "{k}": [')
        row = "    "
        rows = []
        for it in items:
            piece = it + ", "
            if len(row) + len(piece) > width and row.strip():
                rows.append(row.rstrip())
                row = "    "
            row += piece
        rows.append(row.rstrip().rstrip(","))
        lines.extend(rows)
        lines.append("  ]" + ("," if i < len(keys) - 1 else ""))
    lines.append("}")
    return "\n".join(lines) + "\n"


out = sys.argv[1]
with open(out, "w") as f:
    f.write(dump(features))
json.load(open(out))  # sanity: valid JSON
print(f"wrote {out}: {len(beats)} beats, {len(onsets)} onsets, {len(t)} curve samples,",
      f"median centroid {np.median([c[1] for c in features['centroid']]):.1f}")
