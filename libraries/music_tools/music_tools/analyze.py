#!/usr/bin/env python3
"""Extract musical features from an audio file with Librosa and write features.json.

    python -m music_tools.analyze clip.wav -o features.json

Output (see assets/schemas/features.example.json); all times in seconds:
    beats        beat times
    downbeats    estimated downbeats: every 4th beat, with the phase (0-3) whose
                 beats have the strongest onsets (assumes 4/4; an estimate only)
    tempo_curve  [[t, bpm], ...] local tempo from successive beat intervals
                 (median-filtered over 5 beats)
    onsets       onset times
    rms          [[t, 0-1], ...] RMS energy normalized by the clip's maximum
    centroid     [[t, Hz], ...] spectral centroid
    sections     [[start, end, "A"], ...] estimated sections from sustained
                 changes in sound texture and energy; similar sections share
                 a label (up to three labels; not verse/chorus identification)
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

SR = 22050
HOP = 512
SERIES_HZ = 20.0  # sample rate of the rms / centroid curves
MAX_LABELS = 3
MIN_SECTION_S = 4.0
SECTION_WINDOW_S = 1.5  # compare this much audio on each side of a possible change
SECTION_CHANGE = 0.65  # minimum contrast in the scaled texture / energy features
SECTION_SIMILARITY = SECTION_CHANGE / 2  # whole-passage averages dilute local changes


def _decimate(times: np.ndarray, values: np.ndarray, hz: float) -> list:
    step = max(1, int(round((SR / HOP) / hz)))
    return [[round(float(t), 4), round(float(v), 4)] for t, v in zip(times[::step], values[::step])]


def _sections(y: np.ndarray, sr: float, duration: float) -> list:
    import librosa
    from scipy.cluster.hierarchy import cut_tree, fcluster, linkage  # type: ignore[import-untyped]
    from scipy.ndimage import uniform_filter1d  # type: ignore[import-untyped]
    from scipy.signal import find_peaks  # type: ignore[import-untyped]

    single = [[0.0, round(float(duration), 4), "A"]]
    if duration <= 2 * MIN_SECTION_S:
        return single

    # Separate texture from loudness: MFCC 0 largely tracks energy, so use
    # coefficients 1..12 for texture and log RMS for energy. Scale floors stop
    # tiny fluctuations in steady audio from becoming large apparent changes.
    mfcc = librosa.feature.mfcc(y=y, sr=sr, hop_length=HOP, n_mfcc=13)[1:]
    rms = librosa.feature.rms(y=y, hop_length=HOP)[0]
    if rms.max() <= 1e-6:
        return single
    texture = (mfcc - mfcc.mean(axis=1, keepdims=True)) / np.maximum(
        mfcc.std(axis=1, keepdims=True), 5.0
    )
    texture /= np.sqrt(len(texture))  # equal weight for texture and energy
    energy_db = 20.0 * np.log10(np.maximum(rms, 1e-6))
    energy = (energy_db - energy_db.mean()) / max(float(energy_db.std()), 6.0)
    features = np.vstack([texture, energy])
    n_frames = features.shape[1]
    window = max(1, int(round(SECTION_WINDOW_S * sr / HOP)))

    # Contrast between adjacent windows detects a sustained change rather
    # than requiring a fixed number of sections based on the clip's length.
    sums = np.pad(np.cumsum(features, axis=1), ((0, 0), (1, 0)))
    left = (sums[:, window:n_frames - window] - sums[:, :n_frames - 2 * window]) / window
    right = (sums[:, 2 * window:n_frames] - sums[:, window:n_frames - window]) / window
    novelty = np.zeros(n_frames)
    novelty[window:-window] = np.linalg.norm(right - left, axis=0) / np.sqrt(2.0)
    novelty = uniform_filter1d(novelty, size=max(1, int(round(0.25 * sr / HOP))))

    min_frames = int(np.ceil(MIN_SECTION_S * sr / HOP))
    last_boundary = int(np.floor((duration - MIN_SECTION_S) * sr / HOP))
    interior = novelty[min_frames:last_boundary + 1]
    if not len(interior):
        return single
    median = float(np.median(interior))
    spread = float(np.median(np.abs(interior - median)))
    candidates, _ = find_peaks(
        novelty,
        height=max(SECTION_CHANGE, median + 2 * spread),
        prominence=max(0.2, 2 * spread),
    )
    # Keep the strongest eligible changes first. Filtering real peaks before
    # enforcing spacing avoids creating a cut exactly at the four-second edge.
    kept: list[int] = []
    for frame in sorted(candidates.tolist(), key=lambda i: float(novelty[i]), reverse=True):
        if min_frames <= frame <= last_boundary and all(abs(frame - other) >= min_frames for other in kept):
            kept.append(frame)
    bounds = np.array(sorted(kept), dtype=int)
    edges = [0, *bounds.tolist(), n_frames]
    edge_t = librosa.frames_to_time(edges, sr=sr, hop_length=HOP)
    edge_t[-1] = duration

    # Repeated passages can share a label (A, B, A). A distance threshold
    # avoids inventing different labels for nearly identical passages.
    means = np.array([features[:, a:b].mean(axis=1) for a, b in zip(edges[:-1], edges[1:])]) / np.sqrt(2.0)
    if len(means) > 1:
        tree = linkage(means, "average")
        raw = fcluster(tree, t=SECTION_SIMILARITY, criterion="distance")
        if len(np.unique(raw)) > MAX_LABELS:
            raw = cut_tree(tree, n_clusters=[MAX_LABELS]).ravel()
    else:
        raw = np.array([1])
    names: dict[int, str] = {}
    out: list = []
    for (start, end), r in zip(zip(edge_t[:-1], edge_t[1:]), raw):
        names.setdefault(int(r), chr(ord("A") + len(names)))
        label = names[int(r)]
        if out and out[-1][2] == label:
            out[-1][1] = round(float(end), 4)
        else:
            out.append([round(float(start), 4), round(float(end), 4), label])
    return out


def analyze(path) -> dict:
    import librosa
    from scipy.signal import medfilt  # type: ignore[import-untyped]

    y, sr = librosa.load(str(path), sr=SR, mono=True)
    duration = len(y) / sr

    onset_env = librosa.onset.onset_strength(y=y, sr=sr, hop_length=HOP)
    tempo, beat_frames = librosa.beat.beat_track(onset_envelope=onset_env, sr=sr, hop_length=HOP)
    beats = librosa.frames_to_time(beat_frames, sr=sr, hop_length=HOP)

    # downbeats: assume 4/4, choose the phase whose beats carry the most onset energy
    if len(beats) >= 4:
        strength = onset_env[beat_frames]
        phase = int(np.argmax([strength[p::4].mean() for p in range(4)]))
        downbeats = beats[phase::4]
    else:
        downbeats = beats[:1]

    # local tempo from beat intervals
    if len(beats) >= 2:
        bpm = 60.0 / np.diff(beats)
        size = min(5, len(bpm) if len(bpm) % 2 == 1 else len(bpm) - 1)
        if size >= 3:
            bpm = medfilt(bpm, kernel_size=size)
        tempo_curve = [[round(float(t), 4), round(float(b), 2)] for t, b in zip(beats[1:], bpm)]
    else:
        tempo_curve = [[0.0, round(float(np.atleast_1d(tempo)[0]), 2)]]

    onsets = librosa.onset.onset_detect(onset_envelope=onset_env, sr=sr, hop_length=HOP, units="time")

    rms = librosa.feature.rms(y=y, hop_length=HOP)[0]
    rms = rms / (rms.max() if rms.max() > 0 else 1.0)
    rms_t = librosa.times_like(rms, sr=sr, hop_length=HOP)
    centroid = librosa.feature.spectral_centroid(y=y, sr=sr, hop_length=HOP)[0]
    cent_t = librosa.times_like(centroid, sr=sr, hop_length=HOP)

    return {
        "beats": [round(float(t), 4) for t in beats],
        "downbeats": [round(float(t), 4) for t in downbeats],
        "tempo_curve": tempo_curve,
        "onsets": [round(float(t), 4) for t in onsets],
        "rms": _decimate(rms_t, rms, SERIES_HZ),
        "centroid": _decimate(cent_t, centroid, SERIES_HZ),
        "sections": _sections(y, sr, duration),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Audio file -> features.json")
    ap.add_argument("audio", help="audio file (wav/mp3/flac...)")
    ap.add_argument("-o", "--out", default=None, help="output path (default: <audio>.features.json)")
    args = ap.parse_args(argv)
    out = Path(args.out) if args.out else Path(args.audio).with_suffix(".features.json")
    features = analyze(args.audio)
    out.write_text(json.dumps(features))
    print(
        f"wrote {out}: {len(features['beats'])} beats, {len(features['onsets'])} onsets, "
        f"{len(features['sections'])} sections",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
