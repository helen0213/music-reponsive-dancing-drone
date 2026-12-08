#!/usr/bin/env python3
"""features.json -> schedule.json.

Plain script and importable module (no ROS). Usage:

    python generate.py features.json --limits assets/config/limits.yaml -o schedule.json
    python generate.py features.json -o schedule.vertical.json --vertical-only   # bounce / spin only

Mapping (see the constants below for the exact numbers)
-------------------------------------------------------
* beats            -> move timing, from the real beat times (see "Timing").
* RMS energy       -> amplitude, between the primitive's min and max amplitude.
* spectral centroid-> move type, read at the beat the move accents. Below the
                      track's median centroid (bass-heavy) pick the section
                      palette's first pattern, above it (treble-heavy) the second.
* sections         -> palette. Each distinct section label gets one pair of
                      patterns (PALETTES), in order of first appearance.
* vertical-only    -> ``palettes=VERTICAL_PALETTES`` (CLI ``--vertical-only``):
                      one pair, bass-heavy -> bounce, treble-heavy -> spin, for
                      every section. These are the only patterns the Duckiematrix
                      sim can score (bounce on the bottom ToF, spin on IMU yaw);
                      side_step and circle fly open loop there and drift.
* reversals        -> see "Reversals"; a ``hover`` of at least HOVER_S is put
                      between two moves that reverse direction.
* signs            -> side steps, circles and bounces alternate sign move to move
                      (bounce: up-bounce, then dip, then up-bounce ...); spins keep
                      one direction within a section and flip only when the
                      section of the accent beat differs from the previous spin's.
* dip fallback     -> a dip that fails only the altitude band (base altitude near
                      altitude_min) is retried on the same beat as an up-bounce.
                      Up after up is a reversal, so it gets a hover (or the usual
                      "no room for reversal hover"). It is a normal schedule entry,
                      not listed in ``skipped``; the sign still flips after it, so
                      the next bounce tries a dip again.
* limits.yaml      -> amplitude is scaled down until velocity, acceleration and
                      yaw-rate limits hold; below the minimum amplitude, or if the
                      motion would leave the geofence / altitude band, a longer
                      stretch is tried and finally the beat is rejected.
* altitude band    -> checked with VERTICAL_OVERSHOOT_RATIO: the vertical
                      excursion may reach 1.25 x the commanded dz (Track A's
                      measured overshoot), so base + 1.25 dz (up) and
                      base - 1.25 |dz| (dip) must stay inside altitude min / max.

Timing (slots built from the real beat times b_0 .. b_N-1)
----------------------------------------------------------
* A 1-beat move on beat k owns the slot between the half-beat points around it,
  [(b_k-1 + b_k)/2, (b_k + b_k+1)/2] (the first / last beat mirror their one gap).
* An n-beat move (n in STRETCH_BEATS, n even) starting on beat s owns the slot
  [b_s, b_s+n]; its accent is the middle beat b_s+n/2. It covers beats
  s .. s+n-1; those other than the accent are reported as ``absorbed``. Beat
  s+n is where the next move may start, so stretched moves tile back to back.
* Accent rule: every move is centred on its accent beat (``t_peak``), so
  ``t_start + duration/2 == t_peak`` holds exactly. Its half-width is the
  *shorter* side of the slot, so when the tempo drifts or the beat tracker
  jitters, the move is slightly shorter than its slot (a short still gap at
  one end) instead of overlapping a neighbour or moving the accent off the beat.
* Moves are placed greedily: the first beat not yet danced, absorbed or
  rejected gets the shortest stretch (1, 2, 4, then 8 beats) that fits;
  if none fits it is rejected with a reason.
* Because slots tile, jitter cannot make moves overlap. Any remaining overlap
  with the previous move (float rounding) of up to OVERLAP_SLACK_S is removed
  by trimming the new move symmetrically about its accent; a larger overlap
  (e.g. a 1-beat slot right after a stretched move) means that stretch does
  not fit. A move that reverses direction may be trimmed the same way by up
  to HOVER_S + OVERLAP_SLACK_S to make room for its hover.
* End of song (``song_end``): features.json has no duration field, so the clip
  ends at the last section's end time, ``sections[-1][1]`` (Track B's
  definition); without sections, at the last beat plus the median beat gap.
  An n-beat slot already ends on a real beat, and only the last beat's 1-beat
  slot reaches past it (by half a gap), so the check mostly hits the last beat
  or beats after the last section ends. A move ending up to OVERLAP_SLACK_S
  after song_end is trimmed symmetrically to end exactly on it; a longer
  overrun means that stretch does not fit ("past end of song"). Longer
  stretches end even later, so the beat ends up rejected with that reason.

Reversals
---------
The direction of motion just after a move starts and just before it ends is
sampled from its ``Motion`` (``sample``). A hover is needed when the previous
move's final xyz direction is roughly opposite (cosine < REVERSAL_DOT) to the
next move's initial direction, or when both turn in yaw and the yaw direction
flips (spin cw then ccw). Out-and-back moves end moving back: a +y side step
ends moving -y, so a following -y side step flows on, while a following +y side
step (or any move starting along +y) reverses. Bounces alternate up / dip: an
up-bounce ends moving down and the following dip starts down (and vice versa),
so consecutive bounces flow. Spins keep one direction within a section, so
only a spin pair across a section change can flip yaw and get a hover.

Output: ``generate_schedule`` returns (schedule, skipped). Schedule entries are
{"t_start", "t_peak", "primitive", "params", "duration"} (seconds; amplitudes
in metres, spin in degrees). Every beat that is not a move's ``t_peak`` appears
once in ``skipped`` as {"t", "primitive", "reason", "kind"} with kind
"absorbed" (covered by a stretched move) or "rejected" (no move fits; never
silently dropped). Takeoff and landing are not in the schedule; the player
handles them.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

try:
    import drone_primitives  # noqa: F401  (installed / on PYTHONPATH)
except ImportError:  # running from a source checkout
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "drone_primitives"))

from drone_primitives.primitives import AMPLITUDE_PARAM, AMPLITUDE_RANGE, build_motion
from drone_primitives.trajectory import Limits

# --------------------------------------------------------------------------- #
# Tunables
# --------------------------------------------------------------------------- #
PALETTES: List[Tuple[str, str]] = [  # (bass-heavy pick, treble-heavy pick) per section
    ("bounce", "side_step"),
    ("bounce", "circle"),
    ("side_step", "spin"),
    ("circle", "spin"),
]
# Vertical-only mode: bounce for bass-heavy beats (a short vertical punch, like a
# kick), spin for treble-heavy beats (a sustained turn, like bright pads / melody),
# the same bass / treble roles bounce and spin have in PALETTES. One pair, so
# every section uses it (spin direction still flips at section changes).
VERTICAL_PALETTES: List[Tuple[str, str]] = [("bounce", "spin")]
# The altitude band is checked as if the vertical excursion were this many times
# the commanded one. Track A (results/primitives/duckiematrix/parameter_sheet.md,
# notes.md): ascend / descend / bounce overshoot by ~15 %, the pass limit is amp
# ratio 1.25, and 3 of 20 runs exceeded it. Horizontal and yaw are not scaled.
VERTICAL_OVERSHOOT_RATIO = 1.25
STRETCH_BEATS = (1, 2, 4, 8)  # allowed move lengths in beats (1, then even numbers)
HOVER_S = 0.15  # minimum hover between moves that reverse direction
OVERLAP_SLACK_S = 0.025  # overlap with the previous move that is trimmed away instead of rejected
DEFAULT_MIN_DURATION_S = 0.5  # used if limits.yaml has no entry for a primitive
AMPLITUDE_SAFETY = 0.98  # scale-to-fit margin under the limits
REVERSAL_DOT = -0.5  # end/start directions with cosine below this count as a reversal
DIRECTION_SAMPLE_FRAC = 0.02  # fraction of a move sampled to get its start / end direction
QUEUE_MARGIN_S = 0.10  # Two 20 Hz ticks: finish current motion and dispatch the next.
TOL = 1e-6


# --------------------------------------------------------------------------- #
# Helpers
# --------------------------------------------------------------------------- #
def _curve(points, default: float):
    """Callable t -> value from a [[t, v], ...] list (linear interpolation)."""
    if not points:
        return lambda t: default
    arr = np.asarray(points, dtype=float)
    return lambda t: float(np.interp(t, arr[:, 0], arr[:, 1]))


def _section_index(sections, t: float, labels: Dict[str, int]) -> int:
    for start, end, label in sections:
        if start <= t < end:
            return labels[label]
    return labels[sections[-1][2]] if sections else 0


def _section_occurrence(sections, t: float) -> int:
    """Index of the section (occurrence, not label) containing t; outside every
    section the last one, as in ``_section_index``."""
    for i, (start, end, _) in enumerate(sections):
        if start <= t < end:
            return i
    return len(sections) - 1 if sections else 0


def _amplitude(prim: str, rms: float) -> float:
    lo, hi = AMPLITUDE_RANGE[prim]
    return lo + float(np.clip(rms, 0.0, 1.0)) * (hi - lo)


def _make_params(prim: str, amplitude: float, sign: float) -> dict:
    key = AMPLITUDE_PARAM[prim]
    if prim == "circle":
        return {"radius": round(amplitude, 4), "direction": int(sign)}
    if prim == "spin":
        return {"angle_deg": round(sign * amplitude, 2)}
    return {key: round(sign * amplitude, 4)}


def _min_duration(limits: Limits, prim: str) -> float:
    return limits.min_duration.get(prim, DEFAULT_MIN_DURATION_S)


def _hits_envelope(peaks, base_altitude: float, limits: Limits) -> Optional[str]:
    """Reason string if a motion's swept extent leaves the geofence / altitude band.

    Vertical offsets are scaled by VERTICAL_OVERSHOOT_RATIO (offsets are relative
    to the start, so offset_min <= 0 <= offset_max and the dip side grows too)."""
    lo, hi = peaks.offset_min, peaks.offset_max
    if hi[0] > limits.geofence_half_x + TOL or lo[0] < -limits.geofence_half_x - TOL:
        return "geofence x"
    if hi[1] > limits.geofence_half_y + TOL or lo[1] < -limits.geofence_half_y - TOL:
        return "geofence y"
    z_hi, z_lo = VERTICAL_OVERSHOOT_RATIO * hi[2], VERTICAL_OVERSHOOT_RATIO * lo[2]
    if base_altitude + z_hi > limits.altitude_max + TOL or base_altitude + z_lo < limits.altitude_min - TOL:
        return "altitude"
    return None


def _limit_factor(peaks, limits: Limits) -> float:
    """Amplitude divisor needed to satisfy the limits (velocity, acceleration and
    yaw rate all scale linearly with amplitude). <= 1 means already fine."""
    return max(
        peaks.velocity / limits.max_velocity,
        peaks.acceleration / limits.max_accel,
        peaks.yaw_rate_dps / limits.max_yaw_rate,
    )


def _unit_or_zero(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros(3)


def motion_directions(motion) -> Tuple[Tuple[np.ndarray, float], Tuple[np.ndarray, float]]:
    """((start xyz unit vector, start yaw sign), (end xyz unit vector, end yaw sign)).

    Sampled from the motion's public ``sample`` just after the start and just
    before the end (min-jerk moves are at rest exactly at both ends). A zero
    vector / 0.0 means no xyz / yaw motion there."""
    dt = DIRECTION_SAMPLE_FRAC * motion.duration
    p0, y0 = motion.sample(0.0)
    p1, y1 = motion.sample(dt)
    p2, y2 = motion.sample(motion.duration - dt)
    p3, y3 = motion.sample(motion.duration)

    def yaw_sign(d: float) -> float:
        return float(np.sign(d)) if abs(d) > 1e-12 else 0.0

    return (_unit_or_zero(p1 - p0), yaw_sign(y1 - y0)), (_unit_or_zero(p3 - p2), yaw_sign(y3 - y2))


def is_reversal(prev_motion, next_motion) -> bool:
    """True if ``next_motion`` starts roughly opposite to the way ``prev_motion`` ended
    (xyz cosine < REVERSAL_DOT), or flips the yaw direction (spin cw -> ccw)."""
    (_, _), (end_xyz, end_yaw) = motion_directions(prev_motion)
    (start_xyz, start_yaw), (_, _) = motion_directions(next_motion)
    if np.any(end_xyz) and np.any(start_xyz) and float(np.dot(end_xyz, start_xyz)) < REVERSAL_DOT:
        return True
    return end_yaw * start_yaw < 0


# --------------------------------------------------------------------------- #
# Validation (independent of how the schedule was produced)
# --------------------------------------------------------------------------- #
def validate_schedule(
    schedule: List[dict],
    limits: Limits,
    base_altitude: Optional[float] = None,
    song_end: Optional[float] = None,
    leads=None,
) -> List[str]:
    """Return a list of human-readable violations (empty = valid).

    With ``song_end`` (seconds, see ``song_end_of``) an entry ending after it is
    flagged as "past end of song"; None skips that check."""
    if base_altitude is None:
        base_altitude = 0.5 * (limits.altitude_min + limits.altitude_max)
    problems: List[str] = []
    queue_end = -np.inf
    prev_end = -np.inf
    for i, m in enumerate(schedule):
        name, dur = m["primitive"], float(m["duration"])
        where = f"#{i} {name}@{m['t_start']}"
        if m["t_start"] < -TOL:
            problems.append(f"{where}: starts before t=0")
        if m["t_start"] < prev_end - 1e-3:
            problems.append(f"{where}: overlaps the previous move")
        send = m["t_start"] - (leads or {}).get(name, 0.0)
        if send < queue_end - 0.00015:
            problems.append(f"{where}: compensated command queues for {queue_end - send:.3f}s")
        queue_end = max(send, queue_end) + dur + (QUEUE_MARGIN_S if leads is not None else 0.0)
        prev_end = m["t_start"] + dur
        if song_end is not None and prev_end > song_end + 1e-3:
            problems.append(f"{where}: past end of song (ends {prev_end:.3f}s, song ends {song_end:.3f}s)")
        if name != "hover" and dur < _min_duration(limits, name) - 1e-3:
            problems.append(f"{where}: duration {dur:.3f}s below min {_min_duration(limits, name):.3f}s")
        try:
            motion = build_motion(name, m.get("params"), dur)
        except (KeyError, ValueError) as exc:
            problems.append(f"{where}: {exc}")
            continue
        pk = motion.peaks()
        if pk.velocity > limits.max_velocity * 1.01:
            problems.append(f"{where}: velocity {pk.velocity:.2f} > {limits.max_velocity}")
        if pk.acceleration > limits.max_accel * 1.01:
            problems.append(f"{where}: acceleration {pk.acceleration:.2f} > {limits.max_accel}")
        if pk.yaw_rate_dps > limits.max_yaw_rate * 1.01:
            problems.append(f"{where}: yaw rate {pk.yaw_rate_dps:.0f} > {limits.max_yaw_rate}")
        why = _hits_envelope(pk, base_altitude, limits)
        if why:
            problems.append(f"{where}: {why}")
    return problems


# --------------------------------------------------------------------------- #
# Generation
# --------------------------------------------------------------------------- #
def song_end_of(features: dict) -> Optional[float]:
    """End of the clip in seconds: the last section's end time (Track B: clip
    length = ``sections[-1][1]``); without sections, the last beat plus the
    median gap between beats (0 if there is no positive gap). None without
    beats or sections."""
    sections = features.get("sections") or []
    if sections:
        return float(sections[-1][1])
    beats = np.asarray(features.get("beats") or [], dtype=float)
    if len(beats) == 0:
        return None
    gaps = np.diff(beats)
    gaps = gaps[gaps > TOL]
    return float(beats[-1] + (np.median(gaps) if len(gaps) else 0.0))


def _slot_points(beats: np.ndarray) -> np.ndarray:
    """Half-beat points m_0 .. m_N: m_k sits between beat k-1 and beat k; the
    first / last mirror the first / last gap. A 1-beat move on beat k owns
    [m_k, m_k+1]."""
    gaps = np.diff(beats)
    mids = 0.5 * (beats[:-1] + beats[1:])
    return np.concatenate([[beats[0] - gaps[0] / 2.0], mids, [beats[-1] + gaps[-1] / 2.0]])


def generate_schedule(
    features: dict,
    limits: Limits,
    base_altitude: Optional[float] = None,
    palettes: Optional[Sequence[Tuple[str, str]]] = None,
    leads=None,
) -> Tuple[List[dict], List[dict]]:
    """Returns (schedule, skipped).

    ``palettes``: (bass-heavy pick, treble-heavy pick) pairs, one per section
    label in order of first appearance (cycled); None = PALETTES (the full
    palette), VERTICAL_PALETTES = bounce / spin only.

    ``skipped`` lists every beat that is not a move's ``t_peak``, each with a
    ``reason`` and ``kind``: "absorbed" (covered by a stretched move) or
    "rejected" (no move fits there)."""
    if base_altitude is None:
        base_altitude = 0.5 * (limits.altitude_min + limits.altitude_max)
    pals = list(PALETTES if palettes is None else palettes)
    if not pals or any(len(p) != 2 or set(p) - set(AMPLITUDE_RANGE) for p in pals):
        raise ValueError(f"palettes must be non-empty (bass, treble) pairs of {sorted(AMPLITUDE_RANGE)}: {pals}")
    beats = np.asarray(features.get("beats", []), dtype=float)
    if len(beats) < 2:
        return [], []
    n_total = len(beats)
    mids = _slot_points(beats)
    song_end = song_end_of(features)
    rms_at = _curve(features.get("rms"), 0.5)
    cent = features.get("centroid") or []
    cent_median = float(np.median([c[1] for c in cent])) if cent else 0.0
    cent_at = _curve(cent, cent_median)
    sections = features.get("sections") or []
    labels: Dict[str, int] = {}
    for _, _, lab in sections:
        labels.setdefault(lab, len(labels))

    def pick(t: float) -> str:
        pal = pals[_section_index(sections, t, labels) % len(pals)]
        return pal[1] if cent_at(t) > cent_median else pal[0]

    schedule: List[dict] = []
    skipped: List[dict] = []
    queue_margin = QUEUE_MARGIN_S if leads is not None else 0.0
    leads = leads or {}
    queue_end = -np.inf
    prev_end = 0.0
    prev_motion = None
    flip: Dict[str, float] = {"side_step": 1.0, "circle": 1.0, "spin": 1.0, "bounce": 1.0}
    last_spin_section: Optional[int] = None  # section of the last placed spin

    def sign_for(prim: str, b: float) -> float:
        """Sign of the next ``prim`` accented at b: alternating patterns use
        ``flip``; a spin flips only when its section differs from the last spin's."""
        if prim == "spin" and last_spin_section is not None and _section_occurrence(sections, b) != last_spin_section:
            return -flip["spin"]
        return flip[prim]

    def skip(t, prim, why, kind):
        skipped.append({"t": round(float(t), 4), "primitive": prim, "reason": why, "kind": kind})

    def try_candidate(prim: str, n_beats: int, k: int, lo: float, hi: float):
        """(move, None) if ``prim`` fits accented on beat k inside slot [lo, hi],
        else (None, reason).

        Dip fallback: a dip (bounce, sign < 0) that fails only the altitude band
        is retried on the same beat and slot as an up-bounce, through every
        normal check (scale-down, envelope, min duration, reversal hover)."""
        sign = sign_for(prim, float(beats[k]))
        move, why = fit_candidate(prim, n_beats, k, lo, hi, sign)
        if prim == "bounce" and sign < 0 and why == "altitude":
            move, up_why = fit_candidate(prim, n_beats, k, lo, hi, -sign)
            if move is None:
                why = f"{up_why} (as up-bounce; dip: altitude)"
        return move, why

    def fit_candidate(prim: str, n_beats: int, k: int, lo: float, hi: float, sign: float):
        """``try_candidate`` for one fixed sign."""
        b = float(beats[k])
        min_dur = _min_duration(limits, prim)
        amp_lo, _ = AMPLITUDE_RANGE[prim]
        if lo < -TOL:  # tolerance: 0.9 - 0.3 != 0.6 in floating point
            return None, "would start before t=0"
        lo = max(lo, 0.0)
        # spacing: trim up to the slack (plus a hover on a reversal), never overlap
        amp = _amplitude(prim, rms_at(b))
        # direction depends on the params' signs only, not on duration or size
        probe = build_motion(prim, _make_params(prim, amp, sign), 1.0)
        reversal = prev_motion is not None and is_reversal(prev_motion, probe)
        if prev_end - lo > OVERLAP_SLACK_S:
            return None, "overlaps previous move"
        half_plain = min(b - max(lo, prev_end), hi - b)  # without a reversal hover
        earliest = max(prev_end, queue_end + leads.get(prim, 0.0))
        if reversal:
            hover_start = max(prev_end, queue_end + leads.get("hover", 0.0))
            earliest = hover_start + HOVER_S + max(0.0, queue_margin + leads.get(prim, 0.0) - leads.get("hover", 0.0))
        lo = max(lo, earliest)
        half = min(b - lo, hi - b)
        # end of song: a small overrun (<= slack) is trimmed, a larger one does not fit
        if b + half > song_end + OVERLAP_SLACK_S + TOL:
            return None, (
                f"past end of song: {n_beats}-beat move would end at {b + half:.3f}s, song ends at {song_end:.3f}s"
            )
        if b + half > song_end:
            half = song_end - b
            half_plain = min(half_plain, half)
        dur = 2.0 * half
        if dur <= TOL or dur < min_dur - TOL:  # zero = duplicate beat
            if reversal and 2.0 * half_plain >= min_dur - TOL and half_plain > TOL:
                return None, f"no room for reversal hover ({max(dur, 0.0):.3f}s left over {n_beats} beat(s), min {min_dur}s)"
            return None, f"too short: {max(dur, 0.0):.3f}s over {n_beats} beat(s) (min {min_dur}s)"
        motion = build_motion(prim, _make_params(prim, amp, sign), dur)
        pk = motion.peaks()
        factor = _limit_factor(pk, limits)
        if factor > AMPLITUDE_SAFETY:
            amp = amp * AMPLITUDE_SAFETY / factor
            if amp < amp_lo:
                return None, f"limits require amplitude {amp:.3f} below minimum {amp_lo} (even over {n_beats} beats)"
            motion = build_motion(prim, _make_params(prim, amp, sign), dur)
            pk = motion.peaks()
        envelope = _hits_envelope(pk, base_altitude, limits)
        if envelope:
            return None, envelope
        return (b - half, dur, amp, sign, motion, reversal), None

    i = 0
    while i < n_total:
        own_prim = pick(float(beats[i]))
        why_not, why_prim, chosen = None, own_prim, None
        for n_beats in STRETCH_BEATS:
            if n_beats == 1:
                k, lo, hi, covered = i, float(mids[i]), float(mids[i + 1]), [i]
            else:
                if i + n_beats > n_total - 1:  # the slot must end on a real beat
                    if why_not is None:
                        why_not = f"too few beats left for a {n_beats}-beat stretch"
                    continue
                k = i + n_beats // 2
                lo, hi, covered = float(beats[i]), float(beats[i + n_beats]), list(range(i, i + n_beats))
            prim = pick(float(beats[k]))
            move, why = try_candidate(prim, n_beats, k, lo, hi)
            if move is not None:
                chosen = (prim, n_beats, k, covered, move)
                break
            why_not, why_prim = why, prim
        if chosen is None:
            if why_prim != own_prim:
                why_not = f"{why_not} (as {why_prim})"
            skip(beats[i], own_prim, why_not, "rejected")
            i += 1
            continue

        prim, n_beats, k, covered, (t_start, dur, amp, sign, motion, reversal) = chosen
        if reversal and t_start - prev_end > TOL:
            hover_start = max(prev_end, queue_end + leads.get("hover", 0.0))
            hov = t_start - hover_start - max(0.0, queue_margin + leads.get(prim, 0.0) - leads.get("hover", 0.0))
            schedule.append(
                {
                    "t_start": round(hover_start, 4),
                    "t_peak": round(hover_start + hov / 2.0, 4),
                    "primitive": "hover",
                    "params": {},
                    "duration": round(hov, 4),
                }
            )
        schedule.append(
            {
                "t_start": round(t_start, 4),
                "t_peak": round(float(beats[k]), 4),
                "primitive": prim,
                "params": _make_params(prim, amp, sign),
                "duration": round(dur, 4),
            }
        )
        for j in covered:
            if j != k:
                skip(beats[j], prim, f"covered by {n_beats}-beat {prim} at {round(float(beats[k]), 4)}s", "absorbed")
        if prim == "spin":  # same direction for the rest of this section
            flip[prim] = sign
            last_spin_section = _section_occurrence(sections, float(beats[k]))
        else:  # side_step, circle, bounce alternate move to move
            flip[prim] = -sign
        queue_end = t_start + dur - leads.get(prim, 0.0) + queue_margin
        prev_end = t_start + dur
        prev_motion = motion
        i = covered[-1] + 1

    skipped.sort(key=lambda r: r["t"])
    return schedule, skipped


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def _default_limits_path() -> Path:
    return Path(__file__).resolve().parents[3] / "assets" / "config" / "limits.yaml"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Generate schedule.json from features.json")
    ap.add_argument("features", help="features.json written by music_tools.analyze")
    ap.add_argument("--limits", default=str(_default_limits_path()), help="limits.yaml")
    ap.add_argument("-o", "--out", default="schedule.json", help="output schedule.json")
    ap.add_argument("--latency", default=str(_default_limits_path().with_name("latency.yaml")))
    ap.add_argument("--base-altitude", type=float, default=0.7, help="hover altitude the moves are relative to, m")
    ap.add_argument(
        "--vertical-only",
        action="store_true",
        help="use only bounce (bass) and spin (treble): the moves the Duckiematrix sim can score",
    )
    args = ap.parse_args(argv)

    with open(args.features) as f:
        features = json.load(f)
    limits = Limits.from_yaml(args.limits)
    palettes = VERTICAL_PALETTES if args.vertical_only else None
    with open(args.latency) as f:
        # Common audio/link offsets cancel between two sequential commands.
        leads = {key: float(ms) / 1000 for key, ms in yaml.safe_load(f)["response_ms"].items()}
    schedule, skipped = generate_schedule(features, limits, args.base_altitude, palettes, leads)
    problems = validate_schedule(schedule, limits, args.base_altitude, song_end_of(features), leads)
    if problems:  # should never happen; refuse to write an unsafe schedule
        print("Generated schedule violates limits:\n  " + "\n  ".join(problems), file=sys.stderr)
        return 1
    with open(args.out, "w") as f:
        json.dump(schedule, f, indent=2)
    n_moves = sum(1 for m in schedule if m["primitive"] != "hover")
    n_hovers = len(schedule) - n_moves
    rejected = [r for r in skipped if r["kind"] == "rejected"]
    n_absorbed = len(skipped) - len(rejected)
    print(
        f"wrote {args.out}: {n_moves} moves, {n_hovers} hovers, "
        f"{n_absorbed} beats absorbed by stretched moves, {len(rejected)} rejected",
        file=sys.stderr,
    )
    for r in rejected:
        print(f"  rejected t={r['t']}s {r['primitive']}: {r['reason']}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
