"""Tests for the choreography generator (features.json -> schedule.json).

Features are built inline in the same shapes ``music_tools.analyze`` emits
(``rms`` / ``centroid`` as [[t, v], ...] at 20 Hz, ``sections`` as
[[start, end, label], ...]); limits are built in code, so these tests do not
depend on any yaml / json file under ``assets/`` (except the one integration
test at the bottom, which skips if those files are missing).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from choreographer import generate as gen
from choreographer.generate import (
    DEFAULT_MIN_DURATION_S,
    HOVER_S,
    OVERLAP_SLACK_S,
    PALETTES,
    REVERSAL_DOT,
    VERTICAL_OVERSHOOT_RATIO,
    VERTICAL_PALETTES,
    BOUNCE_PALETTES,
    generate_schedule,
    main,
    validate_schedule,
)
from drone_primitives.primitives import AMPLITUDE_PARAM, AMPLITUDE_RANGE, build_motion
from drone_primitives.trajectory import Limits

REPO_ROOT = Path(__file__).resolve().parents[1]
PATTERNS = ("bounce", "side_step", "circle", "spin")
ENTRY_KEYS = {"t_start", "t_peak", "primitive", "params", "duration"}
EPS = 2e-4  # emitted times are rounded to 4 decimals
KINDS = {"absorbed", "rejected"}
SERIES_HZ = 20.0
BASS, TREBLE = 800.0, 3000.0
# One palette pair: palette rotation (every ROTATE_BARS bars) cannot change the
# pattern, for tests about stretching / signs of one pattern.
FIRST_PAIR = [PALETTES[0]]  # (bounce, side_step)
CIRCLE_PAIR = [PALETTES[1]]  # (bounce, circle)
SHOW_ALTITUDE = 0.8  # show.launch.py hover_altitude = generate.py --base-altitude default


# --------------------------------------------------------------------------- #
# Builders
# --------------------------------------------------------------------------- #
def beat_grid(start: float, stop: float, gap: float) -> list:
    """Evenly spaced beats from ``start`` to ``stop`` (inclusive), 4 decimals."""
    n = int(round((stop - start) / gap))
    return [round(start + i * gap, 4) for i in range(n + 1)]


def make_features(beats, rms=0.5, treble=None, sections=None) -> dict:
    """Synthetic features.json.

    rms     : constant, or callable t -> 0..1
    treble  : None (all bass) or predicate t -> bool; True gives an above-median
              spectral centroid at t. The series is padded after the last beat
              with bass-level samples so the track's median centroid is BASS.
    sections: [[start, end, label], ...] (default: one section "A").
    """
    beats = [float(b) for b in beats]
    last = max(beats) if beats else 0.0
    music_end = last + 1.0
    total = 2.0 * music_end + 1.0  # bass padding >= half the series -> median == BASS
    ts = [round(i / SERIES_HZ, 4) for i in range(int(total * SERIES_HZ) + 1)]

    def rms_at(t):
        return float(rms(t)) if callable(rms) else float(rms)

    def cent_at(t):
        return TREBLE if (treble is not None and t <= music_end and treble(t)) else BASS

    return {
        "beats": beats,
        "rms": [[t, rms_at(t)] for t in ts],
        "centroid": [[t, cent_at(t)] for t in ts],
        "sections": sections if sections is not None else [[0.0, round(total, 4), "A"]],
    }


def loose_limits(min_dur: float = 0.4, **kw) -> Limits:
    """Limits generous enough that every pattern fits in one 0.5 s beat."""
    base = dict(
        geofence_half_x=1.0,
        geofence_half_y=1.0,
        altitude_min=0.5,
        altitude_max=1.5,
        max_velocity=10.0,
        max_accel=200.0,
        max_yaw_rate=2000.0,
        min_duration={p: min_dur for p in PATTERNS},
    )
    base.update(kw)
    return Limits(**base)


def realistic_limits(min_dur: float = 0.4) -> Limits:
    """The Limits dataclass defaults (0.5 m/s, 1 m/s^2, 90 deg/s, 2x2 m box)."""
    return Limits(min_duration={p: min_dur for p in PATTERNS})


def min_dur_of(limits: Limits, prim: str) -> float:
    return limits.min_duration.get(prim, DEFAULT_MIN_DURATION_S)


def amplitude_of(m: dict) -> float:
    return abs(float(m["params"][AMPLITUDE_PARAM[m["primitive"]]]))


def directions(m: dict):
    """(start xyz dir, start yaw sign, end xyz dir, end yaw sign) of a schedule
    entry, from finite differences of the motion near its two ends."""
    mo = build_motion(m["primitive"], m["params"], m["duration"])
    T, dt = mo.duration, 0.01 * mo.duration

    def unit(v):
        n = np.linalg.norm(v)
        return v / n if n > 1e-12 else np.zeros(3)

    (p0, y0), (p1, y1) = mo.sample(0.0), mo.sample(dt)
    (p2, y2), (p3, y3) = mo.sample(T - dt), mo.sample(T)
    return unit(p1 - p0), np.sign(round(y1 - y0, 12)), unit(p3 - p2), np.sign(round(y3 - y2, 12))


def is_reversal(a: dict, b: dict) -> bool:
    """New rule: a's final direction roughly opposite to b's initial one, or a
    yaw-direction flip (spin cw -> ccw)."""
    _, _, a_end, a_yaw = directions(a)
    b_start, b_yaw, _, _ = directions(b)
    xyz = np.any(a_end) and np.any(b_start) and float(np.dot(a_end, b_start)) < REVERSAL_DOT
    return bool(xyz or a_yaw * b_yaw < 0)


def kind(entries, k):
    return [r for r in entries if r["kind"] == k]


def slots(beats, k):
    """Every (n, lo, hi) slot a move accented on beat index k may own."""
    b = np.asarray(beats, dtype=float)
    gaps = np.diff(b)
    mids = np.concatenate([[b[0] - gaps[0] / 2], (b[:-1] + b[1:]) / 2, [b[-1] + gaps[-1] / 2]])
    out = [(1, mids[k], mids[k + 1])]
    for n in gen.STRETCH_BEATS:
        if n > 1 and k - n // 2 >= 0 and k + n // 2 < len(b):
            out.append((n, b[k - n // 2], b[k + n // 2]))
    return out


def slots_of(m: dict, beats) -> list:
    """Every (n beats, slot start, slot end) slot the move fills (asserts there is
    one; duplicate beats can make several fit)."""
    trim = HOVER_S + OVERLAP_SLACK_S  # most a move may be trimmed per side
    end = m["t_start"] + m["duration"]
    found = []
    for k, bk in enumerate(beats):
        if abs(round(float(bk), 4) - m["t_peak"]) > 1e-9:
            continue
        for n, lo, hi in slots(beats, k):
            full = 2 * min(bk - lo, hi - bk)
            if m["t_start"] >= lo - EPS and end <= hi + EPS and m["duration"] >= full - 2 * trim - EPS:
                found.append((n, lo, hi))
    assert found, f"move does not fill any 1/2/4/8/16-beat slot around its beat: {m}"
    return found


def moves(schedule):
    return [m for m in schedule if m["primitive"] != "hover"]


def beat_gaps(beats) -> dict:
    """beat time -> gap to the next beat (last beat reuses the previous gap)."""
    b = np.asarray(beats, dtype=float)
    g = np.append(np.diff(b), np.diff(b)[-1])
    return {round(float(t), 4): float(x) for t, x in zip(b, g)}


def assert_schedule_ok(schedule, skipped, features, limits):
    """Every invariant the generator promises, checked from the outside."""
    beats = features["beats"]
    beat_set = {round(float(b), 4) for b in beats}

    # format
    for m in schedule:
        assert set(m) == ENTRY_KEYS, m
    # sorted, no overlaps, starts at/after 0
    for prev, cur in zip(schedule, schedule[1:]):
        assert cur["t_start"] >= prev["t_start"], (prev, cur)
        assert cur["t_start"] >= prev["t_start"] + prev["duration"] - EPS, ("overlap", prev, cur)
    for m in schedule:
        assert m["t_start"] >= 0.0, m
        assert m["duration"] > 0.0, m

    for m in moves(schedule):
        prim = m["primitive"]
        assert prim in PATTERNS, m
        # accent on the beat, move centred on it (accent rule)
        assert m["t_peak"] in beat_set, m
        assert m["t_start"] + m["duration"] / 2.0 == pytest.approx(m["t_peak"], abs=EPS), m
        # duration: >= min_duration, and the move fills a 1/2/4/8/16-beat slot
        # built from the real beat times (trimmed at most by hover + slack)
        assert m["duration"] >= min_dur_of(limits, prim) - 1e-3, m
        slots_of(m, beats)
        # amplitude inside the pattern's range
        lo, hi = AMPLITUDE_RANGE[prim]
        assert lo - 1e-9 <= amplitude_of(m) <= hi + 1e-9, m

    # hovers sit exactly between two moves that reverse direction, and every
    # reversal has a hover of at least HOVER_S between the two moves
    for i, m in enumerate(schedule):
        if m["primitive"] == "hover":
            assert 0 < i < len(schedule) - 1, "hover must be between two moves"
            prev, nxt = schedule[i - 1], schedule[i + 1]
            assert prev["primitive"] != "hover" and nxt["primitive"] != "hover"
            assert is_reversal(prev, nxt), (prev, m, nxt)
    mv = moves(schedule)
    for a, b in zip(mv, mv[1:]):
        if is_reversal(a, b):
            ia, ib = schedule.index(a), schedule.index(b)
            assert ib == ia + 2 and schedule[ia + 1]["primitive"] == "hover", (a, b)
            hov = schedule[ia + 1]
            assert hov["duration"] >= HOVER_S - 1e-3
            assert hov["t_start"] == pytest.approx(a["t_start"] + a["duration"], abs=EPS)
            assert hov["t_start"] + hov["duration"] == pytest.approx(b["t_start"], abs=EPS)

    # every beat is danced, absorbed by a stretched move, or rejected with a
    # reason: never silently dropped, never counted twice
    for r in skipped:
        assert set(r) >= {"t", "primitive", "reason", "kind"} and r["reason"], r
        assert r["kind"] in KINDS, r
    move_slots = [(m["primitive"], sl) for m in mv for sl in slots_of(m, beats)]
    for r in kind(skipped, "absorbed"):  # lies inside the slot of a stretched move of the same type
        assert any(p == r["primitive"] and n > 1 and lo - EPS <= r["t"] < hi - EPS for p, (n, lo, hi) in move_slots), r
    assert len(mv) + len(skipped) == len(beats)
    assert sorted([m["t_peak"] for m in mv] + [r["t"] for r in skipped]) == sorted(round(float(b), 4) for b in beats)

    # and the independent validator agrees
    assert validate_schedule(schedule, limits) == []


# --------------------------------------------------------------------------- #
# Scenarios shared by the invariant tests
# --------------------------------------------------------------------------- #
FOUR_SECTIONS = [[0.0, 6.0, "intro"], [6.0, 12.0, "verse"], [12.0, 18.0, "chorus"], [18.0, 60.0, "bridge"]]


def _treble_runs(t: float) -> bool:
    """Alternate bass / treble every second, switching between beats."""
    return int((t + 0.25) // 1.0) % 2 == 1


def _ramp_beats() -> list:
    beats, t, gap = [], 1.0, 0.6
    while t < 20.0:
        beats.append(round(t, 4))
        t += gap
        gap = max(0.05, gap * 0.95)
    return beats


def _dup_beats() -> list:
    b = beat_grid(0.5, 20.0, 0.5)
    i = b.index(12.0)
    return b[:i] + [12.0, 12.0, 12.0] + b[i + 1 :] + [b[-1]]  # triple at 12 s, duplicate at the end


SCENARIOS = {
    "loose-120bpm-4sections": lambda: (
        make_features(beat_grid(1.0, 24.0, 0.5), treble=_treble_runs, sections=FOUR_SECTIONS),
        loose_limits(),
    ),
    "realistic-120bpm-4sections": lambda: (
        make_features(beat_grid(1.0, 24.0, 0.5), treble=_treble_runs, sections=FOUR_SECTIONS),
        realistic_limits(),
    ),
    "loose-200bpm-stretch": lambda: (
        make_features(beat_grid(1.0, 15.0, 0.3), treble=_treble_runs, sections=FOUR_SECTIONS),
        loose_limits(min_dur=0.5),
    ),
    "loose-tempo-ramp": lambda: (
        make_features(_ramp_beats(), rms=lambda t: 0.5 + 0.5 * np.sin(t), treble=_treble_runs, sections=FOUR_SECTIONS),
        loose_limits(min_dur=0.45),
    ),
    "realistic-loud-tempo-ramp": lambda: (
        make_features(_ramp_beats(), rms=1.0, treble=_treble_runs, sections=FOUR_SECTIONS),
        realistic_limits(),
    ),
    "loose-duplicate-beats": lambda: (
        make_features(_dup_beats(), treble=_treble_runs, sections=FOUR_SECTIONS),
        loose_limits(),
    ),
}


@pytest.mark.parametrize("name", list(SCENARIOS))
def test_schedule_valid_and_nonempty(name):
    features, limits = SCENARIOS[name]()
    schedule, skipped = generate_schedule(features, limits)
    assert moves(schedule), "expected at least one move"
    assert validate_schedule(schedule, limits) == []


@pytest.mark.parametrize("name", list(SCENARIOS))
def test_every_move_respects_invariants(name):
    features, limits = SCENARIOS[name]()
    schedule, skipped = generate_schedule(features, limits)
    assert_schedule_ok(schedule, skipped, features, limits)


# --------------------------------------------------------------------------- #
# Duration / stretching (slots from real beat times)
# --------------------------------------------------------------------------- #
def assert_back_to_back(mv):
    for a, b in zip(mv, mv[1:]):
        assert b["t_start"] == pytest.approx(a["t_start"] + a["duration"], abs=EPS), (a, b)


@pytest.mark.parametrize(
    "gap, min_dur, n_expected",
    [(0.5, 0.4, 1), (0.25, 0.4, 2), (0.2, 0.35, 2), (0.12, 0.4, 4), (0.1, 0.35, 4), (0.06, 0.4, 8), (0.05, 0.35, 8)],
)
def test_stretch_over_1_2_4_or_8_beats(gap, min_dur, n_expected):
    beats = beat_grid(1.0, 1.0 + 40 * gap, gap)
    features = make_features(beats, treble=lambda t: True)  # side_step, alternating sides: no reversals
    limits = loose_limits(min_dur=min_dur)
    schedule, skipped = generate_schedule(features, limits)
    mv = moves(schedule)
    assert mv and len(mv) == len(schedule)  # no hovers
    for m in mv:
        assert m["duration"] == pytest.approx(n_expected * gap, abs=EPS), m
        assert m["duration"] >= min_dur
    # stretched moves are back to back; the beats they cover are absorbed, not rejected
    assert_back_to_back(mv)
    assert len(mv) == pytest.approx(len(beats) / n_expected, abs=1)
    assert len(kind(skipped, "absorbed")) == (n_expected - 1) * len(mv)
    last_end = mv[-1]["t_start"] + mv[-1]["duration"]
    assert all(r["t"] >= last_end - EPS for r in kind(skipped, "rejected"))  # only the tail, no slot left
    assert_schedule_ok(schedule, skipped, features, limits)


def test_eight_beat_stretch_used_when_four_is_not_enough():
    """Under the default (slow) limits a circle needs ~3.8 s: at 120 BPM four
    beats (2 s) are not enough, eight (4 s) are. Circles end the way they start
    (+x), so they follow each other back to back without hovers."""
    features = make_features(beat_grid(1.0, 25.0, 0.5), treble=lambda t: True)
    limits = realistic_limits()
    schedule, skipped = generate_schedule(features, limits, palettes=CIRCLE_PAIR)
    circles = [m for m in moves(schedule) if m["primitive"] == "circle"]
    assert len(circles) >= 5
    assert all(m["duration"] == pytest.approx(4.0, abs=EPS) for m in circles)
    assert not any(m["primitive"] == "hover" for m in schedule)
    assert_back_to_back(circles)
    assert_schedule_ok(schedule, skipped, features, limits)


def test_stretched_moves_are_consecutive_and_absorb_covered_beats():
    """Realistic limits at 100 BPM: every side step needs 4 beats. They follow
    each other with no gap, the 3 other beats of each slot are listed as
    absorbed, and nothing in the middle of the song is rejected."""
    beats = beat_grid(0.6, 24.6, 0.6)
    features = make_features(beats, treble=lambda t: True)
    limits = realistic_limits()
    schedule, skipped = generate_schedule(features, limits, palettes=FIRST_PAIR)
    mv = moves(schedule)
    assert len(mv) == 10 and all(m["primitive"] == "side_step" for m in mv)
    assert all(m["duration"] == pytest.approx(2.4, abs=EPS) for m in mv)
    assert_back_to_back(mv)
    absorbed = kind(skipped, "absorbed")
    assert len(absorbed) == 30
    for m in mv:  # beats 1 and 2 before the accent and 1 after it, inside the move
        covered = [r["t"] for r in absorbed if m["t_start"] - EPS <= r["t"] < m["t_start"] + m["duration"] - EPS]
        assert covered == pytest.approx([m["t_peak"] - 1.2, m["t_peak"] - 0.6, m["t_peak"] + 0.6], abs=EPS)
        assert all(r["primitive"] == "side_step" and "covered by 4-beat side_step" in r["reason"] for r in absorbed)
    assert [r["t"] for r in kind(skipped, "rejected")] == [24.6]  # last beat: no slot left
    assert_schedule_ok(schedule, skipped, features, limits)


def _example_features():
    path = REPO_ROOT / "assets" / "schemas" / "features.example.json"
    if not path.exists():
        pytest.skip("features.example.json not created yet")
    return json.loads(path.read_text())


FRAME_S = 512 / 22050  # librosa hop at 22.05 kHz, ~23 ms


@pytest.mark.parametrize("jitter", ["frame-grid", "noise-0", "noise-1", "noise-2"])
def test_jittered_beats_do_not_drop_moves(jitter):
    """Snapping the example's beats to librosa's 23 ms frame grid, or adding
    +-10 ms noise, must not lose moves (it used to drop a spin over a 0.023 s
    overlap)."""
    features = _example_features()
    limits = Limits.from_yaml(REPO_ROOT / "assets" / "config" / "limits.yaml")
    exact, exact_skipped = generate_schedule(features, limits)
    if jitter == "frame-grid":
        beats = [round(round(b / FRAME_S) * FRAME_S, 4) for b in features["beats"]]
    else:
        rng = np.random.default_rng(int(jitter[-1]))
        beats = [round(b + rng.uniform(-0.01, 0.01), 4) for b in features["beats"]]
    jittered = dict(features, beats=beats)
    schedule, skipped = generate_schedule(jittered, limits)

    def count(sched):
        return sorted((m["primitive"]) for m in moves(sched))

    def n_overlap(skp):
        return sum("overlap" in r["reason"] for r in skp)

    assert count(schedule) == count(exact)
    assert n_overlap(skipped) <= n_overlap(exact_skipped)  # jitter adds no overlap rejections
    assert_schedule_ok(schedule, skipped, jittered, limits)


def test_overlap_slack_is_about_25ms():
    assert 0.02 <= OVERLAP_SLACK_S <= 0.03


def test_limits_scale_amplitude_down_and_stretch():
    """With the default (slow) limits a 0.5 s side step is too fast at any legal
    amplitude, so it is stretched to 4 beats and its amplitude scaled down."""
    features = make_features(beat_grid(1.0, 12.0, 0.5), rms=1.0, treble=lambda t: True)
    limits = realistic_limits()
    schedule, skipped = generate_schedule(features, limits, palettes=FIRST_PAIR)
    mv = moves(schedule)
    assert mv
    lo, hi = AMPLITUDE_RANGE["side_step"]
    for m in mv:
        assert m["duration"] == pytest.approx(2.0, abs=EPS)
        assert lo <= amplitude_of(m) < hi  # rms=1 would ask for hi
        pk = build_motion(m["primitive"], m["params"], m["duration"]).peaks()
        assert pk.velocity <= limits.max_velocity and pk.acceleration <= limits.max_accel
    assert_schedule_ok(schedule, skipped, features, limits)


def test_rms_maps_to_amplitude():
    beats = beat_grid(1.0, 10.0, 0.5)
    features = make_features(beats, rms=lambda t: 1.0 if t < 5.4 else 0.0)
    limits = loose_limits()
    schedule, _ = generate_schedule(features, limits)
    lo, hi = AMPLITUDE_RANGE["bounce"]
    loud = [amplitude_of(m) for m in moves(schedule) if m["t_peak"] <= 5.0]
    quiet = [amplitude_of(m) for m in moves(schedule) if m["t_peak"] >= 6.0]
    assert loud and quiet
    assert all(a == pytest.approx(hi) for a in loud)
    assert all(a == pytest.approx(lo) for a in quiet)


# --------------------------------------------------------------------------- #
# Rejections
# --------------------------------------------------------------------------- #
def test_gap_too_short_even_over_8_beats_is_rejected():
    min_dur = 0.4
    fast = beat_grid(5.5, 7.0, 0.04)  # 8 beats = 0.32 s < min_dur
    beats = beat_grid(1.0, 5.0, 0.5) + fast + beat_grid(7.5, 12.0, 0.5)
    features = make_features(beats, treble=lambda t: True)
    limits = loose_limits(min_dur=min_dur)
    schedule, skipped = generate_schedule(features, limits, palettes=FIRST_PAIR)
    deep = [b for b in fast if b <= 6.6]  # every slot around these stays inside the fast run
    rejected_at = {r["t"]: r for r in kind(skipped, "rejected")}
    for b in deep:
        assert b in rejected_at, b
        assert "too short" in rejected_at[b]["reason"]
    assert not any(m["t_peak"] in fast and m["t_peak"] <= 6.6 for m in moves(schedule))
    assert any(m["t_peak"] < 5.5 for m in moves(schedule)) and any(m["t_peak"] > 7.0 for m in moves(schedule))
    assert_schedule_ok(schedule, skipped, features, limits)


def test_all_beats_too_fast_gives_empty_schedule():
    beats = beat_grid(1.0, 3.0, 0.05)
    features = make_features(beats)
    schedule, rejected = generate_schedule(features, loose_limits(min_dur=0.5))
    assert schedule == []
    assert len(rejected) == len(beats)
    assert all("too short" in r["reason"] for r in rejected) and all(r["kind"] == "rejected" for r in rejected)


def test_impossible_under_limits_is_rejected_with_reason():
    """Circles cannot meet the default 0.5 m/s, 1 m/s^2 limits at 300 BPM even
    over 16 beats (3.2 s < ~3.8 s): they are rejected with a reason, never
    emitted. (At 150 BPM, the old case, 16 beats = 6.4 s now fit.)"""
    features = make_features(beat_grid(1.0, 12.2, 0.2), treble=lambda t: True)
    limits = realistic_limits()
    schedule, skipped = generate_schedule(features, limits, palettes=CIRCLE_PAIR)
    assert not any(m["primitive"] == "circle" for m in schedule)
    circ = [r for r in skipped if r["primitive"] == "circle"]
    assert circ and all(r["kind"] == "rejected" for r in circ)
    assert all(any(w in r["reason"] for w in ("limits", "start before", "too short")) for r in circ)
    assert any("limits" in r["reason"] and "16 beats" in r["reason"] for r in circ)
    assert validate_schedule(schedule, limits) == []

    at_150bpm = make_features(beat_grid(1.0, 12.2, 0.4), treble=lambda t: True)
    schedule, skipped = generate_schedule(at_150bpm, limits, palettes=CIRCLE_PAIR)
    circles = [m for m in moves(schedule) if m["primitive"] == "circle"]
    assert circles and all(m["duration"] == pytest.approx(6.4, abs=EPS) for m in circles)
    assert_schedule_ok(schedule, skipped, at_150bpm, limits)


def test_geofence_too_small_rejects_instead_of_emitting():
    limits = loose_limits(geofence_half_y=0.05)  # side_step min amplitude is 0.10 m
    features = make_features(beat_grid(1.0, 6.0, 0.5), treble=lambda t: True)  # -> side_step
    schedule, rejected = generate_schedule(features, limits)
    assert moves(schedule) == []
    assert rejected and all(r["reason"] == "geofence y" for r in rejected) and all(r["kind"] == "rejected" for r in rejected)


def test_first_beat_too_early_is_absorbed_or_rejected():
    """Beat 0.1 with gap 0.5: a 1-beat move would start at -0.15 s. With a beat
    to spare it starts a 2-beat move instead ([0.1, 1.1], accent 0.6); without
    one it is rejected."""
    features = make_features([0.1, 0.6, 1.1, 1.6])
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    assert skipped[0]["t"] == 0.1 and skipped[0]["kind"] == "absorbed"
    assert moves(schedule)[0]["t_start"] == 0.1 and moves(schedule)[0]["t_peak"] == 0.6
    assert all(m["t_start"] >= 0 for m in schedule)
    assert_schedule_ok(schedule, skipped, features, limits)

    schedule, skipped = generate_schedule(make_features([0.1, 0.6]), limits)
    assert skipped[0]["t"] == 0.1 and skipped[0]["kind"] == "rejected" and "before t=0" in skipped[0]["reason"]
    assert [m["t_peak"] for m in moves(schedule)] == [0.6]


def test_move_may_start_exactly_at_zero():
    """beat 0.3 with gap 0.6: the move spans [0.0, 0.6]. Floating point gives
    0.9 - 0.3 = 0.6000000000000001; that must not count as starting before 0."""
    features = make_features([0.3, 0.9, 1.5, 2.1])
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    first = schedule[0]
    assert first["t_peak"] == 0.3
    assert first["t_start"] == 0.0
    assert_schedule_ok(schedule, skipped, features, limits)


def test_overlap_and_hover_reasons_are_distinct():
    """'no room for reversal hover' only when the move would fit without the
    hover; a plain overlap is reported as such."""
    # side steps (no reversal) with min 0.6 s at 0.5 s gaps: [1.0, 2.0] is one
    # 2-beat move; beat 2.0 cannot be a 1-beat move (it would start at 1.75)
    # and has no 2-beat slot left -> overlap
    features = make_features([1.0, 1.5, 2.0, 2.5], treble=lambda t: True)
    _, skipped = generate_schedule(features, loose_limits(min_dur=0.6))
    at = {r["t"]: r for r in skipped}
    assert at[2.0]["kind"] == "rejected" and at[2.0]["reason"] == "overlaps previous move"

    # spins fill a 0.5 s beat exactly; the section changes between them, so the
    # 2nd spin turns the other way (reversal): it fits back to back but not
    # after a 0.15 s hover
    sections = [[0.0, 0.2, "a"], [0.2, 0.4, "b"], [0.4, 1.25, "c"], [1.25, 60.0, "d"]]  # c, d -> (.., spin)
    features = make_features([1.0, 1.5, 2.0], treble=lambda t: True, sections=sections)
    limits = loose_limits(min_dur=0.5)
    schedule, skipped = generate_schedule(features, limits)
    assert [m["primitive"] for m in schedule] == ["spin", "hover", "spin"]
    assert len(skipped) == 1 and skipped[0]["t"] == 1.5 and skipped[0]["reason"].startswith("no room for reversal hover")
    assert_schedule_ok(schedule, skipped, features, limits)


# --------------------------------------------------------------------------- #
# End of song (song_end = last section's end, else last beat + median gap)
# --------------------------------------------------------------------------- #
def _ends(schedule):
    return [m["t_start"] + m["duration"] for m in schedule]


def test_song_end_is_last_section_end_else_last_beat_plus_median_gap():
    assert gen.song_end_of(make_features([1.0, 1.5], sections=[[0.0, 1.0, "A"], [1.0, 7.25, "B"]])) == 7.25
    assert gen.song_end_of({"beats": [1.0, 1.5, 2.0, 2.0, 4.0]}) == pytest.approx(4.5)  # gaps 0.5, 0.5, 2.0 (0 ignored)
    assert gen.song_end_of({"beats": [3.0]}) == 3.0
    assert gen.song_end_of({}) is None


def test_move_past_end_of_song_is_rejected_with_reason():
    """The song ends 0.1 s after beat 5.0: that beat's 1-beat move would end at
    5.25 s and every longer stretch later still, so beats 5.0 .. 6.0 are
    rejected as past the end of the song. With a long last section they dance."""
    beats = beat_grid(1.0, 6.0, 0.5)
    limits = loose_limits()
    features = make_features(beats, sections=[[0.0, 5.1, "A"]])
    schedule, skipped = generate_schedule(features, limits)
    rejected = kind(skipped, "rejected")
    assert [r["t"] for r in rejected] == [5.0, 5.5, 6.0]
    assert all("past end of song" in r["reason"] for r in rejected), rejected
    assert max(_ends(schedule)) <= 5.1 + 1e-9
    assert [m["t_peak"] for m in moves(schedule)] == beat_grid(1.0, 4.5, 0.5)
    assert_schedule_ok(schedule, skipped, features, limits)

    long_song = make_features(beats, sections=[[0.0, 60.0, "A"]])
    schedule, skipped = generate_schedule(long_song, limits)
    assert kind(skipped, "rejected") == [] and moves(schedule)[-1]["t_peak"] == 6.0


def test_move_overrunning_end_of_song_by_less_than_slack_is_shortened():
    """The last beat's 1-beat move would end 10 ms after the song (inside
    OVERLAP_SLACK_S): it is trimmed symmetrically to end exactly on song_end."""
    song_end = 6.25 - 0.01
    features = make_features(beat_grid(1.0, 6.0, 0.5), sections=[[0.0, song_end, "A"]])
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    last = moves(schedule)[-1]
    assert last["t_peak"] == 6.0 and kind(skipped, "rejected") == []
    assert last["t_start"] + last["duration"] == pytest.approx(song_end, abs=EPS)
    assert last["duration"] == pytest.approx(0.5 - 0.02, abs=EPS)
    assert validate_schedule(schedule, limits, song_end=song_end) == []
    assert_schedule_ok(schedule, skipped, features, limits)


def test_song_without_sections_ends_one_median_gap_after_last_beat():
    """No sections: the song ends at last beat + median gap (7.0 + 0.5). The
    last beat comes 2 s after the previous one, so its mirrored 1-beat slot
    would run to 8.0 s; it is rejected instead of dancing past the end."""
    beats = beat_grid(1.0, 5.0, 0.5) + [7.0]
    features = {"beats": beats}
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    assert gen.song_end_of(features) == pytest.approx(7.5)
    assert [r["t"] for r in kind(skipped, "rejected")] == [7.0]
    assert "past end of song" in kind(skipped, "rejected")[0]["reason"]
    assert max(_ends(schedule)) <= 7.5 + 1e-9
    assert_schedule_ok(schedule, skipped, make_features(beats, sections=[[0.0, 7.5, "A"]]), limits)


@pytest.mark.parametrize(
    "path",
    [
        "assets/schemas/features.example.json",
        "assets/music/heat_waves_clip.features.json",
        "assets/music/carrying_you_clip.features.json",
        "assets/music/neon_clip.features.json",
    ],
)
def test_nothing_ends_after_song_end_on_example_and_real_clips(path):
    features_path = REPO_ROOT / path
    if not features_path.exists():
        pytest.skip(f"{path} not created yet")
    features = json.loads(features_path.read_text())
    limits = Limits.from_yaml(REPO_ROOT / "assets" / "config" / "limits.yaml")
    song_end = gen.song_end_of(features)
    assert song_end == features["sections"][-1][1]
    schedule, skipped = generate_schedule(features, limits, 1.0)
    assert moves(schedule)
    assert max(_ends(schedule)) <= song_end + 1e-9
    assert validate_schedule(schedule, limits, 1.0, song_end) == []


def test_validate_flags_entries_past_song_end():
    sched, limits = _valid_schedule(), realistic_limits()  # last entry ends at 6.5 s
    assert validate_schedule(sched, limits) == []  # no song_end: check skipped (old signature)
    assert validate_schedule(sched, limits, song_end=6.5) == []
    problems = validate_schedule(sched, limits, song_end=6.0)
    assert len(problems) == 1 and "past end of song" in problems[0] and problems[0].startswith("#3 ")


# --------------------------------------------------------------------------- #
# Reversal hover (end direction of one move vs start direction of the next)
# --------------------------------------------------------------------------- #
def _m(prim, params, dur=1.0):
    return build_motion(prim, params, dur)


@pytest.mark.parametrize(
    "prev, nxt, expected",
    [
        (("side_step", {"dy": 0.2}), ("side_step", {"dy": -0.2}), False),  # ends moving -y, next starts -y: flows on
        (("side_step", {"dy": 0.2}), ("side_step", {"dy": 0.2}), True),  # ends moving -y, next starts +y
        (("side_step", {"dy": 0.2}), ("translate", {"dy": 0.3}), True),  # any move starting along +y
        (("side_step", {"dy": 0.2}), ("translate", {"dy": -0.3}), False),
        (("side_step", {"dy": 0.2}), ("bounce", {"dz": 0.1}), False),  # orthogonal
        (("bounce", {"dz": 0.1}), ("bounce", {"dz": 0.1}), True),  # ends moving down, next starts up
        (("bounce", {"dz": 0.1}), ("bounce", {"dz": -0.1}), False),  # up-bounce ends down, dip starts down
        (("bounce", {"dz": -0.1}), ("bounce", {"dz": 0.1}), False),  # dip ends up, up-bounce starts up
        (("circle", {"radius": 0.2, "direction": 1}), ("circle", {"radius": 0.2, "direction": -1}), False),  # +x -> +x
        (("spin", {"angle_deg": 180}), ("spin", {"angle_deg": -180}), True),  # cw -> ccw
        (("spin", {"angle_deg": 180}), ("spin", {"angle_deg": 90}), False),
        (("spin", {"angle_deg": 180}), ("side_step", {"dy": 0.2}), False),  # yaw vs xyz
    ],
)
def test_reversal_rule_end_vs_start_direction(prev, nxt, expected):
    assert gen.is_reversal(_m(*prev), _m(*nxt)) is expected
    a = {"primitive": prev[0], "params": prev[1], "duration": 1.0}
    b = {"primitive": nxt[0], "params": nxt[1], "duration": 1.0}
    assert is_reversal(a, b) is expected  # the tests' independent copy agrees


def test_alternating_side_steps_flow_without_hover():
    """+y then -y side steps continue the same way (the +y step ends moving -y):
    no reversal, so no hover, and they stay back to back."""
    features = make_features(beat_grid(1.0, 10.0, 0.5), treble=lambda t: True)
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits, palettes=FIRST_PAIR)
    mv = moves(schedule)
    assert len(mv) == len(schedule) >= 15
    assert [np.sign(m["params"]["dy"]) for m in mv] == [(-1) ** i for i in range(len(mv))]
    assert_back_to_back(mv)
    assert_schedule_ok(schedule, skipped, features, limits)


def test_consecutive_bounces_alternate_and_flow_without_hover():
    """Bounces alternate up-bounce / dip like side steps: an up-bounce ends moving
    down and the dip starts down (and vice versa), so no reversal and no hover."""
    features = make_features(beat_grid(1.0, 10.0, 0.5))  # bounce only
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    mv = moves(schedule)
    assert len(mv) == len(schedule) >= 15 and {m["primitive"] for m in mv} == {"bounce"}
    assert [np.sign(m["params"]["dz"]) for m in mv] == [(-1) ** i for i in range(len(mv))]
    assert_back_to_back(mv)
    assert_schedule_ok(schedule, skipped, features, limits)


def test_dip_below_altitude_min_falls_back_to_up_bounce_with_hover():
    """Flying 0.1 m above altitude_min, a 0.15 m dip would leave the band: the
    beat is danced as an up-bounce instead. Up after up is a reversal, so every
    pair gets a hover; bounces keep being placed and none is rejected for
    "altitude" (it used to reject every bounce after the first)."""
    features = make_features(beat_grid(1.0, 10.0, 0.5))  # bounce only, rms 0.5 -> 0.15 m
    limits = loose_limits()
    base = limits.altitude_min + 0.1
    schedule, skipped = generate_schedule(features, limits, base_altitude=base)
    mv = moves(schedule)
    assert len(mv) >= 8 and all(m["params"]["dz"] > 0 for m in mv)
    for a, b in zip(mv, mv[1:]):  # a hover of at least HOVER_S between each pair
        nxt = schedule[schedule.index(a) + 1]
        assert nxt["primitive"] == "hover" and nxt["duration"] >= HOVER_S - 1e-3, (a, nxt, b)
        assert schedule[schedule.index(a) + 2] is b
    rejected = kind(skipped, "rejected")
    assert not any("altitude" in r["reason"] for r in rejected), rejected
    assert len(rejected) <= 1 and all(r["t"] >= 9.0 for r in rejected)  # at most one beat squeezed out at the tail
    assert validate_schedule(schedule, limits, base) == []
    assert_schedule_ok(schedule, skipped, features, limits)


def test_dip_fallback_without_room_for_hover_is_rejected_with_reason():
    """The fallback up-bounce must pass the normal checks: in a 1-beat slot right
    after an up-bounce there is no room for its reversal hover."""
    features = make_features([1.0, 1.5])  # one 1-beat slot each, no stretch possible
    limits = loose_limits()
    base = limits.altitude_min + 0.1
    schedule, skipped = generate_schedule(features, limits, base_altitude=base)
    assert [m["t_peak"] for m in schedule] == [1.0] and schedule[0]["params"]["dz"] > 0
    assert len(skipped) == 1 and skipped[0]["t"] == 1.5 and skipped[0]["kind"] == "rejected"
    assert skipped[0]["reason"].startswith("no room for reversal hover")
    assert skipped[0]["reason"].endswith("(as up-bounce; dip: altitude)")


def test_dips_return_when_altitude_allows():
    """Loud (0.25 m) dips do not fit 0.1 m above altitude_min, so the loud part
    is up-bounces with hovers; quiet (0.05 m) dips fit, so the quiet part
    alternates up / dip again and flows without hovers."""
    features = make_features(beat_grid(1.0, 12.0, 0.5), rms=lambda t: 1.0 if t < 5.4 else 0.0)
    limits = loose_limits()
    base = limits.altitude_min + 0.1
    schedule, skipped = generate_schedule(features, limits, base_altitude=base)
    mv = moves(schedule)
    loud = [m for m in mv if m["t_peak"] <= 5.0]
    quiet = [m for m in mv if m["t_peak"] >= 6.0]
    assert len(loud) >= 3 and all(m["params"]["dz"] > 0 for m in loud)
    assert len(quiet) >= 5
    signs = [np.sign(m["params"]["dz"]) for m in quiet]
    assert -1.0 in signs and all(a == -b for a, b in zip(signs, signs[1:]))  # dips are back, alternating
    first_quiet = schedule.index(quiet[0])
    assert not any(m["primitive"] == "hover" for m in schedule[first_quiet:])
    assert not any("altitude" in r["reason"] for r in kind(skipped, "rejected"))
    assert validate_schedule(schedule, limits, base) == []
    assert_schedule_ok(schedule, skipped, features, limits)


# --------------------------------------------------------------------------- #
# Vertical overshoot margin (Track A: bounce overshoots ~15 %, limit 1.25)
# --------------------------------------------------------------------------- #
def test_overshoot_ratio_is_track_a_pass_limit():
    assert VERTICAL_OVERSHOOT_RATIO == 1.25


@pytest.mark.parametrize(
    "dz, ok",
    [(0.4, True), (0.41, False), (-0.4, True), (-0.41, False)],
    ids=["up-at-edge", "up-over", "dip-at-edge", "dip-over"],
)
def test_validate_checks_band_with_overshoot_margin(dz, ok):
    """Base 1.0 in [0.5, 1.5]: |dz| up to 0.5 / 1.25 = 0.4 m fits, more does not
    (used to be up to 0.5 m)."""
    sched = [{"t_start": 0.0, "t_peak": 5.0, "primitive": "bounce", "params": {"dz": dz}, "duration": 10.0}]
    problems = validate_schedule(sched, realistic_limits(), 1.0)
    assert (problems == []) is ok, problems
    if not ok:
        assert problems == ["#0 bounce@0.0: altitude"]


def test_overshoot_margin_does_not_touch_horizontal_or_yaw():
    """A side step / circle / spin that reaches exactly the geofence edge still passes."""
    sched = [
        {"t_start": 0.0, "t_peak": 5.0, "primitive": "side_step", "params": {"dy": 1.0}, "duration": 10.0},
        {"t_start": 10.0, "t_peak": 20.0, "primitive": "spin", "params": {"angle_deg": 360}, "duration": 20.0},
    ]
    assert validate_schedule(sched, realistic_limits(), 1.0) == []


def test_up_bounce_that_fits_only_without_margin_is_rejected(monkeypatch):
    """altitude_max 1.17, base 1.0, 0.15 m bounces: the up-bounce reaches 1.15 m
    (fits at ratio 1.0) but may overshoot to 1.1875 m. The envelope check rejects
    instead of scaling (OPEN_QUESTIONS #6) and only dips have a fallback, so the
    up-bounce is rejected for "altitude" at every stretch; the sign only flips
    when a bounce is placed, so every bounce is."""
    features = make_features(beat_grid(1.0, 6.0, 0.5))  # bounce only, rms 0.5 -> 0.15 m
    limits = loose_limits(altitude_max=1.17)
    monkeypatch.setattr(gen, "VERTICAL_OVERSHOOT_RATIO", 1.0)
    before, _ = generate_schedule(features, limits, 1.0)
    assert moves(before) and moves(before)[0]["params"]["dz"] == pytest.approx(0.15)
    assert validate_schedule(before, limits, 1.0) == []
    monkeypatch.setattr(gen, "VERTICAL_OVERSHOOT_RATIO", 1.25)
    assert validate_schedule(before, limits, 1.0) != []  # the old schedule is now flagged
    after, skipped = generate_schedule(features, limits, 1.0)
    assert after == []
    assert len(kind(skipped, "rejected")) == len(features["beats"])
    assert all(r["reason"] == "altitude" for r in kind(skipped, "rejected"))


def test_dip_that_fits_only_without_margin_falls_back_to_up_bounce(monkeypatch):
    """Base 0.66, altitude_min 0.5, 0.15 m bounces: the dip reaches 0.51 m (fits
    at ratio 1.0, bounces alternate and flow) but may overshoot to 0.4725 m, so
    with the margin every dip becomes an up-bounce with a reversal hover."""
    features = make_features(beat_grid(1.0, 10.0, 0.5))
    limits = loose_limits()
    base = 0.66
    monkeypatch.setattr(gen, "VERTICAL_OVERSHOOT_RATIO", 1.0)
    before, _ = generate_schedule(features, limits, base)
    assert [np.sign(m["params"]["dz"]) for m in moves(before)] == [(-1) ** i for i in range(len(moves(before)))]
    assert not any(m["primitive"] == "hover" for m in before)
    monkeypatch.setattr(gen, "VERTICAL_OVERSHOOT_RATIO", 1.25)
    schedule, skipped = generate_schedule(features, limits, base)
    mv = moves(schedule)
    assert len(mv) >= 8 and all(m["params"]["dz"] > 0 for m in mv)
    assert sum(m["primitive"] == "hover" for m in schedule) == len(mv) - 1
    assert not any("altitude" in r["reason"] for r in kind(skipped, "rejected"))
    assert validate_schedule(schedule, limits, base) == []
    assert_schedule_ok(schedule, skipped, features, limits)


def test_example_schedule_unchanged_at_normal_altitude():
    """At the default (mid-band) altitude no dip hits the band, so the fallback
    never fires: the checked-in example schedule is reproduced byte for byte."""
    features = _example_features()
    path = REPO_ROOT / "assets" / "schemas" / "schedule.example.json"
    if not path.exists():
        pytest.skip("schedule.example.json not created yet")
    limits = Limits.from_yaml(REPO_ROOT / "assets" / "config" / "limits.yaml")
    schedule, _ = generate_schedule(features, limits)
    assert json.dumps(schedule, indent=2) == path.read_text()


SPIN_SECTIONS = [[0.0, 0.2, "a"], [0.2, 0.4, "b"], [0.4, 5.25, "c"], [5.25, 60.0, "d"]]  # c, d -> (.., spin)


def test_spins_keep_one_direction_within_a_section():
    sections = SPIN_SECTIONS[:2] + [[0.4, 60.0, "c"]]  # one spin section
    features = make_features(beat_grid(1.0, 10.0, 0.5), treble=lambda t: True, sections=sections)
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    spins = moves(schedule)
    assert len(spins) == len(schedule) >= 15 and {m["primitive"] for m in spins} == {"spin"}
    assert len({np.sign(m["params"]["angle_deg"]) for m in spins}) == 1
    assert_back_to_back(spins)
    assert_schedule_ok(schedule, skipped, features, limits)


def test_spin_direction_flips_at_section_change_with_hover():
    """Same direction inside each section; the flip at the section change is a
    genuine reversal, so exactly that pair gets a hover of at least HOVER_S."""
    features = make_features(beat_grid(1.0, 10.0, 0.5), treble=lambda t: True, sections=SPIN_SECTIONS)
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    spins = moves(schedule)
    assert {m["primitive"] for m in spins} == {"spin"}
    first = [np.sign(m["params"]["angle_deg"]) for m in spins if m["t_peak"] < 5.25]
    second = [np.sign(m["params"]["angle_deg"]) for m in spins if m["t_peak"] >= 5.25]
    assert len(first) >= 4 and len(second) >= 4
    assert set(first) == {1.0} and set(second) == {-1.0}
    hovers = [i for i, m in enumerate(schedule) if m["primitive"] == "hover"]
    assert len(hovers) == 1
    i = hovers[0]
    assert schedule[i - 1]["t_peak"] < 5.25 <= schedule[i + 1]["t_peak"]
    assert schedule[i]["duration"] >= HOVER_S - 1e-3
    assert_schedule_ok(schedule, skipped, features, limits)


# --------------------------------------------------------------------------- #
# Sections / centroid -> pattern
# --------------------------------------------------------------------------- #
def test_section_and_centroid_pick_from_palette_pair():
    sections = FOUR_SECTIONS[:3] + [[18.0, 24.0, "bridge"], [24.0, 30.0, "verse"]]  # verse repeats
    beats = beat_grid(1.0, 29.5, 0.5)
    features = make_features(beats, treble=_treble_runs, sections=sections)
    limits = loose_limits()
    schedule, skipped = generate_schedule(features, limits)
    label_index = {"intro": 0, "verse": 1, "chorus": 2, "bridge": 3}  # order of first appearance

    def expected(t):
        label = next(lab for s, e, lab in sections if s <= t < e)
        pal = PALETTES[label_index[label] % len(PALETTES)]
        return pal[1] if _treble_runs(t) else pal[0]

    mv = moves(schedule)
    for m in mv:
        assert m["primitive"] == expected(m["t_peak"]), m
    for r in kind(skipped, "rejected"):
        assert r["primitive"] == expected(r["t"]), r
    # every (section, bass/treble) combination is actually danced at least once
    seen = {(next(lab for s, e, lab in sections if s <= m["t_peak"] < e), _treble_runs(m["t_peak"])) for m in mv}
    assert seen == {(lab, tr) for lab in label_index for tr in (False, True)}
    assert {m["primitive"] for m in mv} == set(PATTERNS)
    assert_schedule_ok(schedule, skipped, features, limits)


def test_missing_sections_and_centroid_default_to_first_palette_bass():
    beats = beat_grid(1.0, 6.0, 0.5)
    schedule, _ = generate_schedule({"beats": beats}, loose_limits())
    assert moves(schedule)
    assert {m["primitive"] for m in moves(schedule)} == {PALETTES[0][0]}


# --------------------------------------------------------------------------- #
# Variety: palette rotation on downbeats, lookahead for long moves
# --------------------------------------------------------------------------- #
ROTATION_SECTIONS = [[0.0, 20.25, "A"], [20.25, 60.0, "B"]]


def expected_palette(t, sections, downbeats) -> int:
    """Independent copy of the rotation rule: the section label's palette,
    advanced by one every ROTATE_BARS downbeats from the first downbeat of the
    section occurrence."""
    labels = {}
    for _, _, lab in sections:
        labels.setdefault(lab, len(labels))
    start, _, label = next(sec for sec in sections if sec[0] <= t < sec[1])
    n = sum(1 for d in downbeats if start - 1e-9 <= d <= t + 1e-9)
    return (labels[label] + max(0, n - 1) // gen.ROTATE_BARS) % len(PALETTES)


def _rotation_case(downbeats_field):
    """Loose limits (every beat takes a 1-beat move), bass / treble every second."""
    beats = beat_grid(0.5, 40.0, 0.5)
    features = make_features(beats, treble=_treble_runs, sections=ROTATION_SECTIONS)
    if downbeats_field is not None:
        features["downbeats"] = downbeats_field(beats)
    return features, loose_limits()


def _assert_picks_follow(features, schedule, skipped, downbeats):
    def expected(t):
        pal = PALETTES[expected_palette(t, ROTATION_SECTIONS, downbeats)]
        return pal[1] if _treble_runs(t) else pal[0]

    for m in moves(schedule):
        assert m["primitive"] == expected(m["t_peak"]), m
    for r in kind(skipped, "rejected"):
        assert r["primitive"] == expected(r["t"]), r


def test_rotation_constants():
    assert gen.ROTATE_BARS == 4 and gen.BEATS_PER_BAR == 4
    assert gen.STRETCH_BEATS == (1, 2, 4, 8, 16) and gen.SIXTEEN_BEAT_PATTERNS == ("circle",)


def test_palette_rotates_every_4_bars_on_downbeats_within_a_long_section(monkeypatch):
    """Section A (40 beats, 10 bars) is one label, but it goes through palettes
    0, 1, 2 at its 1st, 5th and 9th downbeat; section B restarts its own count
    from its label's palette (1). The downbeats are off the every-4th-beat grid
    (phase 2), so this is the features' downbeats, not the fallback."""
    features, limits = _rotation_case(lambda beats: beats[2::4])
    downbeats = features["downbeats"]
    schedule, skipped = generate_schedule(features, limits)
    _assert_picks_follow(features, schedule, skipped, downbeats)
    in_a = [m for m in moves(schedule) if m["t_peak"] < 20.25]
    used = {expected_palette(m["t_peak"], ROTATION_SECTIONS, downbeats) for m in in_a}
    assert used == {0, 1, 2}  # one section label, three palettes
    assert len({m["primitive"] for m in in_a}) >= 3
    # the switch is on the 5th downbeat of A: the beat before it is still palette 0
    fifth = downbeats[4]
    assert expected_palette(fifth - 0.5, ROTATION_SECTIONS, downbeats) == 0
    assert expected_palette(fifth, ROTATION_SECTIONS, downbeats) == 1
    # without rotation the whole of section A uses palette 0
    monkeypatch.setattr(gen, "ROTATE_BARS", 0)
    plain, _ = generate_schedule(features, limits)
    assert {m["primitive"] for m in moves(plain) if m["t_peak"] < 20.25} <= set(PALETTES[0])
    assert_schedule_ok(schedule, skipped, features, limits)


@pytest.mark.parametrize("field", [None, lambda beats: []], ids=["missing", "empty"])
def test_palette_rotation_falls_back_to_every_4th_beat_without_downbeats(field):
    features, limits = _rotation_case(field)
    schedule, skipped = generate_schedule(features, limits)
    fallback = features["beats"][::4]
    _assert_picks_follow(features, schedule, skipped, fallback)
    used = {expected_palette(m["t_peak"], ROTATION_SECTIONS, fallback) for m in moves(schedule) if m["t_peak"] < 20.25}
    assert used == {0, 1, 2}
    assert_schedule_ok(schedule, skipped, features, limits)


def test_lookahead_places_a_circle_the_greedy_starved(monkeypatch):
    """Realistic limits at 120 bpm: a bounce needs 4 beats, a circle 8 (~3.8 s).
    One treble beat (5.0 s, beat 8) is the only circle accent. Plain greedy
    starts a move every 4 beats (0, 4, 8, ...), so beat 8 is always a start,
    never an accent, and is absorbed by a bounce. Lookahead: at beat 4 the
    shortest stretch repeats the bounce, and the 8-beat stretch places a circle
    that needs those 8 beats, so it takes that one."""
    beats = beat_grid(1.0, 12.0, 0.5)
    features = make_features(beats, treble=lambda t: abs(t - 5.0) < 0.2)
    limits = realistic_limits()
    schedule, skipped = generate_schedule(features, limits, palettes=CIRCLE_PAIR)
    circles = [m for m in moves(schedule) if m["primitive"] == "circle"]
    assert [(m["t_peak"], m["duration"]) for m in circles] == [(5.0, 4.0)]
    assert_schedule_ok(schedule, skipped, features, limits)

    monkeypatch.setattr(gen, "LOOKAHEAD", False)
    greedy, greedy_skipped = generate_schedule(features, limits, palettes=CIRCLE_PAIR)
    assert {m["primitive"] for m in moves(greedy)} == {"bounce"}
    assert next(r for r in greedy_skipped if r["t"] == 5.0)["reason"] == "covered by 4-beat bounce at 6.0s"


def test_lookahead_does_not_stretch_moves_that_fit_shorter():
    """Loose limits: every pattern fits one beat, so nothing needs a stretch and
    the lookahead keeps the 1-beat moves (no beat absorbed)."""
    features = make_features(beat_grid(1.0, 24.0, 0.5), treble=_treble_runs, sections=FOUR_SECTIONS)
    schedule, skipped = generate_schedule(features, loose_limits())
    assert all(r["kind"] == "rejected" for r in skipped)
    assert len(moves(schedule)) >= len(features["beats"]) - 3


def test_lookahead_starts_a_long_move_on_the_next_downbeat(monkeypatch):
    """Downbeats on beats 2, 6, 10, ... A bounce from beat 0 ends on beat 4 (not
    a downbeat); from there the shortest stretch is another bounce and no longer
    stretch from beat 4 places a move that needs it. From the downbeat at beat 6
    a 4-beat side step accented on the only treble beat (beat 8) fits and needs
    4 beats, so beats 4 and 5 are left out (rejected with that reason) and the
    side step starts on the downbeat. Plain greedy gives bounces only."""
    beats = beat_grid(1.0, 12.0, 0.5)
    features = make_features(beats, treble=lambda t: abs(t - 5.0) < 0.2)
    features["downbeats"] = beats[2::4]
    limits = realistic_limits()
    schedule, skipped = generate_schedule(features, limits, palettes=FIRST_PAIR)
    step = next(m for m in moves(schedule) if m["primitive"] == "side_step")
    assert (step["t_start"], step["t_peak"], step["duration"]) == (4.0, 5.0, 2.0)
    left_out = [r for r in kind(skipped, "rejected") if r["reason"].startswith("left out")]
    assert [r["t"] for r in left_out] == [3.0, 3.5]
    assert all("4-beat side_step on the downbeat at 4.0s" in r["reason"] for r in left_out)
    assert_schedule_ok(schedule, skipped, features, limits)

    monkeypatch.setattr(gen, "LOOKAHEAD", False)
    greedy, _ = generate_schedule(features, limits, palettes=FIRST_PAIR)
    assert {m["primitive"] for m in moves(greedy)} == {"bounce"}


def _clip_schedule(clip, vertical):
    features_path = REPO_ROOT / "assets" / "music" / f"{clip}_clip.features.json"
    if not features_path.exists():
        pytest.skip(f"{features_path.name} not created yet")
    features = json.loads(features_path.read_text())
    limits = Limits.from_yaml(REPO_ROOT / "assets" / "config" / "limits.yaml")
    latency = yaml.safe_load((REPO_ROOT / "assets/config/latency.yaml").read_text())
    leads = {name: ms / 1000 for name, ms in latency["response_ms"].items()}
    palettes = VERTICAL_PALETTES if vertical else None
    schedule, skipped = generate_schedule(features, limits, SHOW_ALTITUDE, palettes, leads)
    assert validate_schedule(schedule, limits, SHOW_ALTITUDE, gen.song_end_of(features), leads) == []
    assert len(moves(schedule)) + len(skipped) == len(features["beats"])  # every beat accounted for
    return schedule


@pytest.mark.parametrize("clip", ["heat_waves", "carrying_you", "neon"])
def test_real_clips_full_palette_variety(clip):
    """Full palette (the demo schedules) at the show altitude with the latency
    leads: at least 3 move types and at most half of the moves bounces."""
    mv = moves(_clip_schedule(clip, vertical=False))
    counts = {p: sum(m["primitive"] == p for m in mv) for p in PATTERNS}
    assert sum(1 for c in counts.values() if c) >= 3, counts
    assert counts["bounce"] <= 0.5 * len(mv), counts


def test_real_clips_have_a_circle_and_vertical_uses_bounce_and_spin():
    clips = ("heat_waves", "carrying_you", "neon")
    assert any(m["primitive"] == "circle" for c in clips for m in _clip_schedule(c, vertical=False))
    for c in clips:
        assert {m["primitive"] for m in moves(_clip_schedule(c, vertical=True))} == {"bounce", "spin"}, c


# --------------------------------------------------------------------------- #
# Vertical-only mode (bounce / spin: what the Duckiematrix sim can score)
# --------------------------------------------------------------------------- #
VERTICAL_PRIMS = {"bounce", "spin", "hover"}
CLIPS = ("heat_waves", "carrying_you", "neon")


def test_vertical_palette_maps_bass_to_bounce_and_treble_to_spin():
    assert VERTICAL_PALETTES == [("bounce", "spin")]


@pytest.mark.parametrize("name", ["loose-120bpm-4sections", "loose-200bpm-stretch", "loose-tempo-ramp"])
def test_vertical_only_emits_only_bounce_spin_hover(name):
    features, limits = SCENARIOS[name]()
    schedule, skipped = generate_schedule(features, limits, palettes=VERTICAL_PALETTES)
    assert {m["primitive"] for m in schedule} <= VERTICAL_PRIMS
    assert {m["primitive"] for m in moves(schedule)} == {"bounce", "spin"}
    cent = np.asarray(features["centroid"])  # median is BASS (see make_features)
    for m in moves(schedule):  # every section: bass -> bounce, treble -> spin (centroid at the accent)
        treble = np.interp(m["t_peak"], cent[:, 0], cent[:, 1]) > BASS
        assert m["primitive"] == ("spin" if treble else "bounce"), m
    assert {r["primitive"] for r in skipped} <= VERTICAL_PRIMS
    assert_schedule_ok(schedule, skipped, features, limits)


def test_default_palettes_argument_is_the_full_palette():
    features, limits = _example_features(), Limits.from_yaml(REPO_ROOT / "assets" / "config" / "limits.yaml")
    assert generate_schedule(features, limits) == generate_schedule(features, limits, None, PALETTES)
    assert generate_schedule(features, limits) != generate_schedule(features, limits, None, VERTICAL_PALETTES)


@pytest.mark.parametrize("palettes", [[], [("bounce",)], [("bounce", "wobble")]], ids=["empty", "single", "unknown"])
def test_bad_palettes_raise(palettes):
    with pytest.raises(ValueError):
        generate_schedule(make_features(beat_grid(1.0, 6.0, 0.5)), loose_limits(), palettes=palettes)


@pytest.mark.parametrize("vertical", [False, True], ids=["full", "vertical"])
@pytest.mark.parametrize("clip", CLIPS)
def test_checked_in_clip_schedules_are_reproduced_and_valid(clip, vertical):
    """assets/music/<clip>.schedule.json and <clip>.vertical.schedule.json are
    the CLI output at the show's hover altitude (0.8 m, the CLI default), byte
    for byte, and pass validate_schedule with the song end and latency leads."""
    features_path = REPO_ROOT / "assets" / "music" / f"{clip}_clip.features.json"
    path = features_path.with_name(f"{clip}_clip.{'vertical.' if vertical else ''}schedule.json")
    if not path.exists():
        pytest.skip(f"{path.name} not created yet")
    features = json.loads(features_path.read_text())
    limits = Limits.from_yaml(REPO_ROOT / "assets" / "config" / "limits.yaml")
    latency = yaml.safe_load((REPO_ROOT / "assets/config/latency.yaml").read_text())
    leads = {name: ms / 1000 for name, ms in latency["response_ms"].items()}
    schedule, _ = generate_schedule(features, limits, SHOW_ALTITUDE, VERTICAL_PALETTES if vertical else None, leads)
    assert json.dumps(schedule, indent=2) == path.read_text()
    assert validate_schedule(schedule, limits, SHOW_ALTITUDE, gen.song_end_of(features), leads) == []
    if vertical:
        assert {m["primitive"] for m in schedule} <= VERTICAL_PRIMS


@pytest.mark.parametrize("vertical", [False, True], ids=["full", "vertical"])
def test_cli_defaults_reproduce_checked_in_clip_schedule(tmp_path, vertical):
    """The CLI's defaults (0.8 m base altitude, repo limits.yaml and latency.yaml)
    write the checked-in heat_waves schedules byte for byte."""
    features = REPO_ROOT / "assets" / "music" / "heat_waves_clip.features.json"
    checked_in = features.with_name(f"heat_waves_clip.{'vertical.' if vertical else ''}schedule.json")
    if not checked_in.exists():
        pytest.skip(f"{checked_in.name} not created yet")
    out = tmp_path / "schedule.json"
    assert main([str(features), "-o", str(out)] + (["--vertical-only"] if vertical else [])) == 0
    assert out.read_text() == checked_in.read_text()


def test_checked_in_bounce_schedule_is_reproduced_and_valid(tmp_path):
    """assets/music/heat_waves_clip.bounce.schedule.json (Part D's altitude-PID
    sync demo) is the CLI's --bounce-only output at 0.8 m, byte for byte, and
    holds bounces and hovers only (the PID can only fly z)."""
    features = REPO_ROOT / "assets" / "music" / "heat_waves_clip.features.json"
    checked_in = features.with_name("heat_waves_clip.bounce.schedule.json")
    out = tmp_path / "schedule.json"
    assert main([str(features), "-o", str(out), "--bounce-only"]) == 0
    assert out.read_text() == checked_in.read_text()
    schedule = json.loads(checked_in.read_text())
    assert {m["primitive"] for m in schedule} <= {"bounce", "hover"}
    limits = Limits.from_yaml(REPO_ROOT / "assets" / "config" / "limits.yaml")
    latency = yaml.safe_load((REPO_ROOT / "assets/config/latency.yaml").read_text())
    leads = {name: ms / 1000 for name, ms in latency["response_ms"].items()}
    assert validate_schedule(schedule, limits, SHOW_ALTITUDE, gen.song_end_of(json.loads(features.read_text())), leads) == []


def test_bounce_only_palette_emits_only_bounces():
    features = make_features(beat_grid(1.0, 24.0, 0.5), treble=_treble_runs, sections=FOUR_SECTIONS)
    schedule, _ = generate_schedule(features, loose_limits(), palettes=BOUNCE_PALETTES)
    assert {m["primitive"] for m in moves(schedule)} == {"bounce"}


def test_cli_rejects_both_only_flags(tmp_path):
    with pytest.raises(SystemExit):
        main(["x.json", "--vertical-only", "--bounce-only"])


def test_cli_vertical_only(tmp_path, capsys):
    feats = tmp_path / "features.json"
    feats.write_text(json.dumps(make_features(beat_grid(1.0, 24.0, 0.5), treble=_treble_runs, sections=FOUR_SECTIONS)))
    limits_path = _limits_yaml(tmp_path / "limits.yaml")
    out = tmp_path / "schedule.json"
    assert main([str(feats), "--limits", str(limits_path), "-o", str(out), "--vertical-only"]) == 0
    schedule = json.loads(out.read_text())
    assert {m["primitive"] for m in moves(schedule)} == {"bounce", "spin"}
    assert {m["primitive"] for m in schedule} <= VERTICAL_PRIMS
    assert validate_schedule(schedule, Limits.from_yaml(limits_path)) == []


# --------------------------------------------------------------------------- #
# Edge cases
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("features", [{}, {"beats": []}, {"beats": [1.0]}, make_features([2.0])])
def test_fewer_than_two_beats_gives_empty(features):
    assert generate_schedule(features, loose_limits()) == ([], [])


@pytest.mark.parametrize(
    "min_duration",
    [{}, {p: 0.4 for p in PATTERNS}, {p: 0.0 for p in PATTERNS}],
    ids=["default-min", "min-0.4", "min-0"],
)
@pytest.mark.parametrize(
    "beats",
    [
        beat_grid(0.5, 11.5, 0.5) + [12.0, 12.0] + beat_grid(12.5, 16.0, 0.5),
        beat_grid(0.5, 11.5, 0.5) + [12.0, 12.0, 12.0] + beat_grid(12.5, 16.0, 0.5),
        [1.0, 1.0] + beat_grid(1.5, 6.0, 0.5),
        beat_grid(0.5, 6.0, 0.5) + [6.0],
        [3.0, 3.0],
    ],
    ids=["double", "triple", "at-start", "at-end", "only-duplicates"],
)
def test_duplicate_beats_do_not_crash_or_emit_bad_moves(beats, min_duration):
    limits = loose_limits()
    limits.min_duration = dict(min_duration)
    features = make_features(beats, treble=_treble_runs)
    schedule, skipped = generate_schedule(features, limits)
    for m in schedule:
        assert m["duration"] > 0, m
    peaks = [m["t_peak"] for m in moves(schedule)]
    assert len(peaks) == len(set(peaks)), "a duplicated beat was danced twice"
    assert_schedule_ok(schedule, skipped, features, limits)


# --------------------------------------------------------------------------- #
# validate_schedule catches violations on its own
# --------------------------------------------------------------------------- #
def _valid_schedule():
    return [
        {"t_start": 0.0, "t_peak": 1.0, "primitive": "bounce", "params": {"dz": 0.1}, "duration": 2.0},
        {"t_start": 2.0, "t_peak": 3.0, "primitive": "side_step", "params": {"dy": 0.1}, "duration": 2.0},
        {"t_start": 4.0, "t_peak": 4.25, "primitive": "hover", "params": {}, "duration": 0.5},
        {"t_start": 4.5, "t_peak": 5.5, "primitive": "side_step", "params": {"dy": -0.1}, "duration": 2.0},
    ]


def test_validate_accepts_hand_written_valid_schedule():
    assert validate_schedule(_valid_schedule(), realistic_limits()) == []


def _inject(index, **changes):
    def mutate(s):
        s[index].update(changes)
        return s

    return mutate


@pytest.mark.parametrize(
    "mutate, base_altitude, keyword",
    [
        (_inject(1, t_start=1.5), None, "overlaps"),
        (_inject(0, t_start=-0.2), None, "before t=0"),
        (_inject(1, params={"dy": 0.4}, duration=0.5), None, "velocity"),
        (_inject(1, params={"dy": 0.4}, duration=0.5), None, "acceleration"),
        (_inject(1, primitive="spin", params={"angle_deg": 360}, duration=2.0), None, "yaw rate"),
        (_inject(1, duration=0.2), None, "below min"),
        (_inject(3, params={"dy": -1.5}, duration=20.0), None, "geofence y"),
        (_inject(3, primitive="circle", params={"radius": 1.2, "direction": 1}, duration=40.0), None, "geofence x"),
        (_inject(3, primitive="bounce", params={"dz": 0.8}, duration=20.0), None, "altitude"),
        (lambda s: s, 0.45, "altitude"),  # flying below altitude_min
        (_inject(1, primitive="wobble"), None, "unknown primitive"),
        (_inject(2, duration=0.0), None, "duration must be > 0"),
    ],
    ids=[
        "overlap",
        "starts-before-0",
        "too-fast-velocity",
        "too-fast-accel",
        "too-fast-yaw",
        "below-min-duration",
        "geofence-y",
        "geofence-x",
        "altitude-max",
        "altitude-min",
        "unknown-primitive",
        "zero-duration",
    ],
)
def test_validate_catches_injected_violation(mutate, base_altitude, keyword):
    limits = realistic_limits()
    problems = validate_schedule(mutate(_valid_schedule()), limits, base_altitude)
    assert any(keyword in p for p in problems), problems


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def _limits_yaml(path: Path, min_dur: float = 0.4) -> Path:
    path.write_text(
        yaml.safe_dump(
            {
                "geofence": {"half_x_m": 1.0, "half_y_m": 1.0},
                "altitude": {"min_m": 0.5, "max_m": 1.5},
                "max_velocity_mps": 10.0,
                "max_accel_mps2": 200.0,
                "max_yaw_rate_dps": 2000.0,
                "link_timeout_s": 0.5,
                "min_duration_s": {p: min_dur for p in PATTERNS},
            }
        )
    )
    return path


def test_cli_writes_valid_schedule(tmp_path, capsys):
    feats = tmp_path / "features.json"
    feats.write_text(json.dumps(make_features(beat_grid(1.0, 24.0, 0.5), treble=_treble_runs, sections=FOUR_SECTIONS)))
    limits_path = _limits_yaml(tmp_path / "limits.yaml")
    out = tmp_path / "out" / "schedule.json"
    out.parent.mkdir()

    assert main([str(feats), "--limits", str(limits_path), "-o", str(out)]) == 0
    summary = capsys.readouterr().err.splitlines()[0]
    assert "moves" in summary and "absorbed" in summary and "rejected" in summary  # counted separately

    schedule = json.loads(out.read_text())
    assert isinstance(schedule, list) and moves(schedule)
    assert all(set(m) == ENTRY_KEYS for m in schedule)
    assert validate_schedule(schedule, Limits.from_yaml(limits_path)) == []


def test_cli_refuses_to_write_invalid_schedule(tmp_path, monkeypatch):
    feats = tmp_path / "features.json"
    feats.write_text(json.dumps(make_features(beat_grid(1.0, 6.0, 0.5))))
    limits_path = _limits_yaml(tmp_path / "limits.yaml")
    out = tmp_path / "schedule.json"
    monkeypatch.setattr(gen, "validate_schedule", lambda *a, **k: ["#0 bounce@0.75: injected"])

    assert main([str(feats), "--limits", str(limits_path), "-o", str(out)]) == 1
    assert not out.exists()


# --------------------------------------------------------------------------- #
# Integration with the real config + example features (skips until they exist)
# --------------------------------------------------------------------------- #
def test_integration_with_repo_limits_and_example_features():
    limits_path = REPO_ROOT / "assets" / "config" / "limits.yaml"
    features_path = REPO_ROOT / "assets" / "schemas" / "features.example.json"
    missing = [str(p.relative_to(REPO_ROOT)) for p in (limits_path, features_path) if not p.exists()]
    if missing:
        pytest.skip(f"not created yet: {', '.join(missing)}")

    limits = Limits.from_yaml(limits_path)
    features = json.loads(features_path.read_text())
    schedule, skipped = generate_schedule(features, limits)

    assert validate_schedule(schedule, limits) == []
    assert {m["primitive"] for m in moves(schedule)} >= set(PATTERNS), (
        f"patterns used: {sorted({m['primitive'] for m in moves(schedule)})}; skipped: {skipped[:10]}"
    )
    assert_schedule_ok(schedule, skipped, features, limits)
