# Choreographer: open design questions

Found while writing `tests/test_choreographer.py` and `assets/schemas/features.example.json` (2026-12-01).
Line numbers in the "To decide" table refer to the 2026-12-01 version of `choreographer/generate.py`.

## Resolved (2026-12-02, Track C decisions)

| # | Resolution |
| --- | --- |
| 1 | Moves now fill slots built from real beat times (1 beat: half-beat to half-beat; n = 2/4/8: beat s to beat s+n, accent on the middle beat), so stretched moves tile back to back; covered beats are returned with `"kind": "absorbed"` and the CLI counts them apart from rejections. Example: 40 rejected became 40 absorbed + 3 rejected. |
| 2 | Durations come from the beat times, not n × one gap; each move is centred on its accent with the shorter half-slot, so jitter shortens a move a little instead of overlapping (`OVERLAP_SLACK_S` = 25 ms catches rounding). The example snapped to the 23 ms frame grid or with ±10 ms noise keeps every move (tested). |
| 3 | `STRETCH_BEATS = (1, 2, 4, 8)`: circles now fit at 120 bpm (8 beats = 4 s). Retuning the limits themselves still waits for Track A's parameter sheet (M8). |
| 4 | Reversal = previous move's final direction vs next move's initial direction (sampled from `Motion.sample`), plus a yaw flip between spins; the next move is trimmed symmetrically to make room for the hover. Alternating side steps now flow without hovers; bounce→bounce and cw→ccw spins get one. |
| 10 | Bounces alternate up-bounce / dip (`flip`, like side_step), so consecutive bounces flow without hovers; a dip that would leave the altitude band is rejected ("altitude") by the existing envelope check. |
| 10b | Weak spot "bounce sign only flips when a bounce is placed" fixed: a dip that fails only the altitude band is retried as an up-bounce (with a reversal hover, all normal checks), and the next bounce tries a dip again; normal-altitude output unchanged. |
| 11 | Spins keep one direction within a section and flip only when the accent falls in a different section (occurrence, not label) than the previous spin; only that pair gets a hover. |

## Resolved (2026-12-03, Track C decisions)

| # | Resolution |
| --- | --- |
| 5 | `song_end_of(features)` = `sections[-1][1]` (Track B), else last beat + median beat gap; a move ending up to `OVERLAP_SLACK_S` past it is trimmed to end on it, a longer overrun is rejected "past end of song" (only the last beat's 1-beat slot can reach past the last beat). `validate_schedule(..., song_end=)` flags it; the CLI passes it. Real clips: same schedules, heat_waves' last beat now says "past end of song". |
| 16 | `limits.yaml` `min_duration_s` bounce 1.5 s, yaw 1.5 s (marked measured). Jitter failures were the example outro (160 bpm): a 4-beat slot was exactly 1.5 s, and the accent rule's shorter half-slot makes any jitter shrink it below min, so moves fell back to 8 beats. Outro moved to 150 bpm (4 beats = 1.6 s) in `build_features_example.py`; example 15 → 14 moves (5/5/1/3), real clips unchanged. |
| 15 | Not a bug: `bounce: too short ... (as side_step)` is correct. The primitive is the rejected beat's own pick (bass, bounce); the suffix names the last stretch tried, a 2-beat move whose accent beat is treble (side_step). |
| 19 | `VERTICAL_OVERSHOOT_RATIO = 1.25` (Track A's amp-ratio pass limit): `_hits_envelope`, and so `validate_schedule`, checks base + 1.25·dz / base − 1.25·\|dz\| against the altitude band; horizontal and yaw unchanged, `limits.yaml` untouched. No change at 1.0 m (example and all clip schedules identical; largest bounce 0.25 m needs 0.31 m of room); it matters near the band edges, e.g. at 0.7 m dips deeper than 0.16 m now become up-bounces. |

## Resolved (2026-12-08, Track C decisions)

| # | Resolution |
| --- | --- |
| 12 | Lookahead: when the shortest stretch would repeat the previous pattern, take a longer stretch, or else a stretch starting on the next downbeat (less than a bar ahead; the beats before it are rejected as "left out"), if it places a different pattern that needs that length (`needs_stretch`); circles may use 16 beats (`SIXTEEN_BEAT_PATTERNS`). Real clips, full palette at 0.8 m with latency leads: 24 → 21 moves, bounces 22 → 8, 2 circles (table below). |
| 13 | Palette rotation: inside a section the palette advances by one every `ROTATE_BARS` = 4 bars (downbeats; fallback every 4th beat), counted from the section's first downbeat; a section change still switches palette and repeated labels restart from their own pair. heat_waves (one section) now goes through 4 palettes. |
| 9 | Partly: `downbeats` now drive palette rotation (#13) and the lookahead's downbeat start (#12). `onsets` and `tempo_curve` are still unused. |
| — | Track A's measured minimums adopted in `limits.yaml`: side_step 2.0 s (was 0.8), circle 4.0 s (was 2.0), translate 1.0 s (now marked measured). The measured minimum is now the stricter constraint for bounce, side_step and circle; only spin is still limited by the amplitude check (~1.92 s for 90°). |
| — | Show / sim / CLI hover altitude 0.7 → 0.8 m (`show.launch.py`, `primitives_launch.py`, `sim_runner --altitude`, `generate.py --base-altitude`). At 0.7 m with the 1.25 margin only dips ≤ 0.16 m fit, so the 3 clips needed 10 up-bounce + reversal hovers; at 0.8 m dips ≤ 0.24 m fit and the new schedules have none. |

## To decide (Track C)

| # | Issue | Evidence | Proposed fix |
| --- | --- | --- | --- |
| 6 | Leaving the geofence or altitude band rejects the move, but kinematic limits scale it down | Inconsistent handling | Scale down for the envelope too? |
| 7 | Beats outside every section use the last section's palette | Edge case | Use the nearest section |
| 8 | The centroid median includes silence | Quiet intro or outro skews the bass/treble split | Compute the median over beats only |
| 9 | ~~`downbeats`~~, `onsets`, `tempo_curve` are unused | Plan only requires beats, energy, spectrum, sections | `downbeats` used since 2026-12-08 (see Resolved) |

## New (2026-12-02, after #1–#4)
- **Greedy placement covers the current beat with the shortest stretch that fits**, so a beat that cannot take a 1-beat move (e.g. the first beat too close to t=0, or right after a stretched move) starts a 2-beat move instead of being skipped. Alternative: skip it to keep 1-beat moves.
  - Knock-on after #10: in the example the bounce at 13.2 s then fit as a 1-beat move (no hover needed), so beat 14.4 could only start a 4-beat circle (3.6 s, too fast; needs ~3.8 s) and the example lost its only circle. Worked around in the example data (2026-12-02): `build_features_example.py` starts the breakdown's treble pads one beat earlier (12.75–17.0 s instead of 13.95–18.2 s, same length, median unchanged).
- ~~**Greedy placement can still starve circles on real songs**~~ resolved 2026-12-08 by the lookahead (#12).
- **Move type is read at the accent beat**, so the beats a stretch absorbs can belong to a different bass/treble run or section.

## Real clips (2026-12-03, Track B's 3 analyzed songs)

All three produce valid schedules (`validate_schedule` passes) under the placeholder limits (unchanged with the measured bounce / yaw minimums of #16, 2026-12-03).

| Clip | BPM | Sections | Moves | bounce / side_step / circle / spin | Rejected |
| --- | --- | --- | --- | --- | --- |
| heat_waves | 161.5 | 1 (A) | 8 | 8 / 0 / 0 / 0 | 3 (end of song) |
| carrying_you | 117.5 | 3 (A, B, C) | 12 | 7 / 4 / 0 / 1 | 1 (end of song) |
| neon | 129.2 | 2 (A, B) | 10 | 8 / 2 / 0 / 0 | 2 (circles near the end) |

- ~~**12. Low variety on real songs:**~~ resolved 2026-12-08 (see Resolved table and the 0.8 m table below). 23 of 30 moves are bounces, no circles at all. Causes: greedy placement starves circles (confirmed: neon's circle at 20.7 s needed 2.0 s but got 1.86 s over 4 beats, and 8 beats ran out of song), the first palette entry is bounce for two of four palettes, and the placeholder limits make circle/spin need long slots. Options: lookahead placement; palette order that puts bounce in fewer pairs; retune after Track A's real limits.
- ~~**13. One-section songs get one palette:**~~ resolved 2026-12-08 (palette rotation). heat_waves is detected as a single section, so the whole song only chooses between bounce and side_step. Option: rotate palettes every N downbeats (uses the unused `downbeats`, #9) when a section is long.
- **14. Fast songs give few, long moves:** at 161.5 bpm the moves stretch to ~3 s (8 beats), only 8 moves in 25 s. Track B warns beat tracking can lock to double tempo; if the real pulse is ~81 bpm this is expected. Listen-check before tuning.
  - Still open (2026-12-08). The measured minimums make it stronger: at 161.5 bpm a 4-beat slot is 1.49 s, just under bounce's 1.5 s, so every move is 8 beats (circles 16); heat_waves now has 7 moves. The lookahead does not add moves, it only changes which ones.
- ~~**15. Reject reason label (unverified)**~~ resolved 2026-12-03: not a bug (see Resolved table).

## Real clips at 0.8 m (2026-12-08)

Measured minimums (side_step 2.0 s, circle 4.0 s), 0.8 m, `latency.yaml` leads, CLI output. "Before" = the 2026-12-03 placement (greedy, no rotation) with the same inputs. Bounce / side_step / circle / spin; rejected includes beats "left out" by the lookahead.

| Clip | Mode | Before: moves, b/ss/c/sp, hovers, rejected | After |
| --- | --- | --- | --- |
| heat_waves | full | 8, 8/0/0/0, 1, 3 | 7, 1/1/1/4, 0, 3 (2 left out) |
| carrying_you | full | 8, 6/2/0/0, 0, 1 | 8, 4/3/0/1, 0, 1 |
| neon | full | 8, 8/0/0/0, 0, 2 | 6, 3/1/1/1, 0, 6 (1 left out) |
| heat_waves | vertical | 8, 8/0/–/0, 1, 3 | 8, 1/–/–/7, 0, 3 (2 left out) |
| carrying_you | vertical | 9, 7/–/–/2, 0, 5 | unchanged |
| neon | vertical | 8, 8/–/–/0, 0, 2 | 7, 3/–/–/4, 0, 2 (1 left out) |

- heat_waves' downbeats are treble-heavy: once the moves start on downbeats their accents are on downbeats, so treble picks (spin, circle, side_step) dominate; the vertical file went from all bounces to mostly spins.
- The example (`schedule.example.json`) is unchanged: every move there fits its shortest stretch (100 bpm), so the lookahead never fires, and only section C is longer than 4 bars, where the rotated palette's treble pick is spin as before.

## Track A parameter sheet (2026-12-03)

- ~~**16. Adopt the measured minimum durations**~~ resolved 2026-12-03 (see Resolved table). Still open: the strict pass rule gives bounce 3.0 s (2 of 10 runs at 2.0 s overshot); we use the 1.5 s sweep value.
- **17. Spin minimum duration unknown:** spin was only flown at 4 s (10/10 pass, no sweep); our placeholder is 1.0 s and real-clip spins run ~2 s.
- **18. Horizontal moves can't be checked in sim:** side_step and circle fly open loop and are not scored. Variety fixes (#12) that add circles add moves nobody can verify yet.
  - 2026-12-08: with the simulator's true-pose hold (Track A, `results/primitives/duckiematrix_true_pose`) side_step and circle are scored in the sim, so the full-palette schedules are the demo schedules and the vertical ones the fallback. Still unchecked: side steps up to 0.27 m and circles up to 0.26 m radius in the clips, larger than the 20 cm Track A measured.
  - 2026-12-03: vertical-only mode added (`generate_schedule(..., palettes=VERTICAL_PALETTES)`, CLI `--vertical-only`: bass → bounce, treble → spin). Sim-scorable schedules: `assets/music/<clip>.vertical.schedule.json` (heat_waves and neon come out bounce-only: their treble-accented 4-beat slots, 1.49 s and 1.81–1.86 s, are shorter than a 90° spin needs under the placeholder 90 °/s yaw-rate limit, ~1.92 s, so the next stretch, 8 beats, has a bass accent and becomes a bounce; with a looser yaw-rate limit heat_waves would get 16 spins, neon 6).
- ~~**19. Bounce overshoot ~15 %**~~ resolved 2026-12-03: altitude band checked with a 1.25 × dz margin (see Resolved table).

## Smaller
- ~~`limits.yaml` comment says "2 or 4 beats"~~ fixed 2026-12-02 (now 2, 4 or 8).
- ~~"no room for reversal hover" reported when the move simply overlaps~~ fixed 2026-12-02: "overlaps previous move" vs "no room for reversal hover" (only when the move fits without the hover).
- ~~`bounce` never flips sign~~ fixed 2026-12-02 (#10).
