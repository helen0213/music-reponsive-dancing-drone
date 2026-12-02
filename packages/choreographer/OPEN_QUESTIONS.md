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
| 11 | Spins keep one direction within a section and flip only when the accent falls in a different section (occurrence, not label) than the previous spin; only that pair gets a hover. |

## To decide (Track C)

| # | Issue | Evidence | Proposed fix |
| --- | --- | --- | --- |
| 5 | No end-of-song check (l. 242) | A move can run past the end of the audio | Needs the clip length in features.json (contract change with Track B) |
| 6 | Leaving the geofence or altitude band rejects the move, but kinematic limits scale it down | Inconsistent handling | Scale down for the envelope too? |
| 7 | Beats outside every section use the last section's palette | Edge case | Use the nearest section |
| 8 | The centroid median includes silence | Quiet intro or outro skews the bass/treble split | Compute the median over beats only |
| 9 | `downbeats`, `onsets`, `tempo_curve` are unused | Plan only requires beats, energy, spectrum, sections | Optional: anchor big moves on downbeats |

## New (2026-12-02, after #1–#4)
- **Greedy placement covers the current beat with the shortest stretch that fits**, so a beat that cannot take a 1-beat move (e.g. the first beat too close to t=0, or right after a stretched move) starts a 2-beat move instead of being skipped. Alternative: skip it to keep 1-beat moves.
  - Knock-on after #10: in the example the bounce at 13.2 s then fit as a 1-beat move (no hover needed), so beat 14.4 could only start a 4-beat circle (3.6 s, too fast; needs ~3.8 s) and the example lost its only circle. Worked around in the example data (2026-12-02): `build_features_example.py` starts the breakdown's treble pads one beat earlier (12.75–17.0 s instead of 13.95–18.2 s, same length, median unchanged).
- **Greedy placement can still starve circles on real songs**: a short move that fits on the current beat can take the only slot long enough for a circle (~3.8 s under limits.yaml). Possible future fix: lookahead (prefer the longer stretch when it lets a circle fit).
- **A dip retries until it fits**: the bounce sign flips only when a bounce is placed, so if base altitude sits so close to `altitude_min` that no dip fits, every bounce after the first up-bounce is rejected. Option: fall back to an up-bounce (and accept the hover) when the dip hits the band.
- **Move type is read at the accent beat**, so the beats a stretch absorbs can belong to a different bass/treble run or section.
- `limits.yaml` comment still says the choreographer stretches "over 2 or 4 beats" (now 2, 4 or 8); owner of that file to update.

## Smaller
- ~~"no room for reversal hover" reported when the move simply overlaps~~ fixed 2026-12-02: "overlaps previous move" vs "no room for reversal hover" (only when the move fits without the hover).
- ~~`bounce` never flips sign~~ fixed 2026-12-02 (#10).
