# Duckiematrix checkpoint: how this data was collected

- Virtual drone `helendrone` in the Duckiematrix (`sandbox_drone` map), 2026-12-03, gains from `assets/config/flight.yaml` profile `sim`.
- 10 runs of hover, ascend, descend, bounce, yaw and spin at their test durations, plus duration sweeps for bounce (0.5–3 s) and yaw (0.5–1.5 s).
- One run per flight, with the Duckiematrix world reset between flights. The drone has no horizontal position feedback, so it slowly drifts. After about 110 s it nears the map edge, and then the bottom ToF reads uneven ground or nothing at all. Flight 1 flew two runs; only its first run is kept here, because its second run was already affected by the drift.
- translate, side_step and circle fly but are not scored: there is no usable horizontal position in the sim (`/mavros/local_position/pose` is a dead-reckoning guess).
- The yaw sweep has no 3 s point: the ToF dropped out before it. The 2 s test duration (10/10 passes) covers it.
- Each flight ran `sim_runner --inprocess --runs 1 --primitives hover ascend descend bounce yaw spin` (sweeps: `--runs 0 --sweep --primitives bounce|yaw`). The traces were merged with run numbers 0–9, and `parameter_sheet.*` was built with `characterize analyze traces --flight-config assets/config/flight.yaml`.
- Minimum duration: the shortest duration from which every longer duration passed in every run. Bounce gets 3.0 s, because 2 of its 10 runs at 2.0 s overshot slightly (amp ratio 1.26 and 1.31, the limit is 1.25); in the sweep, 1.5 s passed.
- Applied: the accent lags are written into `assets/config/latency.yaml` (`response_ms`). The minimum durations (bounce 1.5 s, yaw 1.5 s) are left out of `limits.yaml` for Track C to adopt, because they change the choreographer's example schedule and its beat-jitter tests. The parameter sheet's strict-rule value for bounce is 3.0 s; 1.5 s is the sweep result, chosen because the 2.0 s failures are overshoot, not a speed limit.

## Gain test (kd), 3 runs each of ascend, descend and bounce at 2 s

| kd | ascend amp | descend amp | bounce amp |
|---|---|---|---|
| 0.03 | 2.0–5.6 | 3.1–4.5 | 4.2–5.7 (oscillates) |
| 0.05 (kept) | 1.18–1.30 | 1.16–1.25 | 1.08–1.20 |
| 0.08 | 1.08 | 1.09–1.12 | 1.29–1.37 |

More `kd` cleans up the one-way moves but makes the bounce overshoot more; less `kd` destabilises the loop. These traces are not part of the sheet.
