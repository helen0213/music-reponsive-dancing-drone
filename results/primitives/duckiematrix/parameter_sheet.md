# Track A parameter sheet (duckiematrix:helendrone 2026-12-03 04:37)

Gains: k=0.7, kp=0.1, ki=0.05, kd=0.05, thrust_cap=0.85, max_tilt_deg=10.0

Pass rule for the minimum duration: 0.8 <= amp_ratio <= 1.25, shape_err <= 25% of amplitude, no thrust/tilt saturation.

| Primitive | Test (s) | Runs | Amplitude | Onset (ms) | Accent lag (ms) | Amp ratio | RMS err | Shape err | Final err | Min duration (s) | Pass |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ascend | 2.0 | 10 | 19.98 cm | 185 ± 66 | 97 ± 49 | 1.14 ± 0.02 | 1.7 ± 0.3 cm | 1.5 ± 0.1 cm | 1.6 ± 0.5 cm | ≤ 2.0 | 10/10 |
| bounce | 2.0 | 10 | 15.0 cm | 181 ± 147 | 201 ± 63 | 1.15 ± 0.09 | 3.6 ± 0.6 cm | 2.3 ± 0.9 cm | 1.7 ± 0.8 cm | 3.0 | 8/10 |
| descend | 2.0 | 10 | 20.0 cm | 264 ± 129 | 185 ± 113 | 1.18 ± 0.05 | 2.7 ± 0.7 cm | 2.0 ± 0.3 cm | 1.7 ± 0.9 cm | – | 9/10 |
| hover | 4.0 | 10 | – | – | – | – | 0.8 ± 0.4 cm | 0.8 ± 0.4 cm | 0.3 ± 0.2 cm | – | 10/10 |
| spin | 4.0 | 10 | 180.0 deg | 443 ± 16 | 367 ± 24 | 1.00 ± 0.00 | 18.5 ± 0.4 deg | 1.9 ± 0.2 deg | 0.5 ± 0.1 deg | ≤ 4.0 | 10/10 |
| yaw | 2.0 | 10 | 90.0 deg | 458 ± 14 | 424 ± 32 | 1.09 ± 0.02 | 18.3 ± 0.9 deg | 4.3 ± 0.6 deg | 1.2 ± 0.3 deg | 1.5 | 10/10 |

Accent lag = how late the move's accent (bounce apex, 50 % of a one-way move) arrives;
it is what `response_ms` in latency.yaml compensates. Min duration feeds `min_duration_s` in limits.yaml
("≤": even the shortest duration flown passed). "–" = no passing duration in the sweep.
