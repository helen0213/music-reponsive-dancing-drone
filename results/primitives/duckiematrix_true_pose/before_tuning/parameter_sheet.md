# Track A parameter sheet (duckiematrix:helendrone 2026-12-08 05:40)

Gains: k=0.7, kp=0.1, ki=0.05, kd=0.05, thrust_cap=0.85, max_tilt_deg=10.0

Pass rule for the minimum duration: 0.8 <= amp_ratio <= 1.25, shape_err <= 25% of amplitude, no thrust/tilt saturation.

| Primitive | Test (s) | Runs | Amplitude | Onset (ms) | Accent lag (ms) | Amp ratio | RMS err | Shape err | Final err | Min duration (s) | Pass |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| circle | 6.0 | 10 | 40.0 cm | 639 ± 151 | 246 ± 55 | 1.20 ± 0.06 | 16.0 ± 2.2 cm | 15.1 ± 2.4 cm | 10.1 ± 1.2 cm | – | 0/10 |
| side_step | 2.5 | 10 | 20.0 cm | -203 ± 224 | 304 ± 57 | 1.59 ± 0.28 | 10.1 ± 2.2 cm | 8.7 ± 3.0 cm | 7.6 ± 3.3 cm | – | 1/10 |
| translate | 2.0 | 10 | 30.0 cm | 449 ± 66 | 364 ± 66 | 1.11 ± 0.11 | 6.1 ± 0.4 cm | 4.2 ± 1.0 cm | 3.2 ± 1.3 cm | 3.0 | 9/10 |

Accent lag = how late the move's accent (bounce apex, 50 % of a one-way move) arrives;
it is what `response_ms` in latency.yaml compensates. Min duration feeds `min_duration_s` in limits.yaml
("≤": even the shortest duration flown passed). "–" = no passing duration in the sweep.
