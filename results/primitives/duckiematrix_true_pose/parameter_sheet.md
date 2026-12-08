# Track A parameter sheet (duckiematrix:helendrone 2026-12-08 05:58)

Gains: k=0.7, kp=0.1, ki=0.05, kd=0.05, thrust_cap=0.85, max_tilt_deg=10.0

Pass rule for the minimum duration: 0.8 <= amp_ratio <= 1.25, shape_err <= 25% of amplitude, no thrust/tilt saturation.

| Primitive | Test (s) | Runs | Amplitude | Onset (ms) | Accent lag (ms) | Amp ratio | RMS err | Shape err | Final err | Min duration (s) | Pass |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| circle | 6.0 | 10 | 40.0 cm | -71 ± 417 | 406 ± 48 | 1.07 ± 0.02 | 7.5 ± 0.8 cm | 3.1 ± 0.6 cm | 1.1 ± 0.7 cm | 4.0 | 10/10 |
| side_step | 2.5 | 10 | 20.0 cm | 292 ± 27 | 415 ± 39 | 1.02 ± 0.05 | 6.3 ± 0.3 cm | 1.6 ± 0.3 cm | 3.5 ± 1.1 cm | 2.0 | 10/10 |
| translate | 2.0 | 10 | 29.97 cm | 406 ± 98 | 373 ± 60 | 1.13 ± 0.04 | 6.0 ± 1.1 cm | 2.3 ± 0.5 cm | 2.1 ± 0.9 cm | 1.0 | 10/10 |

Accent lag = how late the move's accent (bounce apex, 50 % of a one-way move) arrives;
it is what `response_ms` in latency.yaml compensates. Min duration feeds `min_duration_s` in limits.yaml
("≤": even the shortest duration flown passed). "–" = no passing duration in the sweep.
