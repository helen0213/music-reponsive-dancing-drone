# Track A parameter sheet (offline model calibrated to the Duckiematrix (results/duckiematrix))

Gains: k=0.7, kp=0.1, ki=0.05, kd=0.05, thrust_cap=0.85, max_tilt_deg=10.0

Pass rule for the minimum duration: 0.8 <= amp_ratio <= 1.25, shape_err <= 25% of amplitude, no thrust/tilt saturation.

| Primitive | Test (s) | Runs | Amplitude | Onset (ms) | Accent lag (ms) | Amp ratio | RMS err | Shape err | Final err | Min duration (s) | Pass |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| hover | 4.0 | 10 | – | – | – | – | 0.5 ± 0.2 cm | 0.5 ± 0.2 cm | 0.4 ± 0.2 cm | – | 10/10 |
| ascend | 2.0 | 10 | 20.0 cm | 135 ± 79 | 68 ± 22 | 1.10 ± 0.02 | 1.4 ± 0.2 cm | 1.1 ± 0.2 cm | 1.1 ± 0.3 cm | ≤ 0.6 | 10/10 |
| descend | 2.0 | 10 | 20.0 cm | 48 ± 71 | 41 ± 23 | 1.09 ± 0.02 | 1.2 ± 0.2 cm | 1.1 ± 0.1 cm | 0.9 ± 0.2 cm | ≤ 0.6 | 10/10 |
| bounce | 2.0 | 10 | 15.0 cm | 129 ± 44 | 120 ± 56 | 1.13 ± 0.05 | 2.5 ± 0.2 cm | 1.8 ± 0.3 cm | 1.1 ± 0.3 cm | 1.0 | 10/10 |
| yaw | 2.0 | 10 | 90.0 deg | 205 ± 0 | 261 ± 0 | 1.00 ± 0.00 | 11.3 ± 0.0 deg | 1.9 ± 0.0 deg | 0.0 ± 0.0 deg | ≤ 0.5 | 10/10 |
| spin | 4.0 | 10 | 180.0 deg | 235 ± 0 | 272 ± 0 | 1.00 ± 0.00 | 13.0 ± 0.0 deg | 1.2 ± 0.0 deg | 0.0 ± 0.0 deg | ≤ 1.0 | 10/10 |
| translate | 2.0 | 10 | 30.0 cm | 105 ± 0 | 162 ± 1 | 0.78 ± 0.00 | 6.9 ± 0.0 cm | 6.3 ± 0.0 cm | 16.3 ± 0.1 cm | – | 0/10 |
| side_step | 2.5 | 10 | 20.0 cm | 96 ± 0 | -50 ± 0 | 0.84 ± 0.00 | 3.7 ± 0.1 cm | 3.7 ± 0.1 cm | 3.3 ± 0.2 cm | 2.0 | 10/10 |
| circle | 6.0 | 10 | 40.0 cm | 118 ± 0 | -120 ± 0 | 0.78 ± 0.00 | 8.1 ± 0.1 cm | 7.9 ± 0.1 cm | 5.5 ± 0.2 cm | – | 0/10 |

Accent lag = how late the move's accent (bounce apex, 50 % of a one-way move) arrives;
it is what `response_ms` in latency.yaml compensates. Min duration feeds `min_duration_s` in limits.yaml
("≤": even the shortest duration flown passed). "–" = no passing duration in the sweep.
