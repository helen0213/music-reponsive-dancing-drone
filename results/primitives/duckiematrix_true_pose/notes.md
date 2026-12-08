# Duckiematrix horizontal moves with the true-pose hold: how this data was collected

- Virtual drone `helendrone` in the Duckiematrix (`sandbox_drone` map), 2026-12-08, gains from `assets/config/flight.yaml` profile `sim`.
- **Horizontal position comes from the simulator's true pose**, not from an onboard sensor. `matrix_pose_bridge` reads the drone's pose from the Duckiematrix engine and publishes it as `/matrix/true_pose`. `primitives_node` uses it (`pose_topic:=/matrix/true_pose`) to hold position and to record x/y in the traces. It is the simulator's equivalent of a motion-capture system. The physical drone has no such source.
- Without the hold, the drone drifts 2–8 m per flight (8.15 m in a 40 s hover + yaw flight today). With the hold, a 75 s hover stayed within 1.8 cm of the takeoff point.
- Frame check: the engine's yaw follows the IMU yaw with the same sign, offset by −0.5° (spread 0.7°), so the bridge needs no mirroring or rotation.

## Results (`parameter_sheet.*`, `traces/`)

One flight: `sim_runner --inprocess --runs 10 --sweep --primitives circle translate side_step` with `-p pose_topic:=/matrix/true_pose`. It flew 10 runs of each move at its test duration, then one run at each sweep duration.

| Move | Test | Passed | Amp ratio | Shape error | Final error | Accent lag | Min duration |
|---|---|---|---|---|---|---|---|
| translate (30 cm) | 2.0 s | 10/10 | 1.13 ± 0.04 | 2.3 cm | 2.1 cm | 373 ms | 1.0 s |
| side_step (20 cm) | 2.5 s | 10/10 | 1.02 ± 0.05 | 1.6 cm | 3.5 cm | 415 ms | 2.0 s |
| circle (20 cm radius) | 6.0 s | 10/10 | 1.07 ± 0.02 | 3.1 cm | 1.1 cm | 406 ms | 4.0 s |

- side_step below 1.5 s barely moves (amp ratio 0.15–0.19 at 1.0–1.25 s): with the sim's delay (below) the drone cannot go out and back in that time.
- Circle's onset (−71 ± 417 ms) is not meaningful: a circle starts too gently for a start time to be picked out. Its accent lag is.
- Applied: the accent lags are written into `assets/config/latency.yaml` (`response_ms`). The minimum durations are left for Track C to adopt in `limits.yaml`.

## Tuning: the sim's tilt delay (`before_tuning/`)

`before_tuning/` holds the first checkpoint, flown with `xy_kp` 1.2, `xy_kd` 1.0, no lead and full feedforward. It ran as four flights, one per move plus a sweep.

| Move | Passed | Amp ratio | Shape error | Off target after the move |
|---|---|---|---|---|
| translate | 9/10 | 1.11 ± 0.11 | 4.2 cm | 4.6 cm |
| side_step | 1/10 | 1.59 ± 0.28 | 8.7 cm | 13.8 cm |
| circle | 0/10 | 1.20 ± 0.06 | 15.1 cm | – |

Fitting the commanded tilt against the acceleration measured from the pose in these traces gives a **delay of about 300 ms** (translate 305 ± 15, side_step 290 ± 30, circle 300 ms; correlation 0.93–0.96). The drone reaches about 85 % of the commanded acceleration. The hold had been tuned without that delay. It overshot and then kept swinging for seconds after each move, and the next run started mid-swing. That is why slower side steps did worse.

Fix, tuned on the drone model with the measured delay added and then confirmed by the results above:

- `xy_lead_s: 0.3`: feed back the position predicted 0.3 s ahead (position + 0.3 s × velocity).
- `xy_ff: 0.7`: use 70 % of each move's built-in acceleration.
- `xy_kd: 0.6`, down from 1.0. `xy_kp` stays 1.2.

On the model, these settings passed 12/12 runs, against 6/12 for the old ones. The swing left after a move dropped from 5–8 cm to about 2 cm.

## Sim quirk: PX4 refusing to arm

PX4 sometimes loses its simulated baro and compass right at arming (`vehicle_air_data BARO failed: TIMEOUT` / `STALE` in the dt-px4 log). It then refuses every later arm ("Arming denied: Resolve system health failures first") until the virtual drone is restarted. The flight that is already in the air is not affected, because control uses the ToF, the IMU and the bridge's pose. This happened 3 times today, after 5, 4 and 1 flights; it also happened on 2026-12-03. So the final checkpoint was flown as one long flight, about 10 minutes in the air.
