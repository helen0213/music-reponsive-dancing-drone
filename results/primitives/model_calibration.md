# Offline model of the virtual Duckiedrone: calibration

`packages/drone_primitives/drone_primitives/vehicle_model.py` stands in for the
Duckiematrix when the sim is not running. It takes what PX4 receives over MAVROS
(normalized thrust, attitude quaternion) and returns the bottom ToF range and
the IMU attitude. This note records how its vertical parameters were chosen.

## Data

1. **Part D Duckiematrix runs** (`results/duckiematrix/baseline` and
   `lead_470ms`). The LX altitude PID (Kp 0.1, Ki 0, Kd 0.08, K 0.70036,
   thrust cap 0.85) tracked three min-jerk bounces (12, 10 and 14 cm over 2 s)
   streamed as `setpoint_z` at 20 Hz. The bottom ToF was logged on receipt,
   with a median interval of 82 ms (~12 Hz).
2. **LX hover demo** (`lx-dd-altitude-pid-control/DEMO_hover_sim.md`). With
   Kp 0.20, Ki 0.10, Kd 0.15 and K 0.70, takeoff to 0.25 m overshot ~23 % and
   settled in ~3.3 s. A step from 0.25 m to 0.50 m overshot ~24 % and settled
   in ~3.7 s.

## Fit

A grid search replayed each setup in the model and compared:

* the simulated ToF stream with the recorded one, over the bounce segments of
  both runs (RMS);
* the overshoot and settling time of the demo steps with the recorded values.

| Thrust exponent n | Bounce RMS | Demo takeoff overshoot | Demo step overshoot |
| --- | --- | --- | --- |
| 1 (linear) | 5.1 cm | 37 % | 40 % |
| 1.5 | 3.1 cm | 28 % | 29 % |
| **2 (chosen)** | **1.9 cm** | **22 %** | **23 %** |
| 3, bounces only | 1.1 cm | the demo gains oscillate (contradicts the demo) | |

With a linear thrust curve the model cannot reproduce how far the recorded
bounces overshoot (17 cm measured for 12 cm commanded). A cubic curve fits the
bounces best, but it makes the demo gains unstable, and on the sim drone they
were stable. A quadratic curve, force proportional to thrust², is the textbook
rotor relation and fits both data sets.

Chosen values: `hover_thrust 0.70036`, `thrust_exponent 2`,
`tau_thrust 0.05 s`, `drag 0`, `tof_delay 0`, `tof_rate 12 Hz`,
`tof_offset 0.0456 m` (floor reading in the telemetry). The model settles
~0.6 s slower than the demo reported. `tests/test_flight_control.py` replays
both runs and fails if the bounce RMS goes above 2.5 cm (it is 1.7 cm on the
baseline run).

## Not calibrated

No horizontal or yaw data has been recorded in the sim, so `tau_att 0.08 s`,
`tau_yaw 0.25 s`, `max_yaw_rate_dps 200` and `drag_xy 0.3 /s` are
assumptions. The yaw and horizontal rows of `model/parameter_sheet.md` show
what the code does, not what the drone does.

## What the model sheet says (results/primitives/model)

The controller is primitives_node's MAVROS backend (`flight_control.py`) with
the `sim` gains of `assets/config/flight.yaml`, with 10 runs per primitive plus
a duration sweep.

* **Vertical moves track well:** 1–2.5 cm RMS, and the bounce apex arrives
  ~120 ms late. Part D measured ~470 ms through the `setpoint_z` parameter
  bridge, because that path has no feedforward and a slower loop.
* **Horizontal moves are open loop:** the virtual drone has no position sensor,
  so translate drifts (16 cm final error) and the circle shrinks (amplitude
  ratio 0.78). Side steps pass, at 0.84 amplitude ratio. Closing the loop needs
  a pose source (`pose_topic`) if the sim provides one.
* **None of these numbers replace the sim checkpoint.** They are expectations
  to compare against. Fly `sim_runner` on the virtual drone, then copy those
  numbers into `assets/config` (`--apply`).

Reproduce:

```sh
PYTHONPATH=packages/drone_primitives python -m drone_primitives.characterize model \
  --runs 10 --flight-config assets/config/flight.yaml --out results/primitives/model
```
