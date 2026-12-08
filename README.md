# Music-Responsive Dancing Drone

A Duckietown DD24-B Duckiedrone that dances to music. Audio is analyzed **offline**
with Librosa, turned into a timed choreography schedule, and executed through
**ROS 2** (distro `ente`, base image `dt-ros2-commons`), first in the Duckiematrix
simulator and then on the physical drone.

Built from Duckietown's [template-ros2](https://github.com/duckietown/template-ros2).

## Pipeline

Only predefined clips are used. Everything musical is computed ahead of time on
the laptop; the music itself is played on a phone.

```
laptop (offline, plain Python venv)
  clip.wav --analyze--> features.json --generate--> schedule.json   (schedule shipped to the drone)

laptop (show time)
  microphone hears the phone --listen_sync--> "song t=0 was N s ago"  ---> show/start_at

drone (ROS 2, runs on the DD24-B or the virtual drone)
  player_node --> safety_node --> primitives_node --> MAVROS --> PX4 (OFFBOARD)
   schedule on     geofence,       min-jerk reference,
   one monotonic   altitude,       altitude PID on the bottom ToF + feedforward,
   clock + CSV log speed, kill,    yaw/tilt in the attitude setpoint
                   0.5 s watchdog
```

The player runs on the drone so Wi-Fi jitter only affects the single start
signal, and the safety node can still land the drone if the link drops.

## Layout

| Path | Contents |
| --- | --- |
| `packages/drone_primitives` | Movement primitives, patterns, min-jerk trajectories, flight controller + MAVROS backend, `sim_runner` / `characterize` (Track A) |
| `packages/drone_interfaces` | `Primitive.action` (primitives as ROS 2 actions) |
| `packages/choreographer` | `generate.py`: features.json -> schedule.json |
| `packages/show_runner` | `safety_node`, `player_node`, `show.launch.py` |
| `libraries/music_tools` | Laptop-only tools: `analyze.py`, `sync_eval.py`, `listen_sync.py` (plain Python, not in the drone image; see its `requirements.txt`) |
| `assets/config` | `limits.yaml`, `latency.yaml`, `flight.yaml` (controller gains, `sim` / `physical`) |
| `assets/schemas` | Example `features.json` / `schedule.json` |
| `assets/music` | Three WAV clips, their generated `*.features.json` analyses and `*.schedule.json` / `*.vertical.schedule.json` choreographies (plus `heat_waves_clip.bounce.schedule.json` for the PID sync demo) |
| `launchers/` | `default.sh` (show), `primitives.sh` (primitives_node + actions) |
| `results/` | Duckiematrix runs (Part D), Track A model calibration and parameter sheets |
| `tests/` | pytest tests, Track B unittest checks, and playback validation scripts |
| `dtproject/` | Duckietown project metadata |

## Status

Work in progress. Items that depend on the Duckietown tutorials (setpoint
topic/message, takeoff/land/arm services, simulator commands) are marked `TODO`
in the code.

## Build and run

See the Duckietown docs for `dts devel build` / `dts devel run`.

## Track B: offline music analysis

Track B describes the music for Track C's choreography generator. It runs in
plain Python on the laptop and does not require ROS or the simulator. Three
clips have been analyzed; both the recordings and their JSON results are
included in `assets/music` so teammates can reproduce the analyses.
Manual beat annotations and F-measure evaluation remain outstanding; the
results below are automatic estimates, not verified musical ground truth.

### Setup

Open a terminal in the project's main folder, the one containing this README.
Create a Python environment, activate it, and install the offline tools:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r libraries/music_tools/requirements.txt
```

Activate it again with `source .venv/bin/activate` whenever you open a new
terminal. In VS Code, select `.venv/bin/python` as the Python interpreter so
the editor can find the installed packages too. The environment is ignored by
Git; teammates should create their own from the requirements file.

For audio decoder system dependencies, see the comments in
`libraries/music_tools/requirements.txt`.

### Analyze a clip

Place WAV recordings in `assets/music`. Keep each recording alongside its
generated JSON result so the analysis can be reproduced from the same audio.

With the environment activated, run:

```sh
PYTHONPATH=libraries/music_tools python -m music_tools.analyze assets/music/heat_waves_clip.wav
```

This writes `assets/music/heat_waves_clip.features.json` beside the recording.
To choose another output filename, add `-o path/to/results.json`.
Running the command again replaces the output file.

To regenerate the other two analyses:

```sh
PYTHONPATH=libraries/music_tools python -m music_tools.analyze assets/music/carrying_you_clip.wav
PYTHONPATH=libraries/music_tools python -m music_tools.analyze assets/music/neon_clip.wav
```

The three WAV recordings are included with their results. The section tests
below generate their own audio and do not need the recordings.

### Current clip results

| Recording | Duration | Detected beats | Median estimated BPM | Estimated sections |
| --- | --- | --- | --- | --- |
| `heat_waves_clip.wav` | 25 s | 67 | 161.5 | A: 0-25 s |
| `carrying_you_clip.wav` | 25 s | 49 | 117.5 | A: 0-10.05 s; B: 10.05-19.57 s; C: 19.57-25 s |
| `neon_clip.wav` | 24 s | 50 | 129.2 | A: 0-9.20 s; B: 9.20-24 s |

Each result has the same filename stem and ends in `.features.json`. BPM in
this table is the median of the file's `tempo_curve`; it is not a separate
JSON field. Beat tracking can follow half or double the intended pulse, so
listen-check the timing before using it to plan a performance.

### What the JSON contains

All timestamps are seconds from the beginning of the clip.

| Field | Format | Meaning |
| --- | --- | --- |
| `beats` | `[time, ...]` | Estimated regular musical pulse |
| `downbeats` | `[time, ...]` | Estimated bar starts; assumes four beats per bar |
| `tempo_curve` | `[[time, bpm], ...]` | Tempo from successive beat gaps, smoothed where enough beats exist |
| `onsets` | `[time, ...]` | Detected beginnings of sounds, including attacks between beats |
| `rms` | `[[time, value], ...]` | Signal energy scaled to 0-1 using this clip's maximum; not absolute loudness |
| `centroid` | `[[time, hz], ...]` | Spectral brightness; higher values indicate more high-frequency content |
| `sections` | `[[start, end, label], ...]` | Estimated passages labelled A, B or C; similar passages may reuse a label |

The analyzer converts audio to mono at 22,050 samples per second and advances
by 512 samples between analysis frames. RMS and centroid output is reduced to
roughly 20 points per second to keep JSON files small.

Section detection compares average sound texture (MFCCs) and log energy in
1.5-second windows on either side of a candidate change. It smooths brief
fluctuations, selects sufficiently strong changes, and keeps each section at
least four seconds long. Clips of eight seconds or less remain one section.
Similar passages share a label, adjacent passages with the same label are
merged, and there are at most three distinct labels. The number of passages
is not fixed by clip length. Thresholds are heuristic: labels do not identify
verses, choruses, instruments, or guaranteed movement choices.

Track C reads these results and chooses movements. Improving section detection
can change its choices without changing its code, but does not guarantee
circles or spins. Clip duration is calculated internally and available as the
last section's end time; there is currently no dedicated duration field.

### Validate Track B

With the environment activated, run the ten section detection tests:

```sh
PYTHONPATH=libraries/music_tools python -m unittest discover -s tests -p test_music_sections.py -v
```

They cover steady tones, silence, stationary noise, recurring passages,
three distinct textures, sustained energy changes, regular beats, brief
accents, minimum section lengths, short clips, overall volume changes, and
the three-label limit. These are synthetic signal checks; they do not replace
manual beat accuracy or real-song section evaluation.


## Track C: choreography schedules

`packages/choreographer/choreographer/generate.py` turns a `features.json` into
a `schedule.json` (design notes and open questions:
[packages/choreographer/OPEN_QUESTIONS.md](packages/choreographer/OPEN_QUESTIONS.md)).
Each clip in `assets/music` has two generated schedules:

| File | Moves | Use |
| --- | --- | --- |
| `<clip>.schedule.json` | full palette: bounce, side_step, circle, spin | **the demo**: with the true-pose hold (the default in `show.launch.py`, see Part A) side_step and circle hold position and are scored in the sim |
| `<clip>.vertical.schedule.json` | bounce (bass-heavy beats) and spin (treble-heavy beats) only | **fallback**: bounce is measured on the bottom ToF and spin on IMU yaw, so it needs no horizontal position (no true pose, or the physical drone) |
| `heat_waves_clip.bounce.schedule.json` | bounces only (`--bounce-only`) | Part D's Heat Waves sync demo on the LX altitude PID, which can only fly z |

How moves are chosen: the beat times give the slots, energy the amplitude, the
spectral centroid at the accent beat picks the bass or treble pattern of the
current palette pair, and the section label picks the pair. Inside a section the
pair rotates every 4 bars (on `downbeats`), so a one-section song still uses
several pairs. A lookahead takes a longer stretch, or starts on the next
downbeat, when that places a long move (circle, side step, spin) that the
shortest stretch would starve; circles may span 16 beats. Details:
`generate.py`'s docstring and `OPEN_QUESTIONS.md` (#12, #13).

Both files are generated for the show's hover altitude, **0.8 m** (`hover_altitude`
in `show.launch.py`, the `--base-altitude` default; at 0.7 m the deeper dips
did not fit above the 0.5 m floor with the 1.25 overshoot margin and became
up-bounces with hovers). Flying at a different altitude needs a schedule
generated with that `--base-altitude`. The CLI reads `assets/config/limits.yaml`
(measured minimum durations) and `assets/config/latency.yaml` (each move's
lead) by default. To regenerate (no ROS needed, NumPy and PyYAML only), e.g.
for heat_waves:

```sh
python3 packages/choreographer/choreographer/generate.py assets/music/heat_waves_clip.features.json \
  -o assets/music/heat_waves_clip.schedule.json
python3 packages/choreographer/choreographer/generate.py assets/music/heat_waves_clip.features.json \
  --vertical-only -o assets/music/heat_waves_clip.vertical.schedule.json
python3 packages/choreographer/choreographer/generate.py assets/music/heat_waves_clip.features.json \
  --bounce-only -o assets/music/heat_waves_clip.bounce.schedule.json
```

The CLI refuses to write a schedule that fails its own validation (limits,
geofence, altitude band with a 1.25 × vertical overshoot margin, end of song,
and FIFO availability at compensated send times). Allow 100 ms between jobs
for the two 20 Hz ticks used to complete and dispatch adjacent moves.
`tests/test_choreographer.py` checks that the checked-in files match the
generator byte for byte, so regenerate them after changing the generator,
`limits.yaml`, `latency.yaml` or a `features.json`. Play one with
`ros2 launch show_runner show.launch.py schedule_path:=$PWD/assets/music/<clip>.schedule.json`
(the launch default is the Heat Waves full-palette file, the demo).

## Part A: movement primitives

`primitives_node` flies the primitives itself with `backend:=mavros` (the
default in `show.launch.py`), using the same interface as
lx-dd-altitude-pid-control: `/mavros/setpoint_attitude/attitude` +
`/thrust` at 20 Hz in PX4 OFFBOARD mode, with arming, touchdown detection and
a ToF-loss failsafe (`mavros_backend.py`). On exit it switches PX4 to AUTO.LAND
and waits up to 40 s for PX4 to disarm by itself. It force-disarms only if that
fails: in the Duckiematrix a force-disarm leaves PX4 unable to arm again until
the virtual drone is restarted. The controller (`flight_control.py`):

* **Altitude:** the LX PID closed on the bottom ToF, plus velocity and
  acceleration feedforward so it follows a moving reference. Each ToF sample
  is compared with the reference at the time it was measured.
* **Yaw:** part of the attitude setpoint; PX4 tracks it.
* **Horizontal:** reference acceleration -> tilt, plus a PD position hold
  when a pose topic is given (`pose_topic`). The drone has no horizontal
  position sensor: without a pose, it drifts 2–8 m per flight in the sim.
  In the Duckiematrix, `matrix_pose_bridge` publishes the simulator's true
  pose on `/matrix/true_pose` (the sim's equivalent of a motion-capture
  system). Both launch files start it and use it by default (`true_pose:=true`;
  pass `true_pose:=false` on the physical drone). The hold feeds back the
  position predicted 0.3 s ahead (`xy_lead_s`), which offsets the sim's
  ~0.3 s delay from tilt command to acceleration.

Gains are in `assets/config/flight.yaml` (`flight_profile:=sim|physical`;
the `physical` section is an untuned placeholder). **The LX's
`altitude_pid_node` must not run at the same time:** both would publish
setpoints. Same renderer rule as the LX: do not touch the Duckiematrix window
while flying.

**Actions** (`drone_interfaces/action/Primitive`, one server per primitive at
`/primitives/<name>`; needs a colcon build):

```sh
ros2 launch drone_primitives primitives_launch.py            # or: dts devel run ... -L primitives
ros2 action send_goal /primitives/takeoff drone_interfaces/action/Primitive '{duration: 6.0}'
ros2 action send_goal /primitives/ascend drone_interfaces/action/Primitive \
  '{params_json: "{\"dz\": 0.2}", duration: 2.0}' --feedback
ros2 action send_goal /primitives/land drone_interfaces/action/Primitive '{}'
```

### Checkpoint: 10 runs in the sim and the parameter sheet

`sim_runner` takes off to 0.8 m (`--altitude`; the checked-in results were
flown at 0.7 m) and flies hover, ascend, descend, bounce, yaw,
spin, translate, side_step and circle (`--runs N` times; `--primitives` picks
a subset). Each move is recorded
(reference, bottom ToF, IMU yaw, thrust, tilt) and the runner writes
`parameter_sheet.yaml/.md`: onset and accent lag (ms), amplitude ratio,
RMS / shape / final error, and minimum duration (needs `--sweep`). With
`--apply assets/config` the measured `response_ms` and `min_duration_s` are
written into `latency.yaml` and `limits.yaml`.

Without building (inside the workspace, same as the LX demo): start the
engine, renderer and virtual drone as in `DEMO_hover_sim.md` step 0, but do
**not** start the PID workbench (Terminal C). Copy this repository into
`/tmp/lx-dd-altitude-pid-control/dancing`, then open the workbench shell
(`dts code workbench -R <ROBOT> --shell`) and run:

```sh
cd /code/src/lx-dd-altitude-pid-control/dancing     # check the mount with: ls /code/src
export PYTHONPATH=$PWD/packages/drone_primitives:$PYTHONPATH
python3 -m drone_primitives.matrix_pose_bridge &    # the simulator's true pose -> /matrix/true_pose
python3 -m drone_primitives.sim_runner --inprocess --flight-config assets/config/flight.yaml \
  --out results/primitives/sim --ros-args -p range_topic:=/<ROBOT>/bottom_tof_driver_node/range \
  -p pose_topic:=/matrix/true_pose
# then a duration sweep for the minimum durations:
python3 -m drone_primitives.sim_runner --inprocess --sweep --runs 0 --flight-config assets/config/flight.yaml \
  --out results/primitives/sim_sweep --ros-args -p range_topic:=/<ROBOT>/bottom_tof_driver_node/range
```

The runner refuses to start if another node publishes setpoints, or if the
ToF does not read the floor. Ctrl-C lands and hands over to AUTO.LAND.

**With the true-pose hold, fly everything in one long flight** (a 10-minute
flight held position within a few cm). PX4 in the sim sometimes loses its
simulated baro and compass right at arming. The flight in the air is not
affected, but PX4 then refuses every later arm ("Arming denied: Resolve system
health failures first" in the `dt-px4` log) until the virtual drone is
restarted and attached again. Copy the code in again after a restart (the
restart clears it).

**Without the hold** (`pose_topic` unset), keep each flight under about 90 s:
the virtual drone drifts and after about 2 minutes reaches the edge of the
`sandbox_drone` map, where the ToF reads uneven ground and finally nothing,
which triggers the failsafe descent. Then fly one run per flight and reset
the world between flights: restart the engine, `dts matrix run`, restart the
virtual drone, then `dts matrix attach`, and wait for PX4's "Ready for takeoff". Re-analyse saved
traces (e.g. both folders together) with
`python3 -m drone_primitives.characterize analyze results/primitives/sim/traces --out ...`.

Offline, before any sim time: `characterize model` flies the same plan on a
model of the virtual drone, calibrated to the Part D runs and the LX demo
([results/primitives/model_calibration.md](results/primitives/model_calibration.md)).
Its sheet is in [results/primitives/model](results/primitives/model/parameter_sheet.md).
It gives expected values only; the checkpoint needs the sim numbers.

### Checkpoint results (Duckiematrix, 10 runs)

Sheet, traces and collection notes:
[results/primitives/duckiematrix](results/primitives/duckiematrix/parameter_sheet.md).
Gains: `sim` profile (k 0.70, kp 0.10, ki 0.05, kd 0.05).

| Move | Accent lag | Amp ratio | Error | Passed | Min duration |
|---|---|---|---|---|---|
| hover 4 s | – | – | 0.8 cm RMS | 10/10 | – |
| ascend 20 cm / 2 s | 97 ± 49 ms | 1.14 | 1.7 cm RMS | 10/10 | not swept |
| descend 20 cm / 2 s | 185 ± 113 ms | 1.18 | 2.7 cm RMS | 9/10 | not swept |
| bounce 15 cm / 2 s | 201 ± 63 ms | 1.15 | 3.6 cm RMS | 8/10 | 1.5 s (sweep) |
| yaw 90° / 2 s | 424 ± 32 ms | 1.09 | 4.3° shape | 10/10 | 1.5 s |
| spin 180° / 4 s | 367 ± 24 ms | 1.00 | 1.9° shape | 10/10 | not swept |

* The accent lags are in `assets/config/latency.yaml` (`response_ms`), where
  the show player uses them to send each move early.
* **Minimum durations:** bounce 1.5 s and yaw 1.5 s, adopted in `limits.yaml`
  by Track C (2026-12-03, `OPEN_QUESTIONS.md` #16).
* **Known limitation, vertical overshoot:** ascend, descend and bounce overshoot
  by about 15 %, and 3 of 20 runs went over the 1.25 amplitude limit. Changing
  `kd` only trades one move against another: at 0.08, ascend and descend are
  clean but bounce overshoots by about 30 %; at 0.03, the loop oscillates.
  Fixing it needs a controller change (e.g. a better vertical speed estimate
  from the 15 Hz ToF), not new gains.
* The physical drone's `flight.yaml` profile is still untuned.

### Checkpoint results: horizontal moves (Duckiematrix, true-pose hold, 10 runs)

Flown with the simulator's true pose (`matrix_pose_bridge`) for the hold and
for the x/y in the traces. Sheet, traces and collection notes (including the
first, untuned checkpoint and the delay measurement):
[results/primitives/duckiematrix_true_pose](results/primitives/duckiematrix_true_pose/parameter_sheet.md).
Hold gains: `xy_kp` 1.2, `xy_kd` 0.6, `xy_lead_s` 0.3, `xy_ff` 0.7.

| Move | Accent lag | Amp ratio | Shape error | Passed | Min duration |
|---|---|---|---|---|---|
| translate 30 cm / 2 s | 373 ± 60 ms | 1.13 | 2.3 cm | 10/10 | 1.0 s |
| side_step 20 cm / 2.5 s | 415 ± 39 ms | 1.02 | 1.6 cm | 10/10 | 2.0 s |
| circle r 20 cm / 6 s | 406 ± 48 ms | 1.07 | 3.1 cm | 10/10 | 4.0 s |

* The accent lags are in `assets/config/latency.yaml` (`response_ms`).
* **Minimum durations:** translate 1.0 s, side_step 2.0 s, circle 4.0 s,
  adopted in `limits.yaml` by Track C (2026-12-08).
* Without the hold the drone drifted 8 m in a 40 s flight; with it, a 75 s
  hover stayed within 1.8 cm of the takeoff point.

## Part D playback and measurement

The bundled fixture has three vertical bounces with target apexes at 2, 6 and
10 seconds. From the repository root, run the deterministic callback simulation:

```sh
python tests/part_d_playback.py --out logs/part_d_model
```

This requires NumPy, PyYAML and SciPy. It runs the player, safety gate and
primitive executor with a virtual clock and in-process message delivery. A
20 Hz altitude model follows the commanded height with an 80 ms first-order
response. The test checks landing, altitude rejection, kill latching and
watchdog hover/land. It writes paired event and range CSVs and prints metrics.
These timings characterize the model only.

### ROS 2 playback

In a sourced ROS 2 workspace with both packages built, launch the same model
in its own ROS domain. Run the following commands in the repository root:

```sh
export ROS_DOMAIN_ID=74
ros2 launch show_runner show.launch.py model_sim:=true \
  schedule_path:="$PWD/assets/schemas/part_d_bounces.json" \
  config_path:="$PWD/assets/config" log_dir:="$PWD/logs/model_ros"
```

In a second sourced shell in the same domain:

```sh
export ROS_DOMAIN_ID=74
ros2 topic pub --once /show/takeoff std_msgs/msg/Empty '{}'
ros2 topic pub --once /show/start_in std_msgs/msg/Float64 '{data: 5.0}'
```

The five-second count-in leaves room for the modeled takeoff. After landing,
stop the launch. For phone playback, take off first, then use the laptop
microphone with the reference audio instead of sending the manual start:

```sh
PYTHONPATH=libraries/music_tools python -m music_tools.listen_sync clip.wav --publish
```

On a Mac, replace `--publish` with `--ros-container NAME` to use an existing
Duckietown container with access to the same ROS graph and domain. The
microphone stays on the laptop. The message carries the estimated Unix time
of the first sample of the song. Synchronize laptop and receiver clocks before
using this path. ROS CLI startup and discovery time then do not shift the song
origin. Commands more than 250 ms late are skipped.

### Evaluate a recording

Set `LOG` to the event CSV from one run:

```sh
LOG=logs/model_ros/show_YYYYMMDD_HHMMSS_microseconds.csv
PYTHONPATH=libraries/music_tools python -m music_tools.sync_eval \
  --log "$LOG" --telemetry "${LOG%.csv}.telemetry.csv" -o "${LOG%.csv}.metrics.json"
```

The telemetry CSV records valid bottom range in meters and song time on receipt
at the player. The evaluator uses that monotonic song time, including transport
and sampling delay, and counts all scheduled non-hover accents. Unmatched
accents count as misses. The 100 ms hit window includes its endpoints.
New vertical show logs include the planned direction and angle. The evaluator
uses each executed bounce's signed ToF peak and each spin's measured yaw
crossing halfway through its commanded turn. The MAVROS backend supplies
`yaw_rad` in the telemetry CSV. Missing feedback and out-of-window accents
remain misses. Inspect `per_move` for send-to-start delay and the observed
offset even when it exceeds 300 ms. Historical vertical logs can use
`--schedule PATH` with the exact schedule flown.

The model publishes only on `/show/model_range`. In Duckiematrix, launch with
`model_sim:=false` and select the vehicle's actual range topic, e.g.
`range_topic:=/piddemo/bottom_tof_driver_node/range`. End-to-end Duckiematrix
playback also requires Track A's primitive executor to drive the virtual flight
controller: that is now primitives_node's MAVROS backend (see "Part A" above);
the checkpoint below predates it and drives the LX PID's `setpoint_z` instead.

### Duckiematrix vertical playback checkpoint

On macOS the command below locates the running PID workbench, copies the test
into it, and retrieves the resulting logs. It also works directly inside the
**piddemo virtual workbench** with this checkout mounted. Start the
altitude lab's PID node with its verified virtual gains and bottom ToF topic.
Leave the controller idle and run the following from this repository in the
same sourced ROS environment (NumPy, PyYAML and SciPy required):

```sh
python3 tests/duckiematrix_playback.py --out logs/duckiematrix
```

The runner starts the production player, safety node and a vertical primitive
executor in one ROS executor. Commands and range measurements travel over ROS
topics. During the three-bounce fixture the executor updates the external PID's
`setpoint_z` parameter. The runner waits for measured hover and touchdown and
evaluates the player CSV against `/piddemo/bottom_tof_driver_node/range`.
Each run writes separate event, range and metrics files. The printed hit rate
is the observed result, including any missed peaks.

The two recorded runs used the same three-bounce schedule and a 10 s takeoff.
With zero compensation, the three measured apexes arrived 514, 444 and 444 ms
late, outside the evaluator's 300 ms matching window. Advancing the bounce
commands by 470 ms brought the offsets to +31.3, +14.2 and +66.5 ms. All three
fell within the 100 ms hit tolerance. This comparison covers one simulated
run per setting.

| Bounce lead | Hits | Recorded events, bottom ToF and evaluator output |
| --- | --- | --- |
| 0 ms | 0/3 | [Baseline run](results/duckiematrix/baseline/) |
| 470 ms | 3/3 | [Compensated run](results/duckiematrix/lead_470ms/) |

### Heat Waves simulation demo (macOS)

With the Duckiematrix renderer and piddemo PID workbench running, use:

```sh
python3 tests/duckiematrix_playback.py --heat-waves --out logs/heat_waves
```

After the virtual drone settles, the runner schedules the song origin four
seconds ahead. The Mac plays the bundled 25 s WAV through its speakers using
afplay. Keep the Mac and workbench clocks synchronized. Reported offsets
compare ToF peaks with the scheduled audio clock; speaker output latency is
unmeasured. This mode runs without a phone or microphone.

The music demo uses the checked-in Heat Waves bounce-only schedule
(`assets/music/heat_waves_clip.bounce.schedule.json`, generated for the show's
0.8 m hover, which this script now also flies; the PID can only fly z, so the
vertical and full schedules with spins are for `show.launch.py`) and
the 201 ms bounce lead from assets/config/latency.yaml. Track A measured
this lead with its own backend. Repeat the simulation to measure sync on
the piddemo PID. The three-bounce calibration fixture keeps its original
0.5 m hover and 470 ms lead.
