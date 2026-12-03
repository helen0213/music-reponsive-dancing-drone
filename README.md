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
  player_node --> safety_node --> primitives_node --> send_setpoint (TODO)
   schedule on     geofence,       min-jerk
   one monotonic   altitude,       setpoint
   clock + CSV log speed, kill,    streams
                   0.5 s watchdog
```

The player runs on the drone so Wi-Fi jitter only affects the single start
signal, and the safety node can still land the drone if the link drops.

## Layout

| Path | Contents |
| --- | --- |
| `packages/drone_primitives` | Movement primitives, patterns, min-jerk trajectories |
| `packages/choreographer` | `generate.py`: features.json -> schedule.json |
| `packages/show_runner` | `safety_node`, `player_node`, `show.launch.py` |
| `libraries/music_tools` | Laptop-only tools: `analyze.py`, `sync_eval.py`, `listen_sync.py` (plain Python, not in the drone image; see its `requirements.txt`) |
| `assets/config` | `limits.yaml`, `latency.yaml` |
| `assets/schemas` | Example `features.json` / `schedule.json` |
| `assets/music` | Three WAV clips and their generated `*.features.json` analyses |
| `launchers/` | `default.sh` (show), `analyze.sh`, `sim.sh` |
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
Use the vertical fixture to evaluate bounce apexes. Side steps, circles and
spins require a corresponding horizontal or yaw signal.

The model publishes only on `/show/model_range`. In Duckiematrix, launch with
`model_sim:=false` and select the vehicle's actual range topic, e.g.
`range_topic:=/piddemo/bottom_tof_driver_node/range`. End-to-end Duckiematrix
playback also requires Track A's primitive executor to drive the virtual flight
controller. Its current `send_setpoint` method is a stub.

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
