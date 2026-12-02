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
| `assets/music` | Place test clips here (no copyrighted audio) |
| `launchers/` | `default.sh` (show), `analyze.sh`, `sim.sh` |
| `tests/` | pytest unit tests |
| `dtproject/` | Duckietown project metadata |

## Status

Work in progress. Items that depend on the Duckietown tutorials (setpoint
topic/message, takeoff/land/arm services, simulator commands) are marked `TODO`
in the code.

## Build and run

See the Duckietown docs for `dts devel build` / `dts devel run`.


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
