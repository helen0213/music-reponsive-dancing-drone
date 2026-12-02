# Project status: Week 1 (simulation)

Shared team status. Update your track's rows when something changes. Last full check against the repo: 2026-12-02.

## Week 1 plan: 4 parallel tracks

| Track | Goal | Checkpoint |
| --- | --- | --- |
| **A** Movement primitives | hover, ascend/descend, translate, yaw as ROS 2 actions · patterns bounce, side-step, circle, spin · every move starts/ends at hover, min-jerk trajectories, velocity/acceleration/yaw-rate limits · measure response time, min duration, position error → parameter sheet | every primitive runs 10× in sim within limits; parameter sheet filled |
| **B** Music analysis | 3 clips of 30–60 s (steady tempo, gradual change, abrupt change) · Librosa beats, onsets, tempo over time, RMS, spectral centroid, sections · hand-label beats on 1 clip and score them · export `features.json` per clip | beat F-measure ≥ 0.8; 3 `features.json` files |
| **C** Choreography generator | mapping: beats → timing, energy → size, spectrum → move type, sections → pattern · scale duration to beat gaps, stretch over several beats if too fast · hover between abrupt reversals · check every schedule against the parameter sheet, reject anything over limits | valid `schedule.json` from the fake features file |
| **D** Safety, playback, measurement | safety node (geofence, altitude caps, speed clamp, kill, hover-then-land on link loss) · player (send each command early by the latency offset) · log beat times, command times, drone telemetry on one shared clock · sync script (mean offset, MAE, jitter, hit rate) | fake schedule plays in sim with audio; script prints sync metrics |

## Status per track

### A: Movement primitives (`packages/drone_primitives/`)

| | Item |
| --- | --- |
| ✅ Done | `primitives.py`: hover, ascend, descend, translate, yaw, takeoff, land + bounce, side_step, circle, spin, `build_motion` |
| ✅ Done | `trajectory.py`: min-jerk + `Limits` (velocity/acceleration/yaw-rate clamps, time scaling) |
| ✅ Done | `primitives_node.py`: JSON command topic `show/cmd_safe`, queue, abort / emergency land, 20 Hz setpoint stream |
| 🧪 Tested | no tests for drone_primitives yet |
| ❌ Missing | **main blocker:** `send_setpoint`, `request_arm`, `request_disarm` are TODO no-ops |
| ❌ Missing | ROS 2 actions (a JSON topic is used instead; keep-or-convert pending) |
| ❌ Missing | parameter sheet (M8), 10-run checkpoint (M9) · axis convention TODO in `primitives.py` |

### B: Music analysis (`libraries/music_tools/`)

| | Item |
| --- | --- |
| ✅ Done | `analyze.py` writes `features.json` |
| 🧪 Tested | smoke test only, synthetic click track (117 vs 120 bpm); no saved test |
| ❌ Missing | 3 real clips, hand labels, F-measure script (mir_eval), checkpoint |
| ⚠️ Env | librosa and mir_eval need a laptop venv (`libraries/music_tools/requirements.txt`) |

### C: Choreography generator (`packages/choreographer/`)

| | Item |
| --- | --- |
| ✅ Done | `generate.py`: mapping; beat-slot timing from real beat times; stretches over 1/2/4/8 beats; covered beats reported as "absorbed"; 25 ms overlap slack; reversal hover when one move's end direction opposes the next move's start; bounces alternate up/dip; spins keep one direction per section; limits scale-down / reject; `validate_schedule`; CLI |
| ✅ Done | example inputs: `assets/schemas/features.example.json` (+ `build_features_example.py`), `schedule.example.json` |
| 🧪 Tested | `tests/test_choreographer.py`: 89 passing |
| ✅ Checkpoint | valid `schedule.json` from the fake features file |
| 📝 Open | `packages/choreographer/OPEN_QUESTIONS.md` |
| ⚠️ Note | limits are placeholders until Track A's parameter sheet (M8) |

### D: Safety, playback, measurement (`packages/show_runner/`, `libraries/music_tools/`)

| | Item |
| --- | --- |
| ✅ Done | `safety_logic.py` + `safety_node.py` (position = dead reckoning from commands, not sensors) |
| ✅ Done | `player_logic.py` + `player_node.py` (latency lead, CSV event log; waits for `show/start_in`, does **not** play audio: music plays on a phone) |
| ✅ Done | `launch/show.launch.py`, `music_tools/sync_eval.py`, `listen_sync.py` |
| 🧪 Tested | never run under ROS 2; no saved tests |
| ❌ Missing | telemetry logger (M6), start-signal delivery to the drone (`listen_sync.py` TODO), sim checkpoint (M10) |

## Shared files

| Item | State |
| --- | --- |
| `assets/config/limits.yaml`, `latency.yaml` | all values PLACEHOLDER; Track A fills them after M8 |
| `assets/schemas/` | example features/schedule |
| `tests/` | `conftest.py` puts all packages on `sys.path`; run `python3 -m pytest tests -q` |
| `launchers/analyze.sh`, `launchers/sim.sh` | ❌ listed in the README, not written yet |

## Sim status

- ✅ Setup works: `dts`, the `dt-duckiematrix` and `dt-virtual-device` (ente) images, virtual drone `vdd24` (DD24). The 3D view runs in a browser tab.
- ❌ **Open question, the biggest project risk:** does vdd24 accept position setpoints, or only attitude + thrust?
  - The Duckietown tutorials document only `/mavros/setpoint_attitude/attitude` + `/mavros/setpoint_attitude/thrust` (~20 Hz, altitude loop on the bottom ToF range).
  - If attitude + thrust is the only option, Track A needs a position controller, which is much bigger than M5's estimate.
- Proposed: a short read-only discovery session (list MAVROS topics, services and modes, plus the pose topic for M6), written up as `docs/sim-interface.md`.

## Tasks

| # | Track | Task | Checkpoint it serves | Est. | Needs sim | Status |
| --- | --- | --- | --- | --- | --- | --- |
| M1 | C/D | `limits.yaml`, `latency.yaml`, example features/schedule | C | 20 min | no | ✅ |
| M2 | C | `tests/test_choreographer.py` | **C ✔** | 30 min | no | ✅ |
| C-fix | C | beat-slot timing, absorbed beats, 8-beat stretch, end-vs-start reversals, alternating bounces | C | n/a | no | ✅ |
| M3 | B | 3 copyright-free clips (steady / gradual / abrupt), librosa venv, 3 `features.json` | B | 30 min | no | |
| M4 | B | hand-label beats on 1 clip, `score_beats.py` (mir_eval), F ≥ 0.8 | **B ✔** | 30 min | no | |
| M5 | A | `send_setpoint` / `request_arm` / `request_disarm` (depends on the sim question above) | A blocker | 45 min+ | yes | |
| M6 | D | telemetry logger: drone pose to CSV on the player's monotonic clock | D | 25 min | yes | |
| M7 | A/D | run all nodes and `show.launch.py` in sim, fix crashes | A, D | 40 min | yes | |
| M8 | A | measure response time, min duration and position error → parameter sheet → `limits.yaml` / `latency.yaml` | A, C | 40 min | yes | |
| M9 | A | 10 runs per primitive in sim, all within limits | **A ✔** | 30 min | yes | |
| M10 | D | fake schedule + audio in sim, `sync_eval` prints metrics | **D ✔** | 30 min | yes | |
| ⏩ M11 | all | remaining tests: SafetyLogic, player_logic, sync_eval loaders, analyze on a click track, build_motion | none | 45 min | no | |
| ⏩ M12 | A | decide: keep the JSON topic (document the deviation) or convert to ROS 2 actions | spec | 10 min | no | |

⏩ = can be skipped without replanning.

## Team decisions

- 2026-12-02: M5 and M8 are owned by Track A. Track C is not blocked by them; only the real limits wait on M8.
- 2026-12-02: Track C design: beat-slot timing, 8-beat stretches, end-vs-start reversal hovers, alternating bounces, one spin direction per section.
- ⏳ Pending: JSON topic vs ROS 2 actions (suggested: keep the topic and document the deviation).
- ⏳ Pending: end-of-song check needs the clip length in `features.json` (Track B ↔ C contract change).
