"""Forward the checkpoint from macOS to the altitude workbench inside piddemo."""
import io
import json
import shlex
import subprocess
import tarfile
import time
import wave
from pathlib import Path

ROBOT = "dts-virtual-piddemo"
WORKBENCH = "dts-run-dd-altitude-pid-control"


def run_from_mac(root, out, heat_waves=False):
    song = root / "assets/music/heat_waves_clip.wav"
    if heat_waves:
        with wave.open(str(song)) as wav:
            if not wav.getnframes():
                raise ValueError("Empty Heat Waves recording")
    def running(docker, container):
        check = subprocess.run([*docker, "inspect", "--format", "{{.State.Running}}", container],
                               capture_output=True, text=True)
        return check.returncode == 0 and check.stdout.strip() == "true"

    docker = ["docker"]
    subprocess.run([*docker, "info", "--format", "{{.ServerVersion}}"], check=True)
    if not running(docker, WORKBENCH):
        if not running(docker, ROBOT):
            raise SystemExit("piddemo is stopped or missing. Start the Duckiematrix virtual robot and attach it to sandbox_drone first.")
        networks = json.loads(subprocess.check_output(
            ["docker", "inspect", "--format", "{{json .NetworkSettings.Networks}}", ROBOT], text=True))
        # DTS connects the Mac Docker client to the virtual robot's own daemon.
        candidates = [["docker", "-H", f"tcp://{net['IPAddress']}:2375"]
                      for net in networks.values() if net.get("IPAddress")]
        candidates.append(["docker", "exec", "-i", ROBOT, "docker"])
        errors = []
        listing = None
        for candidate in candidates:
            try:
                listing = subprocess.run([*candidate, "ps", "--format", "{{.Names}}"],
                                         timeout=5, capture_output=True, text=True)
            except subprocess.TimeoutExpired:
                errors.append("Timed out contacting the virtual robot's Docker daemon.")
                continue
            if listing.returncode == 0:
                docker = candidate
                break
            errors.append(listing.stderr.strip() or listing.stdout.strip())
        else:
            raise SystemExit("Cannot list containers inside piddemo:\n" + "\n".join(errors))
        if WORKBENCH not in listing.stdout.splitlines():
            raise SystemExit("Start the PID workbench in another Mac terminal and leave it running:\n"
                             f"cd {shlex.quote(str(root.parent / 'lx-dd-altitude-pid-control'))} && dts code workbench -R piddemo")

    remote = [*docker, "exec", "-i", WORKBENCH]
    # Confirm the target before staging or running anything.
    subprocess.run([*remote, "bash", "-c", 'test "$VEHICLE_NAME" = piddemo && '
                    'test "$(cat /data/config/robot_hardware)" = virtual'], check=True)
    stage = subprocess.check_output([*remote, "mktemp", "-d", "/tmp/part-d.XXXXXXXX"], text=True).strip()
    source = io.BytesIO()
    with tarfile.open(fileobj=source, mode="w:gz") as archive:
        for folder in ("packages/show_runner/show_runner", "packages/drone_primitives/drone_primitives",
                       "libraries/music_tools/music_tools"):
            for file in (root / folder).glob("*.py"):
                archive.add(file, arcname=str(file.relative_to(root)))
        if heat_waves:
            for path in ("assets/music/heat_waves_clip.vertical.schedule.json", "assets/config/latency.yaml", "assets/config/limits.yaml"):
                archive.add(root / path, arcname=path)
        for file in ("tests/duckiematrix_playback.py", "tests/duckiematrix_config/latency.yaml",
                     "assets/schemas/part_d_bounces.json"):
            archive.add(root / file, arcname=file)
    subprocess.run([*remote, "tar", "-xzf", "-", "-C", stage], input=source.getvalue(), check=True)
    print(f"Running in {WORKBENCH} on piddemo. Workbench output: {stage}/logs", flush=True)
    try:
        command = [*remote, "bash", "-c",
                        'if [ -f /environment.sh ]; then source /environment.sh; fi\n'
                        'if [ -f /code/install/setup.bash ]; then source /code/install/setup.bash; fi\n'
                        'cd "$1" && mkdir -p logs && exec python3 tests/duckiematrix_playback.py --out logs "${@:2}"',
                        "bash", stage]
        if heat_waves:
            with subprocess.Popen([*command, "--heat-waves"], stdout=subprocess.PIPE,
                                  text=True, bufsize=1) as run:
                audio = None
                try:
                    for line in run.stdout:
                        print(line, end="", flush=True)
                        if line.startswith("AUDIO_START_AT "):
                            delay = float(line.split()[1]) - time.time()
                            if not 0 < delay <= 5:
                                raise RuntimeError("Audio countdown missed; check Mac and workbench clocks")
                            time.sleep(delay)
                            audio = subprocess.Popen(["/usr/bin/afplay", str(song)])
                    if run.wait() or audio is None or audio.wait():
                        raise RuntimeError("Music demo or audio playback did not finish")
                finally:
                    if audio is not None and audio.poll() is None:
                        audio.terminate()
        else:
            subprocess.run(command, check=True)
    finally:
        # Keep the original logs in the workbench too, including failed attempts.
        data = subprocess.run([*remote, "tar", "-czf", "-", "-C", stage + "/logs", "."],
                              capture_output=True)
        if data.returncode == 0:
            out.mkdir(parents=True, exist_ok=True)
            with tarfile.open(fileobj=io.BytesIO(data.stdout), mode="r:gz") as archive:
                for member in archive:
                    name = Path(member.name).name
                    if member.isfile() and name.startswith("show_") and name.endswith((".csv", ".json")):
                        with (out / name).open("xb") as output:
                            output.write(archive.extractfile(member).read())
                        print(out / name)
