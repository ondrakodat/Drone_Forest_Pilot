"""Repeat a warehouse SITL check with a fresh PX4 and Gazebo instance each time."""

import argparse
import json
from math import isfinite
import os
from pathlib import Path
import subprocess
from time import monotonic


ROOT = Path(__file__).resolve().parents[2]


def run_check(compose, check, directory, environment):
    directory.mkdir()
    started = monotonic()
    phase = "startup"
    status = 1
    with (directory / "check.log").open("w", encoding="utf-8") as log:
        try:
            status = subprocess.run(
                [*compose, "up", "-d", "--no-build", "--pull", "never"],
                cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT, timeout=90,
            ).returncode
            if status == 0:
                phase = "flight"
                status = subprocess.run(
                    [*compose, "exec", "-T", "ros", "bash", "/checks/ros-sitl.sh", "bash",
                     "/control-checks/sitl-control-check.sh", check],
                    cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT, timeout=600,
                ).returncode
        except subprocess.TimeoutExpired:
            log.write(f"Timed out during {phase}.\n")
            status = 124
        finally:
            with (directory / "services.log").open("w", encoding="utf-8") as service_log:
                try:
                    subprocess.run([*compose, "logs", "--tail", "80"], cwd=ROOT, env=environment,
                                   stdout=service_log, stderr=subprocess.STDOUT, timeout=20)
                except subprocess.TimeoutExpired:
                    service_log.write("Timed out while collecting Compose logs.\n")
                    service_log.flush()
                finally:
                    subprocess.run([*compose, "down", "--remove-orphans"], cwd=ROOT, env=environment,
                                   stdout=service_log, stderr=subprocess.STDOUT, timeout=30, check=True)
    result = {"phase": phase, "exit_code": status, "elapsed_sec": round(monotonic() - started, 2), "detail": ""}
    lines = (directory / "check.log").read_text(encoding="utf-8", errors="replace").splitlines()
    if status:
        last_line = next((line.strip() for line in reversed(lines) if line.strip()), "")
        result["detail"] = next((line for line in reversed(lines)
                                 if line.startswith(("RuntimeError:", "AssertionError:"))), last_line)
    if check == "live-obstacle":
        prefix = "OBSTACLE_TIMING: "
        for line in lines:
            if line.startswith(prefix):
                result["obstacle_timing"] = json.loads(line.removeprefix(prefix))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new directory for the separate flight logs and summary")
    parser.add_argument("--runs", type=int, default=4)
    parser.add_argument("--check", choices=("live-explore", "live-obstacle"), default="live-explore")
    parser.add_argument("--image", default="forestpilot-phase2:local", help="already built local ROS image")
    parser.add_argument("--mapping-period", type=float, default=0.63, help="occupancy publication period in seconds")
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    if not isfinite(args.mapping_period) or args.mapping_period <= 0:
        parser.error("--mapping-period must be finite and positive")
    output = args.output.resolve()
    output.mkdir(parents=True)
    override = output / "compose.json"
    override.write_text(json.dumps({"services": {"ros": {"image": args.image}}}), encoding="utf-8")
    compose = ["docker", "compose", "-f", str(ROOT / "simulation/compose.yaml"), "-f", str(override),
               "-p", f"forestpilot-warehouse-{os.getpid()}"]
    arrival = args.check == "live-explore"
    environment = os.environ | {
        "FOREST_SCENARIO": "warehouse",
        "FORESTPILOT_MAPPING_LIDAR": "1",
        "FORESTPILOT_LIDAR_SCAN": "panoramic-upper",
        "FORESTPILOT_MAPPING_PERIOD_SEC": str(args.mapping_period),
        "FORESTPILOT_SITL_SENSOR_ONLY": "1",
        "FORESTPILOT_SITL_LOW_LOAD": str(int(arrival)),
        "FORESTPILOT_SITL_COMPACT_RGB": str(int(not arrival)),
        "FORESTPILOT_FOLLOW_TARGET_ID": "0",
        "FORESTPILOT_SITL_OFFBOARD": "0",
    }

    passed = 0
    print(f"Logs at {output}", flush=True)
    with (output / "summary.jsonl").open("w", encoding="utf-8") as summary:
        for index in range(1, args.runs + 1):
            result = run_check(compose, args.check, output / f"run-{index:02}", environment)
            passed += result["exit_code"] == 0
            summary.write(json.dumps({
                "run": index, "check": args.check, "image": args.image, "mapping_period_sec": args.mapping_period,
                **result,
            }) + "\n")
            summary.flush()
            print(f"{index}/{args.runs} {'PASS' if result['exit_code'] == 0 else 'FAIL'} {result['detail']}".rstrip(),
                  flush=True)
    print(f"{args.check} passed {passed}/{args.runs}", flush=True)
    return int(passed != args.runs)


if __name__ == "__main__":
    raise SystemExit(main())
