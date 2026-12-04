"""Repeat warehouse or prepared course checks with fresh PX4 and Gazebo instances."""

import argparse
import json
from math import isfinite
import os
from pathlib import Path
import subprocess
from time import monotonic

from prepared_course import COURSE_CHECKS, FOREST_CHECKS, SPATIAL_CHECKS, TRACED_CHECKS, scenario_for

ROOT = Path(__file__).resolve().parents[2]


def run_check(compose, check, directory, environment):
    directory.mkdir()
    started = monotonic()
    phase = "startup"
    status = 1
    cleanup_status = 0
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
                    try:
                        cleanup_status = subprocess.run(
                            [*compose, "down", "--remove-orphans"], cwd=ROOT, env=environment,
                            stdout=service_log, stderr=subprocess.STDOUT, timeout=30,
                        ).returncode
                    except subprocess.TimeoutExpired:
                        service_log.write("Timed out while removing the Compose instance.\n")
                        cleanup_status = 124
    if cleanup_status and status == 0:
        phase, status = "cleanup", cleanup_status
    result = {"phase": phase, "exit_code": status, "elapsed_sec": round(monotonic() - started, 2), "detail": ""}
    if cleanup_status:
        result["cleanup_exit_code"] = cleanup_status
    lines = (directory / "check.log").read_text(encoding="utf-8", errors="replace").splitlines()
    if status:
        detail_lines = ((directory / "services.log").read_text(encoding="utf-8", errors="replace").splitlines()
                        if phase == "cleanup" else lines)
        last_line = next((line.strip() for line in reversed(detail_lines) if line.strip()), "")
        result["detail"] = next((line for line in reversed(lines)
                                 if line.startswith(("RuntimeError:", "AssertionError:"))), last_line)
    if check == "live-obstacle":
        prefix = "OBSTACLE_TIMING: "
        for line in lines:
            if line.startswith(prefix):
                result["obstacle_timing"] = json.loads(line.removeprefix(prefix))
    if check in TRACED_CHECKS:
        prefix = "COURSE_CHAIN: "
        for line in lines:
            if line.startswith(prefix):
                trace = json.loads(line.removeprefix(prefix))
                (directory / "course-trace.json").write_text(json.dumps(trace, indent=2) + "\n", encoding="utf-8")
                result["course_chain"] = {name: trace[name] for name in (
                    "checkpoint_errors_m", "net_displacement_m", "vertical_displacements_m", "handoffs_ms",
                )}
                if "checkpoint_distance_m" in trace:
                    result["course_chain"]["checkpoint_distance_m"] = trace["checkpoint_distance_m"]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new directory for the separate flight logs and summary")
    parser.add_argument("--runs", type=int, default=4)
    parser.add_argument("--check", choices=("live-explore", "live-obstacle", "course", "forest", *COURSE_CHECKS),
                        default="live-explore")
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
    suites = {"course": SPATIAL_CHECKS, "forest": FOREST_CHECKS}
    checks = suites.get(args.check, (args.check,))
    prepared = checks[0] in COURSE_CHECKS
    low_load = args.check == "live-explore"
    environment = os.environ | {
        "FOREST_SCENARIO": "warehouse",
        "FORESTPILOT_MAPPING_LIDAR": str(int(not prepared)),
        "FORESTPILOT_LIDAR_SCAN": "panoramic-upper",
        "FORESTPILOT_MAPPING_PERIOD_SEC": "" if prepared else str(args.mapping_period),
        "FORESTPILOT_SITL_SENSOR_ONLY": "1",
        "FORESTPILOT_SITL_LOW_LOAD": str(int(low_load)),
        "FORESTPILOT_SITL_COMPACT_RGB": str(int(not prepared and not low_load)),
        "FORESTPILOT_FOLLOW_TARGET_ID": "0",
        "FORESTPILOT_SITL_OFFBOARD": "0",
    }

    passed = 0
    total = args.runs * len(checks)
    print(f"Logs at {output}", flush=True)
    with (output / "summary.jsonl").open("w", encoding="utf-8") as summary:
        for index in range(1, total + 1):
            check = checks[(index - 1) % len(checks)]
            if prepared:
                environment["FOREST_SCENARIO"] = scenario_for(check)
            result = run_check(compose, check, output / f"run-{index:02}", environment)
            passed += result["exit_code"] == 0
            summary.write(json.dumps({
                "run": index, "check": check, "image": args.image,
                "mapping_period_sec": None if prepared else args.mapping_period,
                **result,
            }) + "\n")
            summary.flush()
            print(f"{index}/{total} {check} {'PASS' if result['exit_code'] == 0 else 'FAIL'} {result['detail']}".rstrip(),
                  flush=True)
            if result.get("cleanup_exit_code"):
                print("Stopping the series because Compose cleanup failed. See services.log.", flush=True)
                break
    print(f"{args.check} passed {passed}/{total}", flush=True)
    return int(passed != total)


if __name__ == "__main__":
    raise SystemExit(main())
