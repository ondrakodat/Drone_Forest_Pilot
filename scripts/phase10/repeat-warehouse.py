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


def read_resources(compose, environment, service="ros"):
    result = subprocess.run(
        [*compose, "exec", "-T", service, "cat", "/sys/fs/cgroup/cpu.max", "/sys/fs/cgroup/memory.max",
         "/sys/fs/cgroup/memory.swap.max", "/sys/fs/cgroup/memory.peak", "/sys/fs/cgroup/cpu.stat",
         "/sys/fs/cgroup/memory.events"],
        cwd=ROOT, env=environment, capture_output=True, text=True, timeout=15, check=True,
    )
    cpu_max, memory_max, swap_max, memory_peak, *counters = result.stdout.splitlines()
    quota, period = cpu_max.split()
    counters = dict(line.split() for line in counters)
    return {
        "cpu_limit": None if quota == "max" else int(quota) / int(period),
        "cpu_period_us": int(period),
        "memory_limit_mib": None if memory_max == "max" else int(memory_max) / 2**20,
        "swap_limit_mib": None if swap_max == "max" else int(swap_max) / 2**20,
        "memory_peak_mib": round(int(memory_peak) / 2**20, 1),
        "cpu_usage_sec": round(int(counters["usage_usec"]) / 1e6, 3),
        "cpu_periods": int(counters["nr_periods"]),
        "cpu_throttled_periods": int(counters["nr_throttled"]),
        "oom_kills": int(counters["oom_kill"]),
    }


def run_check(compose, check, directory, environment, *, profile_resources=False):
    directory.mkdir()
    started = monotonic()
    phase = "startup"
    status = 1
    cleanup_status = 0
    resources = None
    sitl_resources = None
    resource_error = None
    trace_env = ["-e", "FORESTPILOT_TRACE_REVALIDATION=true"] if environment.get(
        "FORESTPILOT_TRACE_REVALIDATION") == "true" else []
    with (directory / "check.log").open("w", encoding="utf-8") as log:
        try:
            status = subprocess.run(
                [*compose, "up", "-d", "--no-build", "--pull", "never"],
                cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT, timeout=90,
            ).returncode
            if status == 0:
                phase = "flight"
                status = subprocess.run(
                    [*compose, "exec", "-T", *trace_env, "ros", "bash", "/checks/ros-sitl.sh", "bash",
                     "/control-checks/sitl-control-check.sh", check],
                    cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT, timeout=600,
                ).returncode
        except subprocess.TimeoutExpired:
            log.write(f"Timed out during {phase}.\n")
            status = 124
        finally:
            with (directory / "services.log").open("w", encoding="utf-8") as service_log:
                try:
                    if profile_resources and phase == "flight":
                        try:
                            resources = read_resources(compose, environment)
                            if check == "course-speed":
                                sitl_resources = read_resources(compose, environment, "sitl")
                                for stats, cap in ((resources, 1400), (sitl_resources, 2400)):
                                    if (stats["memory_limit_mib"] != cap or stats["swap_limit_mib"] != 0
                                            or stats["oom_kills"]):
                                        raise ValueError("speed track memory budget not enforced or OOM kill detected")
                        except (subprocess.SubprocessError, ValueError, KeyError) as error:
                            stderr = error.stderr if isinstance(error, subprocess.CalledProcessError) else None
                            resource_error = (stderr or str(error)).strip()
                            if status == 0:
                                phase, status = "resources", 1
                                log.write(f"Resource counters unavailable: {resource_error}\n")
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
    if resources is not None:
        result["ros_resources"] = resources
    if sitl_resources is not None:
        result["sitl_resources"] = sitl_resources
        result["combined_peak_upper_mib"] = round(resources["memory_peak_mib"] + sitl_resources["memory_peak_mib"], 1)
    if resource_error is not None:
        result["ros_resource_error"] = resource_error
    lines = (directory / "check.log").read_text(encoding="utf-8", errors="replace").splitlines()
    for prefix, filename, count in (
        ("REVALIDATION_TIMING: ", "revalidation-timing.jsonl", "revalidation_attempts"),
        ("PLANNER_LEASE_REJECTION: ", "planner-lease-rejections.jsonl", "planner_lease_rejections"),
        ("PLANNER_WITHDRAWAL: ", "planner-withdrawals.jsonl", "planner_withdrawals"),
        ("OFFBOARD_INHIBITION: ", "offboard-inhibitions.jsonl", "offboard_inhibitions"),
    ):
        rows = [line.removeprefix(prefix) for line in lines if line.startswith(prefix)]
        if rows:
            (directory / filename).write_text("\n".join(rows) + "\n", encoding="utf-8")
            result[count] = len(rows)
    if status:
        detail_lines = ((directory / "services.log").read_text(encoding="utf-8", errors="replace").splitlines()
                        if phase == "cleanup" else lines)
        last_line = next((line.strip() for line in reversed(detail_lines) if line.strip()), "")
        result["detail"] = next((line for line in reversed(lines)
                                 if line.startswith(("RuntimeError:", "AssertionError:"))), last_line)
    timing_output = {"course-speed": ("SPEED_TRACK: ", "speed_track"),
                     "live-obstacle": ("OBSTACLE_TIMING: ", "obstacle_timing"),
                     "live-explore": ("LIVE_EXPLORE_TIMING: ", "exploration_timing")}
    if check in timing_output:
        prefix, name = timing_output[check]
        for line in lines:
            if line.startswith(prefix):
                result[name] = json.loads(line.removeprefix(prefix))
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
    parser.add_argument("--sim-rate", type=float, help="Gazebo real-time factor target for live-explore (default: 0.5)")
    parser.add_argument("--ros-cpus", type=float, help="CPU quota for the ROS service in logical-core equivalents")
    parser.add_argument("--ros-cpu-period-us", type=int, help="CPU quota period in microseconds (requires --ros-cpus)")
    parser.add_argument("--ros-memory-mib", type=int, help="ROS service memory limit in MiB, with swap disabled")
    parser.add_argument("--trace-revalidation", action="store_true", help="record map-revalidation stage timings")
    args = parser.parse_args()
    if args.runs < 1:
        parser.error("--runs must be positive")
    if not isfinite(args.mapping_period) or args.mapping_period <= 0:
        parser.error("--mapping-period must be finite and positive")
    low_load = args.check == "live-explore"
    sim_rate = args.sim_rate
    if sim_rate is not None:
        if not low_load:
            parser.error("--sim-rate is available for live-explore")
        if not isfinite(sim_rate) or sim_rate <= 0:
            parser.error("--sim-rate must be finite and positive")
    elif low_load:
        sim_rate = 0.5
    if args.ros_cpus is not None and (not isfinite(args.ros_cpus) or args.ros_cpus <= 0):
        parser.error("--ros-cpus must be finite and positive")
    cpu_quota = None
    if args.ros_cpu_period_us is not None:
        if args.ros_cpus is None or args.ros_cpu_period_us <= 0:
            parser.error("--ros-cpu-period-us must be positive and requires --ros-cpus")
        cpu_quota = round(args.ros_cpus * args.ros_cpu_period_us)
        if cpu_quota <= 0:
            parser.error("the requested CPU quota must round to at least one microsecond")
    if args.ros_memory_mib is not None and args.ros_memory_mib <= 0:
        parser.error("--ros-memory-mib must be positive")
    speed_track = args.check == "course-speed"
    if speed_track:
        if args.ros_memory_mib is not None:
            parser.error("course-speed uses a fixed combined memory budget")
        args.ros_memory_mib = 1400
        sim_rate = 1.0
    output = args.output.resolve()
    output.mkdir(parents=True)
    override = output / "compose.json"
    ros = {"image": args.image}
    if cpu_quota is not None:
        ros.update(cpu_period=args.ros_cpu_period_us, cpu_quota=cpu_quota)
    elif args.ros_cpus is not None:
        ros["cpus"] = args.ros_cpus
    if args.ros_memory_mib is not None:
        memory = f"{args.ros_memory_mib}m"
        ros.update(mem_limit=memory, memswap_limit=memory)
    profile_resources = args.ros_cpus is not None or args.ros_memory_mib is not None
    services = {"ros": ros}
    if speed_track:
        services["sitl"] = {"mem_limit": "2400m", "memswap_limit": "2400m",
                            "environment": {"PX4_PARAM_MPC_XY_P": "1.8", "PX4_PARAM_MPC_XY_VEL_P_ACC": "3.5",
                                            "PX4_PARAM_MPC_XY_VEL_D_ACC": "0.1"}}
    override.write_text(json.dumps({"services": services}), encoding="utf-8")
    compose = ["docker", "compose", "-f", str(ROOT / "simulation/compose.yaml"), "-f", str(override),
               "-p", f"forestpilot-warehouse-{os.getpid()}"]
    suites = {"course": SPATIAL_CHECKS, "forest": FOREST_CHECKS}
    checks = suites.get(args.check, (args.check,))
    prepared = checks[0] in COURSE_CHECKS
    environment = os.environ | {
        "FOREST_SCENARIO": "warehouse",
        "FORESTPILOT_MAPPING_LIDAR": str(int(not prepared)),
        "FORESTPILOT_LIDAR_SCAN": "panoramic-upper",
        "FORESTPILOT_MAPPING_PERIOD_SEC": "" if prepared else str(args.mapping_period),
        "FORESTPILOT_SITL_SENSOR_ONLY": "1",
        "FORESTPILOT_SITL_LOW_LOAD": str(int(low_load)),
        "FORESTPILOT_SITL_LOW_LOAD_RATE": "" if sim_rate is None else str(sim_rate),
        "FORESTPILOT_SITL_COMPACT_RGB": str(int(not prepared and not low_load)),
        "FORESTPILOT_FOLLOW_TARGET_ID": "0",
        "FORESTPILOT_SITL_OFFBOARD": "0",
        "FORESTPILOT_TRACE_REVALIDATION": "true" if args.trace_revalidation else "false",
    }

    passed = 0
    total = args.runs * len(checks)
    print(f"Logs at {output}", flush=True)
    with (output / "summary.jsonl").open("w", encoding="utf-8") as summary:
        for index in range(1, total + 1):
            check = checks[(index - 1) % len(checks)]
            if prepared:
                environment["FOREST_SCENARIO"] = scenario_for(check)
            result = run_check(compose, check, output / f"run-{index:02}", environment,
                               profile_resources=profile_resources)
            passed += result["exit_code"] == 0
            summary.write(json.dumps({
                "run": index, "check": check, "image": args.image,
                "mapping_period_sec": None if prepared else args.mapping_period,
                "target_sim_rate": sim_rate,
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
