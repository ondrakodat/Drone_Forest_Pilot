"""Sweep approach speeds on a 100 m model using a measured ROS replay budget."""

import argparse
import json
import re
from bisect import bisect_right
from dataclasses import dataclass
from math import atan2, ceil, dist, hypot, radians
from pathlib import Path
from time import perf_counter_ns

import yaml
from forestpilot_planning.local_motion import MotionLimits, Sample, brake, rest_to_rest

from record_forest_replay import box_limits, integrate_recording, inverse_direction, ray_entry, scan_building


TRACK_M = 100.0
START_Y = -50.0
ALTITUDE = 1.6
SCAN_PHASES = 12
LIDAR_HZ = 12
STEP_KMH = 0.5
REFERENCE_KMH = 42.0
IDENTITY = (0.0, 0.0, 0.0, 1.0)
MS = 1_000
NS = 1_000_000_000
CORRIDOR_HALF_WIDTH = 3.0
LANES = (-1.20, 1.20)
OBSTACLE_MARKERS = (23.0, 49.0, 75.0)
ZERO = (0.0, 0.0, 0.0)


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")


def read_measurement(path):
    text = path.read_text(encoding="utf-8-sig")
    timing = next((json.loads(line) for line in text.splitlines() if line.startswith('{"clock_to_wall_ratio"')), None)
    kernel = re.search(r"VOXEL_TIMING: .*? p95_ms=(\d+\.\d+)", text)
    if timing is None or kernel is None or not timing["map_diagnostic_to_candidate_ms"]:
        raise ValueError("Run the warehouse ROS bag replay and fused voxel benchmark before the speed sweep.")

    def message_count(topic):
        found = re.search(rf"Topic: /forestpilot/input/{topic} \| Type: .*? \| Count: (\d+)", text)
        if found is None:
            raise ValueError(f"Bag info is missing for {topic}")
        return int(found.group(1))

    elapsed = timing["sim_seconds"]
    return {
        "seconds": elapsed,
        "clockToWall": timing["clock_to_wall_ratio"],
        "lidarHz": round(message_count("lidar/points") / elapsed, 3),
        "depthHz": round(message_count("camera/depth/image_raw") / elapsed, 3),
        "mapHz": round(timing["map_updates"] / elapsed, 3),
        "mapUpdates": timing["map_updates"],
        "fusedUpdates": timing["fused_updates"],
        "mapAgeP95Ms": timing["map_acquisition_age_ms"]["p95"],
        "rayP95Ms": timing["ray_update_ms"]["p95"],
        "kernelP95Ms": float(kernel[1]),
        "candidateP95Ms": timing["map_diagnostic_to_candidate_ms"]["p95"],
        "candidateSamples": timing["map_diagnostic_to_candidate_ms"]["samples"],
    }


def world_for(track_reserve):
    end = START_Y + TRACK_M + track_reserve
    left, right, back, top = -CORRIDOR_HALF_WIDTH, CORRIDOR_HALF_WIDTH, -53.0, 4.4
    span = end - back
    mid = (back + end) / 2
    width = right - left
    boxes = [
        {"center": [0, end + 0.1, top / 2], "size": [width, 0.2, top], "kind": "shell"},
        {"center": [0, back - 0.1, top / 2], "size": [width, 0.2, top], "kind": "shell"},
        {"center": [0, mid, top + 0.1], "size": [width + 0.4, span + 0.4, 0.2], "kind": "ceiling"},
    ]
    for wall in (left - 0.1, right + 0.1):
        boxes.append({"center": [wall, mid, top / 2], "size": [0.2, span + 0.4, top], "kind": "shell"})
    for i, marker in enumerate(OBSTACLE_MARKERS):
        # Alternate which side is blocked, with usable sense and stopping space between barriers.
        boxes.append({"center": [(-1) ** i * (right - 0.2) / 2, START_Y + marker + 0.6, top / 2],
                      "size": [right + 0.2, 1.2, top], "kind": "barrier"})
    return {"layout": "building", "seed": 100, "trees": [], "bounds": [left, right, back, end, top], "boxes": boxes}


@dataclass(frozen=True)
class Maneuver:
    marker: float
    detected: float
    start: float
    entry: float
    exit: float
    target: float
    samples: tuple


def at_time(samples, seconds, axis):
    elapsed = seconds * NS
    index = bisect_right(samples, elapsed, key=lambda sample: sample.elapsed_ns)
    if index == 0 or index == len(samples):
        sample = samples[0 if index == 0 else -1]
        return sample.position[axis], sample.velocity[axis]
    a, b = samples[index - 1:index + 1]
    factor = (elapsed - a.elapsed_ns) / (b.elapsed_ns - a.elapsed_ns)
    return (a.position[axis] + factor * (b.position[axis] - a.position[axis]),
            a.velocity[axis] + factor * (b.velocity[axis] - a.velocity[axis]))


@dataclass(frozen=True)
class Phase:
    speed: float
    finish: float
    reached: float
    margin: float
    avoided: int
    maneuvers: tuple
    failure: str = ""
    wall_seen: float | None = None
    brake_start: float | None = None
    brake_samples: tuple = ()

    def motion(self, time):
        x, side_speed = 0.0, 0.0
        for move in self.maneuvers:
            if time < move.start or not move.samples:
                break
            x, side_speed = at_time(move.samples, time - move.start, 0)
        forward_speed = self.speed
        travel = forward_speed * time
        if self.brake_start is not None and time >= self.brake_start:
            braking_travel, forward_speed = at_time(self.brake_samples, time - self.brake_start, 1)
            travel = self.brake_start * self.speed + braking_travel
        return (x, START_Y + travel, ALTITUDE), travel, hypot(side_speed, forward_speed)


def scan_at_or_after(time, offset):
    step = max(0, ceil((time - offset) * LIDAR_HZ - 1e-10))
    return step / LIDAR_HZ + offset


def sees_free_lane(x, y, lane, front, range_m, reserve, obstacles):
    # Test the corridor at the detected face. Later clearance checks include the whole barrier.
    for target_x in (lane - reserve, lane, lane + reserve):
        direction = (target_x - x, front + 0.04 - y, 0.0)
        if hypot(*direction) > range_m or abs(atan2(direction[0], direction[1])) > radians(74):
            return False
        inverse = inverse_direction(direction)
        if any(ray_entry(limits, (x, y, ALTITUDE), inverse, 1.0) is not None for limits in obstacles):
            return False
    return True


def clearance_at(x, limits, reserve):
    low, high = limits[0]
    return max(low - x, x - high) - reserve


def run_phase(speed, offset, range_m, reserve, wall, obstacles, delay, limits, braking):
    x = 0.0
    moves = []
    worst_margin = float("inf")
    for marker, obstacle in zip(OBSTACLE_MARKERS, obstacles):
        front, back = obstacle[1]
        first_possible = (front - START_Y - range_m) / speed
        detected = scan_at_or_after(first_possible, offset)
        if moves and moves[-1].samples and moves[-1].start + moves[-1].samples[-1].elapsed_ns / NS > detected:
            raise RuntimeError("The next barrier enters sensing range before the prior maneuver settles.")
        entry = (front - reserve - START_Y) / speed
        exit = (back + reserve - START_Y) / speed
        if ray_entry(obstacle, (x, START_Y + speed * detected, ALTITUDE), (None, 1.0, None), range_m + 1e-9) is None:
            raise RuntimeError("The expected forward ray did not hit the next barrier.")
        observed = detected
        target = None
        while observed + delay < entry:
            visible_y = START_Y + speed * observed
            target = next((lane for lane in sorted(LANES, key=lambda lane: abs(lane - x))
                           if sees_free_lane(x, visible_y, lane, front, range_m, reserve, obstacles)), None)
            if target is not None:
                break
            observed += 1 / LIDAR_HZ

        samples = ()
        start = observed + delay
        entry_x = x
        if target is not None:
            initial = Sample(0, (x, 0.0, 0.0), IDENTITY, ZERO, ZERO)
            samples = (initial, *rest_to_rest(initial, (target, 0.0, 0.0), IDENTITY, limits, limits.max_path_points - 1))
            entry_x, _ = at_time(samples, entry - start, 0)
        move = Maneuver(marker, detected, start, entry, exit, target if target is not None else x, samples)
        moves.append(move)
        margin = clearance_at(entry_x, obstacle, reserve)
        worst_margin = min(worst_margin, margin)
        if margin < 0.0001:
            return Phase(speed, entry, speed * entry, worst_margin, len(moves) - 1, tuple(moves), "avoidance")
        # The lateral segment is monotone. Once it clears the front envelope it stays clear
        # until the rear edge, and the next barrier is beyond the settled lane's sensing range.
        x = target if target is not None else x

    wall_seen = scan_at_or_after((wall[1][0] - START_Y - range_m) / speed, offset)
    if ray_entry(wall, (x, START_Y + speed * wall_seen, ALTITUDE), (None, 1.0, None), range_m + 1e-9) is None:
        raise RuntimeError("The projected detection scan missed the end wall.")
    braking_distance = braking[-1].position[1]
    brake_start = max((TRACK_M - braking_distance) / speed, wall_seen + delay)
    stop_margin = TRACK_M - (brake_start * speed + braking_distance)
    finish = brake_start + braking[-1].elapsed_ns / NS
    trial = Phase(speed, finish, TRACK_M, worst_margin, len(moves), tuple(moves), "", wall_seen, brake_start, braking)
    if stop_margin >= -1e-9:
        return trial
    lo, hi = 0.0, finish
    for _ in range(52):
        mid = (lo + hi) / 2
        if trial.motion(mid)[1] < TRACK_M:
            lo = mid
        else:
            hi = mid
    return Phase(speed, hi, TRACK_M, min(worst_margin, stop_margin), len(moves), tuple(moves),
                 "braking", wall_seen, brake_start, braking)


def run_trial(kmh, range_m, reserve, wall, obstacles, delay, acceleration):
    speed = kmh / 3.6
    # Reuse the repository's forward braking and lateral rest-to-rest profiles in the study.
    limits = MotionLimits(horizon_m=2 * TRACK_M, max_speed_mps=speed, max_acceleration_mps2=acceleration,
                          max_path_points=512)
    braking = brake(ZERO, IDENTITY, (0.0, speed, 0.0), limits)
    phases = [run_phase(speed, i / (SCAN_PHASES * LIDAR_HZ), range_m, reserve, wall, obstacles, delay, limits, braking)
              for i in range(SCAN_PHASES)]
    failures = sum(bool(phase.failure) for phase in phases)
    worst = min(phases, key=lambda phase: (not phase.failure, phase.reached, phase.margin))
    return ({"kmh": kmh, "passed": failures == 0, "failedPhases": failures, "reachedM": round(worst.reached, 4),
             "avoidances": worst.avoided, "failure": worst.failure, "marginM": round(worst.margin, 3),
             "arrivalSpeedKmh": round(worst.motion(worst.finish)[2] * 3.6, 3)}, worst)


def export_trial(result, trial, world, sensor_range, reserve, output):
    started = perf_counter_ns()
    duration = round(trial.finish, 6)
    times = {round(i / LIDAR_HZ, 6) for i in range(ceil(duration * LIDAR_HZ)) if i / LIDAR_HZ < duration}
    checkpoint_data = []
    for move in trial.maneuvers:
        at = f"{move.marker:g} m"
        direction = "vlevo" if move.target < 0 else "vpravo"
        checkpoint_data.append((move.detected, f"Zachycena překážka u {at}", "Přední paprsek detekoval stěnu v koridoru."))
        if move.samples:
            checkpoint_data.append((move.start, f"Úhyb {direction} u {at}", "Snímání potvrdilo volnou stranu a plánovač zahájil boční přesun."))
        if move.exit <= trial.finish:
            checkpoint_data.append((move.exit, f"Překážka u {at} minuta", "Dron projel s požadovaným bočním odstupem."))
        times.add(round(move.entry, 6))
    if trial.brake_start is not None:
        checkpoint_data.extend(((trial.wall_seen, "Zachycení čelní stěny", "Přední paprsek zachytil konec koridoru."),
                                (trial.brake_start, "Začátek brzdění", "Rychlost klesá podle brzdné trajektorie plánovače.")))
    ending = {
        "avoidance": ("Nedostatečný odstup od překážky", "Dron nedokončil úhyb před vstupem do bezpečnostní zóny."),
        "braking": ("Nedobrzdil na 100 m", "Dron má na hranici 100 m stále nenulovou rychlost."),
        "": ("Zastavení na hranici 100 m", "Dron minul všechny překážky a dobrzdil na nulu."),
    }
    checkpoint_data.append((trial.finish, *ending[trial.failure]))
    times.update(round(t, 6) for t, *_ in checkpoint_data)
    times = sorted(t for t in times if t <= duration)
    positions = []
    for t in times:
        pose, travel, speed = trial.motion(min(t, trial.finish))
        if t == duration:
            pose, _, speed = trial.motion(trial.finish)
            travel = trial.reached
        positions.append((t, pose, 0.0, travel, speed))

    # Validate exactly the polyline reconstructed on the web, using the expanded solid boxes.
    if result["passed"]:
        expanded = [box_limits(box, reserve - 1e-6) for box in world["boxes"]]
        serialized = [tuple(round(axis, 4) for axis in pose) for _, pose, *_ in positions]
        for before, after in zip(serialized, serialized[1:]):
            inverse = inverse_direction(tuple(b - a for a, b in zip(before, after)))
            if any(ray_entry(bounds, before, inverse, 1) is not None for bounds in expanded):
                raise RuntimeError(f"Passing replay crossed an expanded obstacle near {before}")

    checkpoints = [{"index": times.index(round(t, 6)), "label": label, "detail": detail}
                   for t, label, detail in checkpoint_data if round(t, 6) in times]
    failure = not result["passed"]
    data = {
        "format": "forestpilot-replay", "version": 1, "id": "FP-100-F" if failure else "FP-100-P",
        "title": "100 m · První chybný pokus" if failure else "100 m · Nejrychlejší úspěšný pokus",
        "environment": "Testovací koridor", "source": "offline-model",
        "duration": duration, "length": result["reachedM"], "hz": LIDAR_HZ,
        "sensor": {"range": sensor_range, "horizontalFov": 148, "rays": 675},
        "grid": {"origin": [-3.6, -50.4, 0], "size": [18, 256, 13], "resolution": 0.4},
        "world": world, "checkpoints": checkpoints, "speedTrial": result,
    }
    boxes = [box_limits(box) for box in world["boxes"]]
    write_json(output, integrate_recording(data, positions, lambda pose, yaw: scan_building(pose, yaw, boxes, sensor_range),
                                           False, started))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros-log", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="directory for the report and two saved replays")
    parser.add_argument("--map-period", type=float, default=0.63, help="seconds used by the measured ROS bag replay")
    args = parser.parse_args()
    if not 0 < args.map_period < 10:
        parser.error("map period must be between 0 and 10 seconds")

    measured = read_measurement(args.ros_log)
    config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    planner = config["/**/path_planner"]["ros__parameters"]
    acceleration = planner["max_acceleration_mps2"]
    speed_cap = planner["max_speed_mps"]
    sensor_range = config["/**/frontier_explorer"]["ros__parameters"]["sensor_range_m"]
    radius = hypot(*(dimension / 2 for dimension in planner["vehicle_dimensions_m"]))
    reserve = ceil((radius + planner["safety_margin_m"] + planner["uncertainty_m"]) * 100) / 100
    delay_sec = args.map_period + (measured["mapAgeP95Ms"] + measured["candidateP95Ms"]) / MS
    world = world_for(reserve)
    wall = box_limits(world["boxes"][0])
    obstacles = tuple(box_limits(box) for box in world["boxes"] if box["kind"] == "barrier")
    cases = [run_trial(step * STEP_KMH, sensor_range, reserve, wall, obstacles, delay_sec, acceleration)
             for step in range(2, round(REFERENCE_KMH / STEP_KMH) + 1)]
    last_pass = max((i for i, (result, _) in enumerate(cases) if result["passed"]), default=-1)
    assert 0 <= last_pass < len(cases) - 1, "Speed sweep must bracket a passing and a failing trial."
    good, bad = cases[last_pass:last_pass + 2]

    configured = MotionLimits(horizon_m=planner["horizon_m"], max_speed_mps=speed_cap, max_acceleration_mps2=acceleration)
    standard_brake = brake((0.0, 0.0, 0.0), IDENTITY, (0.0, speed_cap, 0.0), configured)
    assert dist(standard_brake[0].position, standard_brake[-1].position) < configured.horizon_m
    rejections = []
    for kmh in (speed_cap * 3.6 + 0.36, REFERENCE_KMH):
        try:
            brake((0.0, 0.0, 0.0), IDENTITY, (0.0, kmh / 3.6, 0.0), configured)
        except ValueError as error:
            if "current speed exceeds" not in str(error):
                raise
            rejections.append(round(kmh, 3))
        else:
            raise RuntimeError(f"The production motion limit accepted {kmh:g} km/h")

    report = {
        "version": 2, "trackM": TRACK_M, "scanHz": LIDAR_HZ, "scanPhases": SCAN_PHASES, "rangeM": sensor_range,
        "obstaclesM": OBSTACLE_MARKERS,
        "reserveM": reserve, "accelerationMps2": acceleration, "stepKmh": STEP_KMH,
        "mapPeriodMs": round(args.map_period * MS, 2), "delayMs": round(delay_sec * MS, 2), "ros": measured,
        "plannerCapKmh": round(speed_cap * 3.6, 3), "plannerRejectedKmh": rejections,
        "topPass": good[0], "firstFail": bad[0], "reference": cases[-1][0],
        "trials": [case[0] for case in cases],
    }
    args.output.mkdir(parents=True, exist_ok=True)
    export_trial(*good, world, sensor_range, reserve, args.output / "speed-100m-pass.json")
    export_trial(*bad, world, sensor_range, reserve, args.output / "speed-100m-fail.json")
    write_json(args.output / "speed-test-100m.json", report)
    print(json.dumps({key: report[key] for key in ("topPass", "firstFail", "reference", "plannerRejectedKmh")}), flush=True)


if __name__ == "__main__":
    main()
