"""Precompute a flight, LiDAR returns and occupancy updates for the Vue player."""

import argparse
import json
import platform
from bisect import bisect_left
from math import atan2, ceil, cos, dist, floor, hypot, inf, pi, radians, sin, sqrt
from pathlib import Path
from random import Random
from time import perf_counter_ns


ROOT = Path(__file__).resolve().parents[1]
INDOOR_SCENARIOS = ROOT / "simulation/scenarios/replay_indoor.json"
RESOLUTION = 0.4
DEFAULT_SPEED_KMH = 42
FAST_SCAN_RATE = 40
SLOW_SCAN_RATE = 5
SCAN_RANGE = 16
NO_RETURN = 0
GROUND = 1
OBSTACLE = 2
DRONE_RADIUS = 0.30
ELEVATIONS = tuple((sin(radians(tilt)), cos(radians(tilt))) for tilt in (-24, -18, -12, -6, -2, 2, 6, 12, 18))
FILES = {"forest": "forest-20m", "building": "building", "course": "obstacle-course"}


def trail_x(y):
    return -1.6 + 0.235 * y + 1.32 * sin(y * 0.39)


def forest_path(length):
    return [(trail_x(y / 100), y / 100, 1.56 + 0.27 * sin(y / 360))
            for y in range(int(length * 100) + 3)]


def sample_route(path, length, duration, scan_rate, flight_speed):
    distances = [0.0]
    for before, after in zip(path, path[1:]):
        distances.append(distances[-1] + dist(before, after))

    def at(distance):
        if distance >= distances[-1]:
            return path[-1]
        right = max(1, bisect_left(distances, distance))
        fraction = (distance - distances[right - 1]) / (distances[right] - distances[right - 1])
        return tuple(a + (b - a) * fraction for a, b in zip(path[right - 1], path[right]))

    last_step = ceil(duration * scan_rate - 1e-9)
    for step in range(last_step + 1):
        time = duration if step == last_step else step / scan_rate
        progress = time / duration
        if flight_speed is None:
            # Custom duration mode preserves the easing of earlier recordings.
            distance = length * (progress - 0.60 * sin(2 * pi * progress) / (2 * pi))
            speed = length / duration * (1 - 0.60 * cos(2 * pi * progress))
        else:
            distance = length * progress
            speed = flight_speed
        position = at(distance)
        direction = at(min(distance + 0.5, length))
        before = at(max(0, distance - 0.5))
        yaw = atan2(direction[0] - before[0], direction[1] - before[1])
        yield round(time, 6), position, yaw, distance, speed


def make_forest(seed, length):
    random = Random(seed)
    trees = []

    def plant(x, y, radius, height):
        trees.append([round(x, 2), round(y, 2), round(radius, 2), round(height, 2)])

    # These foreground trunks bound the trail and make its bends visible in the scans.
    for n in range(-1, int(length / 1.55) + 3):
        y = n * 1.55 + random.uniform(-0.2, 0.2)
        side = 1 if n % 2 else -1
        plant(trail_x(y) + side * random.uniform(1.7, 2.45), y,
              random.uniform(0.23, 0.43), random.uniform(9, 15))

    for _ in range(round(1_100 + length * 30)):
        x, y = random.uniform(-23, 24 + length * 0.15), random.uniform(-13, length + 19)
        if abs(x - trail_x(y)) < 2.65 or any(hypot(x - tx, y - ty) < 1.6 for tx, ty, *_ in trees):
            continue
        plant(x, y, random.uniform(0.10, 0.39), random.uniform(7, 16))
    return trees


def scan_forest(position, yaw, trees):
    x, y, z = position
    nearby = [(x - tx, y - ty, (x - tx) ** 2 + (y - ty) ** 2 - radius ** 2, height)
              for tx, ty, radius, height in trees if hypot(tx - x, ty - y) < SCAN_RANGE + radius]
    for heading in range(-74, 75, 2):
        east, north = sin(yaw + radians(heading)), cos(yaw + radians(heading))
        # An infinite horizontal line intersects the circular footprint of each nearby trunk.
        crossings = []
        for offset_x, offset_y, constant, height in nearby:
            projection = offset_x * east + offset_y * north
            discriminant = projection * projection - constant
            if projection < 0 and discriminant > 0:
                entry = -projection - sqrt(discriminant)
                if 0 < entry < SCAN_RANGE:
                    crossings.append((entry, height))
        crossings.sort()
        for vertical, horizontal in ELEVATIONS:
            ground = -z / vertical if vertical < 0 else inf
            depth, hit = (ground, GROUND) if ground < SCAN_RANGE else (SCAN_RANGE, NO_RETURN)
            for entry, height in crossings:
                trunk_depth = entry / horizontal
                if trunk_depth >= depth:
                    break
                if 0 < z + vertical * trunk_depth < height:
                    depth, hit = trunk_depth, OBSTACLE
                    break
            yield (x + east * horizontal * depth,
                   y + north * horizontal * depth,
                   max(0, z + vertical * depth)), hit, depth


def indoor_scene(scenario):
    layout = json.loads(INDOOR_SCENARIOS.read_text(encoding="utf-8"))[scenario]
    left, right, back, front, top = layout["bounds"]
    width, length = right - left, front - back
    center_y = (back + front) / 2
    boxes = list(layout["boxes"])

    def add(center, size, kind):
        boxes.append({"center": center, "size": size, "kind": kind})

    for x in (left - 0.1, right + 0.1):
        add([x, center_y, top / 2], [0.2, length + 0.4, top], "shell")
    for y in (back - 0.1, front + 0.1):
        add([(left + right) / 2, y, top / 2], [width, 0.2, top], "shell")
    add([(left + right) / 2, center_y, top + 0.1], [width + 0.4, length + 0.4, 0.2], "ceiling")
    for x, y, gap, head in layout["doors"]:
        low, high = x - gap / 2, x + gap / 2
        kind = "door" if scenario == "building" else "gate"
        add([(left + low) / 2, y, top / 2], [low - left, 0.30, top], kind)
        add([(high + right) / 2, y, top / 2], [right - high, 0.30, top], kind)
        add([x, y, (head + top) / 2], [gap, 0.30, top - head], kind)
    return layout, boxes


def box_limits(box, padding=0):
    return tuple((center - width / 2 - padding, center + width / 2 + padding)
                 for center, width in zip(box["center"], box["size"]))


def ray_entry(limits, position, inverse, depth):
    """Find the entry of a ray (or a bounded segment) into an axis-aligned box."""
    near, far = 0, depth
    for (low, high), origin, reciprocal in zip(limits, position, inverse):
        if reciprocal is None:
            if not low <= origin <= high:
                return None
            continue
        a, b = (low - origin) * reciprocal, (high - origin) * reciprocal
        if reciprocal < 0:
            a, b = b, a
        near, far = max(near, a), min(far, b)
        if near > far:
            return None
    return near


def inverse_direction(direction):
    return tuple(None if abs(axis) < 1e-12 else 1 / axis for axis in direction)


def scan_building(position, yaw, boxes, max_range=SCAN_RANGE):
    x, y, z = position
    for heading in range(-74, 75, 2):
        east, north = sin(yaw + radians(heading)), cos(yaw + radians(heading))
        for vertical, horizontal in ELEVATIONS:
            direction = (east * horizontal, north * horizontal, vertical)
            ground = -z / vertical if vertical < 0 else inf
            depth, hit = (ground, GROUND) if ground < max_range else (max_range, NO_RETURN)
            inverse = inverse_direction(direction)
            for limits in boxes:
                entry = ray_entry(limits, position, inverse, depth)
                if entry is not None and 0 < entry < depth:
                    depth, hit = entry, OBSTACLE
            yield (x + direction[0] * depth, y + direction[1] * depth, max(0, z + vertical * depth)), hit, depth


def indoor_path(waypoints):
    path = [waypoints[0]]
    for start, end in zip(waypoints, waypoints[1:]):
        steps = ceil((end[1] - start[1]) * 36)
        for i in range(1, steps + 1):
            t = i / steps
            ease = t * t * (3 - 2 * t)
            path.append(tuple(a + (b - a) * (t if axis == 1 else ease)
                              for axis, (a, b) in enumerate(zip(start, end))))
    return path


def check_clear_route(positions, boxes):
    expanded = [box_limits(box, DRONE_RADIUS) for box in boxes]
    for before, after in zip(positions, positions[1:]):
        if min(before[2], after[2]) < DRONE_RADIUS:
            raise ValueError(f"Route runs too close to the floor near {before}")
        inverse = inverse_direction(tuple(b - a for a, b in zip(before, after)))
        if any(ray_entry(limits, before, inverse, 1) is not None for limits in expanded):
            raise ValueError(f"Route crosses an expanded obstacle near {before}")


def cell_id(index, size):
    return index[0] + size[0] * (index[1] + size[1] * index[2])


def inside(index, size):
    return all(0 <= value < limit for value, limit in zip(index, size))


def traversed_cells(start, end, size):
    """Use voxel boundary crossings to mark positive-length free space along a beam."""
    index = [floor(value) for value in start]
    delta = [b - a for a, b in zip(start, end)]
    step = [1 if axis >= 0 else -1 for axis in delta]
    interval = [abs(1 / axis) if axis else inf for axis in delta]
    crossing = [((cell + (sign > 0)) - value) / axis if axis else inf
                for cell, sign, value, axis in zip(index, step, start, delta)]
    previous = 0.0
    while inside(index, size):
        boundary = min(crossing)
        if min(boundary, 1) > previous + 1e-10:
            yield cell_id(index, size)
        if boundary >= 1:
            return
        for axis in range(3):
            if crossing[axis] <= boundary + 1e-10:
                crossing[axis] += interval[axis]
                index[axis] += step[axis]
        previous = boundary


def integrate_recording(recording, route, scan, include_profile, started):
    origin, size = recording["grid"]["origin"], recording["grid"]["size"]
    observed_free, observed_occupied = set(), set()
    frames = []
    timings = []

    def grid_point(position):
        return tuple((value - offset) / RESOLUTION for value, offset in zip(position, origin))

    for t, position, yaw, distance, speed in route:
        scan_start = perf_counter_ns()
        returns = list(scan(position, yaw))
        map_start = perf_counter_ns()
        hits, occupied, free = [], set(), set()
        nearest = None
        start = grid_point(position)
        for endpoint, hit, depth in returns:
            end = grid_point(endpoint)
            if hit:
                hits.extend([*(round(axis * 100) for axis in endpoint), hit])
                index = [floor(value) for value in end]
                if inside(index, size):
                    occupied.add(cell_id(index, size))
            if hit == OBSTACLE:
                nearest = depth if nearest is None else min(nearest, depth)
            free.update(traversed_cells(start, end, size))
        new_occupied = occupied - observed_occupied
        observed_occupied.update(new_occupied)
        new_free = free - observed_occupied - observed_free
        observed_free.difference_update(new_occupied)
        observed_free.update(new_free)
        frames.append({
            "t": t, "position": [round(axis, 4) for axis in position], "yaw": round(yaw, 5),
            "distance": round(distance, 4), "speed": round(speed, 4),
            "nearest": round(nearest, 3) if nearest is not None else None,
            "hits": hits, "free": sorted(new_free), "occupied": sorted(new_occupied),
        })
        if include_profile:
            map_end = perf_counter_ns()
            timings.append([round((map_start - scan_start) / 1e6, 4), round((map_end - map_start) / 1e6, 4)])
    recording["frames"] = frames
    if include_profile:
        recording["profile"] = {
            "totalMs": round((perf_counter_ns() - started) / 1e6, 3),
            "runtime": f"Python {platform.python_version()} · {platform.system()} {platform.machine()}",
            "scanMapMs": timings,
        }
    return recording


def make_recording(length, duration, seed, scenario="forest", include_profile=False, *, speed_kmh=DEFAULT_SPEED_KMH):
    started = perf_counter_ns()
    if scenario == "forest":
        trees = make_forest(seed, length)
        origin = [-10, -5, 0]
        size = [round((24 + length * 0.24) / RESOLUTION), round((length + 19) / RESOLUTION), 17]
        world = {"seed": seed, "trees": trees}
        identity = {"id": f"FP-{seed:04}", "title": "Průlet lesem", "environment": "Jehličnatý les"}
        path = forest_path(length)

        def scan(position, yaw):
            return scan_forest(position, yaw, trees)
    else:
        layout, boxes = indoor_scene(scenario)
        left, right, back, front, top = layout["bounds"]
        origin = [left - 0.4, back - 0.4, 0]
        size = [ceil(span / RESOLUTION) for span in (right - left + 0.8, front - back + 0.8, top + 0.4)]
        world = {"seed": seed, "trees": [], "layout": scenario, "bounds": layout["bounds"], "boxes": boxes}
        identity = {key: layout[key] for key in ("id", "title", "environment")}
        path = indoor_path(layout["waypoints"])
        length = sum(dist(a, b) for a, b in zip(path, path[1:]))
        boxes_for_scanning = [box_limits(box) for box in boxes]

        def scan(position, yaw):
            return scan_building(position, yaw, boxes_for_scanning)

    scan_rate = FAST_SCAN_RATE if duration is None else SLOW_SCAN_RATE
    flight_speed = speed_kmh / 3.6 if duration is None else None
    duration = round(length / flight_speed, 6) if flight_speed is not None else duration
    route = list(sample_route(path, length, duration, scan_rate, flight_speed))
    if scenario != "forest":
        check_clear_route(path, boxes)
        check_clear_route([tuple(round(value, 4) for value in position) for _, position, *_ in route], boxes)
        checkpoints = layout.get("checkpoints") or [
            {"y": y, "label": f"Průchod dveřmi {i}", "detail": f"Šířka otvoru {width:.2f} m.".replace(".", ",", 1)}
            for i, (_, y, width, _) in enumerate(layout["doors"], start=1)
        ]
        identity["checkpoints"] = [
            {"index": min(range(len(route)), key=lambda index: abs(route[index][1][1] - point["y"])),
             "label": point["label"], "detail": point["detail"]}
            for point in checkpoints
        ]
        identity["clearanceRadius"] = DRONE_RADIUS
    recording = {
        "format": "forestpilot-replay", "version": 1, **identity, "source": "offline-model",
        "duration": round(duration, 6), "length": round(length, 4), "hz": scan_rate,
        "sensor": {"range": SCAN_RANGE, "horizontalFov": 148, "rays": 675},
        "grid": {"origin": origin, "size": size, "resolution": RESOLUTION},
        "world": world,
    }
    return integrate_recording(recording, route, scan, include_profile, started)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=FILES, default="forest")
    parser.add_argument("--length", type=float, help="forest trajectory length in meters (5 to 40)")
    motion = parser.add_mutually_exclusive_group()
    motion.add_argument("--speed-kmh", type=float, default=DEFAULT_SPEED_KMH,
                        help="constant flight speed in km/h (20 to 120, default 42)")
    motion.add_argument("--duration", type=int, help="use an eased route over 8 to 60 seconds")
    parser.add_argument("--seed", type=int, default=27, help="forest seed (0 to 9999)")
    parser.add_argument("--profile", action="store_true", help="include measured scan and voxel integration times")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    length = 20 if args.length is None else args.length
    if args.length is not None and args.scenario != "forest":
        parser.error("--length is only supported for the forest scenario")
    if not (5 <= length <= 40 and 0 <= args.seed <= 9999):
        parser.error("length or seed is out of range")
    if args.duration is not None and not 8 <= args.duration <= 60:
        parser.error("duration is out of range")
    if not 20 <= args.speed_kmh <= 120:
        parser.error("speed is out of range")
    output = args.output or ROOT / "web/public/recordings" / f"{FILES[args.scenario]}.json"
    recording = make_recording(length, args.duration, args.seed, args.scenario, args.profile, speed_kmh=args.speed_kmh)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(recording, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")
    print(f"{output} · {recording['length']:g} m · {len(recording['frames'])} scans · {output.stat().st_size:,} bytes")


if __name__ == "__main__":
    main()
