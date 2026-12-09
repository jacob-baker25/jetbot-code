#!/usr/bin/env python3
"""Measure whether a ROS occupancy map preserves clearance and connectivity.

This intentionally scores navigation properties, not visual attractiveness. It
uses only the Python 3.6 standard library so it can run on the Jetson or host.
"""
import argparse
from collections import deque
import csv
import json
import math
from pathlib import Path


def read_map_yaml(path):
    values = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, value = line.split(":", 1)
        values[key.strip()] = value.strip()
    required = ("image", "resolution", "origin", "negate", "occupied_thresh", "free_thresh")
    missing = [key for key in required if key not in values]
    if missing:
        raise ValueError("Map YAML missing: " + ", ".join(missing))
    origin_text = values["origin"].strip()
    if not (origin_text.startswith("[") and origin_text.endswith("]")):
        raise ValueError("Map origin must be a three-value list")
    origin = [float(value.strip()) for value in origin_text[1:-1].split(",")]
    if len(origin) != 3 or not all(math.isfinite(value) for value in origin):
        raise ValueError("Map origin must contain three finite values")
    image = Path(values["image"].strip("'\""))
    if not image.is_absolute():
        image = path.parent / image
    result = {
        "image": image,
        "resolution": float(values["resolution"]),
        "origin": origin,
        "negate": int(values["negate"]),
        "occupied_thresh": float(values["occupied_thresh"]),
        "free_thresh": float(values["free_thresh"]),
    }
    if result["resolution"] <= 0 or result["negate"] not in (0, 1):
        raise ValueError("Invalid map resolution or negate value")
    return result


def pgm_tokens(stream):
    token = bytearray()
    while True:
        byte = stream.read(1)
        if not byte:
            if token:
                yield bytes(token)
            return
        if byte == b"#" and not token:
            stream.readline()
            continue
        if byte.isspace():
            if token:
                yield bytes(token)
                token = bytearray()
            continue
        token.extend(byte)


def read_pgm(path):
    with path.open("rb") as stream:
        tokens = pgm_tokens(stream)
        magic = next(tokens)
        width, height, maximum = (int(next(tokens)) for unused in range(3))
        if width <= 0 or height <= 0 or not 0 < maximum <= 255:
            raise ValueError("Unsupported PGM dimensions or maximum value")
        if magic == b"P5":
            # Tokenization has consumed the delimiter after maxval, so the
            # stream now points at the first raster byte.
            pixels = stream.read(width * height)
            if len(pixels) != width * height:
                raise ValueError("Truncated PGM raster")
            return width, height, pixels, maximum
        if magic == b"P2":
            values = bytes(int(next(tokens)) for unused in range(width * height))
            return width, height, values, maximum
        raise ValueError("Only P2 and P5 PGM maps are supported")


class OccupancyMap(object):
    FREE = 0
    UNKNOWN = 1
    OCCUPIED = 2

    def __init__(self, yaml_path):
        self.config = read_map_yaml(yaml_path)
        self.width, self.height, pixels, maximum = read_pgm(self.config["image"])
        self.cells = []
        for value in pixels:
            normalized = float(value) / float(maximum)
            probability = normalized if self.config["negate"] else 1.0 - normalized
            if probability > self.config["occupied_thresh"]:
                self.cells.append(self.OCCUPIED)
            elif probability < self.config["free_thresh"]:
                self.cells.append(self.FREE)
            else:
                self.cells.append(self.UNKNOWN)

    def index(self, column, row):
        return row * self.width + column

    def in_bounds(self, cell):
        column, row = cell
        return 0 <= column < self.width and 0 <= row < self.height

    def world_to_cell(self, x_value, y_value):
        local_x, local_y = self.world_to_local(x_value, y_value)
        column = int(math.floor(local_x / self.config["resolution"]))
        grid_y = int(math.floor(local_y / self.config["resolution"]))
        return column, self.height - 1 - grid_y

    def world_to_local(self, x_value, y_value):
        origin_x, origin_y, yaw = self.config["origin"]
        dx, dy = x_value - origin_x, y_value - origin_y
        return (
            math.cos(yaw) * dx + math.sin(yaw) * dy,
            -math.sin(yaw) * dx + math.cos(yaw) * dy,
        )

    def local_to_world(self, local_x, local_y):
        origin_x, origin_y, yaw = self.config["origin"]
        return (
            origin_x + math.cos(yaw) * local_x - math.sin(yaw) * local_y,
            origin_y + math.sin(yaw) * local_x + math.cos(yaw) * local_y,
        )

    def cell_to_world(self, column, row):
        if not self.in_bounds((column, row)):
            raise ValueError("Cell is outside the map")
        resolution = self.config["resolution"]
        grid_y = self.height - 1 - row
        return self.local_to_world(
            (column + 0.5) * resolution,
            (grid_y + 0.5) * resolution)

    def cell_polygon_local(self, column, row):
        resolution = self.config["resolution"]
        grid_y = self.height - 1 - row
        left = column * resolution
        right = left + resolution
        bottom = grid_y * resolution
        top = bottom + resolution
        return ((left, bottom), (right, bottom),
                (right, top), (left, top))


def normalize_angle(value):
    while value > math.pi:
        value -= 2.0 * math.pi
    while value <= -math.pi:
        value += 2.0 * math.pi
    return value


def footprint_polygon_local(grid, pose, robot_width, robot_length,
                            safety_margin=0.0):
    x_value, y_value, yaw = pose
    half_width = robot_width / 2.0 + safety_margin
    half_length = robot_length / 2.0 + safety_margin
    result = []
    for forward, lateral in ((-half_length, -half_width),
                             (half_length, -half_width),
                             (half_length, half_width),
                             (-half_length, half_width)):
        world_x = (x_value + math.cos(yaw) * forward -
                   math.sin(yaw) * lateral)
        world_y = (y_value + math.sin(yaw) * forward +
                   math.cos(yaw) * lateral)
        result.append(grid.world_to_local(world_x, world_y))
    return tuple(result)


def polygon_projection(polygon, axis):
    values = [point[0] * axis[0] + point[1] * axis[1]
              for point in polygon]
    return min(values), max(values)


def convex_polygons_intersect(first, second):
    """Conservatively count boundary contact as polygon intersection."""
    for polygon in (first, second):
        for index, point in enumerate(polygon):
            following = polygon[(index + 1) % len(polygon)]
            edge_x = following[0] - point[0]
            edge_y = following[1] - point[1]
            axis = -edge_y, edge_x
            first_min, first_max = polygon_projection(first, axis)
            second_min, second_max = polygon_projection(second, axis)
            if first_max < second_min or second_max < first_min:
                return False
    return True


def footprint_cells(grid, pose, robot_width, robot_length,
                    safety_margin=0.0):
    polygon = footprint_polygon_local(
        grid, pose, robot_width, robot_length, safety_margin)
    resolution = grid.config["resolution"]
    minimum_x = min(point[0] for point in polygon)
    maximum_x = max(point[0] for point in polygon)
    minimum_y = min(point[1] for point in polygon)
    maximum_y = max(point[1] for point in polygon)
    minimum_column = int(math.floor(minimum_x / resolution))
    maximum_column = int(math.floor(maximum_x / resolution))
    minimum_grid_y = int(math.floor(minimum_y / resolution))
    maximum_grid_y = int(math.floor(maximum_y / resolution))
    cells = set()
    outside = False
    for column in range(minimum_column, maximum_column + 1):
        for grid_y in range(minimum_grid_y, maximum_grid_y + 1):
            row = grid.height - 1 - grid_y
            cell = column, row
            if not grid.in_bounds(cell):
                outside = True
                continue
            if convex_polygons_intersect(
                    polygon, grid.cell_polygon_local(column, row)):
                cells.add(cell)
    return cells, outside


def footprint_collision(grid, pose, robot_width, robot_length,
                        safety_margin=0.0, unknown_blocked=True):
    cells, outside = footprint_cells(
        grid, pose, robot_width, robot_length, safety_margin)
    occupied = []
    unknown = []
    for cell in sorted(cells):
        state = grid.cells[grid.index(*cell)]
        if state == grid.OCCUPIED:
            occupied.append(cell)
        elif state == grid.UNKNOWN:
            unknown.append(cell)
    return {
        "collision": bool(outside or occupied or
                          (unknown_blocked and unknown)),
        "out_of_bounds": outside,
        "occupied_cells": occupied,
        "unknown_cells": unknown,
        "covered_cells": cells,
    }


def interpolate_pose_path(poses, maximum_step_m,
                          maximum_yaw_step_rad=None):
    if maximum_step_m <= 0 or not math.isfinite(maximum_step_m):
        raise ValueError("Maximum path step must be finite and positive")
    if not poses:
        return []
    if maximum_yaw_step_rad is not None:
        if (maximum_yaw_step_rad <= 0 or
                not math.isfinite(maximum_yaw_step_rad)):
            raise ValueError("Maximum yaw step must be finite and positive")
    samples = [tuple(poses[0])]
    for start, end in zip(poses, poses[1:]):
        delta_x = end[0] - start[0]
        delta_y = end[1] - start[1]
        delta_yaw = normalize_angle(end[2] - start[2])
        distance = math.hypot(delta_x, delta_y)
        steps = max(1, int(math.ceil(distance / maximum_step_m)))
        if maximum_yaw_step_rad is not None:
            steps = max(
                steps,
                int(math.ceil(abs(delta_yaw) / maximum_yaw_step_rad)))
        for index in range(1, steps + 1):
            fraction = float(index) / float(steps)
            samples.append((
                start[0] + delta_x * fraction,
                start[1] + delta_y * fraction,
                normalize_angle(start[2] + delta_yaw * fraction),
            ))
    return samples


def evaluate_footprint_path(grid, poses, robot_width, robot_length,
                            safety_margin=0.0, maximum_step_m=None,
                            unknown_blocked=True):
    if maximum_step_m is None:
        maximum_step_m = grid.config["resolution"] / 2.0
    swept_radius = math.hypot(
        robot_length / 2.0 + safety_margin,
        robot_width / 2.0 + safety_margin)
    maximum_yaw_step_rad = (
        maximum_step_m / swept_radius if swept_radius > 0 else math.pi)
    samples = interpolate_pose_path(
        poses, maximum_step_m, maximum_yaw_step_rad)
    collision_rows = []
    for index, pose in enumerate(samples):
        result = footprint_collision(
            grid, pose, robot_width, robot_length,
            safety_margin=safety_margin,
            unknown_blocked=unknown_blocked)
        if result["collision"]:
            collision_rows.append({
                "sample_index": index,
                "pose": list(pose),
                "out_of_bounds": result["out_of_bounds"],
                "occupied_cells": [list(cell) for cell in result["occupied_cells"]],
                "unknown_cells": [list(cell) for cell in result["unknown_cells"]],
            })
    return {
        "pose_count": len(poses),
        "sample_count": len(samples),
        "maximum_sample_step_m": maximum_step_m,
        "maximum_yaw_step_rad": maximum_yaw_step_rad,
        "collision_sample_count": len(collision_rows),
        "collision_free": not collision_rows,
        "first_collision": collision_rows[0] if collision_rows else None,
        "samples": samples,
    }


def disk_offsets(radius_cells):
    result = []
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx * dx + dy * dy <= radius_cells * radius_cells:
                result.append((dx, dy))
    return result


def inflated_blocked(grid, clearance_m, unknown_blocked=True):
    radius = int(math.ceil(clearance_m / grid.config["resolution"]))
    blocked = bytearray(grid.width * grid.height)
    offsets = disk_offsets(radius)
    sources = []
    for row in range(grid.height):
        for column in range(grid.width):
            state = grid.cells[grid.index(column, row)]
            if state == grid.OCCUPIED or (unknown_blocked and state == grid.UNKNOWN):
                sources.append((column, row))
    for column, row in sources:
        for dx, dy in offsets:
            target = (column + dx, row + dy)
            if grid.in_bounds(target):
                blocked[grid.index(*target)] = 1
    return blocked, radius


def reachable_cells(grid, blocked, start):
    if not grid.in_bounds(start) or blocked[grid.index(*start)]:
        return set()
    seen = {start}
    queue = deque([start])
    while queue:
        column, row = queue.popleft()
        for target in ((column - 1, row), (column + 1, row),
                       (column, row - 1), (column, row + 1)):
            if (target not in seen and grid.in_bounds(target) and
                    not blocked[grid.index(*target)]):
                seen.add(target)
                queue.append(target)
    return seen


def component_sizes(grid, included, diagonal=False):
    """Return connected-component sizes for a byte mask in map coordinates."""
    if len(included) != grid.width * grid.height:
        raise ValueError("Component mask size does not match map")
    if diagonal:
        offsets = tuple(
            (dx, dy)
            for dy in (-1, 0, 1)
            for dx in (-1, 0, 1)
            if dx or dy)
    else:
        offsets = ((-1, 0), (1, 0), (0, -1), (0, 1))
    visited = bytearray(len(included))
    sizes = []
    for row in range(grid.height):
        for column in range(grid.width):
            index = grid.index(column, row)
            if not included[index] or visited[index]:
                continue
            visited[index] = 1
            size = 0
            queue = deque([(column, row)])
            while queue:
                current_column, current_row = queue.popleft()
                size += 1
                for dx, dy in offsets:
                    target = current_column + dx, current_row + dy
                    if not grid.in_bounds(target):
                        continue
                    target_index = grid.index(*target)
                    if included[target_index] and not visited[target_index]:
                        visited[target_index] = 1
                        queue.append(target)
            sizes.append(size)
    return sorted(sizes, reverse=True)


def read_trajectory(path, grid):
    cells = []
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            try:
                point = grid.world_to_cell(float(row["slam_x_m"]), float(row["slam_y_m"]))
            except (KeyError, ValueError):
                continue
            if grid.in_bounds(point) and (not cells or point != cells[-1]):
                cells.append(point)
    return cells


def parse_point(value):
    try:
        x_value, y_value = (float(part.strip()) for part in value.split(",", 1))
    except (ValueError, TypeError):
        raise argparse.ArgumentTypeError("Use X,Y in map-frame meters")
    if not math.isfinite(x_value) or not math.isfinite(y_value):
        raise argparse.ArgumentTypeError("Coordinates must be finite")
    return x_value, y_value


def parse_pose(value):
    try:
        x_value, y_value, yaw_degrees = (
            float(part.strip()) for part in value.split(",", 2))
    except (ValueError, TypeError):
        raise argparse.ArgumentTypeError("Use X,Y,YAW_DEG in map-frame units")
    if not all(math.isfinite(item)
               for item in (x_value, y_value, yaw_degrees)):
        raise argparse.ArgumentTypeError("Pose values must be finite")
    return x_value, y_value, math.radians(yaw_degrees)


def analyze(yaml_path, robot_width, safety_margin, trajectory=None,
            robot_length=0.22,
            start_world=None, goals_world=None, pose_path=None):
    grid = OccupancyMap(yaml_path)
    clearance = robot_width / 2.0 + safety_margin
    blocked, radius_cells = inflated_blocked(grid, clearance, unknown_blocked=True)
    counts = {
        "free": grid.cells.count(grid.FREE),
        "unknown": grid.cells.count(grid.UNKNOWN),
        "occupied": grid.cells.count(grid.OCCUPIED),
    }
    trajectory_cells = read_trajectory(trajectory, grid) if trajectory else []
    if start_world is not None:
        start = grid.world_to_cell(*start_world)
    elif trajectory_cells:
        start = trajectory_cells[0]
    else:
        start = None
    reachable = reachable_cells(grid, blocked, start) if start is not None else set()
    goal_rows = []
    for point in goals_world or []:
        cell = grid.world_to_cell(*point)
        goal_rows.append({
            "world": list(point),
            "cell": list(cell),
            "in_bounds": grid.in_bounds(cell),
            "reachable": cell in reachable,
        })
    trajectory_blocked = sum(
        bool(blocked[grid.index(*cell)]) for cell in trajectory_cells)
    occupied_mask = bytearray(
        state == grid.OCCUPIED for state in grid.cells)
    occupied_components = component_sizes(
        grid, occupied_mask, diagonal=True)
    clearance_mask = bytearray(not value for value in blocked)
    clearance_components = component_sizes(
        grid, clearance_mask, diagonal=False)
    cell_area = grid.config["resolution"] ** 2
    footprint_path = None
    if pose_path:
        footprint_path = evaluate_footprint_path(
            grid, pose_path, robot_width, robot_length,
            safety_margin=safety_margin,
            maximum_step_m=grid.config["resolution"] / 2.0,
            unknown_blocked=True)
        footprint_path.pop("samples")
    return {
        "map_yaml": str(yaml_path),
        "image": str(grid.config["image"]),
        "width_cells": grid.width,
        "height_cells": grid.height,
        "resolution_m": grid.config["resolution"],
        "cell_counts": counts,
        "robot_width_m": robot_width,
        "robot_length_m": robot_length,
        "safety_margin_m": safety_margin,
        "required_center_clearance_m": clearance,
        "straight_passage_minimum_m": robot_width + 2.0 * safety_margin,
        "turning_clearance_evaluated": bool(pose_path),
        "inflation_radius_cells": radius_cells,
        "unknown_treated_as_blocked": True,
        "start_cell": list(start) if start is not None else None,
        "reachable_cell_count": len(reachable),
        "occupied_geometry": {
            "component_count_8_connected": len(occupied_components),
            "isolated_cell_count_8_connected": sum(
                size == 1 for size in occupied_components),
            "largest_component_cells": (
                occupied_components[0] if occupied_components else 0),
        },
        "clearance_connectivity": {
            "component_count_4_connected": len(clearance_components),
            "largest_component_cells": (
                clearance_components[0] if clearance_components else 0),
            "largest_component_area_m2": (
                (clearance_components[0] if clearance_components else 0)
                * cell_area),
        },
        "goals": goal_rows,
        "trajectory": {
            "unique_cells": len(trajectory_cells),
            "blocked_cells": trajectory_blocked,
            "blocked_fraction": (
                float(trajectory_blocked) / len(trajectory_cells)
                if trajectory_cells else None),
        },
        "footprint_path": footprint_path,
        "interpretation": (
            "Preliminary navigation geometry check. A pass still requires measured openings, "
            "held-out localization, a Nav2 plan, and supervised execution."
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("--robot-width", type=float, default=0.22)
    parser.add_argument("--robot-length", type=float, default=0.22)
    parser.add_argument("--safety-margin", type=float, default=0.05,
                        help="Additional clearance on each side of the robot")
    parser.add_argument("--trajectory", type=Path)
    parser.add_argument("--start", type=parse_point)
    parser.add_argument("--goal", type=parse_point, action="append", default=[])
    parser.add_argument(
        "--pose", type=parse_pose, action="append", default=[],
        help="Ordered X,Y,YAW_DEG pose for orientation-aware path checking")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    for label, value in (("robot width", args.robot_width),
                         ("robot length", args.robot_length),
                         ("safety margin", args.safety_margin)):
        if not math.isfinite(value) or value < 0:
            parser.error(label + " must be finite and nonnegative")
    if args.robot_width == 0 or args.robot_length == 0:
        parser.error("robot width and length must be greater than zero")
    report = analyze(args.map_yaml, args.robot_width, args.safety_margin,
                     args.trajectory, args.robot_length, args.start, args.goal,
                     args.pose)
    output = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(output, encoding="utf-8")
    else:
        print(output, end="")


if __name__ == "__main__":
    main()
