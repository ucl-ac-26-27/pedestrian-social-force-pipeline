"""Generate a navigation grid from a floor plan and simulate evacuation."""

import argparse
import heapq
import json
import math
import sys
from pathlib import Path

import numpy as np

EPSILON = 1e-8


def cross(a, b, p):
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])


def ring_edges(ring):
    return list(zip(ring, ring[1:] + ring[:1]))


def point_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return math.dist(p, a)
    fraction = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length_squared
    fraction = min(1, max(0, fraction))
    return math.dist(p, (a[0] + fraction * dx, a[1] + fraction * dy))


def intersects(a, b, c, d):
    if cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0:
        return True
    return min(point_distance(a, c, d), point_distance(b, c, d),
               point_distance(c, a, b), point_distance(d, a, b)) < EPSILON


def inside(point, edges):
    x, y = point
    contained = False
    for a, b in edges:
        if (a[1] > y) != (b[1] > y):
            if x < a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
                contained = not contained
    return contained


def load_floor(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    scale = float(data.get("meters_per_unit", 1))
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("meters_per_unit must be positive.")

    def xy(raw):
        x, y = (float(value) * scale for value in raw)
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("Coordinates must be finite.")
        return x, y

    boundary = [xy(point) for point in data["boundary"]]
    holes = [[xy(point) for point in ring] for ring in data.get("holes", [])]
    walls = [(xy(a), xy(b)) for a, b in data.get("walls", [])]
    exits = [(xy(a), xy(b)) for a, b in data["exits"]]
    starts = [xy(point) for point in data["starts"]]
    if len(boundary) < 3 or any(len(ring) < 3 for ring in holes):
        raise ValueError("Each boundary needs at least three vertices.")
    if not exits or not starts:
        raise ValueError("Provide at least one exit and one agent start.")
    return boundary, holes, walls, exits, starts


class Floor:
    def __init__(self, boundary, holes, walls, clearance):
        self.boundary = ring_edges(boundary)
        self.holes = [ring_edges(ring) for ring in holes]
        self.borders = self.boundary + [edge for ring in self.holes for edge in ring]
        self.walls = walls
        self.clearance = clearance

    def contains(self, point):
        return inside(point, self.boundary) and not any(inside(point, ring) for ring in self.holes)

    def clear_walls(self, a, b):
        margin = self.clearance
        for c, d in self.walls:
            if (max(a[0], b[0]) + margin < min(c[0], d[0])
                    or max(c[0], d[0]) + margin < min(a[0], b[0])
                    or max(a[1], b[1]) + margin < min(c[1], d[1])
                    or max(c[1], d[1]) + margin < min(a[1], b[1])):
                continue
            if intersects(a, b, c, d) or min(
                point_distance(a, c, d), point_distance(b, c, d),
                point_distance(c, a, b), point_distance(d, a, b),
            ) < margin:
                return False
        return True

    def walkable(self, a, b):
        return (self.contains(a) and self.contains(b)
                and not any(intersects(a, b, c, d) for c, d in self.borders)
                and self.clear_walls(a, b))

    def exit_points(self, exit_line):
        a, b = exit_line
        width = math.dist(a, b)
        if width <= max(2 * self.clearance, EPSILON):
            raise ValueError("Exit is too narrow for the configured wall clearance.")
        middle = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        if min(point_distance(middle, c, d) for c, d in self.boundary) > 1e-5:
            raise ValueError("The center of each exit must lie on the outer boundary.")
        offset = max(self.clearance, 0.35)
        dx = -(b[1] - a[1]) / width * offset
        dy = (b[0] - a[0]) / width * offset
        first = middle[0] + dx, middle[1] + dy
        second = middle[0] - dx, middle[1] - dy
        if not inside(first, self.boundary):
            first, second = second, first
        if (not self.contains(first) or inside(second, self.boundary)
                or not self.clear_walls(first, second)):
            raise ValueError("Exit must connect the interior and exterior through a clear opening.")
        return first, second


def build_grid(boundary, floor, spacing):
    base_x = min(x for x, _ in boundary)
    base_y = min(y for _, y in boundary)
    columns = math.ceil((max(x for x, _ in boundary) - base_x) / spacing)
    rows = math.ceil((max(y for _, y in boundary) - base_y) / spacing)
    if columns * rows > 250_000:
        raise ValueError("The grid is too large. Check Rhino units or increase --grid.")

    coordinates = {}
    for column in range(columns):
        for row in range(rows):
            point = (base_x + (column + 0.5) * spacing, base_y + (row + 0.5) * spacing)
            if floor.walkable(point, point):
                coordinates[column, row] = point

    graph = {cell: {} for cell in coordinates}
    for (column, row), point in coordinates.items():
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            neighbor = column + dx, row + dy
            if neighbor in coordinates and floor.walkable(point, coordinates[neighbor]):
                cost = math.dist(point, coordinates[neighbor])
                graph[column, row][neighbor] = cost
                graph[neighbor][column, row] = cost
    return coordinates, graph


def attach(key, point, coordinates, graph, floor, spacing):
    graph[key] = {}
    for node, neighbor in coordinates.items():
        distance = math.dist(point, neighbor)
        if distance <= 2 * spacing and floor.walkable(point, neighbor):
            graph[key][node] = distance
            graph[node][key] = distance
    coordinates[key] = point


def plan(graph, coordinates, start, exits):
    costs = {start: 0}
    previous = {}
    queue = [(0, 0, start)]
    order = 0
    best_cost = math.inf
    best_exit = None
    while queue:
        cost, _, node = heapq.heappop(queue)
        if cost >= best_cost:
            break
        if cost > costs[node]:
            continue
        if node in exits:
            candidate = cost + math.dist(coordinates[node], exits[node])
            if candidate < best_cost:
                best_cost, best_exit = candidate, node
        for neighbor, length in graph[node].items():
            candidate = cost + length
            if candidate < costs.get(neighbor, math.inf):
                costs[neighbor], previous[neighbor] = candidate, node
                order += 1
                heapq.heappush(queue, (candidate, order, neighbor))
    if best_exit is None:
        return None
    node = best_exit
    path = [coordinates[node]]
    while node != start:
        node = previous[node]
        path.append(coordinates[node])
    return best_exit, path[::-1]


def simplify(path, floor):
    kept = [path[0]]
    index = 0
    while index < len(path) - 1:
        for next_index in range(len(path) - 1, index, -1):
            if floor.walkable(path[index], path[next_index]):
                if math.dist(kept[-1], path[next_index]) > EPSILON:
                    kept.append(path[next_index])
                index = next_index
                break
        else:
            raise ValueError("The planner produced an invalid path segment.")
    return kept


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("--grid", type=float, default=0.25, help="Grid spacing in meters.")
    parser.add_argument("--clearance", type=float, default=0.3, help="Wall clearance in meters.")
    parser.add_argument("--speed", type=float, default=1.0, help="Initial speed in meters per second.")
    parser.add_argument("--steps", type=int, default=1500)
    parser.add_argument("--project-root", type=Path, default=Path(__file__).resolve().parents[2] / "02-python-social-force-simulation")
    args = parser.parse_args()
    if (args.steps < 1 or not all(math.isfinite(value) and value > 0
                                  for value in (args.grid, args.speed, args.clearance))):
        parser.error("Grid, clearance, speed and steps must be positive.")

    root = args.project_root.resolve()
    if not (root / "pysocialforce" / "simulator.py").is_file():
        parser.error("--project-root must point to your PySocialForce project.")
    sys.path.insert(0, str(root))
    import pysocialforce as psf

    boundary, holes, walls, exits, starts = load_floor(args.scene)
    floor = Floor(boundary, holes, walls, args.clearance)
    coordinates, graph = build_grid(boundary, floor, args.grid)
    outside = {}
    for key, line in enumerate(exits, 1):
        inside_point, outside[key] = floor.exit_points(line)
        attach(key, inside_point, coordinates, graph, floor, args.grid)

    states, routes, start_times, assigned = [], [], [], []
    for index, start in enumerate(starts, 1):
        key = -index
        attach(key, start, coordinates, graph, floor, args.grid)
        for exit_id in outside:
            approach = coordinates[exit_id]
            if floor.walkable(start, approach):
                graph[key][exit_id] = math.dist(start, approach)
        result = plan(graph, coordinates, key, outside)
        for neighbor in graph[key]:
            graph[neighbor].pop(key, None)
        del graph[key], coordinates[key]
        if result is None:
            assigned.append(None)
            routes.append([])
            start_times.append(1e9)
            states.append([*start, 0, 0, *start])
            print(f"Agent {index}: no reachable exit")
            continue
        exit_id, path = result
        path = simplify(path, floor) + [outside[exit_id]]
        direction = np.subtract(path[1], start)
        velocity = args.speed * direction / np.linalg.norm(direction)
        states.append([*start, *velocity, *path[-1]])
        routes.append(path[1:-1])
        start_times.append(0)
        assigned.append(exit_id)
        print(f"Agent {index}: planned exit {exit_id}")

    obstacles = [[a[0], b[0], a[1], b[1]] for a, b in walls]
    sim = psf.Simulator(np.array(states), waypoints=routes, obstacles=obstacles,
                        start_times=start_times, config_file=root / "examples" / "example.toml")
    escaped = {}
    for _ in range(args.steps):
        if len(escaped) == sum(exit_id is not None for exit_id in assigned):
            break
        before = sim.peds.pos().copy()
        sim.step()
        for index, (start, end) in enumerate(zip(before, sim.peds.pos())):
            if index in escaped or assigned[index] is None:
                continue
            for exit_id, (a, b) in enumerate(exits, 1):
                outward = math.copysign(1, cross(a, b, outside[exit_id]))
                if (outward * cross(a, b, start) <= 0 < outward * cross(a, b, end)
                        and intersects(start, end, a, b)):
                    escaped[index] = exit_id
                    sim.start_steps[index] = np.iinfo(sim.start_steps.dtype).max
                    sim.peds.state[index, 2:4] = 0
                    print(f"Agent {index + 1}: escaped via exit {exit_id} at "
                          f"{sim.current_step * sim.peds.step_width:.2f} s")
                    break
    print(f"Escaped: {len(escaped)}/{len(starts)}")
    return 0 if len(escaped) == len(starts) else 1


if __name__ == "__main__":
    raise SystemExit(main())
