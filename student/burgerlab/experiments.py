"""Готовые прогоны, сцены и контрольные проверки лабораторных."""

from math import isclose

from .render import manual_simulation, show_route
from .sim import RADIUS, TRACK, WORLD, cell_center, find_cell, load_map

WHEEL_COMMANDS = ((4, 4, 160), (2, 4, 100), (0, 0, 30))
GOAL_START = (0.25, 1.25, 0.0)
GOAL = (0.85, 1.25)
GOAL_MODES = ("time", "feedback")
HOLD = 1.6
LOOKAHEAD = 0.8


def run_odometry(sim, drive, update, collect, *, scenarios, commands):
    origin = (0, 0, 0)
    x, y, heading = update(origin, 1, 1)
    assert isclose(x, RADIUS, abs_tol=1e-9) and y == 0 and heading == 0
    x, y, heading = update(origin, -1, 1)
    assert x == 0 and y == 0 and isclose(heading, 2 * RADIUS / TRACK, abs_tol=1e-9)

    runs = []
    commands = tuple(commands)
    for scenario in scenarios:
        sim.reset(scenario=scenario)
        wheel_commands = ((left, right) for left, right, steps in commands for _ in range(steps))
        samples = drive(sim, wheel_commands, sim.true_pose(), update, collect)
        runs.append((scenario.name, samples))
    return runs


def run_odometry_square(drive, update, collect, *, view_speed):
    grid = load_map(WORLD / "odometry_square.txt")
    route = [cell_center(grid, find_cell(grid, marker)) for marker in "S123S"]
    print("Кликните по окну. Стрелки задают движение, пробел останавливает.")
    print("Объедьте островок по голубому квадрату и вернитесь на зелёную метку.")
    print("Нажмите пробел, затем Enter, чтобы закончить заезд и увидеть ошибки.", flush=True)
    with manual_simulation(grid=grid, path=route, view_speed=view_speed) as (sim, commands):
        samples = drive(sim, commands, sim.true_pose(), update, collect)
        sim.robot.stop()
        if sim.hit_wall:
            print("Во время заезда робот коснулся стены.")
    return samples


def draw_path(grid, path):
    rows = [list(row) for row in grid]
    for r, c in path:
        if rows[r][c] == ".":
            rows[r][c] = "*"
    return "\n".join("".join(row) for row in rows)


def run_search(search, heuristic, neighbors, zero_heuristic, *, view_speed=None):
    grid = load_map()
    start, goal = find_cell(grid, "S"), find_cell(grid, "G")
    route, expanded = search(grid, start, goal, heuristic)
    assert len(route) == 11 and route[0] == start and route[-1] == goal
    assert all(b in neighbors(grid, a) for a, b in zip(route, route[1:]))
    sealed = (grid[0][:3] + "#" + grid[0][4:], *grid[1:])
    assert search(sealed, start, goal, heuristic)[0] == []
    assert search(grid, start, start, heuristic)[0] == [start]
    print(draw_path(grid, route))
    print(f"Склад: {len(route) - 1} переходов, раскрыто {expanded} клеток.")

    comparison = load_map(WORLD / "search_comparison.txt")
    start, goal = find_cell(comparison, "S"), find_cell(comparison, "G")
    rows = []
    for label, estimate in (("manhattan", heuristic), ("zero", zero_heuristic)):
        path, count = search(comparison, start, goal, estimate)
        assert path and path[0] == start and path[-1] == goal
        assert all(b in neighbors(comparison, a) for a, b in zip(path, path[1:]))
        rows.append((label, path, count))
    assert len(rows[0][1]) == len(rows[1][1])
    assert rows[0][2] < rows[1][2]
    if view_speed is not None:
        show_route(grid, [cell_center(grid, cell) for cell in route])
    return route, rows
