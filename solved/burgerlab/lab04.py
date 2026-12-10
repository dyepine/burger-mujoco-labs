"""Лабораторная 4. От клеточного пути к траектории в MuJoCo."""

from math import atan2, hypot

from .experiments import HOLD, LOOKAHEAD
from .lab01 import odometry_step, wheel_velocity
from .lab02 import GOAL_TOLERANCE, V_LIMIT, heading_rate
from .lab03 import astar, manhattan
from .notebook_cli import notebook_exercises, notebook_function
from .render import parse_view_args, simulation
from .scenarios import CLEAN
from .sim import WORLD, cell_center, find_cell, load_map, wrap

DRIVE_SPEED = 0.10
TURN_SPEED = 0.65


def tracking_turn_rate(error):
    return max(-1.2, min(1.2, heading_rate(error, gain=2.0)))


def tracking_command(pose, goal):
    """Подойти к опорной точке, снижая скорость по мере приближения."""
    x, y, heading = pose
    dx, dy = goal[0] - x, goal[1] - y
    distance = hypot(dx, dy)
    if distance <= GOAL_TOLERANCE:
        return 0.0, 0.0
    error = wrap(atan2(dy, dx) - heading)
    v = min(V_LIMIT, 0.8 * distance) if abs(error) <= 0.25 else 0.0
    return v, tracking_turn_rate(error)


def make_segments(points, initial_heading, duration):
    x, y = points[0]
    heading = initial_heading
    segments = []
    for next_x, next_y in points[1:]:
        dx, dy = next_x - x, next_y - y
        target_heading = atan2(dy, dx)
        turn = wrap(target_heading - heading)
        if abs(turn) > 1e-9:
            seconds = duration(0, abs(turn), DRIVE_SPEED, TURN_SPEED)
            segments.append(("turn", (x, y, heading), (x, y, target_heading), seconds))
        seconds = duration(hypot(dx, dy), 0, DRIVE_SPEED, TURN_SPEED)
        segments.append(("drive", (x, y, target_heading), (next_x, next_y, target_heading), seconds))
        x, y, heading = next_x, next_y, target_heading
    return segments


def sample_segment(start, end, seconds, time):
    fraction = min(1.0, time / seconds)
    x, y, heading = start
    return (
        x + fraction * (end[0] - x),
        y + fraction * (end[1] - y),
        wrap(heading + fraction * wrap(end[2] - heading)),
    )


def distance_to_segment(x, y, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    fraction = 0.0
    if length_squared > 0:
        projection = ((x - start[0]) * dx + (y - start[1]) * dy) / length_squared
        fraction = max(0.0, min(1.0, projection))
    return hypot(x - start[0] - fraction * dx, y - start[1] - fraction * dy)


def follow(sim, segments, initial, inverse, update, controller, collect, *, hold, lookahead):
    return notebook_function(__file__, "follow")(sim, segments, initial, inverse, update, controller, collect, hold=hold, lookahead=lookahead)


def run_tracking(
    sim, grid, path, layout, merge, duration, inverse, update, controller, collect,
    *, scenario=CLEAN, hold=HOLD, lookahead=LOOKAHEAD, drive=follow,
):
    """Выполнить один проезд и вернуть (результат, фазы траектории)."""
    if layout not in ("all_cells", "merged"):
        raise ValueError("Разбиения траектории: all_cells и merged")
    initial = (*cell_center(grid, path[0]), 0.0)
    target = cell_center(grid, path[-1])
    cells = merge(path) if layout == "merged" else path
    points = [cell_center(grid, cell) for cell in cells]
    segments = make_segments(points, initial[2], duration)

    sim.reset(initial, scenario=scenario)
    try:
        samples = drive(
            sim, segments, initial, inverse, update, controller, collect, hold=hold, lookahead=lookahead,
        )
    finally:
        sim.robot.stop()
    return (layout, target, sim.hit_wall, samples), segments


def main(
    merge=None, duration=None, search=astar, heuristic=manhattan,
    inverse=wheel_velocity, update=odometry_step, controller=tracking_command,
    *, collect=None, analyze=None,
    grid=None, layout=None, scenario=CLEAN, hold=HOLD, lookahead=LOOKAHEAD, view_speed=None,
):
    merge, duration, collect, analyze = notebook_exercises(
        __file__, merge_straights=merge, segment_duration=duration,
        collect_sample=collect, tracking_metrics=analyze,
    )
    if layout is None:
        layouts = ("all_cells", "merged")
        corner = [(0, 0), (0, 1), (0, 2), (1, 2)]
        assert merge(corner) == [(0, 0), (0, 2), (1, 2)]
        assert merge([(0, 0)]) == [(0, 0)]
        assert abs(duration(0.5, 0, 0.1, 0.65) - 5) < 1e-9
        assert abs(duration(0, 1.3, 0.1, 0.65) - 2) < 1e-9
    elif layout in ("all_cells", "merged"):
        layouts = (layout,)
    else:
        raise ValueError("Разбиения траектории: all_cells и merged")

    grid = load_map() if grid is None else grid
    start, goal = find_cell(grid, "S"), find_cell(grid, "G")
    path, _ = search(grid, start, goal, heuristic)
    if not path:
        raise ValueError("Цель на выбранной карте недостижима")
    route = [cell_center(grid, cell) for cell in path]
    runs = []
    with simulation(view_speed, grid=grid, path=route) as sim:
        for label in layouts:
            result, _ = run_tracking(
                sim, grid, path, label, merge, duration, inverse, update, controller, collect,
                scenario=scenario, hold=hold, lookahead=lookahead,
            )
            runs.append(result)
    for label, goal, hit_wall, samples in runs:
        time, final_error, rms, deviation = analyze(samples, goal)
        print(f"{label}: {time:.2f} с, ошибка у цели {final_error:.3f} м, "
              f"RMS {rms:.3f} м, макс. расстояние до отрезка {deviation:.3f} м, касание {int(hit_wall)}")
    return runs


if __name__ == "__main__":
    grid = load_map(WORLD / "warehouse.txt")
    layout = None  # Выберите "all_cells" или "merged" для одного проезда.
    hold = HOLD  # Время удержания в секундах после каждой фазы, по умолчанию 1.6.
    main(grid=grid, layout=layout, hold=hold, view_speed=parse_view_args(__doc__))
