"""Лабораторная 3. Поиск пути алгоритмом A*."""

from .experiments import draw_path, run_search
from .notebook_cli import notebook_exercises, notebook_function
from .render import parse_view_args, show_route
from .sim import WORLD, cell_center, find_cell, load_map


def neighbors(grid, cell):
    row, col = cell
    for r, c in ((row - 1, col), (row, col + 1), (row + 1, col), (row, col - 1)):
        if 0 <= r < len(grid) and 0 <= c < len(grid[r]) and grid[r][c] != "#":
            yield r, c


def reconstruct_path(parent, goal):
    path = []
    cell = goal
    while cell is not None:
        path.append(cell)
        cell = parent[cell]
    return path[::-1]


def manhattan(cell, goal):
    return notebook_function(__file__, "manhattan")(cell, goal)


def zero_heuristic(cell, goal):
    return 0


def astar(grid, start, goal, heuristic):
    return notebook_function(__file__, "astar")(grid, start, goal, heuristic)


def main(search=astar, heuristic=manhattan, *, analyze=None, grid=None, view_speed=None):
    if grid is not None:
        start, goal = find_cell(grid, "S"), find_cell(grid, "G")
        route, expanded = search(grid, start, goal, heuristic)
        if route:
            print(draw_path(grid, route))
            print(f"Путь: {route}")
            print(f"{len(route) - 1} переходов, раскрыто {expanded} клеток.")
            if view_speed is not None:
                show_route(grid, [cell_center(grid, cell) for cell in route])
        else:
            print(f"Цель недостижима. Число раскрытий — {expanded}.")
        return route, [("selected", route, expanded)]

    analyze, = notebook_exercises(__file__, search_metrics=analyze)
    route, runs = run_search(search, heuristic, neighbors, zero_heuristic, view_speed=view_speed)
    for label, steps, expanded in analyze(runs):
        result = f"{steps} переходов" if steps is not None else "цель недостижима"
        print(f"{label}: {result}, раскрыто {expanded} клеток.")
    return route, runs


if __name__ == "__main__":
    # Для одного поиска задайте grid = load_map(WORLD / "search_comparison.txt").
    grid = None
    heuristic = manhattan  # Для одного поиска можно выбрать zero_heuristic.
    main(heuristic=heuristic, grid=grid, view_speed=parse_view_args(__doc__))
