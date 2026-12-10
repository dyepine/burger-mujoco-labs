"""Лабораторная 2. Движение к точке с обратной связью."""

from math import atan2, hypot, pi

from .experiments import GOAL, GOAL_START, GOAL_MODES
from .lab01 import odometry_step, wheel_velocity
from .notebook_cli import notebook_exercises, notebook_function
from .render import parse_view_args, simulation
from .scenarios import CLEAN, WEAK_RIGHT
from .sim import DT, wrap

GOAL_TOLERANCE = 0.025
V_LIMIT = 0.15
HEADING_GAIN = 4.0


def command(pose, goal):
    return notebook_function(__file__, "command")(pose, goal)


def heading_rate(error, gain=HEADING_GAIN):
    return gain * error


def commands_by_time(initial_pose, goal):
    x, y, heading = initial_pose
    dx, dy = goal[0] - x, goal[1] - y
    distance = hypot(dx, dy)
    if distance == 0:
        return
    angle = wrap(atan2(dy, dx) - heading)
    turn_steps = round(abs(angle) / 0.8 / DT)
    for _ in range(turn_steps):
        yield 0.0, (0.8 if angle > 0 else -0.8)
    for _ in range(round(distance / V_LIMIT / DT)):
        yield V_LIMIT, 0.0


def drive_to_goal(sim, pose, next_command, inverse, update, collect):
    return notebook_function(__file__, "drive_to_goal")(sim, pose, next_command, inverse, update, collect)


def run_goal_comparison(
    drive, timed_commands, inverse, update, controller, collect, *, start=GOAL_START, goal=GOAL,
    scenarios=(CLEAN, WEAK_RIGHT), modes=GOAL_MODES, tolerance=0.025, view_speed=None,
):
    modes = tuple(modes)
    if not modes or any(mode not in GOAL_MODES for mode in modes):
        raise ValueError("Режимы управления: time и feedback")
    if "feedback" in modes:
        assert controller((0, 0, 0), (0, 0)) == (0, 0)
        v, omega = controller((0, 0, -pi + 0.02), (-1, 0.02))
        assert v >= 0
        assert omega < 0, "Проверьте кратчайший поворот через границу ±π"

    runs = []
    with simulation(view_speed) as sim:
        for scenario in scenarios:
            for mode in modes:
                sim.reset(start, scenario=scenario)

                if mode == "time":
                    timed = timed_commands(start, goal)

                    def next_command(_pose):
                        return next(timed, None)
                else:
                    def next_command(pose):
                        request = controller(pose, goal)
                        if request == (0, 0):
                            assert hypot(goal[0] - pose[0], goal[1] - pose[1]) <= tolerance
                            return None
                        return request

                samples = drive(sim, start, next_command, inverse, update, collect)
                runs.append((scenario, mode, samples))
    return runs


def main(
    inverse=wheel_velocity, update=odometry_step, controller=command,
    *, collect=None, analyze=None, start=GOAL_START, goal=GOAL,
    scenarios=(CLEAN, WEAK_RIGHT), modes=GOAL_MODES, view_speed=None,
):
    collect, analyze = notebook_exercises(__file__, collect_sample=collect, goal_metrics=analyze)
    runs = run_goal_comparison(
        drive_to_goal, commands_by_time, inverse, update, controller, collect,
        start=start, goal=goal, scenarios=scenarios, modes=modes,
        tolerance=GOAL_TOLERANCE, view_speed=view_speed,
    )
    for scenario, mode, samples in runs:
        time, error = analyze(samples, goal)
        print(f"{scenario.name}, {mode}: {time:.2f} с, ошибка {error:.3f} м")
    return runs


if __name__ == "__main__":
    start = (0.25, 1.25, 0.0)  # x, y, курс
    goal = (0.85, 1.25)  # Для цели сбоку попробуйте (0.25, 1.85).
    modes = ("time", "feedback")  # Для одного режима укажите ("time",) или ("feedback",).
    scenarios = (CLEAN, WEAK_RIGHT)  # Для одного привода укажите (CLEAN,) или (WEAK_RIGHT,).
    main(start=start, goal=goal, modes=modes, scenarios=scenarios, view_speed=parse_view_args(__doc__))
