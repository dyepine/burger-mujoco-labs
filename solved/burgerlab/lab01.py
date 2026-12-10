"""Лабораторная 1. Кинематика дифференциальной платформы и одометрия."""

from math import hypot, isclose, sqrt

from .experiments import WHEEL_COMMANDS, run_odometry, run_odometry_square
from .notebook_cli import notebook_exercises, notebook_function
from .render import simulation, view_parser
from .scenarios import CLEAN, NOISY
from .sim import RADIUS, wrap


def wheel_velocity(v, omega):
    return notebook_function(__file__, "wheel_velocity")(v, omega)


def odometry_step(pose, delta_left, delta_right, left_radius=RADIUS, right_radius=RADIUS):
    return notebook_function(__file__, "odometry_step")(pose, delta_left, delta_right, left_radius, right_radius)


def run_kinematics(sim, body_velocity, wheel_velocity):
    for left, right, expected in (
        (4, 4, (0.132, 0)),
        (-4, 4, (0, 1.65)),
        (2, 4, (0.099, 0.4125)),
    ):
        calculated = body_velocity(left, right)
        assert all(isclose(a, b, abs_tol=1e-9) for a, b in zip(calculated, expected))
        assert all(
            isclose(a, b, abs_tol=1e-9)
            for a, b in zip(wheel_velocity(*calculated), (left, right))
        )

    robot = sim.robot
    rows = []
    for name, left, right in (("straight", 4, 4), ("turn", -4, 4), ("arc", 2, 4)):
        sim.reset()
        x0, y0, heading0 = sim.true_pose()
        left0, right0 = robot.wheel_angles()
        robot.set_wheel_speeds(left, right)
        for _ in range(100):
            sim.step()
        x, y, heading = sim.true_pose()
        left1, right1 = robot.wheel_angles()
        v_cmd, w_cmd = body_velocity(left, right)
        v_enc, w_enc = body_velocity((left1 - left0) / sim.elapsed, (right1 - right0) / sim.elapsed)
        rows.append((name, v_cmd, w_cmd, v_enc, w_enc, x - x0, y - y0, wrap(heading - heading0)))
    robot.stop()
    return rows


def drive_odometry(sim, commands, initial_pose, update, collect):
    return notebook_function(__file__, "drive_odometry")(sim, commands, initial_pose, update, collect)


def odometry_ate(samples):
    """Вернуть ATE по командам и энкодерам в общей системе координат MuJoCo."""
    return tuple(
        sqrt(sum(
            (row[column][0] - row[3][0]) ** 2 + (row[column][1] - row[3][1]) ** 2
            for row in samples
        ) / len(samples))
        for column in (1, 2)
    )


def print_odometry_errors(name, samples, analyze):
    for method, (position, heading), ate in zip(
        ("commands", "encoders"), analyze(samples), odometry_ate(samples),
    ):
        print(f"{name}, {method}: ошибка положения {position:.3f} м, "
              f"ошибка курса {heading:+.3f} рад, ATE {ate:.3f} м.")


def main(
    forward=None, inverse=wheel_velocity, update=odometry_step,
    *, collect=None, analyze=None,
    experiment="all", scenarios=(CLEAN, NOISY), commands=WHEEL_COMMANDS, view_speed=None,
):
    if experiment in ("all", "kinematics"):
        forward, = notebook_exercises(__file__, body_velocity=forward)
    if experiment in ("all", "odometry", "square"):
        collect, analyze = notebook_exercises(__file__, collect_sample=collect, final_errors=analyze)
    if experiment == "square":
        samples = run_odometry_square(
            drive_odometry, update, collect, view_speed=1.0 if view_speed is None else view_speed,
        )
        _, _, _, start = samples[0]
        _, _, _, finish = samples[-1]
        distance = hypot(finish[0] - start[0], finish[1] - start[1])
        print(f"Робот остановился в {distance:.3f} м от старта.")
        print_odometry_errors("square", samples, analyze)
        return {"odometry": [("square", samples)]}
    if experiment not in ("all", "kinematics", "odometry"):
        raise ValueError(f"Неизвестный опыт: {experiment}")
    results = {}
    with simulation(view_speed) as sim:
        if experiment in ("all", "kinematics"):
            results["kinematics"] = run_kinematics(sim, forward, inverse)
            for name, v, omega, v_enc, omega_enc, *_ in results["kinematics"]:
                print(f"{name}: команда ({v:.3f} м/с, {omega:.3f} рад/с), "
                      f"энкодеры ({v_enc:.3f} м/с, {omega_enc:.3f} рад/с)")
        if experiment in ("all", "odometry"):
            results["odometry"] = run_odometry(
                sim, drive_odometry, update, collect, scenarios=scenarios, commands=commands,
            )
            for name, samples in results["odometry"]:
                print_odometry_errors(name, samples, analyze)
    return results


if __name__ == "__main__":
    parser = view_parser(__doc__)
    parser.add_argument("--square", action="store_true", help="проехать квадрат вручную")
    args = parser.parse_args()
    # Выберите "kinematics", "odometry", "square" или "all".
    experiment = "all"
    if args.square:
        experiment = "square"
    scenarios = (CLEAN, NOISY)  # Для одного условия укажите (NOISY,).
    commands = WHEEL_COMMANDS  # Каждая тройка задаёт (левое, правое, шаги).
    main(
        experiment=experiment, scenarios=scenarios, commands=commands,
        view_speed=args.speed if args.view or experiment == "square" else None,
    )
