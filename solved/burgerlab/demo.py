"""Проверка установки и сцены. Запуск с --view открывает штатный просмотрщик."""

from math import hypot

from .render import parse_view_args, simulation
from .sim import save_csv, wrap


def run(sim, *, check_wall=True):
    robot = sim.robot
    start_x, _, _ = sim.true_pose()
    rows = []
    for left, right, steps in ((5.0, 5.0, 100), (-4.0, 4.0, 100)):
        robot.set_wheel_speeds(left, right)
        for _ in range(steps):
            sim.step()
            rows.append((sim.elapsed, *sim.true_pose(), *robot.wheel_angles()))
    robot.stop()
    save_csv("demo.csv", ("t_s", "x_m", "y_m", "heading_rad", "left_rad", "right_rad"), rows)

    dx = rows[99][1] - start_x
    yaw = wrap(rows[-1][3] - rows[99][3])
    print(f"Прямая: {dx:.3f} м. Разворот: {yaw:.3f} рад.")
    assert dx > 0.1 and yaw > 0.5 and not sim.hit_wall, "Демо не прошло"

    if check_wall:
        sim.reset((1.10, 1.25, 0.0))
        robot.set_wheel_speeds(5.0, 5.0)
        for _ in range(300):
            sim.step()
        assert sim.hit_wall, "Не зарегистрирован контакт со стеной"
        sim.reset()
        x, y, _ = sim.true_pose()
        assert hypot(x - 0.25, y - 1.25) < 0.01 and not sim.hit_wall
        print("Контакт со стеной и сброс сцены проверены.")


if __name__ == "__main__":
    view_speed = parse_view_args(__doc__)
    with simulation(view_speed) as sim:
        run(sim, check_wall=view_speed is None)
