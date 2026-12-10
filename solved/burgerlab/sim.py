"""Мир MuJoCo, датчики и приводы Burger для лабораторных работ."""

import csv
from math import atan2, cos, pi, sin
from pathlib import Path
from random import Random

import mujoco

from .scenarios import CLEAN

WORLD = Path(__file__).resolve().parents[1] / "world"
RADIUS = 0.033
TRACK = 0.16
CELL_SIZE = 0.50
DT = 0.02
WHEEL_LIMIT = 6.67


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


def load_map(path=WORLD / "warehouse.txt"):
    return tuple(Path(path).read_text(encoding="utf-8").splitlines())


def find_cell(grid, marker):
    return next(
        (row, col)
        for row, line in enumerate(grid)
        for col, value in enumerate(line)
        if value == marker
    )


def cell_center(grid, cell):
    row, col = cell
    return (col + 0.5) * CELL_SIZE, (len(grid) - row - 0.5) * CELL_SIZE


def limit_wheel_speeds(left, right):
    """Ограничить скорости пары колёс, сохраняя их отношение."""
    scale = max(1.0, abs(left) / WHEEL_LIMIT, abs(right) / WHEEL_LIMIT)
    return left / scale, right / scale


class Robot:
    """Энкодеры и приводы дифференциальной платформы Burger."""

    def __init__(self, data):
        self._data = data
        self._wheel_command = (0.0, 0.0)

    def set_wheel_speeds(self, left, right):
        """Задать скорости колёс в рад/с. Команда действует до следующей записи."""
        self._wheel_command = (left, right)

    def stop(self):
        """Задать нулевые скорости обоим приводам."""
        self.set_wheel_speeds(0.0, 0.0)

    def wheel_angles(self):
        """Показания двух энкодеров в радианах, без приведения угла к ±π."""
        return (
            float(self._data.joint("wheel_left").qpos[0]),
            float(self._data.joint("wheel_right").qpos[0]),
        )

    def wheel_speeds(self):
        """Текущие скорости вращения колёс в рад/с."""
        return (
            float(self._data.joint("wheel_left").qvel[0]),
            float(self._data.joint("wheel_right").qvel[0]),
        )


class Simulator:
    def __init__(self, grid=None, start=None):
        self.grid = load_map() if grid is None else grid
        spec = mujoco.MjSpec.from_file(str(WORLD / "burger/scene_turtlebot3_burger.xml"))
        # Keep wheel velocity control responsive for the small commands in Lab 2.
        for name in ("wheel_left", "wheel_right"):
            motor = spec.actuator(name)
            motor.set_to_velocity(kv=1.0)
        # Use the chassis collision box from the ROBOTIS URDF. The STL hull
        # touches the floor and drags alongside the wheels in the stock scene.
        chassis = next(
            geom for geom in spec.body("base").geoms
            if geom.meshname == "burger_base" and geom.contype
        )
        chassis.type = mujoco.mjtGeom.mjGEOM_BOX
        chassis.meshname = ""
        chassis.pos = [-0.032, 0, 0.08]
        chassis.size = [0.07, 0.07, 0.0715]
        # Make the nominal rolling model useful for the navigation exercises.
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        for name in ("wheel_left", "wheel_right"):
            tire = next(geom for geom in spec.body(name).geoms if geom.contype)
            tire.friction[0] = 5.0
        self._walls = []
        rows, cols = len(self.grid), len(self.grid[0])
        width, height = cols * CELL_SIZE, rows * CELL_SIZE
        for row, line in enumerate(self.grid):
            for col, value in enumerate(line):
                x, y = cell_center(self.grid, (row, col))
                if value == "#":
                    name = f"wall_{row}_{col}"
                    self._add_wall(spec, name, x, y, CELL_SIZE / 2, CELL_SIZE / 2)
                if value in "SG":
                    spec.worldbody.add_geom(
                        name=f"marker_{value}",
                        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                        pos=[x, y, 0.002],
                        size=[0.07, 0.002, 0],
                        contype=0,
                        conaffinity=0,
                        rgba=([0.15, 0.55, 0.3, 1] if value == "S" else [0.9, 0.52, 0.1, 1]),
                    )
        self._add_wall(spec, "west", -0.03, height / 2, 0.03, height / 2 + 0.06)
        self._add_wall(spec, "east", width + 0.03, height / 2, 0.03, height / 2 + 0.06)
        self._add_wall(spec, "south", width / 2, -0.03, width / 2, 0.03)
        self._add_wall(spec, "north", width / 2, height + 0.03, width / 2, 0.03)
        spec.stat.center = [width / 2, height / 2, 0]
        spec.stat.extent = max(width, height)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.robot = Robot(self.data)
        self._wall_ids = {self.model.geom(name).id for name in self._walls}
        self._substeps = round(DT / self.model.opt.timestep)
        self.on_step = None
        self.reset(start)

    def _add_wall(self, spec, name, x, y, half_width, half_height):
        spec.worldbody.add_geom(
            name=name,
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[x, y, 0.12],
            size=[half_width, half_height, 0.12],
            rgba=[0.55, 0.58, 0.65, 1],
        )
        self._walls.append(name)

    def reset(self, start=None, *, scenario=CLEAN):
        """Начать заезд с заданными условиями и сбросить генератор шума."""
        self._scenario = scenario
        self._rng = Random(scenario.seed)
        self._noise_steps = max(1, round(scenario.noise_interval / DT))
        self._step_index = 0
        self._drive_factors = (1.0, 1.0)
        self._applied_wheel_command = (0.0, 0.0)
        self.robot.stop()
        if start is None:
            x, y = cell_center(self.grid, find_cell(self.grid, "S"))
            start = (x, y, 0.0)
        x, y, heading = start

        mujoco.mj_resetData(self.model, self.data)
        base = self.data.joint("base_joint").qpos
        base[:3] = (x, y, 0)
        base[3:] = (cos(heading / 2), 0, 0, sin(heading / 2))
        for _ in range(round(0.5 / self.model.opt.timestep)):
            mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.elapsed = 0.0
        self.hit_wall = False

    def step(self):
        """Применить условия заезда к команде и продвинуть мир на DT секунд."""
        scenario = self._scenario
        if scenario.drive_noise and self._step_index % self._noise_steps == 0:
            amplitude = scenario.drive_noise
            self._drive_factors = (
                1 + self._rng.uniform(-amplitude, amplitude),
                1 + self._rng.uniform(-amplitude, amplitude),
            )

        left, right = self.robot._wheel_command
        left_factor, right_factor = self._drive_factors
        applied_left = left * left_factor
        applied_right = right * right_factor * scenario.right_drive_factor
        self.data.actuator("wheel_left").ctrl[0] = applied_left
        self.data.actuator("wheel_right").ctrl[0] = applied_right
        self._applied_wheel_command = (applied_left, applied_right)

        for _ in range(self._substeps):
            mujoco.mj_step(self.model, self.data)
            self.hit_wall |= any(
                contact.geom1 in self._wall_ids or contact.geom2 in self._wall_ids
                for contact in self.data.contact
            )
        mujoco.mj_forward(self.model, self.data)
        self._step_index += 1
        self.elapsed += DT
        if self.on_step is not None:
            self.on_step()

    @property
    def applied_wheel_command(self):
        """Последняя команда, переданная в MuJoCo, для диагностики опыта."""
        return self._applied_wheel_command

    def true_pose(self):
        """Эталонная поза корпуса (x, y, курс) для оценки опыта."""
        base = self.data.body("base")
        x, y = base.xpos[:2]
        return float(x), float(y), atan2(base.xmat[3], base.xmat[0])


OUT = WORLD.parent / "output"


def save_csv(name, columns, rows):
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / name
    with path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(columns)
        writer.writerows(rows)
    print(f"CSV: {path}")
