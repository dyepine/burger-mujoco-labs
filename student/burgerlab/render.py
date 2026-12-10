"""Необязательное окно MuJoCo для лабораторных работ."""

from argparse import ArgumentParser
from contextlib import contextmanager
from copy import copy
from math import isfinite
from queue import Empty, SimpleQueue
from threading import enumerate as active_threads
from time import perf_counter, sleep

from .sim import DT, Simulator


def _positive_speed(value):
    speed = float(value)
    if not isfinite(speed) or speed <= 0:
        raise ValueError("скорость показа должна быть положительным конечным числом")
    return speed


def view_parser(description):
    parser = ArgumentParser(description=description)
    parser.add_argument("--view", action="store_true", help="открыть окно MuJoCo")
    parser.add_argument("--speed", type=_positive_speed, default=1.0, help="скорость показа, по умолчанию 1×")
    return parser


def parse_view_args(description):
    args = view_parser(description).parse_args()
    return args.speed if args.view else None


def _draw_route(scene, path):
    import mujoco
    import numpy as np

    for start, end in zip(path, path[1:]):
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(
            geom, mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.zeros(3), np.zeros(3), np.eye(3).ravel(), [0.15, 0.9, 0.95, 1.0],
        )
        mujoco.mjv_connector(
            geom, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.012,
            [*start, 0.018], [*end, 0.018],
        )
        scene.ngeom += 1


@contextmanager
def _open_window(sim, path, key_callback=None):
    import mujoco
    from mujoco import viewer

    # Действия мышью влияют только на копию состояния, которую видит окно.
    model = copy(sim.model)
    data = mujoco.MjData(model)
    mujoco.mj_copyData(data, model, sim.data)
    before = set(active_threads())
    window = viewer.launch_passive(
        model, data, key_callback=key_callback, show_left_ui=False, show_right_ui=False,
    )
    started_threads = set(active_threads()) - before
    try:
        with window.lock():
            window.cam.lookat[:] = model.stat.center
            window.cam.distance = model.stat.extent * 1.1
            window.cam.azimuth = 90
            window.cam.elevation = -75
            _draw_route(window.user_scn, path)
        window.sync()
        yield window, model, data
    finally:
        window.close()
        # MuJoCo close() requests shutdown without waiting for the GLFW thread.
        # Wait before interpreter shutdown to avoid the race in MuJoCo #3923.
        for thread in started_threads:
            if thread.daemon and thread.name.endswith("(_launch_internal)"):
                thread.join(timeout=10)


@contextmanager
def _live_simulation(sim, path, view_speed, key_callback=None):
    import mujoco

    with _open_window(sim, path, key_callback) as (window, model, data):
        last_frame = 0.0

        def show_step():
            nonlocal last_frame
            if not window.is_running():
                return
            started = perf_counter()
            if started - last_frame >= 1 / 60:
                with window.lock():
                    mujoco.mj_copyData(data, model, sim.data)
                window.sync(state_only=True)
                last_frame = started
            remaining = DT / view_speed - (perf_counter() - started)
            if remaining > 0:
                sleep(remaining)

        sim.on_step = show_step
        try:
            yield window
        finally:
            sim.on_step = None


@contextmanager
def simulation(view_speed=None, *, grid=None, path=()):
    sim = Simulator(grid)
    if view_speed is None:
        yield sim
    else:
        with _live_simulation(sim, path, view_speed):
            yield sim


def _keyboard_commands(window, events, controls, finish_keys):
    command = (0, 0)
    while window.is_running():
        try:
            while True:
                key = events.get_nowait()
                if key in finish_keys:
                    return
                command = controls.get(key, command)
        except Empty:
            yield command


@contextmanager
def manual_simulation(*, grid, path, view_speed):
    """Открыть окно и выдавать текущую команду колёсам для каждого шага."""
    import glfw

    controls = {
        glfw.KEY_UP: (5, 5),
        glfw.KEY_DOWN: (-3, -3),
        glfw.KEY_LEFT: (-1.8, 1.8),
        glfw.KEY_RIGHT: (1.8, -1.8),
        glfw.KEY_SPACE: (0, 0),
    }
    finish_keys = (glfw.KEY_ENTER, glfw.KEY_KP_ENTER)
    events = SimpleQueue()
    sim = Simulator(grid)
    with _live_simulation(sim, path, view_speed, events.put) as window:
        yield sim, _keyboard_commands(window, events, controls, finish_keys)


def show_route(grid, path):
    # Поиск A* только строит путь, поэтому окно показывает статическую сцену.
    with _open_window(Simulator(grid), path) as (window, _, _):
        while window.is_running():
            sleep(0.05)
