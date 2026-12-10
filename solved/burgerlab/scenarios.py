"""Готовые условия заезда для лабораторных работ."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Scenario:
    name: str
    drive_noise: float = 0.0
    noise_interval: float = 0.5  # секунды модельного времени
    seed: int = 42
    right_drive_factor: float = 1.0


CLEAN = Scenario("clean")
NOISY = Scenario("noisy", drive_noise=0.05)
WEAK_RIGHT = Scenario("weak_right", right_drive_factor=0.8)
