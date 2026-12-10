"""Запустить четыре готовые лабораторные по очереди."""

import lab01
import lab02
import lab03
import lab04
from render import parse_view_args


if __name__ == "__main__":
    view_speed = parse_view_args(__doc__)
    for number, lab in enumerate((lab01, lab02, lab03, lab04), start=1):
        print(f"\nЛабораторная {number}", flush=True)
        lab.main(view_speed=view_speed)
