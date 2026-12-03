# -*- coding: utf-8 -*-
"""
Хост-проверка эффекта 5 «Спираль».

Повторяет формулы firmware/src/EffectSpiral.cpp один в один и печатает,
как спираль ляжет на боковую матрицу 48x16 и на верхний диск.
Нужен, чтобы не собирать прошивку ради проверки узора.

Запуск:
    python check_spiral.py [--angle 45] [--contrast 8] [--phase 0.0]
"""

import argparse
import math

MATRIX_WIDTH = 48
MATRIX_HEIGHT = 16
DISK_RING_COUNT = 8
DISK_RING_SIZES = [1, 8, 12, 16, 24, 32, 40, 48]

SPIRAL_ARM_HALF = 0.18
SPIRAL_BG_VALUE = 40


def side_angle(x):
    return x * (2.0 * math.pi / MATRIX_WIDTH)


def disk_ring_radius(ring):
    return ring / float(DISK_RING_COUNT - 1)


def spiral_brightness(theta, height, phase, turns, arms):
    """Возвращает (доля яркости луча, 1 = фон). Формула как в прошивке."""
    u = (theta / (2.0 * math.pi) + height * turns + phase) * arms
    frac = u - math.floor(u)
    d = frac if frac < 0.5 else (1.0 - frac)
    if d >= SPIRAL_ARM_HALF:
        return None
    b = 1.0 - (d / SPIRAL_ARM_HALF)
    return b * b * (3.0 - 2.0 * b)


def render_side(angle, contrast, phase):
    turns = angle / 180.0
    arms = float(contrast)
    rows = []
    for y in range(MATRIX_HEIGHT):
        height = y / float(MATRIX_HEIGHT - 1)
        row = []
        for x in range(MATRIX_WIDTH):
            b = spiral_brightness(side_angle(x), height, phase, turns, arms)
            row.append(b)
        rows.append(row)
    return rows


def render_disk(angle, contrast, phase):
    turns = angle / 180.0
    arms = float(contrast)
    rings = []
    for ring in range(DISK_RING_COUNT):
        n = DISK_RING_SIZES[ring]
        height = disk_ring_radius(ring)
        row = []
        for seg in range(n):
            theta = seg / float(n) * 2.0 * math.pi
            row.append(spiral_brightness(theta, height, phase, turns, arms))
        rings.append(row)
    return rings


def print_side(rows):
    print("Боковая матрица 48x16 (строки сверху вниз = y 15..0):")
    for y in range(MATRIX_HEIGHT - 1, -1, -1):
        line = ""
        for b in rows[y]:
            if b is None:
                line += "."
            elif b > 0.75:
                line += "#"
            elif b > 0.4:
                line += "+"
            else:
                line += "-"
        print("  %2d |%s|" % (y, line))


def print_disk(rings):
    print("Верхний диск (кольца от центра к краю):")
    for ring in range(DISK_RING_COUNT - 1, -1, -1):
        line = ""
        for b in rings[ring]:
            if b is None:
                line += "."
            elif b > 0.75:
                line += "#"
            elif b > 0.4:
                line += "+"
            else:
                line += "-"
        print("  ring %d |%s|" % (ring, line))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--angle", type=float, default=45.0)
    ap.add_argument("--contrast", type=int, default=8)
    ap.add_argument("--phase", type=float, default=0.0)
    args = ap.parse_args()

    print("Спираль: угол %.0f градусов, лучей %d, фаза %.3f" %
          (args.angle, args.contrast, args.phase))
    print("")
    print_side(render_side(args.angle, args.contrast, args.phase))
    print("")
    print_disk(render_disk(args.angle, args.contrast, args.phase))


if __name__ == "__main__":
    main()
