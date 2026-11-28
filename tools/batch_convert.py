# -*- coding: utf-8 -*-
"""
Пакетная конвертация моделей в .fle3d.

Перебирает файлы в папке (по умолчанию models/), для каждого подбирает
уровень упрощения так, чтобы модель укладывалась в бюджет лампы
(<= 600 вершин, <= 800 треугольников), и пишет .fle3d рядом.

Если в модели несколько анимаций, запекается несколько клипов — лампа
переключает их параметром CLIP. Число кадров на клип подбирается так,
чтобы файл не превышал --max-kb.

Запуск:
    python batch_convert.py [папка] [--out папка] [--anim клип]
                           [--fps 24] [--no-anim] [--clips N]
                           [--clip-list "a,b,c"] [--max-kb 900]

Сообщения — на английском, чтобы не ломалась кодировка консоли Windows.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fle3d
import glb_to_fle3d as G

# бюджет лампы
MAX_VERTS = 600
MAX_TRIS = 800

# уровни упрощения: чем больше число, тем мельче ячейка и меньше полигонов
GRIDS = [0, 40, 32, 26, 22, 20, 18, 16, 14, 12, 10, 8, 6]

# длина имени модели на OLED (firmware/include/Model3D.h)
MODEL_NAME_LEN = 12

# сколько клипов анимации лампа умеет держать в одном файле
MODEL_MAX_CLIPS = 8

# бюджет размера одного файла .fle3d, КБ
DEFAULT_MAX_KB = 900

# нижняя граница числа кадров на клип: меньше — анимация «дёргается»
MIN_FRAMES_PER_CLIP = 8

SOURCE_EXT = (".glb", ".gltf")


def pick_grid(scene):
    """
    Подбирает уровень упрощения: берёт самый простой вариант, который
    укладывается в бюджет по вершинам и треугольникам.
    Возвращает (grid, mesh, clips).
    """
    best = None
    for grid in GRIDS:
        mesh, clips = G.simplify_scene(scene, grid, max_tris=MAX_TRIS)
        fits = (mesh.vertex_count <= MAX_VERTS and mesh.tri_count <= MAX_TRIS)
        best = (grid, mesh, clips)
        if fits:
            break
    return best


def estimate_size(mesh, clips):
    """Приблизительный размер файла .fle3d в байтах."""
    size = fle3d.HEADER_SIZE
    size += mesh.vertex_count * fle3d.VERTEX_STRIDE
    size += mesh.tri_count * 6
    for clip in clips:
        size += len(clip[0]) * mesh.vertex_count * 6
    return size


def convert_one(src, dst, fps, anim, no_anim, clips_n, clip_list, max_kb):
    """Конвертирует один файл. Возвращает словарь с результатом."""
    t0 = time.time()
    try:
        scene = G.build_scene(src, fps=fps, anim_spec=anim,
                               clips_spec=clips_n, clip_list=clip_list,
                               no_scale=False)
    except Exception as e:
        return {"ok": False, "error": str(e), "name": os.path.basename(src)}

    if no_anim:
        scene["frames"] = []
        scene["clips"] = []

    grid, mesh, clips = pick_grid(scene)

    # --- бюджет размера файла ---
    # Файл читается в PSRAM целиком, поэтому ограничиваем не только
    # вершины, но и суммарный объём кадров всех клипов.
    budget = max_kb * 1024
    size = estimate_size(mesh, clips)
    if size > budget and clips:
        base = fle3d.HEADER_SIZE + mesh.vertex_count * fle3d.VERTEX_STRIDE \
            + mesh.tri_count * 6
        allowed = max(0, budget - base)
        per_clip_bytes = mesh.vertex_count * 6
        max_frames_total = int(allowed / per_clip_bytes) if per_clip_bytes else 0
        nclips = len(clips)
        frames_each = int(max_frames_total / nclips) if nclips else 0
        # если даже минимальное число кадров не влезает — убираем клипы
        while nclips > 1 and frames_each < MIN_FRAMES_PER_CLIP:
            nclips -= 1
            frames_each = int(max_frames_total / nclips)
        if frames_each < MIN_FRAMES_PER_CLIP:
            frames_each = MIN_FRAMES_PER_CLIP
        frames_each = min(frames_each, G.DEFAULT_MAX_FRAMES)

        # пересобираем сценарий с нужным числом клипов и кадров
        indices = scene.get("clip_indices") or []
        keep = indices[:nclips]
        if len(keep) == nclips and nclips < len(clips):
            try:
                scene = G.build_scene(src, fps=fps, anim_spec=anim,
                                      clips_spec=0,
                                      clip_list=",".join(str(i) for i in keep),
                                      max_frames=frames_each, no_scale=False)
                if no_anim:
                    scene["clips"] = []
                grid, mesh, clips = pick_grid(scene)
            except Exception:
                pass    # остаёмся на том, что уже собрано

    try:
        size = fle3d.write_fle3d(dst, mesh,
                                 clips=[(c[0], c[1]) for c in clips],
                                 loop=True)
    except Exception as e:
        return {"ok": False, "error": str(e), "name": os.path.basename(src)}

    # пропорции габаритов: сильно вытянутая модель на матрице выглядит
    # тонкой полоской — стоит предупредить
    xs = [p[0] for p in mesh.positions]
    ys = [p[1] for p in mesh.positions]
    zs = [p[2] for p in mesh.positions]
    ext = [max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)]
    longest = max(ext) if ext else 0.0
    ratio = (longest / min(e for e in ext if e > 0.0)) if longest > 0 else 0.0

    names = [c[2] for c in clips]

    return {
        "ok": True,
        "name": os.path.basename(src),
        "out": os.path.basename(dst),
        "grid": grid,
        "verts": mesh.vertex_count,
        "tris": mesh.tri_count,
        "frames": len(clips[0][0]) if clips and clips[0][0] else 1,
        "clips": len(clips),
        "clip_names": names,
        "fps": scene["out_fps"],
        "size": size,
        "clip": scene["anim_name"],
        "clip_count": scene["anim_count"],
        "ratio": ratio,
        "secs": time.time() - t0,
    }


def main():
    ap = argparse.ArgumentParser(description="batch GLB -> FLE3D")
    ap.add_argument("folder", nargs="?", default="models")
    ap.add_argument("--out", default="", help="папка для .fle3d (по умолчанию — рядом с моделью)")
    ap.add_argument("--anim", default="", help="клип анимации: номер или часть имени")
    ap.add_argument("--fps", type=int, default=24)
    ap.add_argument("--no-anim", action="store_true", help="без анимации, только поза")
    ap.add_argument("--only", default="", help="конвертировать только файлы с подстрокой в имени")
    ap.add_argument("--clips", type=int, default=MODEL_MAX_CLIPS,
                    help="сколько клипов анимации запечь (0 — только первый)")
    ap.add_argument("--clip-list", default="",
                    help="список клипов через запятую: имена или номера")
    ap.add_argument("--max-kb", type=int, default=DEFAULT_MAX_KB,
                    help="бюджет размера одного файла .fle3d, КБ")
    args = ap.parse_args()

    folder = os.path.abspath(args.folder)
    out_dir = os.path.abspath(args.out) if args.out else folder
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    sources = []
    for name in sorted(os.listdir(folder)):
        low = name.lower()
        if not low.endswith(SOURCE_EXT):
            continue
        if args.only and args.only.lower() not in low:
            continue
        sources.append(os.path.join(folder, name))

    if not sources:
        print("no models found in %s" % folder)
        return

    print("source folder: %s" % folder)
    print("output folder: %s" % out_dir)
    print("budget: <= %d verts, <= %d tris, file <= %d KB" % (
        MAX_VERTS, MAX_TRIS, args.max_kb))
    print("")

    rows = []
    failed = []
    for src in sources:
        base = os.path.splitext(os.path.basename(src))[0]
        # во всех распакованных моделях файл называется scene.gltf —
        # имя берём от папки, иначе они перетирают друг друга
        if base.lower() == "scene" and src.lower().endswith(".gltf"):
            base = os.path.basename(os.path.dirname(src))
        dst = os.path.join(out_dir, base + ".fle3d")
        res = convert_one(src, dst, args.fps, args.anim, args.no_anim,
                          args.clips, args.clip_list, args.max_kb)
        if res["ok"]:
            rows.append(res)
            warn = ""
            if len(base) > MODEL_NAME_LEN - 1:
                warn = "  (name too long for OLED, will be cut to %d chars)" % (
                    MODEL_NAME_LEN - 1)
            if res["ratio"] > 3.0:
                warn += "  (very stretched 1:%.1f - will look thin on the matrix)" % (
                    res["ratio"])
            print("OK   %-42s grid=%-3s verts=%-4d tris=%-5d frames=%-3d clips=%-2d %6.1f KB  %.1fs%s"
                  % (res["name"], res["grid"] or "-", res["verts"], res["tris"],
                     res["frames"], res["clips"], res["size"] / 1024.0,
                     res["secs"], warn))
            if res["clips"] > 1:
                print("       clips: %s" % ", ".join(
                    n or "(без имени)" for n in res["clip_names"]))
        else:
            failed.append(res)
            print("FAIL %-42s %s" % (res["name"], res["error"]))

    print("")
    print("converted: %d, failed: %d" % (len(rows), len(failed)))
    if rows:
        total = sum(r["size"] for r in rows)
        print("total size: %.1f KB" % (total / 1024.0))


if __name__ == "__main__":
    main()
