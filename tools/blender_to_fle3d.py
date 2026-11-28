# -*- coding: utf-8 -*-
"""
Конвертер модели -> FleXSeeR (.fle3d) средствами Blender.

Blender умеет открыть практически всё (FBX, OBJ, GLB/GLTF, VRM, Blend),
поэтому этот путь подходит, если исходный файл не .glb или если нужно
подготовить модель вручную (упростить, удалить лишнее, поправить позу).

Запуск (Blender 3.6 / 4.x):
    blender --background --python blender_to_fle3d.py -- model.glb out.fle3d
или из самого Blender: Scripting -> Text Editor -> открыть файл -> Run Script
(тогда параметры задаются в переменной ARGS ниже).

Что делает скрипт:
  1) импортирует модель;
  2) находит меш (и арматуру, если она есть);
  3) прогоняет анимацию и запекает положения вершин в кадры;
  4) нормализует модель по габаритам (с учётом всего хода анимации);
  5) пишет .fle3d.

Если в модели несколько анимаций, запекается несколько клипов — лампа
переключает их параметром CLIP. Список клипов задаётся шестым аргументом
(имена через запятую или номера). По умолчанию берётся первый клип.

Анимация запекается, поэтому прошивке не нужен скелет: только готовые
кадры. На матрице 48x16 этого достаточно, а кода в прошивке заметно меньше.
"""

import os
import sys

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fle3d

# Параметры запуска из Blender (если запускаем не из командной строки)
ARGS = ["model.glb", "out.fle3d"]

# Бюджет лампы: сколько вершин и треугольников она держит
MAX_VERTS = 600
MAX_TRIS = 800

# уровни упрощения: чем больше число, тем мельче ячейка и меньше полигонов
GRIDS = [0, 40, 32, 26, 22, 20, 18, 16, 14, 12, 10, 8, 6]


def script_args():
    if "--" in sys.argv:
        return sys.argv[sys.argv.index("--") + 1:]
    return ARGS


def import_model(path):
    ext = os.path.splitext(path)[1].lower()
    if ext in (".glb", ".gltf"):
        bpy.ops.import_scene.gltf(filepath=path)
    elif ext == ".fbx":
        bpy.ops.import_scene.fbx(filepath=path)
    elif ext == ".obj":
        bpy.ops.wm.obj_import(filepath=path)
    elif ext in (".usd", ".usda", ".usdc", ".usdz"):
        bpy.ops.wm.usd_import(filepath=path)     # USD-импортёр встроен в Blender
    elif ext == ".blend":
        bpy.ops.wm.open_mainfile(filepath=path)
    else:
        raise SystemExit("unsupported source: %s" % ext)


def find_mesh_objects():
    """
    Все меши сцены. Их нужно объединить: в glTF-моделях часто десятки
    отдельных мешей (кубики Minecraft, детали персонажа), и если взять
    только самый большой, модель потеряет половину формы.
    """
    objs = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    if not objs:
        raise SystemExit("no mesh in scene")
    objs.sort(key=lambda o: o.name)
    return objs


def mesh_geometry(objs):
    """
    Общая геометрия всех мешей: вершины, треугольники и цвета.

    Возвращает (offsets, triangles, colors), где offsets[i] — сдвиг
    индексов вершин i-го меша в общем массиве.
    """
    offsets = []
    tris = []
    cols = []
    base = 0
    for obj in objs:
        offsets.append(base)
        for poly in obj.data.polygons:
            v = list(poly.vertices)
            for i in range(1, len(v) - 1):
                tris.append((base + v[0], base + v[i], base + v[i + 1]))
        tex_cols = colors_from_texture(obj)
        if tex_cols:
            cols.extend(tex_cols)
        else:
            cols.extend([object_color(obj)] * len(obj.data.vertices))
        base += len(obj.data.vertices)
    return offsets, tris, cols


def evaluated_positions(obj, frame):
    """Положения вершин на кадре (с учётом арматуры)."""
    bpy.context.scene.frame_set(frame)
    dg = bpy.context.evaluated_depsgraph_get()
    obj_eval = obj.evaluated_get(dg)
    me = obj_eval.to_mesh()
    try:
        return [tuple(v.co) for v in me.vertices]
    finally:
        obj_eval.to_mesh_clear()


def evaluated_positions_multi(objs, frame):
    """Положения вершин всех мешей на кадре — в общем массиве."""
    out = []
    for obj in objs:
        out.extend(evaluated_positions(obj, frame))
    return out


def object_color(obj):
    """Цвет объекта: вершинный цвет, иначе цвет материала."""
    me = obj.data
    if len(me.vertex_colors) > 0:
        layer = me.vertex_colors.active
        c = layer.data[0].color
        return (int(c[0] * 255), int(c[1] * 255), int(c[2] * 255), 255)
    if len(me.materials) > 0 and me.materials[0] is not None:
        c = me.materials[0].diffuse_color
        return (int(c[0] * 255), int(c[1] * 255), int(c[2] * 255), 255)
    return (220, 220, 220, 255)


def colors_from_texture(obj):
    """
    Запекает текстуру материала в цвета вершин: в матрице 48x16 текстура
    не помещается, а одноцветная модель выглядит бедно. Если у модели есть
    текстура — берём цвет пикселя в UV-координате каждой вершины.
    Возвращает список цветов или None, если текстуры нет.
    """
    me = obj.data
    uv_layer = me.uv_layers.active if len(me.uv_layers) else None
    if uv_layer is None:
        return None
    if not len(me.materials) or me.materials[0] is None:
        return None

    mat = me.materials[0]
    if not mat.use_nodes:
        return None

    image = None
    for node in mat.node_tree.nodes:
        if node.type == "TEX_IMAGE" and node.image is not None:
            image = node.image
            break
    if image is None:
        return None

    try:
        import numpy as np
    except ImportError:
        return None

    w, h = image.size
    if w == 0 or h == 0:
        return None

    buf = np.empty(w * h * 4, dtype=np.float32)
    image.pixels.foreach_get(buf)
    buf = buf.reshape(h, w, 4)

    def sample(u, v):
        x = int(u * w) % w
        y = int(v * h) % h
        px = buf[y, x]
        rgb = [px[0], px[1], px[2]]
        if px[3] < 0.5:
            return None
        # Blender отдаёт линейные значения — возвращаем в sRGB
        out = []
        for c in rgb:
            c = max(0.0, min(1.0, c))
            s = 12.92 * c if c <= 0.0031308 else 1.055 * (c ** (1 / 2.4)) - 0.055
            out.append(int(max(0.0, min(1.0, s)) * 255))
        return (out[0], out[1], out[2], 255)

    cols = [None] * len(me.vertices)
    fallback = object_color(obj)
    for poly in me.polygons:
        for vi in poly.vertices:
            if cols[vi] is not None:
                continue
            uv = uv_layer.data[vi].uv
            cols[vi] = sample(uv[0], uv[1]) or fallback
    return cols


def triangles_of(obj):
    tris = []
    for poly in obj.data.polygons:
        v = list(poly.vertices)
        for i in range(1, len(v) - 1):
            tris.append((v[0], v[i], v[i + 1]))
    return tris


def find_animated_object():
    """
    Объект, на котором живёт анимация: арматура (для скелетных моделей)
    либо сам меш. Возвращает None, если анимации нет.
    """
    fallback = None
    for obj in bpy.context.scene.objects:
        ad = obj.animation_data
        if not ad or not ad.action:
            continue
        if obj.type == "ARMATURE":
            return obj
        if fallback is None:
            fallback = obj
    return fallback


def list_actions():
    """Все действия сцены (импортёр glTF называет их по именам клипов)."""
    return sorted(bpy.data.actions, key=lambda a: a.name)


def set_action(obj, act):
    """Назначает действие объекту и отключает NLA-дорожки."""
    ad = obj.animation_data
    if ad is None:
        return False
    for track in ad.nla_tracks:
        track.mute = True
    ad.action = act
    return True


def pick_actions(spec, limit):
    """
    Выбор клипов по списку «имена или номера через запятую».
    limit — максимум клипов (0 — без ограничения).
    Пустой spec означает «взять первые limit клипов».
    """
    acts = list_actions()
    if not acts:
        return []

    wanted = []
    if spec:
        for part in spec.split(","):
            part = part.strip()
            if not part:
                continue
            if part.lstrip("-").isdigit():
                i = int(part)
                if 0 <= i < len(acts):
                    wanted.append(acts[i])
                    continue
                raise SystemExit("клипа с номером %d нет (всего %d)" % (i, len(acts)))
            hits = [a for a in acts if part.lower() in a.name.lower()]
            if not hits:
                raise SystemExit("клип '%s' не найден" % part)
            wanted.append(hits[0])
    else:
        wanted = list(acts)

    # убираем повторы, сохраняя порядок
    out = []
    for a in wanted:
        if a not in out:
            out.append(a)
    if limit > 0:
        out = out[:limit]
    return out


def bake_clips(objs, actions, anim_obj, scene_fps, fps, max_frames):
    """
    Запекает клипы в кадры. Возвращает список (кадры, fps, имя).
    Число кадров на клип ограничено max_frames: длинная анимация
    семплируется равномерно по всей длительности.
    """
    clips = []
    for act in actions:
        if anim_obj is not None:
            if not set_action(anim_obj, act):
                anim_obj = None
        start = int(act.frame_range[0])
        end = int(act.frame_range[1])
        if end < start:
            end = start
        dur = (end - start) / scene_fps
        count = max(1, int(round(dur * fps))) if dur > 0.0 else 1
        out_fps = fps
        if count > max_frames > 0:
            count = max_frames
            out_fps = max(1, int(round(count / dur))) if dur > 0.0 else fps
        elif dur > 0.0 and count > 1:
            out_fps = max(1, int(round(count / dur)))

        if count > 1:
            step = (end - start) / float(count - 1)
            frame_list = [start + int(round(i * step)) for i in range(count)]
            frames = []
            for f in frame_list:
                frames.append(evaluated_positions_multi(objs, f))
        else:
            frames = [evaluated_positions_multi(objs, start)]
        clips.append((frames, out_fps, act.name))
        print("  clip      : %-28s %d frames @ %d fps" % (act.name, len(frames), out_fps))
    return clips


def bbox_of(points):
    """Габариты набора точек: (min, max) по каждой оси."""
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    zs = [p[2] for p in points]
    return ((min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs)))


def main():
    args = script_args()
    if len(args) < 2:
        raise SystemExit("usage: blender --background --python blender_to_fle3d.py -- src dst")
    src, dst = args[0], args[1]
    fps = int(args[2]) if len(args) > 2 else 24
    # Предел кадров в файле. Длинная анимация семплируется равномерно:
    # прошивка интерполирует между кадрами, поэтому 72 кадра хватает.
    max_frames = int(args[3]) if len(args) > 3 else 72
    # Упрощение сетки: число ячеек по большей оси (0 — не упрощать).
    # Нужно для моделей с десятками тысяч граней — лампе больше некуда.
    grid = int(args[4]) if len(args) > 4 else 0
    # Клипы анимации: имена или номера через запятую ("-" — не заданы)
    clip_spec = args[5] if len(args) > 5 else "-"
    # Максимум клипов в файле (0 — без ограничения)
    clip_limit = int(args[6]) if len(args) > 6 else 8
    if clip_spec == "-":
        clip_spec = ""
    # Бюджет размера файла .fle3d, КБ (прошивка читает файл целиком в PSRAM)
    max_kb = int(args[7]) if len(args) > 7 else 900

    import_model(src)
    objs = find_mesh_objects()
    scene = bpy.context.scene

    actions = pick_actions(clip_spec, clip_limit)
    if not actions:
        print("no animation found - writing a static pose")
        actions = []

    mesh = fle3d.Mesh()
    _offsets, mesh.triangles, mesh.colors = mesh_geometry(objs)
    print("  meshes    : %d, vertices: %d" % (len(objs), len(mesh.colors)))

    anim_obj = find_animated_object()
    scene_fps = float(scene.render.fps) or 24.0

    # --- запекание клипов ---
    clips = bake_clips(objs, actions, anim_obj, scene_fps, fps, max_frames)

    # --- починка вылетевших кадров ---
    frames_lists = [fr for (fr, _f, _n) in clips]
    frames_lists, fixed, kept = fle3d.repair_frames(frames_lists)
    if fixed:
        print("  repaired  : %d broken frames" % fixed)
    if len(kept) != len(clips):
        print("  dropped   : %d broken clips" % (len(clips) - len(kept)))
        clips = [clips[i] for i in kept]
    clips = [(frames_lists[i], clips[i][1], clips[i][2]) for i in range(len(clips))]
    frames_lists = [c[0] for c in clips]

    # --- оси: Blender Z-верх -> система сцены Y-верх ---
    frames_lists = [[fle3d.blender_to_scene(p) for p in fr] for fr in frames_lists]

    # --- убираем отделённые статичные реквизиты (куб-платформа, мяч и т.п.) ---
    drop = fle3d.find_detached_props(frames_lists)
    if drop:
        print("  props     : dropped %d detached static vertices" % len(drop))
        mesh, frames_lists = fle3d.keep_vertices(
            mesh, frames_lists, drop)
        clips = [(frames_lists[i], clips[i][1], clips[i][2])
                 for i in range(len(clips))]
        # базовая поза берётся из обновлённых кадров
        if clips:
            mesh.positions = list(clips[0][0][0])

    # --- убираем ходьбу по миру: персонаж должен остаться в центре ---
    frames_lists = fle3d.lock_root_motion(frames_lists, up_axis=1)

    clips = [(frames_lists[i], clips[i][1], clips[i][2]) for i in range(len(clips))]

    if clips:
        mesh.positions = clips[0][0][0]
    else:
        mesh.positions = evaluated_positions_multi(objs, scene.frame_start)

    # центрирование: модель должна стоять в начале координат сцены.
    # Учитываем все кадры всех клипов — иначе при переключении клипа
    # модель «прыгала» бы относительно оси цилиндра.
    all_frames = [fr for (frames, _f, _n) in clips for fr in frames]
    print("  bbox raw  : %s" % (bbox_of([p for fr in all_frames for p in fr]),))
    fle3d.center_model(mesh, all_frames)
    print("  bbox ctr  : %s" % (bbox_of([p for fr in all_frames for p in fr]),))

    # нормализация по габаритам с учётом всей анимации
    allpos = list(mesh.positions) + [p for fr in all_frames for p in fr]
    tmp = fle3d.Mesh()
    tmp.positions = allpos
    k = fle3d.normalize_mesh(tmp)
    print("  scale k   : %.6g" % k)
    mesh.positions = [(p[0] * k, p[1] * k, p[2] * k) for p in mesh.positions]
    clips = [([[(p[0] * k, p[1] * k, p[2] * k) for p in fr] for fr in frames], cfps, name)
             for (frames, cfps, name) in clips]

    # упрощение сетки: общая разметка вершин для всех клипов.
    # Если уровень не задан, подбираем его под бюджет лампы.
    def apply_grid(src_mesh, src_clips):
        grids = [grid] if grid > 0 else list(GRIDS)
        best = None
        for g in grids:
            if g > 1:
                m2, nc = fle3d.decimate_cluster_multi(
                    src_mesh, g, [c[0] for c in src_clips])
                c2 = [(nc[i], src_clips[i][1], src_clips[i][2])
                      for i in range(len(src_clips))]
            else:
                m2, c2 = src_mesh, src_clips
            if m2.vertex_count <= MAX_VERTS and m2.tri_count <= MAX_TRIS:
                return g, m2, c2
            if best is None:
                best = (g, m2, c2)  # на случай, если ничего не подошло
        return best

    g, mesh, clips = apply_grid(mesh, clips)
    if g > 1:
        print("  decimated : grid %d -> %d verts / %d tris" % (
            g, mesh.vertex_count, mesh.tri_count))
    if mesh.vertex_count > MAX_VERTS or mesh.tri_count > MAX_TRIS:
        print("  warning   : %d verts / %d tris is over the lamp budget" % (
            mesh.vertex_count, mesh.tri_count))

    # --- бюджет размера файла ---
    # Кадры всех клипов — самая тяжёлая часть файла. Считаем по уже
    # упрощённой сетке: иначе модель с 30 тысячами вершин выглядела бы
    # слишком «тяжёлой» и мы бы выбросили половину кадров зря.
    budget = max_kb * 1024
    if clips:
        vcount = mesh.vertex_count
        base = fle3d.HEADER_SIZE + vcount * fle3d.VERTEX_STRIDE \
            + mesh.tri_count * 6
        per_frame = vcount * 6
        frames_total = sum(len(fr) for (fr, _f, _n) in clips)
        size_now = base + frames_total * per_frame
        if size_now > budget and per_frame > 0:
            max_total = int(max(0, budget - base) / per_frame)
            frames_each = int(max_total / len(clips))
            if frames_each < 8:
                frames_each = 8
            if frames_each < max_frames:
                print("  budget    : %d KB -> %d frames per clip" % (
                    max_kb, frames_each))
                clips = bake_clips(objs, actions, anim_obj, scene_fps, fps,
                                   frames_each)
                frames_lists = [fr for (fr, _f, _n) in clips]
                frames_lists, _fixed = fle3d.repair_frames(frames_lists)
                frames_lists = [[fle3d.blender_to_scene(p) for p in fr]
                                for fr in frames_lists]
                frames_lists = fle3d.lock_root_motion(frames_lists, up_axis=1)
                clips = [(frames_lists[i], clips[i][1], clips[i][2])
                         for i in range(len(clips))]
                # кадры пересчитаны — центрируем, масштабируем и упрощаем заново
                all_frames = [fr for (fr, _f, _n) in clips for fr in frames]
                fle3d.center_model(mesh, all_frames)
                allpos = list(mesh.positions) + [p for fr in all_frames for p in fr]
                tmp = fle3d.Mesh()
                tmp.positions = allpos
                k = fle3d.normalize_mesh(tmp)
                mesh.positions = [(p[0] * k, p[1] * k, p[2] * k) for p in mesh.positions]
                clips = [([[(p[0] * k, p[1] * k, p[2] * k) for p in fr]
                           for fr in frames], cfps, name)
                         for (frames, cfps, name) in clips]
                g, mesh, clips = apply_grid(mesh, clips)

    size = fle3d.write_fle3d(dst, mesh,
                             clips=[(fr, cfps) for (fr, cfps, _n) in clips],
                             loop=True)

    print("done: %s" % dst)
    print("  vertices  : %d" % mesh.vertex_count)
    print("  triangles : %d" % mesh.tri_count)
    print("  clips     : %d" % len(clips))
    for (frames, cfps, name) in clips:
        print("    %-28s %d frames @ %d fps" % (name, len(frames), cfps))
    print("  size      : %d bytes" % size)


if __name__ == "__main__":
    main()
