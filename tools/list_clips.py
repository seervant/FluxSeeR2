# -*- coding: utf-8 -*-
"""
Печатает список клипов анимации у каждой модели в папке.
Нужен, чтобы решить, какие клипы имеет смысл запекать в .fle3d.

Запуск:
    python list_clips.py [папка]
"""

import glob
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import glb_to_fle3d as G

folder = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "models")

srcs = []
for path in sorted(glob.glob(os.path.join(folder, "*.glb")) +
                   glob.glob(os.path.join(folder, "*.gltf")) +
                   glob.glob(os.path.join(folder, "*", "scene.gltf"))):
    srcs.append(path)

multi = 0
for path in srcs:
    try:
        js, _ = G.load_gltf(path)
    except Exception as e:
        print("%-52s ERROR %s" % (os.path.basename(path), e))
        continue
    anims = js.get("animations", [])
    names = [(a.get("name") or "(без имени)") for a in anims]
    if len(anims) > 1:
        multi += 1
    shown = ", ".join(names[:8])
    if len(names) > 8:
        shown += ", ..."
    print("%-52s clips=%-4d %s" % (os.path.basename(path), len(anims), shown))

print("")
print("models with more than one clip: %d of %d" % (multi, len(srcs)))
