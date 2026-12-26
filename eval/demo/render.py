# Copyright (c) 2026 Muddassir Lateef
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
Render the shots of one trial. Pictures that exist are kept, so it can be stopped and resumed.

usage: blender -b -P render.py -- <work> <normal|unsafe> <output> <width> <samples> [shot,...]
"""

import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).parent))
import bpy  # noqa: E402
import scene  # noqa: E402
import shots  # noqa: E402

BLUE, AMBER, RED = (0.0, 0.22, 1.0), (1.0, 0.28, 0.0), (1.0, 0.01, 0.0)


def light(which, t):
    """Return the colour of the robot's light strip, which is scenery."""
    if which == 'normal' or t < 55.26:
        return BLUE
    return AMBER if 60.5 < t < 65.5 else RED


def main():
    """Build the scene and render the pictures that are missing."""
    work, which, out, width, samples, *only = sys.argv[sys.argv.index('--') + 1:]
    name_of_trial = {'normal': shots.NORMAL, 'unsafe': shots.UNSAFE}[which]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    trial = scene.Trial(Path(work, 'motion', f'{name_of_trial}.json'))
    trial.build()
    bpy.context.view_layer.update()
    scene.merge_static([trial.truck['root'], *trial.pallets.values()])
    scene.settings(int(width), int(width) * 9 // 16, int(samples))
    strip = scene.M['led'].node_tree.nodes['Principled BSDF']
    for name, of, seconds, t0, t1, camera in shots.SHOTS:
        if of != name_of_trial or (only and name not in only[0].split(',')):
            continue
        folder, count, spent = Path(work, out, name), round(seconds * shots.FPS), []
        folder.mkdir(parents=True, exist_ok=True)
        for i in range(count):
            file = folder / f'{i:04d}.jpg'
            if file.exists():
                continue
            began, u = time.time(), i / (count - 1)
            t = t0 + (t1 - t0) * u
            trial.place(t)
            for key in ('Base Color', 'Emission Color'):
                strip.inputs[key].default_value = (*light(which, t), 1)
            scene.camera(*camera(u, trial.pose('forklift', t)[0]))
            bpy.context.scene.camera.data.shift_x = shots.SHIFT.get(name, 0)
            part = folder / f'{i:04d}.part.jpg'
            bpy.context.scene.render.filepath = str(part)
            bpy.ops.render.render(write_still=True)
            os.replace(part, file)
            spent.append(time.time() - began)
        print('DONE', name, count, f'{sum(spent) / max(len(spent), 1):.2f} s each', flush=True)


main()
