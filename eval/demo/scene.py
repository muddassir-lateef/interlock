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
The warehouse of a recorded trial as a Blender scene, with everything placed at a given time.

Sizes follow warehouse.yaml, generate_warehouse.py and forklift.urdf.xacro. The building, the goods
on the shelves and the details of the machine are scenery.
"""

import bisect
import json
import math
from pathlib import Path
import random
import sys

import bmesh
import bpy
from mathutils import Quaternion, Vector

WORK = Path(sys.argv[sys.argv.index('--') + 1])
ASSETS = WORK / 'assets'
WALL_H = 6.2
M = {}


# ---------------------------------------------------------------- materials
def mat(name, colour=(0.8, 0.8, 0.8), rough=0.5, metal=0.0, emit=0.0, coat=0.0):
    if name in M:
        return M[name]
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*colour, 1)
    b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal
    b.inputs['Coat Weight'].default_value = coat
    if emit:
        b.inputs['Emission Color'].default_value = (*colour, 1)
        b.inputs['Emission Strength'].default_value = emit
    M[name] = m
    return m


def textured(
    name, folder, scale, tint=(1, 1, 1), rough=1.0, bump=0.5, metal=0.0, rotate=0.0, grey=0.0
):
    """Return a material from a texture set, projected on the object, `scale` per metre."""
    if name in M:
        return M[name]
    m = mat(name, metal=metal)
    t, b = m.node_tree, m.node_tree.nodes['Principled BSDF']
    co, mp = t.nodes.new('ShaderNodeTexCoord'), t.nodes.new('ShaderNodeMapping')
    mp.inputs['Scale'].default_value = (scale,) * 3
    mp.inputs['Rotation'].default_value = (0, 0, rotate)
    t.links.new(co.outputs['Object'], mp.inputs['Vector'])

    def image(file, data):
        n = t.nodes.new('ShaderNodeTexImage')
        n.image = bpy.data.images.load(str(ASSETS / folder / file), check_existing=True)
        n.projection, n.projection_blend = 'BOX', 0.15
        if data:
            n.image.colorspace_settings.name = 'Non-Color'
        t.links.new(mp.outputs['Vector'], n.inputs['Vector'])
        return n

    mix = t.nodes.new('ShaderNodeMix')
    mix.data_type, mix.blend_type = 'RGBA', 'MULTIPLY'
    mix.inputs['Factor'].default_value = 1
    mix.inputs['B'].default_value = (*tint, 1)
    hue = t.nodes.new('ShaderNodeHueSaturation')
    hue.inputs['Saturation'].default_value = 1 - grey
    hue.inputs['Value'].default_value = 1 + 2.2 * grey * (folder == 'box_profile_metal_sheet')
    t.links.new(image('Diffuse.jpg', False).outputs['Color'], hue.inputs['Color'])
    t.links.new(hue.outputs['Color'], mix.inputs['A'])
    t.links.new(mix.outputs['Result'], b.inputs['Base Color'])
    r = t.nodes.new('ShaderNodeMath')
    r.operation = 'MULTIPLY'
    r.inputs[1].default_value = rough
    t.links.new(image('Rough.jpg', True).outputs['Color'], r.inputs[0])
    t.links.new(r.outputs[0], b.inputs['Roughness'])
    if bump:
        n = t.nodes.new('ShaderNodeNormalMap')
        n.inputs['Strength'].default_value = bump
        t.links.new(image('nor_gl.jpg', True).outputs['Color'], n.inputs['Color'])
        t.links.new(n.outputs['Normal'], b.inputs['Normal'])
    return m


def stripes(name, a, b, width, rough=0.5):
    """Diagonal hazard stripes in the object's own axes."""
    if name in M:
        return M[name]
    m = mat(name, rough=rough)
    t = m.node_tree
    co, sep = t.nodes.new('ShaderNodeTexCoord'), t.nodes.new('ShaderNodeSeparateXYZ')
    t.links.new(co.outputs['Object'], sep.inputs[0])
    total = None
    for axis in 'XYZ':
        if total is None:
            total = sep.outputs[axis]
        else:
            add = t.nodes.new('ShaderNodeMath')
            t.links.new(total, add.inputs[0])
            t.links.new(sep.outputs[axis], add.inputs[1])
            total = add.outputs[0]
    mod = t.nodes.new('ShaderNodeMath')
    mod.operation = 'FLOORED_MODULO'
    mod.inputs[1].default_value = 2 * width
    t.links.new(total, mod.inputs[0])
    less = t.nodes.new('ShaderNodeMath')
    less.operation = 'LESS_THAN'
    less.inputs[1].default_value = width
    t.links.new(mod.outputs[0], less.inputs[0])
    mix = t.nodes.new('ShaderNodeMix')
    mix.data_type = 'RGBA'
    mix.inputs['A'].default_value, mix.inputs['B'].default_value = (*a, 1), (*b, 1)
    t.links.new(less.outputs[0], mix.inputs['Factor'])
    t.links.new(mix.outputs['Result'], t.nodes['Principled BSDF'].inputs['Base Color'])
    return m


# ---------------------------------------------------------------- shapes
def add(mesh_or_curve, name, material, parent=None, at=(0, 0, 0), rot=(0, 0, 0)):
    o = bpy.data.objects.new(name, mesh_or_curve)
    bpy.context.scene.collection.objects.link(o)
    if material:
        o.data.materials.append(material)
    o.location, o.rotation_euler, o.parent = at, rot, parent
    return o


def box(name, size, at, material, parent=None, bevel=0.0, rot=(0, 0, 0), segments=3, taper=None):
    """Return a box with rounded edges. taper(v) may move the corners first."""
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1)
    for v in bm.verts:
        v.co = Vector(a * b for a, b in zip(v.co, size))
        if taper:
            v.co = Vector(taper(v.co))
    if bevel:
        bmesh.ops.bevel(
            bm, geom=list(bm.edges), offset=bevel, segments=segments, affect='EDGES', profile=0.5
        )
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    if bevel:
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(50))
    return add(me, name, material, parent, at, rot)


def cyl(name, r, length, at, material, parent=None, rot=(0, 0, 0), sides=40, bevel=0.0, r2=None):
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm, cap_ends=True, segments=sides, radius1=r, radius2=r if r2 is None else r2, depth=length
    )
    if bevel:
        rim = [e for e in bm.edges if any(len(f.verts) > 4 for f in e.link_faces)]
        bmesh.ops.bevel(bm, geom=rim, offset=bevel, segments=3, affect='EDGES', profile=0.5)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(40))
    return add(me, name, material, parent, at, rot)


def text(words, size, at, material, parent=None, rot=(0, 0, 0), depth=0.0, align='CENTER'):
    c = bpy.data.curves.new(words, 'FONT')
    c.body, c.size, c.extrude, c.align_x, c.align_y = words, size, depth, align, 'CENTER'
    c.font = bpy.data.fonts.load('C:/Windows/Fonts/bahnschrift.ttf', check_existing=True)
    return add(c, words, material, parent, at, rot)


def empty(name, parent=None, at=(0, 0, 0)):
    return add(None, name, None, parent, at)


def prop(name, at, turn=0.0, height=None):
    """Import a Poly Haven model, standing on the floor at a place."""
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(ASSETS / name / f'{name}.gltf'))
    new = [o for o in bpy.data.objects if o not in before]
    bpy.context.view_layer.update()
    corners = [o.matrix_world @ Vector(c) for o in new if o.type == 'MESH' for c in o.bound_box]
    low = Vector(min(c[i] for c in corners) for i in range(3))
    high = Vector(max(c[i] for c in corners) for i in range(3))
    k = height / (high.z - low.z) if height else 1
    root = empty(name, at=at)
    root.scale, root.rotation_euler = (k,) * 3, (0, 0, turn)
    for o in new:
        if o.parent is None:
            o.parent = root
            o.location -= Vector(((low.x + high.x) / 2, (low.y + high.y) / 2, low.z))
    return root


# ---------------------------------------------------------------- forklift
def forklift():
    """Return the simulated machine with detail added. Same wheelbase, mast, fork and outline."""
    yellow = mat('paint', (0.95, 0.50, 0.03), 0.32, 0.0, coat=0.6)
    black = mat('black', (0.018, 0.019, 0.022), 0.45)
    steel = mat('steel', (0.16, 0.17, 0.19), 0.38, 0.85)
    bright = mat('chrome', (0.75, 0.76, 0.78), 0.16, 1.0)
    rubber = mat('rubber', (0.012, 0.012, 0.013), 0.85)
    glass = mat('glass', (0.01, 0.012, 0.016), 0.06, coat=1.0)
    blue = mat('led', (0.0, 0.22, 1.0), emit=2.6)
    red = mat('stop', (0.8, 0.02, 0.01), 0.3)
    hazard = stripes('hazard', (0.02, 0.02, 0.02), (0.95, 0.55, 0.02), 0.06)
    root = empty('forklift')
    root.rotation_mode = 'QUATERNION'

    # chassis: x from -0.90 to 0.25, z from 0.15 to 0.60
    box('skirt', (1.13, 0.52, 0.14), (-0.325, 0, 0.20), black, root, 0.03)
    box(
        'hood',
        (0.80, 0.54, 0.33),
        (-0.15, 0, 0.435),
        yellow,
        root,
        0.045,
        taper=lambda c: (
            c.x,
            c.y * (0.90 if c.z > 0 else 1),
            c.z - (0.04 if c.z > 0 and c.x < 0 else 0),
        ),
    )
    box('counterweight', (0.46, 0.74, 0.38), (-0.675, 0, 0.35), black, root, 0.09, segments=6)
    box('band', (0.30, 0.752, 0.055), (-0.70, 0, 0.34), yellow, root, 0.012)
    box('rear_plate', (0.012, 0.50, 0.09), (-0.902, 0, 0.245), hazard, root)
    box('deck', (0.42, 0.42, 0.05), (-0.66, 0, 0.565), black, root, 0.02)
    for i in range(6):
        box('vent', (0.012, 0.30, 0.012), (-0.80 + i * 0.045, 0, 0.592), steel, root, 0.003)
    for s in (-1, 1):
        box('seam', (0.72, 0.004, 0.006), (-0.15, s * 0.263, 0.42), black, root)
        box('led', (0.62, 0.008, 0.014), (-0.15, s * 0.272, 0.292), blue, root)
        text(
            'INTERLOCK',
            0.075,
            (-0.17, s * 0.2715, 0.365),
            black,
            root,
            (math.pi / 2, 0, 0 if s < 0 else math.pi),
        )
        box('fender', (0.36, 0.09, 0.03), (0.0, s * 0.325, 0.322), black, root, 0.012)
        for x in (-0.17, 0.17):
            box(
                'fender_end',
                (0.03, 0.09, 0.09),
                (x, s * 0.325, 0.285),
                black,
                root,
                0.012,
                rot=(0, -0.45 if x > 0 else 0.45, 0),
            )
        cyl(
            'lamp',
            0.032,
            0.02,
            (-0.902, s * 0.27, 0.42),
            mat('tail', (0.8, 0.01, 0.005), emit=1.2),
            root,
            (0, math.pi / 2, 0),
            bevel=0.004,
        )
    # head unit with a dark visor, a stop button and the beacon, behind the mast
    box('tower', (0.20, 0.34, 0.30), (0.06, 0, 0.74), black, root, 0.04)
    box('visor', (0.012, 0.28, 0.10), (-0.042, 0, 0.79), glass, root, 0.005)
    box('ring', (0.215, 0.355, 0.012), (0.06, 0, 0.70), blue, root, 0.004)
    cyl('stop_base', 0.040, 0.02, (-0.045, 0.0, 0.655), yellow, root, (0, math.pi / 2, 0))
    cyl('stop', 0.028, 0.035, (-0.062, 0.0, 0.655), red, root, (0, math.pi / 2, 0), bevel=0.006)
    cyl('beacon_foot', 0.045, 0.03, (0.06, 0.10, 0.905), black, root)
    beacon = cyl(
        'beacon',
        0.036,
        0.075,
        (0.06, 0.10, 0.955),
        mat('beacon', (1.0, 0.22, 0.0), 0.2, emit=1.8),
        root,
        bevel=0.012,
    )
    cyl('antenna', 0.006, 0.26, (0.02, -0.12, 1.0), black, root)

    # wheels, on their simulated axis
    wheels = []
    for s in (1, -1):
        hub = empty('wheel', root, (0, s * 0.33, 0.15))
        tyre = cyl('tyre', 0.15, 0.08, (0, 0, 0), rubber, hub, (math.pi / 2, 0, 0), 64, 0.012)
        tyre.name = 'tyre'
        cyl('rim', 0.095, 0.084, (0, 0, 0), yellow, hub, (math.pi / 2, 0, 0), 48, 0.006)
        cyl('hub', 0.045, 0.094, (0, 0, 0), steel, hub, (math.pi / 2, 0, 0), 24, 0.005)
        for i in range(6):
            a = i * math.pi / 3
            cyl(
                'bolt',
                0.009,
                0.092,
                (0.068 * math.cos(a), 0, 0.068 * math.sin(a)),
                bright,
                hub,
                (math.pi / 2, 0, 0),
                6,
            )
        wheels.append(hub)
    cyl('caster', 0.06, 0.05, (-0.80, 0, 0.06), rubber, root, (math.pi / 2, 0, 0), bevel=0.01)
    box('caster_fork', (0.05, 0.08, 0.09), (-0.80, 0, 0.13), steel, root, 0.01)
    cyl('stabiliser', 0.055, 0.05, (0.25, 0, 0.062), rubber, root, (math.pi / 2, 0, 0), bevel=0.01)

    # scanners on opposite corners
    for x, y in ((0.32, 0.42), (-0.95, -0.42)):
        box(
            'arm',
            (0.14, 0.12, 0.022),
            (x - math.copysign(0.05, x), y * 0.86, 0.07),
            steel,
            root,
            0.006,
        )
        cyl('scan_foot', 0.045, 0.035, (x, y, 0.095), yellow, root, bevel=0.004)
        cyl('scan_window', 0.038, 0.030, (x, y, 0.125), glass, root)
        cyl('scan_cap', 0.045, 0.022, (x, y, 0.150), black, root, bevel=0.006)

    # mast at x = 0.30: two outer channels from 0.15 to 2.05, inner rails, cylinder, chains
    for s in (-1, 1):
        box('channel_web', (0.08, 0.012, 1.90), (0.30, s * 0.244, 1.10), steel, root, 0.003)
        for x in (0.266, 0.334):
            box('channel_flange', (0.012, 0.055, 1.90), (x, s * 0.222, 1.10), steel, root, 0.003)
        box('inner_rail', (0.045, 0.028, 1.84), (0.30, s * 0.200, 1.08), bright, root, 0.004)
        box('chain', (0.020, 0.012, 1.55), (0.315, s * 0.075, 1.12), black, root)
        cyl(
            'pulley',
            0.036,
            0.025,
            (0.315, s * 0.075, 1.90),
            bright,
            root,
            (math.pi / 2, 0, 0),
            bevel=0.004,
        )
        cyl('tilt', 0.018, 0.34, (0.17, s * 0.17, 0.80), bright, root, (0, math.pi / 2 - 0.4, 0))
    cyl('lift_body', 0.034, 1.05, (0.285, 0, 0.72), black, root)
    cyl('lift_rod', 0.020, 0.72, (0.285, 0, 1.55), bright, root)
    for z in (0.22, 1.10, 2.02):
        box('cross', (0.05, 0.47, 0.06), (0.268, 0, z), steel, root, 0.008)
    box('cam', (0.05, 0.11, 0.045), (0.36, 0, 2.08), black, root, 0.01, rot=(0, 0.85, 0))
    cyl('cam_lens', 0.014, 0.02, (0.383, 0, 2.058), glass, root, (0, math.pi / 2 + 0.85, 0))

    # carriage and tines: origin at (0.37, 0, 0.05 + lift)
    fork = empty('fork', root, (0.37, 0, 0.05))
    for z in (0.09, 0.34):
        box('carriage', (0.035, 0.50, 0.075), (0.022, 0, z), steel, fork, 0.006)
    for s in (-1, 1):
        box('side', (0.030, 0.035, 0.40), (0.015, s * 0.21, 0.20), steel, fork, 0.005)
        box('shank', (0.040, 0.12, 0.40), (0.050, s * 0.18, 0.18), black, fork, 0.008)
        box(
            'tine',
            (0.98, 0.12, 0.040),
            (0.51, s * 0.18, 0.0),
            steel,
            fork,
            0.006,
            taper=lambda c: (
                c.x,
                c.y * (0.8 if c.x > 0 else 1),
                c.z * (0.35 if c.x > 0 else 1) - (0.010 if c.x > 0 else 0),
            ),
        )
    for i in range(5):
        box('guard', (0.016, 0.016, 0.44), (0.015, -0.20 + i * 0.10, 0.60), black, fork, 0.003)
    box('guard_top', (0.020, 0.46, 0.024), (0.015, 0, 0.82), black, fork, 0.005)
    return {'root': root, 'fork': fork, 'wheels': wheels, 'beacon': beacon}


# ---------------------------------------------------------------- goods
def carton(size, at, parent=None, turn=0.0, tone=0):
    tints = ((1.0, 0.78, 0.55), (0.90, 0.69, 0.48), (1.0, 0.84, 0.63))
    card = M.get(f'card{tone}')
    if not card:
        card = mat(f'card{tone}', rough=0.82)
        t, b = card.node_tree, card.node_tree.nodes['Principled BSDF']
        co, n = t.nodes.new('ShaderNodeTexCoord'), t.nodes.new('ShaderNodeTexNoise')
        n.inputs['Scale'].default_value, n.inputs['Detail'].default_value = 9, 8
        ramp = t.nodes.new('ShaderNodeValToRGB')
        base = [0.42 * c for c in tints[tone]]
        ramp.color_ramp.elements[0].color = (*[0.80 * c for c in base], 1)
        ramp.color_ramp.elements[1].color = (*[1.12 * c for c in base], 1)
        t.links.new(co.outputs['Object'], n.inputs['Vector'])
        t.links.new(n.outputs['Fac'], ramp.inputs['Fac'])
        t.links.new(ramp.outputs['Color'], b.inputs['Base Color'])
    x, y, z = size
    o = box('carton', (x - 0.006, y - 0.006, z - 0.004), at, card, parent, 0.006, (0, 0, turn), 2)
    tape = mat('tape', (0.50, 0.36, 0.20), 0.22, coat=0.5)
    box('tape', (x - 0.003, 0.045, z - 0.001), (0, 0, 0.0005), tape, o)
    label = mat('label', (0.82, 0.82, 0.80), 0.6)
    ink = mat('ink', (0.02, 0.02, 0.02), 0.7)
    for s in (-1, 1):
        w = min(0.11, 0.4 * x)
        box('label', (w, 0.001, 0.07), (-0.2 * x * s, s * (y / 2 - 0.0025), 0.12 * z), label, o)
        for i in range(7):
            box(
                'bar',
                (0.003 + 0.003 * (i % 3), 0.001, 0.028),
                (-0.2 * x * s - w * 0.36 + i * w * 0.12, s * (y / 2 - 0.0018), 0.12 * z - 0.012),
                ink,
                o,
            )
    return o


def pallet(name, mass):
    """1.2 x 0.8 m on three runners, as simulated, built from boards."""
    wood = textured('pallet_wood', 'plywood', 0.9, (0.82, 0.62, 0.42), 1.1, 0.8)
    root = empty(name)
    root.rotation_mode = 'QUATERNION'
    for i in range(7):
        box(
            'board',
            (0.135, 0.80, 0.021),
            (-0.5325 + i * 0.1775, 0, 0.1335),
            wood,
            root,
            0.003,
            segments=1,
        )
    for y in (-0.36, 0, 0.36):
        box('stringer', (1.2, 0.08, 0.022), (0, y, 0.111), wood, root, 0.003, segments=1)
        box('foot', (1.2, 0.08, 0.020), (0, y, 0.011), wood, root, 0.003, segments=1)
        for x in (-0.53, 0, 0.53):
            box('block', (0.14, 0.08, 0.080), (x, y, 0.060), wood, root, 0.004, segments=1)
    if mass > 0:
        rng = random.Random(name)
        for iz in range(2):
            for ix in range(3):
                for iy in range(2):
                    carton(
                        (0.30, 0.35, 0.25),
                        (-0.30 + ix * 0.30, -0.175 + iy * 0.35, 0.144 + 0.125 + iz * 0.25),
                        root,
                        0,
                        rng.randrange(3),
                    )
        strap = mat('strap', (0.02, 0.10, 0.28), 0.35)
        for x in (-0.24, 0.24):
            box('strap', (0.016, 0.704, 0.503), (x, 0, 0.3955), strap, root)
    return root


def rack(r):
    blue = mat('upright', (0.02, 0.10, 0.30), 0.42, coat=0.3)
    orange = mat('beam', (0.86, 0.20, 0.02), 0.42, coat=0.3)
    zinc = textured('decking', 'metal_plate', 1.5, (0.8, 0.82, 0.85), 1.0, 0.4, 0.6)
    kick = mat('kick', (0.34, 0.36, 0.38), 0.5)
    x0, y0, length, depth = r['x'], r['y'], r['length'], r['depth']
    box('plinth', (length - 0.02, depth - 0.02, 0.29), (x0, y0, 0.145), kick, None, 0.01)
    bays = max(1, round(length / 2.5))
    xs = [x0 - length / 2 + 0.04 + i * (length - 0.08) / bays for i in range(bays + 1)]
    for x in xs:
        for s in (-1, 1):
            box(
                'post', (0.08, 0.07, 2.4), (x, y0 + s * (depth / 2 - 0.04), 1.2), blue, None, 0.006
            )
            for k in range(22):
                box(
                    'slot',
                    (0.014, 0.0715, 0.03),
                    (x, y0 + s * (depth / 2 - 0.04), 0.42 + k * 0.09),
                    mat('hole', (0.004, 0.005, 0.01), 0.9),
                )
        for k in range(4):
            box(
                'brace',
                (0.025, depth * 1.03, 0.025),
                (x, y0, 0.55 + k * 0.5),
                blue,
                None,
                rot=(0.38 * (-1) ** k, 0, 0),
            )
    for i in (0, -1):  # end guards
        side = -1 if i == 0 else 1
        box(
            'end_guard',
            (0.012, depth - 0.04, 0.24),
            (xs[i] + side * 0.045, y0, 0.16),
            stripes('hazard_big', (0.02, 0.02, 0.02), (0.95, 0.55, 0.02), 0.10),
        )
    for z in (1.1, 1.9):
        for s in (-1, 1):
            box(
                'beam',
                (length - 0.09, 0.045, 0.11),
                (x0, y0 + s * (depth / 2 - 0.03), z - 0.02),
                orange,
                None,
                0.006,
            )
        box('deck', (length - 0.09, depth - 0.10, 0.02), (x0, y0, z + 0.025), zinc)
    rng = random.Random(r['name'])
    tote = [
        mat('tote0', (0.03, 0.16, 0.42), 0.4),
        mat('tote1', (0.35, 0.37, 0.40), 0.45),
        mat('tote2', (0.55, 0.05, 0.03), 0.4),
    ]
    for z in (0.29, 1.135, 1.935):  # dressing: goods on the shelves
        for i in range(bays):
            x, end = xs[i] + 0.16, xs[i + 1] - 0.12
            while x < end - 0.35:
                if rng.random() < 0.13:
                    x += rng.uniform(0.25, 0.6)
                    continue
                w = rng.choice((0.38, 0.46, 0.56))
                if x + w > end:
                    break
                for s in (-1, 1):
                    y = y0 + s * 0.22
                    if rng.random() < 0.24:
                        for k in range(rng.choice((1, 2))):
                            c = rng.choice(tote)
                            b = box(
                                'tote',
                                (w - 0.04, 0.38, 0.22),
                                (x + w / 2, y, z + 0.115 + k * 0.23),
                                c,
                                None,
                                0.02,
                                taper=lambda c: (
                                    c.x * (1 if c.z > 0 else 0.9),
                                    c.y * (1 if c.z > 0 else 0.9),
                                    c.z,
                                ),
                            )
                            box('rim', (w - 0.02, 0.40, 0.025), (0, 0, 0.10), c, b, 0.006)
                    else:
                        base = 0.0
                        for k in range(rng.choice((1, 1, 2))):
                            h = rng.choice((0.22, 0.28, 0.34))
                            if base + h > (0.70 if z < 1.9 else 0.8):
                                break
                            carton(
                                (w - 0.03, 0.40, h),
                                (x + w / 2, y, z + base + h / 2),
                                None,
                                rng.uniform(-0.04, 0.04),
                                rng.randrange(3),
                            )
                            base += h
                x += w
    text(
        r['name'].split('_')[1].upper(),
        0.34,
        (x0 - length / 2 - 0.012, y0, 2.0),
        mat('white', (0.85, 0.85, 0.85), 0.5),
        None,
        (math.pi / 2, 0, -math.pi / 2),
    )
    text(
        r['name'].split('_')[1].upper(),
        0.34,
        (x0 + length / 2 + 0.012, y0, 2.0),
        mat('white'),
        None,
        (math.pi / 2, 0, math.pi / 2),
    )
    for i in (0, -1):
        side = -1 if i == 0 else 1
        box('sign', (0.012, 0.52, 0.46), (xs[i] + side * 0.044, y0, 2.0), blue, None, 0.004)


# ---------------------------------------------------------------- building
def paint(size, at, material, rot=0.0):
    return box('paint', (*size, 0.002), (*at, 0.002), material, rot=(0, 0, rot))


def building(cfg):
    (x0, x1), (y0, y1) = cfg['bounds']['x'], cfg['bounds']['y']
    floor = textured(
        'floor', 'concrete_floor_worn_001', 0.22, (1.5, 1.52, 1.56), 0.55, 0.35, grey=0.5
    )
    box('floor', (x1 - x0 + 1, y1 - y0 + 1, 0.1), (0, 0, -0.05), floor)
    sheet = textured(
        'sheet', 'box_profile_metal_sheet', 0.5, (0.80, 0.87, 0.95), 0.9, 0.8, 0.1, grey=1.0
    )
    base = textured('wall_base', 'concrete_wall_008', 0.35, (0.80, 0.83, 0.88), 1.0, 0.6, grey=0.8)
    steel = mat('frame', (0.23, 0.25, 0.28), 0.5, 0.4)
    walls = {}
    for key, size, at in (
        ('s', (x1 - x0, 0.2), (0, y0 - 0.1)),
        ('n', (x1 - x0, 0.2), (0, y1 + 0.1)),
        ('w', (0.2, y1 - y0), (x0 - 0.1, 0)),
        ('e', (0.2, y1 - y0), (x1 + 0.1, 0)),
    ):
        walls[key] = [
            box('wall', (*size, 1.2), (*at, 0.6), base),
            box('wall', (*size, WALL_H - 1.2), (*at, (WALL_H + 1.2) / 2), sheet),
        ]
    for x in (-12, -8, -4, 0, 4, 8, 12):  # portal frames
        for key, y in (('s', y0 + 0.02), ('n', y1 - 0.02)):
            walls[key].append(
                box('column', (0.20, 0.10, WALL_H), (x, y, WALL_H / 2), steel, None, 0.01)
            )
        box('rafter', (0.14, y1 - y0, 0.24), (x, 0, WALL_H - 0.05), steel, None, 0.01)
        box('chord', (0.09, y1 - y0, 0.09), (x, 0, WALL_H - 0.75), steel, None, 0.01)
        for k in range(12):
            box(
                'web',
                (0.05, 0.05, 0.92),
                (x, y0 + 0.75 + k * 1.5, WALL_H - 0.42),
                steel,
                rot=(0.85 * (-1) ** k, 0, 0),
            )
    roof = box(
        'roof',
        (x1 - x0, y1 - y0, 0.1),
        (0, 0, WALL_H + 0.15),
        textured(
            'roof', 'box_profile_metal_sheet', 0.5, (0.40, 0.44, 0.50), 1.0, 0.8, 0.1, grey=1.0
        ),
    )
    for y in (-7.4, -2.6, 2.4, 7.2):
        box('tray', (x1 - x0, 0.14, 0.05), (0, y + 0.5, WALL_H - 0.9), steel)
        for x in (-9.5, -5.7, -1.9, 1.9, 5.7, 9.5):  # high-bay lamps
            cyl(
                'lamp',
                0.24,
                0.13,
                (x, y, WALL_H - 1.05),
                mat('lamp', (0.08, 0.085, 0.09), 0.4),
                r2=0.10,
            )
            cyl('bulb', 0.21, 0.01, (x, y, WALL_H - 1.12), mat('bulb', (1.0, 0.95, 0.86), emit=22))
            cyl('rod', 0.012, 0.9, (x, y, WALL_H - 0.55), steel, sides=8)
    # shutters at the dock and the staging area
    shutter = textured('shutter', 'painted_metal_shutter', 0.42, (0.62, 0.72, 0.85), 0.9, 1.0, 0.3)
    haz = stripes('hazard_big', (0.02, 0.02, 0.02), (0.95, 0.55, 0.02), 0.10)
    for key, x, face in (('w', x0 + 0.02, 1), ('e', x1 - 0.02, -1)):
        for y, label in (
            (6.5, 'DOCK A' if key == 'w' else 'STAGING'),
            (-6.5, 'DOCK B' if key == 'w' else 'CHARGING'),
        ):
            if label == 'CHARGING':
                continue
            walls[key].append(box('door', (0.06, 3.0, 3.3), (x, y, 1.65), shutter))
            for s in (-1, 1):
                walls[key].append(
                    box('jamb', (0.14, 0.16, 3.4), (x, y + s * 1.56, 1.7), haz, None, 0.01)
                )
            walls[key].append(box('head', (0.22, 3.3, 0.35), (x, y, 3.45), steel, None, 0.02))
            walls[key].append(
                text(
                    label,
                    0.42,
                    (x + face * 0.12, y, 4.05),
                    mat('white', (0.85, 0.85, 0.85), 0.5),
                    None,
                    (math.pi / 2, 0, face * math.pi / 2),
                )
            )
    # charging station behind the robot's start
    dark = mat('black', (0.018, 0.019, 0.022), 0.45)
    walls['e'] += [
        box('charger', (0.35, 0.8, 1.5), (x1 - 0.2, -6.5, 0.75), dark, None, 0.03),
        box('charger_face', (0.02, 0.6, 0.5), (x1 - 0.38, -6.5, 1.1), mat('frame'), None, 0.01),
        box(
            'charger_led',
            (0.012, 0.5, 0.03),
            (x1 - 0.392, -6.5, 1.42),
            mat('green', (0.0, 0.8, 0.12), emit=1.8),
        ),
        text(
            'CHARGING',
            0.30,
            (x1 - 0.03, -6.5, 2.2),
            mat('white'),
            None,
            (math.pi / 2, 0, -math.pi / 2),
        ),
    ]
    # floor markings
    line = mat('line', (0.90, 0.58, 0.03), 0.55)
    white = mat('white', (0.85, 0.85, 0.85), 0.5)
    for r in cfg['racks']:
        w, d = r['length'] / 2 + 0.35, r['depth'] / 2 + 0.35
        for s in (-1, 1):
            paint((2 * w + 0.08, 0.08), (r['x'], r['y'] + s * d), line)
            paint((0.08, 2 * d), (r['x'] + s * w, r['y']), line)
    for name, loc in cfg['locations'].items():
        if name in ('dock_a', 'staging', 'charging_bay'):
            c = math.copysign(1, loc['x'])
            for s in (-1, 1):
                paint((3.0, 0.08), (loc['x'] + c * 0.7, loc['y'] + s * 1.0), white)
            paint((0.08, 2.08), (loc['x'] - c * 0.8, loc['y']), white)
    for z in cfg['zones']:
        xs, ys = zip(*z['polygon'])
        cx, cy, w, h = (
            (min(xs) + max(xs)) / 2,
            (min(ys) + max(ys)) / 2,
            max(xs) - min(xs),
            max(ys) - min(ys),
        )
        zone = mat('zone', (0.62, 0.035, 0.03), 0.6)
        edge = stripes('zone_edge', (0.70, 0.03, 0.02), (0.85, 0.85, 0.85), 0.12)
        paint((w, h), (cx, cy), zone).location.z = 0.0015
        for s in (-1, 1):
            paint((w, 0.14), (cx, cy + s * (h / 2 - 0.07)), edge).location.z = 0.004
            paint((0.14, h), (cx + s * (w / 2 - 0.07), cy), edge).location.z = 0.004
        for words, size, dx in (('PEOPLE', 0.95, -0.50), ('WORKSPACE', 0.64, 0.42)):
            text(words, size, (cx + dx, cy, 0.006), white, rot=(0, 0, math.pi / 2))
    return walls, roof


def lights():
    scene = bpy.context.scene
    world = bpy.data.worlds.new('world')
    scene.world, world.use_nodes = world, True
    t = world.node_tree
    env = t.nodes.new('ShaderNodeTexEnvironment')
    env.image = bpy.data.images.load(str(ASSETS / 'empty_warehouse_01.hdr'))
    t.links.new(env.outputs[0], t.nodes['Background'].inputs[0])
    t.nodes['Background'].inputs[1].default_value = 0.22
    for y in (-7.4, -2.6, 2.4, 7.2):
        for x in (-6.0, 6.0):
            d = bpy.data.lights.new('bay', 'AREA')
            d.shape, d.size, d.size_y, d.energy = 'RECTANGLE', 9.0, 0.5, 330
            d.color = (1.0, 0.95, 0.87)
            add(d, 'bay', None, at=(x, y, WALL_H - 1.2))
    for x, y in ((-11.0, 6.5), (11.0, 6.5)):  # cooler light at the doors
        d = bpy.data.lights.new('door', 'AREA')
        d.size, d.energy, d.color, d.use_shadow = 2.5, 90, (0.72, 0.85, 1.0), False
        add(d, 'door', None, at=(x, y, 4.4), rot=(0, 0.6 * math.copysign(1, x), 0))


def dressing(cfg):
    """Things that are scenery only: outside the robot's paths, not in the simulation."""
    prop('korean_fire_extinguisher_01', (-4.3, 8.75, 0.35), math.pi, 0.55)
    prop('hand_truck', (4.6, 8.62, 0), math.pi, 1.25)
    prop('ladder_sectioned_01', (7.0, 8.78, 0), 0, 2.6)
    prop('metal_tool_chest', (-7.2, -8.55, 0), 0, 0.95)
    for i, (x, y) in enumerate(((-11.4, -8.3), (-10.7, -8.45), (-11.35, -7.6))):
        prop('barrel_03', (x, y, 0), i * 1.3, 0.88)
    prop('modular_airduct_circular_01', (0, -8.6, WALL_H - 1.9), 0)
    rng = random.Random(4)
    for x in (2.4, 3.8):
        p = pallet('scenery', 1)
        p.location = (x, -8.4, 0)
        for i in range(3):
            carton(
                (0.36, 0.5, 0.3),
                (x - 0.37 + i * 0.37, -8.4, 0.80),
                None,
                rng.uniform(-0.1, 0.1),
                i,
            )


def clutter(cfg):
    """Show the simulated obstacles, 0.5 x 0.5 x 0.8 m, as stacked blue crates."""
    c = mat('crate', (0.02, 0.13, 0.36), 0.42)
    for o in cfg.get('obstacles', []):
        sx, sy, sz = o['size']
        for k in range(3):
            h = sz / 3
            b = box(
                'crate',
                (sx - 0.03, sy - 0.03, h - 0.01),
                (o['x'], o['y'], h * (k + 0.5)),
                c,
                None,
                0.02,
            )
            box('rim', (sx, sy, 0.03), (0, 0, h / 2 - 0.03), c, b, 0.006)
            for s in (-1, 1):
                box(
                    'grip',
                    (0.14, sy - 0.026, 0.035),
                    (0, 0, 0.03),
                    mat('hole', (0.004, 0.005, 0.01), 0.9),
                    b,
                )


# ---------------------------------------------------------------- a trial
class Trial:

    def __init__(self, path):
        d = json.loads(Path(path).read_text())
        self.cfg, self.events = d['info']['scenario']['layout'], d['events']
        self.poses, self.joints = d['poses'], d['joints']
        self.times = {n: [p[0] for p in ps] for n, ps in self.poses.items()}
        self.jt = [j[0] for j in self.joints]

    def build(self):
        self.walls, self.roof = building(self.cfg)
        for r in self.cfg['racks']:
            rack(r)
        clutter(self.cfg)
        dressing(self.cfg)
        lights()
        self.truck = forklift()
        self.pallets = {p['name']: pallet(p['name'], p['load_mass']) for p in self.cfg['pallets']}

    def pose(self, name, t):
        ps, ts = self.poses[name], self.times[name]
        i = min(max(bisect.bisect_right(ts, t) - 1, 0), len(ts) - 2)
        a, b = ps[i], ps[i + 1]
        k = min(max((t - a[0]) / (b[0] - a[0]), 0), 1)
        p = Vector(a[1:4]).lerp(Vector(b[1:4]), k)
        qa, qb = Quaternion(a[4:]).normalized(), Quaternion(b[4:]).normalized()
        return p, qa.slerp(qb, k)

    def joint(self, t):
        i = min(max(bisect.bisect_right(self.jt, t) - 1, 0), len(self.joints) - 2)
        a, b = self.joints[i], self.joints[i + 1]
        k = min(max((t - a[0]) / max(b[0] - a[0], 1e-6), 0), 1)
        return [x + (y - x) * k for x, y in zip(a[1:], b[1:])]

    def place(self, t):
        p, q = self.pose('forklift', t)
        self.truck['root'].location, self.truck['root'].rotation_quaternion = p, q
        lift, left, right = self.joint(t)
        self.truck['fork'].location.z = 0.05 + lift
        for hub, angle in zip(self.truck['wheels'], (left, right)):
            hub.rotation_euler = (0, angle % (2 * math.pi), 0)
        for name, o in self.pallets.items():
            o.location, o.rotation_quaternion = self.pose(name, t)


def merge_static(keep):
    """Join everything that never moves by material, so that a frame renders quickly."""
    skip = set()
    for k in keep:
        skip.add(k)
        skip.update(k.children_recursive)
    groups = {}
    for o in list(bpy.data.objects):
        if o in skip or o.type != 'MESH' or len(o.data.materials) != 1:
            continue
        m = o.data.materials[0]
        # box-projected and striped materials use object axes, so those objects stay separate
        if (
            m
            and any(n.type == 'TEX_COORD' for n in m.node_tree.nodes)
            and not m.name.startswith('card')
        ):
            continue
        groups.setdefault((m.name if m else ''), []).append(o)
    for objects in groups.values():
        bm = bmesh.new()
        for o in objects:
            me = o.data.copy()
            me.transform(o.matrix_world)
            bm.from_mesh(me)
            bpy.data.meshes.remove(me)
        me = bpy.data.meshes.new('merged')
        bm.to_mesh(me)
        bm.free()
        me.materials.append(objects[0].data.materials[0])
        add(me, 'merged', None)
        for o in objects:
            kids = [(c, c.matrix_world.copy()) for c in o.children]
            bpy.data.objects.remove(o)
            for c, w in kids:
                c.matrix_world = w


def camera(at, target, lens=35, focus=None, fstop=4.0, roll=0.0):
    scene = bpy.context.scene
    if not scene.camera:
        scene.camera = add(bpy.data.cameras.new('camera'), 'camera', None)
    c, at, target = scene.camera, Vector(at), Vector(target)
    q = (target - at).to_track_quat('-Z', 'Y')
    c.rotation_mode = 'QUATERNION'
    c.location, c.rotation_quaternion = at, q @ Quaternion((0, 0, 1), roll)
    c.data.lens, c.data.clip_end = lens, 80
    c.data.dof.use_dof = focus is not None
    if focus is not None:
        c.data.dof.focus_distance = max(0.3, (Vector(focus) - at).length)
        c.data.dof.aperture_fstop = fstop


def settings(width=1920, height=1080, samples=24):
    s = bpy.context.scene
    s.render.engine = 'BLENDER_EEVEE'
    s.render.resolution_x, s.render.resolution_y = width, height
    s.eevee.taa_render_samples = samples
    s.eevee.use_raytracing = True
    s.eevee.use_shadows = True
    s.eevee.shadow_resolution_scale = 0.5
    s.eevee.shadow_pool_size = '1024'
    s.render.image_settings.file_format = 'JPEG'
    s.render.image_settings.quality = 94
    s.view_settings.view_transform = 'AgX'
    s.view_settings.look = 'AgX - High Contrast'
    s.view_settings.exposure = 0.25
