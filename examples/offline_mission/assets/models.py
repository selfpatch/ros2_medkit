# Copyright 2026 ahmedsleem109
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Build the models of the robot and the field with Blender.

The results are in assets/meshes. Only run this after a change here or in field.py:

    blender -b --factory-startup -P assets/models.py                      all models
    blender -b --factory-startup -P assets/models.py -- wheel depot       some of them
"""

import math
import os
import random
import sys
import tempfile

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from field import PANEL, ROWS  # noqa: E402, I100

MESHES = os.path.join(HERE, 'meshes')
TILT = math.radians(PANEL['tilt_deg'])
# Rotations that turn a cylinder from the z axis to the x or the y axis.
ALONG_X = (0, math.pi / 2, 0)
ALONG_Y = (math.pi / 2, 0, 0)

# Colour, metallic, roughness.
MATERIALS = {
    'alu': ((0.55, 0.56, 0.58), 0.9, 0.35),
    'black': ((0.01, 0.01, 0.01), 0, 0.6),
    'blue': ((0.012, 0.14, 0.52), 0.05, 0.32),
    'concrete': ((0.42, 0.41, 0.39), 0, 0.9),
    'dark': ((0.018, 0.019, 0.022), 0.1, 0.55),
    'glass': ((0.004, 0.005, 0.008), 0.3, 0.06),
    'green': ((0.05, 0.30, 0.10), 0.1, 0.5),
    'grey': ((0.13, 0.135, 0.145), 0.2, 0.5),
    'lamp': ((1, 0.95, 0.8), 0, 0.3),
    'leaf': ((0.045, 0.095, 0.025), 0, 0.9),
    'leaf_light': ((0.075, 0.13, 0.035), 0, 0.9),
    'orange': ((0.80, 0.16, 0.012), 0.05, 0.32),
    'red': ((0.65, 0.02, 0.015), 0, 0.4),
    'rubber': ((0.012, 0.012, 0.013), 0, 0.85),
    'steel': ((0.30, 0.31, 0.32), 0.85, 0.45),
    'white': ((0.75, 0.76, 0.76), 0, 0.35),
    'wood': ((0.16, 0.10, 0.06), 0, 0.85),
    'yellow': ((0.85, 0.55, 0.02), 0, 0.5),
}


def material(name):
    found = bpy.data.materials.get(name)
    if found:
        return found
    rgb, metallic, roughness = MATERIALS[name]
    made = bpy.data.materials.new(name)
    made.use_nodes = True
    shader = made.node_tree.nodes['Principled BSDF']
    shader.inputs['Base Color'].default_value = (*rgb, 1)
    shader.inputs['Metallic'].default_value = metallic
    shader.inputs['Roughness'].default_value = roughness
    if name == 'lamp':
        shader.inputs['Emission Color'].default_value = (*rgb, 1)
        shader.inputs['Emission Strength'].default_value = 3
    return made


def picture_material(name, path, metallic, roughness):
    made = bpy.data.materials.new(name)
    made.use_nodes = True
    nodes = made.node_tree
    shader = nodes.nodes['Principled BSDF']
    texture = nodes.nodes.new('ShaderNodeTexImage')
    texture.image = bpy.data.images.load(path)
    nodes.links.new(texture.outputs[0], shader.inputs['Base Color'])
    shader.inputs['Metallic'].default_value = metallic
    shader.inputs['Roughness'].default_value = roughness
    return made


def finish(thing, look, bevel=0, segments=3):
    """Give an object its material, round edges and smooth faces."""
    thing.data.materials.clear()
    thing.data.materials.append(material(look))
    if bevel:
        modifier = thing.modifiers.new('bevel', 'BEVEL')
        modifier.width = bevel
        modifier.segments = segments
        modifier.limit_method = 'ANGLE'
    for face in thing.data.polygons:
        face.use_smooth = True
    thing.modifiers.new('normals', 'WEIGHTED_NORMAL').keep_sharp = True


def box(centre, size, look, bevel=0.004, rotation=(0, 0, 0), segments=2):
    bpy.ops.mesh.primitive_cube_add(size=1, location=centre, rotation=rotation)
    thing = bpy.context.object
    thing.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    finish(thing, look, bevel, segments)


def cylinder(centre, radius, length, look, rotation=(0, 0, 0), sides=32, bevel=0,
             top_radius=None):
    bpy.ops.mesh.primitive_cone_add(
        vertices=sides, radius1=radius, radius2=radius if top_radius is None else top_radius,
        depth=length, location=centre, rotation=rotation)
    finish(bpy.context.object, look, bevel)


def text(words, centre, size, look, rotation):
    bpy.ops.object.text_add(location=centre, rotation=rotation)
    letters = bpy.context.object.data
    letters.body = words
    letters.size = size
    letters.align_x = 'CENTER'
    letters.align_y = 'CENTER'
    letters.extrude = 0.001
    bpy.ops.object.convert(target='MESH')
    thing = bpy.context.object
    thing.data.materials.clear()
    thing.data.materials.append(material(look))


def textured_quads(name, corners, look):
    """Add quads of four corners each. Every quad shows the whole picture."""
    mesh = bpy.data.meshes.new(name)
    faces = [tuple(range(i, i + 4)) for i in range(0, len(corners), 4)]
    mesh.from_pydata(corners, [], faces)
    mesh.update()
    layer = mesh.uv_layers.new(name='UVMap')
    for loop in mesh.loops:
        layer.data[loop.index].uv = ((0, 0), (1, 0), (1, 1), (0, 1))[loop.vertex_index % 4]
    mesh.materials.append(look)
    bpy.context.scene.collection.objects.link(bpy.data.objects.new(name, mesh))


def select_only(thing):
    bpy.ops.object.select_all(action='DESELECT')
    thing.select_set(True)
    bpy.context.view_layer.objects.active = thing


def export(name):
    """Join everything in the scene and write it as a GLB file."""
    things = [thing for thing in bpy.context.scene.objects if thing.type == 'MESH']
    for thing in things:
        select_only(thing)
        for modifier in list(thing.modifiers):
            bpy.ops.object.modifier_apply(modifier=modifier.name)
    for thing in things:
        thing.select_set(True)
    if len(things) > 1:
        bpy.ops.object.join()
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    # Gazebo keeps the axes of a GLB file as they are, so z has to stay up.
    bpy.ops.export_scene.gltf(
        filepath=os.path.join(MESHES, f'{name}.glb'), export_format='GLB', export_yup=False,
        export_apply=True, export_image_format='JPEG')


# The robot. The origin is on the ground in the middle of the wheels, x is forward.

def body():
    length, width = 0.98, 0.50
    box((0, 0, 0.20), (length * 0.94, width * 0.92, 0.16), 'dark', 0.02)
    box((0, 0, 0.355), (length, width, 0.17), 'orange', 0.045, segments=5)
    # Service cover with cooling ribs.
    box((0, 0, 0.446), (length * 0.80, width * 0.80, 0.022), 'dark', 0.008)
    for x in (-0.33, -0.11, 0.11, 0.33):
        box((x, 0, 0.459), (0.012, width * 0.70, 0.006), 'grey', 0.002)
    for side in (-1, 1):
        # Bumper, rail, lamps, number and the housings of the axles.
        box((side * (length / 2 + 0.012), 0, 0.245), (0.05, width * 1.02, 0.085), 'dark', 0.02,
            segments=4)
        box((0, side * 0.245, 0.285), (0.62, 0.012, 0.035), 'alu', 0.004)
        for y in (-0.17, 0.17):
            box((side * (length / 2 - 0.004), y, 0.365), (0.018, 0.085, 0.034), 'black', 0.006)
            box((side * (length / 2 + 0.003), y, 0.365), (0.010, 0.070, 0.018),
                'lamp' if side > 0 else 'red', 0.003)
        text('01', (-0.27, side * 0.2512, 0.365), 0.11, 'white',
             (math.pi / 2, 0, 0 if side < 0 else math.pi))
        for x in (-0.33, 0.33):
            cylinder((x, side * 0.24, 0.18), 0.055, 0.10, 'steel', ALONG_Y, bevel=0.004)
    front_camera()
    lidar()
    mast()
    gnss_and_radio()
    # Emergency stop and the tray for the payload.
    cylinder((-0.42, 0, 0.475), 0.026, 0.02, 'yellow')
    cylinder((-0.42, 0, 0.493), 0.017, 0.02, 'red', bevel=0.004)
    box((-0.30, 0, 0.472), (0.10, 0.20, 0.022), 'grey', 0.004)


def front_camera():
    box((0.47, 0, 0.30), (0.05, 0.15, 0.05), 'black', 0.01)
    cylinder((0.497, 0, 0.30), 0.017, 0.012, 'glass', ALONG_X)


def lidar():
    cylinder((0.27, 0, 0.475), 0.055, 0.035, 'grey', bevel=0.004)
    cylinder((0.27, 0, 0.515), 0.052, 0.045, 'glass', bevel=0.002)
    cylinder((0.27, 0, 0.545), 0.053, 0.016, 'alu', bevel=0.004)


def mast():
    box((-0.08, 0, 0.475), (0.13, 0.13, 0.03), 'steel', 0.006)
    cylinder((-0.08, 0, 0.82), 0.021, 0.70, 'alu')
    for angle in (0, 2.1, 4.2):
        x, y = -0.08 + 0.035 * math.cos(angle), 0.035 * math.sin(angle)
        cylinder((x, y, 0.50), 0.008, 0.03, 'dark', sides=8)
    # The cable of the camera.
    box((-0.105, 0, 0.80), (0.012, 0.010, 0.62), 'black', 0.003)


def gnss_and_radio():
    cylinder((-0.38, 0.14, 0.52), 0.010, 0.14, 'alu')
    cylinder((-0.38, 0.14, 0.60), 0.042, 0.025, 'white', bevel=0.008)
    cylinder((-0.38, 0.14, 0.621), 0.036, 0.018, 'white', top_radius=0.015)
    cylinder((-0.38, -0.14, 0.60), 0.006, 0.28, 'black', sides=12)


def camera_head():
    """Build the inspection camera. The origin is the top of the mast."""
    cylinder((0, 0, -0.02), 0.034, 0.05, 'dark', bevel=0.004)
    box((-0.01, 0, 0.055), (0.15, 0.10, 0.095), 'white', 0.014, segments=4)
    box((0.02, 0, 0.108), (0.19, 0.12, 0.010), 'white', 0.004)
    cylinder((0.072, 0, 0.055), 0.038, 0.03, 'black', ALONG_X, bevel=0.003)
    cylinder((0.088, 0, 0.055), 0.030, 0.006, 'glass', ALONG_X)
    box((-0.09, 0, 0.03), (0.03, 0.03, 0.025), 'black', 0.004)


def wheel():
    """Build a wheel with its axle along y."""
    radius, width = 0.18, 0.11
    cylinder((0, 0, 0), radius - 0.012, width, 'rubber', ALONG_Y, 48, 0.012)
    cylinder((0, 0, 0), 0.098, width + 0.006, 'grey', ALONG_Y, 40, 0.006)
    cylinder((0, 0, 0), 0.040, width + 0.022, 'alu', ALONG_Y, 24, 0.004)
    treads, bolts = 22, 6
    for i in range(treads):
        for side in (-1, 1):
            angle = i * 2 * math.pi / treads + side * 0.07
            x, z = (radius - 0.007) * math.sin(angle), (radius - 0.007) * math.cos(angle)
            box((x, side * width * 0.24, z), (0.024, width * 0.46, 0.016), 'rubber', 0.003,
                (0, angle, side * 0.35), 1)
    for i in range(bolts):
        angle = i * 2 * math.pi / bolts
        for side in (-1, 1):
            cylinder(
                (0.066 * math.sin(angle), side * (width / 2 + 0.004), 0.066 * math.cos(angle)),
                0.008, 0.008, 'alu', ALONG_Y, 6)


# The field. The origin of each part is on the ground, the panels face -y.

def panel_picture(dirty):
    """Paint the cells of a solar panel and return the path of the picture."""
    columns, lines = 512, 1024
    rng = np.random.default_rng(7 if dirty else 1)
    y, x = np.mgrid[0:lines, 0:columns]
    cell_width, cell_height = columns / 6, lines / 12
    shade = (np.floor(x / cell_width) * 7 + np.floor(y / cell_height) * 3) % 5
    rgb = np.array([0.030, 0.048, 0.115]) * (1 + 0.05 * (shade[..., None] - 2))
    # Thin wires, the gaps between the cells and the frame.
    rgb[(x % (cell_width / 3)) < 1.1] = (0.20, 0.22, 0.27)
    to_gap_x = np.minimum(x % cell_width, cell_width - x % cell_width)
    to_gap_y = np.minimum(y % cell_height, cell_height - y % cell_height)
    rgb[(to_gap_x < 1.8) | (to_gap_y < 1.8)] = (0.30, 0.32, 0.36)
    frame = 14
    inside = (x >= frame) & (x < columns - frame) & (y >= frame) & (y < lines - frame)
    rgb[~inside] = (0.62, 0.63, 0.65)
    if dirty:
        dust = np.zeros((lines, columns), np.float32)
        for _ in range(60):
            spot_x, spot_y = rng.uniform(0, columns), rng.beta(1, 2.2) * lines
            size = rng.uniform(25, 95)
            distance2 = (x - spot_x) ** 2 + ((y - spot_y) / 1.4) ** 2
            dust += rng.uniform(0.3, 1) * np.exp(-distance2 / (2 * size * size))
        dust = np.clip(dust * 0.40, 0, 0.80) * (0.85 + 0.15 * rng.random((lines, columns)))
        rgb = rgb * (1 - dust[..., None]) + np.array([0.47, 0.41, 0.32]) * dust[..., None]
    pixels = np.ones((lines, columns, 4), np.float32)
    pixels[..., :3] = rgb
    name = 'panel_dirty' if dirty else 'panel_clean'
    image = bpy.data.images.new(name, columns, lines)
    image.pixels.foreach_set(pixels.ravel())
    image.filepath_raw = os.path.join(tempfile.mkdtemp(), f'{name}.png')
    image.file_format = 'PNG'
    image.save()
    return image.filepath_raw


def panel_edges():
    """Return y and z of the low and of the high edge of a panel."""
    half = PANEL['depth'] / 2 * math.cos(TILT)
    low = PANEL['low_edge']
    return (-half, low), (half, low + PANEL['depth'] * math.sin(TILT))


def glass(left, right):
    (low_y, low_z), (high_y, high_z) = panel_edges()
    return [(left, low_y, low_z), (right, low_y, low_z),
            (right, high_y, high_z), (left, high_y, high_z)]


def panel(dirty):
    """Build one panel on its frame."""
    width, depth = PANEL['width'], PANEL['depth']
    look = picture_material(
        'panel', panel_picture(dirty), 0 if dirty else 0.25, 0.55 if dirty else 0.16)
    textured_quads('glass', glass(-width / 2 + 0.012, width / 2 - 0.012), look)
    middle = sum(z for _, z in panel_edges()) / 2
    box((0, 0, middle - 0.022), (width - 0.02, depth, 0.036), 'alu', 0, (TILT, 0, 0))
    for part in (-0.30, 0.30):
        y, z = part * depth * math.cos(TILT), part * depth * math.sin(TILT)
        box((0, y, middle + z - 0.075), (width, 0.06, 0.07), 'steel', 0)


def far_row():
    """Build 16 panels as one simple mesh, for the rows outside of the fence."""
    width, count = PANEL['width'], 16
    corners = []
    for i in range(count):
        x = (i - count / 2) * width
        corners += glass(x + 0.02, x + width - 0.02)
    textured_quads('glass', corners, picture_material('panel', panel_picture(False), 0.25, 0.16))
    middle = sum(z for _, z in panel_edges()) / 2
    box((0, 0, middle - 0.03), (count * width, PANEL['depth'], 0.03), 'alu', 0, (TILT, 0, 0))
    for i in range(9):
        cylinder(((i - 4) * 3, 0, 0.5), 0.05, 1.6, 'steel', sides=6)


def post():
    """Build the two posts under a panel and the beam between them."""
    depth = PANEL['depth']
    for part in (-0.30, 0.30):
        top = PANEL['low_edge'] + depth * math.sin(TILT) * (0.5 + part) - 0.07
        cylinder((0, part * depth * math.cos(TILT), top / 2 - 0.3), 0.042, top + 0.6, 'steel',
                 sides=12)
    box((0, 0, 1.03), (0.05, 2.1, 0.05), 'steel', 0, (TILT, 0, 0))


def tree(seed):
    random.seed(seed)
    cylinder((0, 0, 1.0), 0.13, 2.4, 'wood', sides=8, top_radius=0.07)
    for i in range(26):
        angle, up = random.uniform(0, 2 * math.pi), random.uniform(0, 1)
        reach = 1.25 * math.sqrt(random.random())
        reach *= math.sin(math.pi * min(0.95, 0.2 + up * 0.75))
        bpy.ops.mesh.primitive_ico_sphere_add(
            subdivisions=2, radius=random.uniform(0.38, 0.72),
            location=(reach * math.cos(angle), reach * math.sin(angle), 1.9 + 2.6 * up))
        leaves = bpy.context.object
        for vertex in leaves.data.vertices:
            vertex.co *= random.uniform(0.70, 1.18)
        finish(leaves, 'leaf' if i % 3 else 'leaf_light')


def fence():
    """Build 3 m of fence along x."""
    cylinder((-1.5, 0, 0.85), 0.03, 1.9, 'green', sides=10)
    for z in np.linspace(0.12, 1.66, 9):
        cylinder((0, 0, z), 0.0045, 3.0, 'green', ALONG_X, 5)
    for x in np.linspace(-1.44, 1.5, 22):
        cylinder((x, 0, 0.88), 0.0035, 1.6, 'green', sides=5)


def depot():
    """Build the shelter with two charging stations. Robots leave it towards +x."""
    box((-0.2, 0, 0.02), (2.6, 3.6, 0.08), 'concrete', 0.01)
    for x in (-1.35, 0.95):
        for y in (-1.7, 1.7):
            box((x, y, 1.15), (0.08, 0.08, 2.3), 'dark', 0.005)
    box((-0.2, 0, 2.36), (2.75, 3.75, 0.07), 'white', 0.01, (0, -0.05, 0))
    box((-1.38, 0, 1.2), (0.04, 3.4, 2.1), 'grey', 0.005)
    for y, stripe in ((0.7, 'orange'), (-0.7, 'blue')):
        box((-1.15, y, 0.55), (0.26, 0.42, 1.0), 'white', 0.03, segments=4)
        box((-1.015, y, 0.80), (0.012, 0.26, 0.17), 'glass', 0.004)
        box((-1.012, y, 0.56), (0.012, 0.30, 0.04), stripe, 0.003)
        box((-0.98, y, 0.30), (0.10, 0.22, 0.10), 'dark', 0.012)
        cylinder((-1.02, y + 0.17, 0.42), 0.012, 0.35, 'black', sides=10)
        for side in (-0.42, 0.42):
            box((-0.1, y + side, 0.0615), (1.6, 0.05, 0.004), 'yellow', 0)
    box((0.97, 0, 2.18), (0.03, 1.0, 0.28), 'white', 0.004)
    text('DEPOT', (1.01, 0, 2.18), 0.20, 'dark', (math.pi / 2, 0, math.pi / 2))


def inverter():
    """Build an electrical cabinet on a wooden pallet."""
    box((0, 0, 0.07), (1.1, 0.9, 0.02), 'wood', 0)
    for i in range(1, 7):
        box((0, -0.4 + 0.13 * i, 0.13), (1.1, 0.09, 0.02), 'wood', 0)
    box((0, 0, 0.55), (0.9, 0.7, 0.8), 'alu', 0.02)
    box((0, -0.352, 0.62), (0.5, 0.01, 0.4), 'yellow', 0)


def sign(row):
    cylinder((0, 0, 0.45), 0.02, 0.9, 'steel', sides=10)
    box((0, 0, 0.88), (0.02, 0.36, 0.24), 'white', 0.004)
    text(str(row), (-0.0115, 0, 0.88), 0.17, 'dark', (math.pi / 2, 0, -math.pi / 2))


MODELS = {
    'body': body,
    'camera_head': camera_head,
    'depot': depot,
    'far_row': far_row,
    'fence': fence,
    'inverter': inverter,
    'panel_clean': lambda: panel(False),
    'panel_dirty': lambda: panel(True),
    'post': post,
    'tree1': lambda: tree(1),
    'tree2': lambda: tree(2),
    'wheel': wheel,
    **{f'sign_{row}': (lambda row=row: sign(row)) for row in ROWS},
}


def main():
    names = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else MODELS
    for name in names:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        MODELS[name]()
        export(name)


main()
