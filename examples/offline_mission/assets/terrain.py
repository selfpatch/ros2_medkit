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

"""Write the meshes that follow the ground: the field, the hills around it and the grass.

They are large and quick to compute, so the image build makes them and the repository does
not carry them. Usage: terrain.py OUT_DIR
"""

import argparse
import json
import math
import os
import struct

from field import DEPOT, FIELD, height, PATH_Y, ROUGH, ROWS
import numpy as np

TUFTS = 15000
GRASS_COLOURS = ((0.075, 0.16, 0.028), (0.12, 0.19, 0.045), (0.27, 0.24, 0.10))


def write_obj(path, x, y, texture_xy, keep=None):
    """Write the ground over a grid as a smooth OBJ mesh."""
    grid_x, grid_y = np.meshgrid(x, y)
    points = np.stack([grid_x, grid_y, height(grid_x, grid_y)], axis=-1).reshape(-1, 3)
    step = 0.05
    dz_dx = (height(grid_x + step, grid_y) - height(grid_x - step, grid_y)) / (2 * step)
    dz_dy = (height(grid_x, grid_y + step) - height(grid_x, grid_y - step)) / (2 * step)
    normals = np.stack([-dz_dx, -dz_dy, np.ones_like(dz_dx)], axis=-1).reshape(-1, 3)
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)

    columns = len(x)
    corner = (np.arange(len(y) - 1)[:, None] * columns + np.arange(columns - 1)).ravel()
    if keep is not None:
        middle = (points[corner] + points[corner + columns + 1]) / 2
        corner = corner[keep(middle[:, 0], middle[:, 1])]
    right, above, across = corner + 1, corner + columns, corner + columns + 1
    faces = np.concatenate([
        np.stack([corner, right, across], axis=1),
        np.stack([corner, across, above], axis=1)]) + 1
    with open(path, 'w', encoding='ascii') as out:
        np.savetxt(out, points, fmt='v %.5f %.5f %.5f')
        np.savetxt(out, texture_xy(points), fmt='vt %.6f %.6f')
        np.savetxt(out, normals, fmt='vn %.4f %.4f %.4f')
        np.savetxt(out, np.repeat(faces, 3, axis=1), fmt='f %d/%d/%d %d/%d/%d %d/%d/%d')
    return len(faces)


def spaced(start, stop, step):
    return np.linspace(start, stop, round((stop - start) / step) + 1)


def field_axis(start, stop, rough_start, rough_stop):
    """Return grid lines every 40 cm, and every 6 cm on the rough part."""
    coarse = spaced(start, stop, 0.4)
    coarse = coarse[(coarse <= rough_start) | (coarse >= rough_stop)]
    fine = spaced(rough_start, rough_stop, 0.06)
    return np.unique(np.round(np.concatenate([coarse, fine]), 4))


def write_ground(path):
    """Write the field inside of the fence. The picture and the physics use the same triangles."""
    def texture_xy(points):
        return np.stack([
            (points[:, 0] - FIELD['x0']) / (FIELD['x1'] - FIELD['x0']),
            (points[:, 1] - FIELD['y0']) / (FIELD['y1'] - FIELD['y0'])], axis=1)

    x = field_axis(FIELD['x0'], FIELD['x1'], ROUGH['x0'], ROUGH['x1'])
    y = field_axis(FIELD['y0'], FIELD['y1'], ROUGH['y0'], ROUGH['y1'])
    return write_obj(path, x, y, texture_xy)


def write_far(path):
    """Write the hills outside of the fence, with a hole for the field."""
    def axis(start, stop, inner):
        return np.unique(np.concatenate([
            np.linspace(start - 160, start, 22), np.linspace(start, stop, inner),
            np.linspace(stop, stop + 160, 22)]))

    def outside(x, y):
        in_x = (FIELD['x0'] < x) & (x < FIELD['x1'])
        in_y = (FIELD['y0'] < y) & (y < FIELD['y1'])
        return ~(in_x & in_y)

    x = axis(FIELD['x0'], FIELD['x1'], 12)
    y = axis(FIELD['y0'], FIELD['y1'], 9)
    return write_obj(path, x, y, lambda points: points[:, :2] / 6.0, keep=outside)


def on_path(x, y):
    for row in ROWS.values():
        if abs(y - (row['y'] + PATH_Y)) < 1.55 and -3 < x < row['x1'] + 2:
            return True
    on_crossing = abs(x - 0.8) < 1.6 and -13 < y < 6
    in_yard = abs(x + 3.2) < 2.7 and abs(y - DEPOT[1]) < 3.7
    return on_crossing or in_yard


def grass_blades():
    """Return the blades of each colour. A blade has five corners, from the root to the tip."""
    rng = np.random.default_rng(9)
    blades = [[] for _ in GRASS_COLOURS]
    tufts = 0
    while tufts < TUFTS:
        x = rng.uniform(FIELD['x0'], FIELD['x1'])
        y = rng.uniform(FIELD['y0'], FIELD['y1'])
        if on_path(x, y) and rng.random() > 0.012:
            continue
        tufts += 1
        z = float(height(x, y))
        colour = int(rng.choice(len(GRASS_COLOURS), p=[0.5, 0.35, 0.15]))
        tall = rng.uniform(0.06, 0.20) * (1.25 if rng.random() < 0.1 else 0.8)
        for _ in range(rng.integers(5, 9)):
            angle = rng.uniform(0, 2 * math.pi)
            root = np.array([x, y]) + rng.normal(0, 0.045, 2)
            half_width = rng.uniform(0.004, 0.008)
            length = tall * rng.uniform(0.6, 1.1)
            forward = np.array([math.cos(angle), math.sin(angle)])
            side = np.array([-forward[1], forward[0]]) * half_width
            lean = forward * length * rng.uniform(0.2, 0.7)
            bend = root + lean * 0.4
            blades[colour].append([
                (*(root - side), z - 0.01), (*(root + side), z - 0.01),
                (*(bend + side * 0.7), z + length * 0.6),
                (*(bend - side * 0.7), z + length * 0.6), (*(root + lean), z + length)])
    return [np.array(b, np.float32) for b in blades]


def blade_mesh(blades):
    """Return corners, normals and triangles. The lower and the upper part are flat."""
    lower, upper = blades[:, [0, 1, 2, 3]], blades[:, [3, 2, 4]]
    corners, normals = [], []
    for part in (lower, upper):
        normal = np.cross(part[:, 1] - part[:, 0], part[:, 2] - part[:, 0])
        normal /= np.linalg.norm(normal, axis=1, keepdims=True)
        corners.append(part)
        normals.append(np.repeat(normal[:, None], part.shape[1], axis=1))
    corners = np.concatenate(corners, axis=1).reshape(-1, 3)
    normals = np.concatenate(normals, axis=1).reshape(-1, 3)
    one = np.array([0, 1, 2, 2, 3, 0, 4, 5, 6], np.uint32)
    triangles = (np.arange(len(blades), dtype=np.uint32)[:, None] * 7 + one).ravel()
    return corners.astype(np.float32), normals.astype(np.float32), triangles


def write_glb(path, meshes):
    """Write (colour, corners, normals, triangles) meshes as one binary glTF file."""
    data = b''
    views, accessors, primitives, materials = [], [], [], []

    def add(array, kind, component, target, **limits):
        nonlocal data
        views.append({
            'buffer': 0, 'byteOffset': len(data), 'byteLength': array.nbytes, 'target': target})
        accessors.append({
            'bufferView': len(views) - 1, 'componentType': component,
            'count': len(array), 'type': kind, **limits})
        data += array.tobytes()
        return len(accessors) - 1

    for colour, corners, normals, triangles in meshes:
        limits = {'min': corners.min(axis=0).tolist(), 'max': corners.max(axis=0).tolist()}
        primitives.append({
            'attributes': {
                'POSITION': add(corners, 'VEC3', 5126, 34962, **limits),
                'NORMAL': add(normals, 'VEC3', 5126, 34962)},
            'indices': add(triangles, 'SCALAR', 5125, 34963),
            'material': len(materials)})
        materials.append({
            'name': f'grass{len(materials) + 1}', 'doubleSided': True,
            'pbrMetallicRoughness': {
                'baseColorFactor': [*colour, 1.0], 'metallicFactor': 0, 'roughnessFactor': 0.9}})
    header = json.dumps({
        'asset': {'version': '2.0'}, 'scene': 0, 'scenes': [{'nodes': [0]}],
        'nodes': [{'mesh': 0, 'name': 'grass'}], 'meshes': [{'primitives': primitives}],
        'materials': materials, 'accessors': accessors, 'bufferViews': views,
        'buffers': [{'byteLength': len(data)}]}).encode()
    header += b' ' * (-len(header) % 4)
    with open(path, 'wb') as out:
        out.write(struct.pack('<4sII', b'glTF', 2, 28 + len(header) + len(data)))
        out.write(struct.pack('<I4s', len(header), b'JSON') + header)
        out.write(struct.pack('<I4s', len(data), b'BIN\0') + data)
    return sum(len(mesh[3]) // 3 for mesh in meshes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out_dir')
    out = parser.parse_args().out_dir
    os.makedirs(out, exist_ok=True)
    print('ground:', write_ground(os.path.join(out, 'ground.obj')), 'triangles')
    print('far:', write_far(os.path.join(out, 'far.obj')), 'triangles')
    grass = [(c, *blade_mesh(b)) for c, b in zip(GRASS_COLOURS, grass_blades())]
    print('grass:', write_glb(os.path.join(out, 'grass.glb'), grass), 'triangles')


if __name__ == '__main__':
    main()
