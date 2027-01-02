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

"""Paint the ground: grass, gravel paths, bare earth on the rough part, wheel tracks.

Usage: ground_texture.py OUT_DIR [--pixels WIDTH]
"""

import argparse
import os

from field import DEPOT, FIELD, PATH_Y, ROUGH, ROWS, TRACKS_Y
import numpy as np
from PIL import Image

TEXTURES = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'textures')
WIDTH = FIELD['x1'] - FIELD['x0']
DEPTH = FIELD['y1'] - FIELD['y0']
# The masks are smooth, a quarter of the resolution is enough for them.
MASK_SCALE = 4
STRIP = 512


def resize(array, width, height, method):
    return np.asarray(Image.fromarray(array).resize((width, height), method))


class Masks:
    """Say for every point of the ground how much of each material is there, 0 to 1."""

    def __init__(self, pixels):
        self.shape = (int(pixels * DEPTH / WIDTH), pixels)
        self.x = np.linspace(FIELD['x0'], FIELD['x1'], pixels, dtype=np.float32)[None, :]
        self.y = np.linspace(FIELD['y1'], FIELD['y0'], self.shape[0], dtype=np.float32)[:, None]
        self.rng = np.random.default_rng(3)
        self.uneven = 0.5 * self.noise(2.5) + 0.3 * self.noise(0.8) + 0.2 * self.noise(0.25)
        self.gravel = self._gravel()
        self.earth = self._earth()
        self.dry = np.clip((self.noise(4) - 0.45) * 2.2, 0, 0.8)
        self.shade = 1 - 0.22 * self._tracks() * (0.6 + 0.8 * self.uneven)
        self.shade *= 0.86 + 0.28 * self.noise(6)

    def noise(self, cell):
        """Return smooth noise from 0 to 1 with features of about `cell` metres."""
        size = (max(2, int(DEPTH / cell)), max(2, int(WIDTH / cell)))
        coarse = self.rng.random(size).astype(np.float32)
        return resize(coarse, *self.shape[::-1], Image.BICUBIC)

    def band(self, distance, half_width, softness=0.35):
        """Return 1 closer than `half_width`, with an uneven soft edge."""
        edge = half_width - distance + (self.uneven - 0.5) * 1.1
        return np.clip(edge / softness, 0, 1)

    def _box(self, x0, x1, y_middle):
        """Return the distance to a line from x0 to x1."""
        return np.maximum(np.abs(self.y - y_middle), np.maximum(x0 - self.x, self.x - x1))

    def _gravel(self):
        gravel = np.zeros(self.shape, np.float32)
        for row in ROWS.values():
            path = self._box(-2, row['x1'] + 1.5, row['y'] + PATH_Y)
            gravel = np.maximum(gravel, self.band(path, 1.45))
        crossing = np.maximum(
            np.abs(self.x - 0.8), np.maximum(-12.5 - self.y, self.y - 5.5))
        gravel = np.maximum(gravel, self.band(crossing, 1.5))
        yard = np.maximum(np.abs(self.x + 3.2), np.abs(self.y - DEPOT[1]) - 1.0)
        return np.maximum(gravel, self.band(yard, 2.6))

    def _earth(self):
        inside_x = np.minimum(self.x - ROUGH['x0'] + 0.8, ROUGH['x1'] + 0.8 - self.x)
        inside_y = np.minimum(self.y - ROUGH['y0'] + 0.5, ROUGH['y1'] + 0.5 - self.y)
        inside = np.minimum(inside_x, inside_y)
        earth = np.clip(inside * 1.5 + (self.uneven - 0.5) * 2, 0, 1)
        for row in ROWS.values():
            # Dry earth under the panels.
            under = self._box(row['x0'], row['x1'], row['y'])
            earth = np.maximum(earth, 0.55 * self.band(under, 1.2, 0.8))
        return earth

    def _tracks(self):
        tracks = np.zeros(self.shape, np.float32)
        for row in ROWS.values():
            on_path = (self.x > -2) & (self.x < row['x1'])
            for lane in TRACKS_Y:
                for wheel in (-0.34, 0.34):
                    distance = self.y - (row['y'] + lane + wheel)
                    tracks = np.maximum(tracks, np.exp(-(distance / 0.09) ** 2) * on_path)
        return tracks

    def enlarge(self, shape):
        """Bring the masks to the size of the picture, as bytes to save memory."""
        for name in ('gravel', 'earth', 'dry', 'shade'):
            mask = np.clip(getattr(self, name) * 200, 0, 255).astype(np.uint8)
            setattr(self, name, resize(mask, *shape[::-1], Image.BILINEAR))

    def strip(self, name, rows):
        """Return some rows of an enlarged mask, ready to multiply with colours."""
        return getattr(self, name)[rows, :, None].astype(np.float32) / 200


class Tiles:
    """A square texture that repeats over the ground."""

    def __init__(self, name, metres, pixels):
        self.size = int(pixels * metres / WIDTH)
        picture = np.asarray(Image.open(os.path.join(TEXTURES, f'{name}.jpg')))
        self.picture = resize(picture, self.size, self.size, Image.BOX)

    def rows(self, first, count, width):
        """Return `count` rows of the repeated texture."""
        rows = self.picture[np.arange(first, first + count) % self.size]
        repeat = width // self.size + 1
        return np.tile(rows, (1, repeat, 1))[:, :width].astype(np.float32)


def tint(colours, red, green, blue):
    return colours * np.array([red, green, blue], np.float32)


def pale(colours, amount):
    return colours * (1 - amount) + colours.mean(axis=2, keepdims=True) * amount


def paint(pixels):
    """Return the colours and the normals of the ground, one strip after the other."""
    shape = (int(pixels * DEPTH / WIDTH), pixels)
    masks = Masks(pixels // MASK_SCALE)
    masks.enlarge(shape)
    grass = Tiles('sparse_grass_diff', 3.0, pixels)
    dry_grass = Tiles('sparse_grass_diff', 3.7, pixels)
    gravel = Tiles('gravel_floor_02_diff', 2.2, pixels)
    earth = Tiles('dirt_aerial_03_diff', 5.0, pixels)
    normals = [
        Tiles('sparse_grass_nor_gl', 3.0, pixels),
        Tiles('gravel_floor_02_nor_gl', 2.2, pixels),
        Tiles('dirt_aerial_03_nor_gl', 5.0, pixels),
    ]
    colour = np.empty((*shape, 3), np.uint8)
    normal = np.empty((*shape, 3), np.uint8)
    for first in range(0, shape[0], STRIP):
        rows = slice(first, min(first + STRIP, shape[0]))
        part = (first, rows.stop - first, pixels)
        is_gravel = masks.strip('gravel', rows)
        is_earth = masks.strip('earth', rows)
        is_dry = masks.strip('dry', rows)

        def mix(on_grass, on_gravel, on_earth, is_gravel=is_gravel, is_earth=is_earth):
            mixed = on_grass * (1 - is_gravel) + on_gravel * is_gravel
            return mixed * (1 - is_earth) + on_earth * is_earth

        green = tint(grass.rows(*part), 0.90, 1.42, 0.75) * (1 - is_dry)
        green += tint(dry_grass.rows(*part), 1.12, 1.40, 1.10) * is_dry
        strip = mix(
            pale(green, 0.38) * 1.25 + 10,
            tint(gravel.rows(*part), 0.88, 0.80, 0.72),
            earth.rows(*part) * 1.12)
        colour[rows] = np.clip(strip * masks.strip('shade', rows), 0, 255)
        normal[rows] = mix(*(tiles.rows(*part) for tiles in normals))
    return colour, normal


def paint_far(pixels):
    """Return one tile of the grass outside of the fence."""
    size = pixels // 4
    grass = Tiles('sparse_grass_diff', 3.0, pixels).rows(0, size, size)
    grass = pale(tint(grass, 0.92, 1.42, 0.78) + 8, 0.38) * 1.2
    grass = np.clip(grass, 0, 255).astype(np.uint8)
    return resize(grass, 1024, 1024, Image.BOX)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out_dir')
    parser.add_argument('--pixels', type=int, default=8192, help='width of the picture')
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    def save(name, picture):
        Image.fromarray(picture).save(os.path.join(args.out_dir, name), quality=92)

    colour, normal = paint(args.pixels)
    save('ground_diff.jpg', colour)
    save('ground_nor.jpg', resize(
        normal, normal.shape[1] // 2, normal.shape[0] // 2, Image.BOX))
    save('far_diff.jpg', paint_far(args.pixels))


if __name__ == '__main__':
    main()
