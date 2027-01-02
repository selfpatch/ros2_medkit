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

"""Layout and terrain of the solar farm. The meshes, the textures and the world read this file.

x points up the slope, y points north, units are metres. The panels face south (-y).
"""

import numpy as np

# Inside of the fence.
FIELD = {'x0': -9.0, 'x1': 35.0, 'y0': -16.0, 'y1': 14.0}
ROWS = {
    16: {'y': -7.5, 'x0': 4.0, 'x1': 13.0},
    17: {'y': 0.0, 'x0': 3.0, 'x1': 27.0},
    18: {'y': 7.5, 'x0': 4.0, 'x1': 13.0},
}
PANEL = {'tilt_deg': 25.0, 'depth': 3.2, 'width': 1.5, 'low_edge': 0.62}
# Row 17 climbs this slope, and a part of the way is rough.
SLOPE = {'x0': 12.0, 'x1': 24.0, 'height': 1.5}
ROUGH = {'x0': 15.5, 'x1': 19.5, 'y0': -5.6, 'y1': -1.7}
# The gravel path of a row and the two wheel tracks on it, relative to the row.
PATH_Y = -3.45
TRACKS_Y = (-2.75, -4.15)
# Where the robot starts, and the middle of the shelter behind it.
DOCK = (-2.0, -2.75)
DEPOT = (-2.35, -3.45)

_BUMP_COUNT = 90


def smooth_step(t):
    """Go from 0 to 1 without a corner."""
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3 - 2 * t)


def _make_bumps():
    """Return x, y, radius and height of every bump of the rough part."""
    rng = np.random.default_rng(17)
    x = rng.uniform(ROUGH['x0'], ROUGH['x1'], _BUMP_COUNT)
    y = rng.uniform(ROUGH['y0'], ROUGH['y1'], _BUMP_COUNT)
    radius = rng.uniform(0.10, 0.24, _BUMP_COUNT)
    bump = rng.uniform(0.015, 0.045, _BUMP_COUNT) * rng.choice([1, 1, -0.7], _BUMP_COUNT)
    return np.stack([x, y, radius, bump], axis=1)


_BUMPS = _make_bumps()


def _rough_weight(x, y):
    """Return 1 on the rough part and 0 outside of it, with a soft edge."""
    along = smooth_step((x - ROUGH['x0']) / 0.5) * smooth_step((ROUGH['x1'] - x) / 0.5)
    across = smooth_step((y - ROUGH['y0']) / 0.4) * smooth_step((ROUGH['y1'] - y) / 0.4)
    return along * across


def height(x, y):
    """Return the height of the ground. Works on numbers and arrays."""
    x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
    z = SLOPE['height'] * smooth_step((x - SLOPE['x0']) / (SLOPE['x1'] - SLOPE['x0']))
    z = z + 0.012 * np.sin(1.3 * x + 0.7 * y) * np.sin(0.9 * y - 0.4 * x)
    # Hills outside of the fence, so that the horizon is not a straight line.
    outside = np.maximum.reduce([
        FIELD['x0'] - x, x - FIELD['x1'], FIELD['y0'] - y, y - FIELD['y1'], np.zeros_like(x)])
    hills = 7 + 5 * np.sin(x * 0.03 + 1) * np.cos(y * 0.024)
    z = z + smooth_step((outside - 12) / 90) * hills
    weight = _rough_weight(x, y)
    if np.any(weight > 0):
        bumps = np.zeros_like(z)
        for bump_x, bump_y, radius, bump in _BUMPS:
            distance2 = (x - bump_x) ** 2 + (y - bump_y) ** 2
            bumps += bump * np.exp(-distance2 / (2 * radius * radius))
        z = z + weight * bumps
    return z


def slope_angle(x, y=0.0, reach=0.6):
    """Return the angle of the ground along x, in radians."""
    rise = float(height(x + reach, y) - height(x - reach, y))
    return float(np.arctan2(rise, 2 * reach))
