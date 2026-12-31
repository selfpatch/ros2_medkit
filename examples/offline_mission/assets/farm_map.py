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

"""Draw the map for Nav2 and write the routes of the missions. Both come from field.py."""

import json
import math
import os
import sys

from field import DEPOT, DOCK, FIELD, PANEL, ROWS, TRACKS_Y
import numpy as np
from PIL import Image

RESOLUTION = 0.05
MARGIN = 1.0
FREE, OCCUPIED = 254, 0

# The robot drives this far south of the middle of a row.
LANE = TRACKS_Y[0]
# Here it changes from one row to the next, west of all panels.
CROSS_X = -0.2
ORDER = [17, 16, 18]
IMAGE_ROW = 17
# The end of row 17 is above the slope, where the robot has room to turn.
END_X = {17: 26.0}
# One image in front of the middle of each of these panels.
IMAGE_PANELS = [0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14]


class FarmMap:

    def __init__(self):
        self.x0, self.y0 = FIELD['x0'] - MARGIN, FIELD['y0'] - MARGIN
        width = round((FIELD['x1'] + MARGIN - self.x0) / RESOLUTION)
        depth = round((FIELD['y1'] + MARGIN - self.y0) / RESOLUTION)
        self.cells = np.full((depth, width), FREE, np.uint8)

    def block(self, x0, y0, x1, y1):
        """Mark a rectangle as occupied."""
        column0, column1 = (int((x - self.x0) / RESOLUTION) for x in (x0, x1))
        line0, line1 = (int((y - self.y0) / RESOLUTION) for y in (y0, y1))
        self.cells[line0:line1 + 1, column0:column1 + 1] = OCCUPIED

    def draw(self):
        half_depth = PANEL['depth'] / 2 * math.cos(math.radians(PANEL['tilt_deg']))
        for row in ROWS.values():
            self.block(row['x0'], row['y'] - half_depth, row['x1'], row['y'] + half_depth)
            # The sign at the start of the row.
            self.block(row['x0'] - 0.53, row['y'] - 1.33, row['x0'] - 0.47, row['y'] - 1.27)
        left, right, bottom, top = (FIELD[k] for k in ('x0', 'x1', 'y0', 'y1'))
        self.block(left, bottom, right, bottom)
        self.block(left, top, right, top)
        self.block(left, bottom, left, top)
        self.block(right, bottom, right, top)
        # The charging stations and the posts of the roof.
        x, y = DEPOT
        self.block(x - 1.45, y - 1.75, x - 1.0, y + 1.75)
        for post_x in (x - 1.35, x + 0.95):
            for post_y in (y - 1.7, y + 1.7):
                self.block(post_x - 0.05, post_y - 0.05, post_x + 0.05, post_y + 0.05)
        # The inverter.
        self.block(-2.36, 1.74, -1.24, 2.66)

    def write(self, folder):
        # The first line of a picture is the top, the first line of the map is the south.
        Image.fromarray(self.cells[::-1]).save(os.path.join(folder, 'farm.pgm'))
        write_yaml(os.path.join(folder, 'farm.yaml'), {
            'image': 'farm.pgm', 'mode': 'trinary', 'resolution': RESOLUTION,
            'origin': [self.x0, self.y0, 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.25})


def routes():
    first = ROWS[IMAGE_ROW]['x0']
    return {
        'dock': list(DOCK),
        'cross_x': CROSS_X,
        'order': ORDER,
        'rows': [
            {'number': number, 'lane_y': row['y'] + LANE, 'end_x': END_X.get(number, row['x1'])}
            for number, row in ROWS.items()],
        'images': {
            'row': IMAGE_ROW,
            'x': [first + (panel + 0.5) * PANEL['width'] for panel in IMAGE_PANELS]},
    }


def write_yaml(path, content):
    # JSON is also YAML.
    with open(path, 'w', encoding='ascii') as out:
        json.dump(content, out, indent=2)
        out.write('\n')


def main():
    folder = sys.argv[1]
    os.makedirs(folder, exist_ok=True)
    farm = FarmMap()
    farm.draw()
    farm.write(folder)
    write_yaml(os.path.join(folder, 'routes.yaml'), routes())


if __name__ == '__main__':
    main()
