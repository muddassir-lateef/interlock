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

"""Check that the warehouse layout is usable by the robot."""

import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ElementTree

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE / 'scripts'))

import generate_warehouse  # noqa: E402, I100

CONFIG = yaml.safe_load((PACKAGE / 'config' / 'warehouse.yaml').read_text())
# Matches the Nav2 footprint: rear, front, half width.
REAR, FRONT, HALF_WIDTH = -1.0, 1.42, 0.48


def footprint_points(x, y, yaw):
    """Yield points covering the robot footprint at a pose."""
    for i in range(50):
        for j in range(21):
            u = REAR + (FRONT - REAR) * i / 49
            v = -HALF_WIDTH + 2 * HALF_WIDTH * j / 20
            yield (x + u * math.cos(yaw) - v * math.sin(yaw),
                   y + u * math.sin(yaw) + v * math.cos(yaw))


def occupied(point):
    """Return whether a point is inside a wall or a rack."""
    origin, rows = generate_warehouse.occupancy(CONFIG)
    res = CONFIG['map_resolution']
    return rows[int((point[1] - origin[1]) / res)][int((point[0] - origin[0]) / res)]


def test_required_locations_and_zone_exist():
    assert {'dock_a', 'aisle_3', 'staging', 'charging_bay'} <= set(CONFIG['locations'])
    assert CONFIG['start'] in CONFIG['locations']
    assert any(z['tag'] == 'human_workspace' for z in CONFIG['zones'])


@pytest.mark.parametrize('name', sorted(CONFIG['locations']))
def test_robot_fits_at_location(name):
    pose = CONFIG['locations'][name]
    grid_origin, rows = generate_warehouse.occupancy(CONFIG)
    res = CONFIG['map_resolution']
    for x, y in footprint_points(**pose):
        assert not rows[int((y - grid_origin[1]) / res)][int((x - grid_origin[0]) / res)]
        for pallet in CONFIG['pallets']:
            assert math.hypot(x - pallet['x'], y - pallet['y']) > 0.75


@pytest.mark.parametrize('name', sorted(CONFIG['locations']))
def test_robot_can_turn_at_location(name):
    pose = CONFIG['locations'][name]
    radius = math.hypot(FRONT, 0.30) + 0.5  # fork tip, plus positioning and sensor error
    origin, rows = generate_warehouse.occupancy(CONFIG)
    res = CONFIG['map_resolution']
    for i in range(360):
        for r in (radius / 2, radius):
            x = pose['x'] + r * math.cos(math.radians(i))
            y = pose['y'] + r * math.sin(math.radians(i))
            assert not rows[int((y - origin[1]) / res)][int((x - origin[0]) / res)]


def test_map_marks_racks_walls_and_free_space():
    assert occupied((0.0, 5.0))
    assert occupied((-12.1, 0.0))
    assert not occupied((0.0, 2.25))


def test_world_is_well_formed_and_complete():
    root = ElementTree.fromstring(generate_warehouse.world(CONFIG))
    names = {m.get('name') for m in root.iter('model')}
    expected = {i['name'] for key in ('racks', 'pallets') for i in CONFIG[key]}
    assert expected <= names
