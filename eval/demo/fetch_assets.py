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
Download the props and textures of the video from Poly Haven. They are all CC0.

usage: fetch_assets.py <work directory>
"""

import hashlib
import json
from pathlib import Path
import sys
import urllib.request

MODELS = ['barrel_03', 'korean_fire_extinguisher_01', 'hand_truck',
          'modular_airduct_circular_01', 'metal_tool_chest', 'ladder_sectioned_01']
TEXTURES = ['concrete_floor_worn_001', 'box_profile_metal_sheet', 'painted_metal_shutter',
            'plywood', 'concrete_wall_008', 'metal_plate']
LIGHT = 'empty_warehouse_01'


def get(url):
    """Download one file."""
    request = urllib.request.Request(url, headers={'User-Agent': 'asset-fetch/1.0'})
    return urllib.request.urlopen(request, timeout=120).read()


def save(item, path):
    """Store a file of the catalogue after checking its checksum."""
    if path.exists():
        return
    data = get(item['url'])
    if hashlib.md5(data).hexdigest() != item['md5']:
        raise SystemExit(f'wrong checksum: {path}')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def main():
    """Download everything that is missing."""
    out = Path(sys.argv[1], 'assets').resolve()
    for name in MODELS + TEXTURES + [LIGHT]:
        files = json.loads(get(f'https://api.polyhaven.com/files/{name}'))
        if name == LIGHT:
            save(files['hdri']['2k']['hdr'], out / f'{name}.hdr')
        elif name in MODELS:
            model = files['gltf']['1k']['gltf']
            save(model, out / name / f'{name}.gltf')
            for relative, item in model['include'].items():
                path = (out / name / relative).resolve()
                if out not in path.parents:
                    raise SystemExit(f'unexpected path: {relative}')
                save(item, path)
        else:
            for kind in ('Diffuse', 'Rough', 'nor_gl'):
                save(files[kind]['2k']['jpg'], out / name / f'{kind}.jpg')
        print(name)


if __name__ == '__main__':
    main()
