#!/usr/bin/env python3
"""
Make the "open" and "columns" warehouses for the two-robot carry from the normal warehouse.

Nothing is edited by hand, the normal world and map stay as they are.

Changes against worlds/warehouse.sdf and maps/warehouse.pgm:
  * no columns in the middle of the hall (a column 1.5 m from a robot blocked the turn of a
    forklift with a load for 100 to 270 s);
  * the platform SHELF_02 (north wall, x = 0) is 2.8 m wide instead of 1.2 m: the destination of
    the big load (2.4 m wide);
  * the yellow pickup marking PICK_02 (south, x = 0) is 2.8 m wide for the same load.
The world keeps the name "warehouse", so every topic and service name stays the same.

  python3 src/forklift_simulation/scripts/make_open_world.py            # write the files
  python3 src/forklift_simulation/scripts/make_open_world.py --check    # fail if not current
"""

import argparse
import pathlib
import re
import sys

import cv2
import numpy as np

SIM = pathlib.Path(__file__).resolve().parents[1]
NAV = SIM.parent / 'forklift_navigation'
WORLD_IN = SIM / 'worlds' / 'warehouse.sdf'
MAP_IN, YAML_IN = NAV / 'maps' / 'warehouse.pgm', NAV / 'maps' / 'warehouse.yaml'
# world:=open (no columns) and world:=columns (the same, but with the two columns moved apart).
# The columns of the normal hall stand at x = -1.5 and 1.5: the clear gap of 2.7 m is hardly wider
# than the formation of two forklifts and the load (about 2.5 m), so it cannot pass between them
# and the Dubin planner finds no way around (docs/two_robot_carry.md). At x = +-2.5 the gap is
# 4.7 m.
COLUMN_X = 2.5
OLD_COLUMN_X = 1.5
VARIANTS = {'open': None, 'columns': COLUMN_X}

PLATFORM_WIDTH = 2.8        # m, SHELF_02 and the pickup marking PICK_02 (the load is 2.4 m wide)
HEADER = ('<!-- scripts/make_open_world.py made this file from warehouse.sdf: {columns}, a wide '
          'SHELF_02 and a wide PICK_02 marking. Do not edit it. -->\n')


def make_world(text, columns_at=None):
    pattern = r'\n    <!-- =+ Columns =+ -->\n    <model name="columns">.*?</model>\n'
    assert len(re.findall(pattern, text, flags=re.S)) == 1, 'columns model not found'
    if columns_at is None:
        text = re.sub(pattern, '\n', text, flags=re.S)
    else:
        for old, new in ((-OLD_COLUMN_X, -columns_at), (OLD_COLUMN_X, columns_at)):
            pose = f'<pose>{old} 0 1.25 0 0 0</pose>'
            assert text.count(pose) == 2, pose
            text = text.replace(pose, f'<pose>{new} 0 1.25 0 0 0</pose>')
    for tag in ('shelf_02', 'shelf_02_v'):
        old = (f'name="{tag}"><pose>0.0 5.3 0.125 0 0 0</pose><geometry><box><size>1.2 1.0 0.25'
               f'</size>')
        assert text.count(old) == 1, tag
        text = text.replace(old, old.replace('1.2 1.0', f'{PLATFORM_WIDTH} 1.0'))
    old = ('<visual name="pick_02_marking">\n          <pose>0.0 -4.6 0.001 0 0 0</pose>\n'
           '          <geometry><box><size>1.2 1.2 0.001</size>')
    assert text.count(old) == 1, 'pick_02 marking'
    text = text.replace(old, old.replace('1.2 1.2', f'{PLATFORM_WIDTH} 1.2'))
    header = HEADER.format(columns='no columns' if columns_at is None
                           else f'the columns at x = +-{columns_at}')
    return text.replace('<sdf version', header + '<sdf version', 1)


def make_map(image, meta_text, columns_at=None):
    """Erase the two columns (unless kept) and draw the wide SHELF_02 as the SLAM map has it."""
    res = float(re.search(r'^resolution:\s*([0-9.]+)', meta_text, re.M).group(1))
    ox, oy = [float(v) for v in re.findall(r'^- (-?[0-9.]+)$', meta_text, re.M)[:2]]
    h = image.shape[0]

    def col(x):
        return int(round((x - ox) / res))

    def row(y):
        return h - 1 - int(round((y - oy) / res))

    out = image.copy()
    for cx in (-OLD_COLUMN_X, OLD_COLUMN_X):                # the columns (0.3 m square)
        patch = image[row(0.35):row(-0.35) + 1, col(cx - 0.35):col(cx + 0.35) + 1]
        out[row(0.35):row(-0.35) + 1, col(cx - 0.35):col(cx + 0.35) + 1] = 254
        if columns_at is not None:                          # draw it again where it stands now
            nx = cx / OLD_COLUMN_X * columns_at
            out[row(0.35):row(-0.35) + 1, col(nx - 0.35):col(nx + 0.35) + 1] = patch
    # SHELF_02: erase the old outline, draw the wide one (outline occupied, inside unknown)
    half = PLATFORM_WIDTH / 2
    out[row(5.95):row(4.65) + 1, col(-1.5):col(1.5) + 1] = 254
    top, bottom, left, right = row(5.8), row(4.8), col(-half), col(half)
    out[top:bottom + 1, left:right + 1] = 205
    out[top:top + 2, left:right + 1] = 0
    out[bottom - 1:bottom + 1, left:right + 1] = 0
    out[top:bottom + 1, left:left + 2] = 0
    out[top:bottom + 1, right - 1:right + 1] = 0
    return out


def build():
    pgm_in = cv2.imread(str(MAP_IN), cv2.IMREAD_GRAYSCALE)
    meta = YAML_IN.read_text(encoding='utf-8')
    files = {}
    for name, columns_at in VARIANTS.items():
        pgm = make_map(pgm_in, meta, columns_at)
        what = 'no columns' if columns_at is None else f'the columns at x = +-{columns_at}'
        yaml_text = (f'# scripts/make_open_world.py made this map from warehouse.pgm: {what}, a '
                     'wide SHELF_02.\n'
                     + meta.replace('image: warehouse.pgm', f'image: warehouse_{name}.pgm'))
        files[SIM / 'worlds' / f'warehouse_{name}.sdf'] = make_world(
            WORLD_IN.read_text(encoding='utf-8'), columns_at).encode()
        files[NAV / 'maps' / f'warehouse_{name}.yaml'] = yaml_text.encode()
        files[NAV / 'maps' / f'warehouse_{name}.pgm'] = pgm
    return files


def encode_pgm(image):
    return b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0]) + image.tobytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--check', action='store_true', help='fail if the files are not current')
    args = parser.parse_args()
    stale = []
    for path, content in build().items():
        data = encode_pgm(content) if isinstance(content, np.ndarray) else content
        if args.check:
            if not path.exists() or path.read_bytes() != data:
                stale.append(path.name)
        else:
            path.write_bytes(data)
            print(f'wrote {path.relative_to(SIM.parent.parent)}')
    if stale:
        print('not current: ' + ', '.join(stale) + ' (run make_open_world.py)')
        sys.exit(1)


if __name__ == '__main__':
    main()
