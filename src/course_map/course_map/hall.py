"""Simulation hall of a format-2 course: textures, meshes, Gazebo world, preview.

Everything is generated from the course file and its seed; nothing is
downloaded or copied. Needs numpy and OpenCV (4.6 API); imported only when a
world or a preview is made, never on the rover.

* Floor: one texture with the concrete pattern and all markings, a quad mesh
  over the hall, a plane collision. Texture pixel (u, v), v down, covers the
  course frame square x = x_min + (u .. u + 1) / ppm_x,
  y = y_max - (v .. v + 1) / ppm_y (ppm = pixels per metre, about
  floor_px_per_m; exactly the texture size over the hall size).
* Walls: a box collision and a plain box each, plus a textured quad on the
  inner face. Objects (pillars, crates): a box collision and a box mesh with
  its own texture atlas.
* World: the "shell" of a base world (everything that is not a model, an
  include or an actor: physics, plugins, scene, lights, coordinates) parsed
  with an XML parser, so the plugin set and the world name have one source.
  Lights keep everything but cast_shadows, which follows sim.hall.shadows.
"""

import math
import os
import xml.etree.ElementTree as ET
import zlib
from typing import Dict, List, Tuple

import cv2
import numpy as np

from . import geometry as geo

SUPERSAMPLE = 4          # paint is drawn at 4x and averaged down: exact anti-aliasing, no seams
SHIFT = 4                # fixed-point bits for cv2 polygon coordinates
CHUNK_POINTS = 50        # long lines are drawn in pieces of this many polyline points
FLOOR_GREY = 112         # mean of the concrete (sRGB)
OBJECT_PX_PER_M = 200.0
WALL_INSET_M = 0.002     # textured quad in front of the wall's inner face (no z-fighting)
SKIP_TAGS = ('model', 'include', 'actor')
SHORT = {'side_right': 'sR', 'side_left': 'sL', 'through_right': 'tR', 'through_left': 'tL'}


# ---------------------------------------------------------------------------
# Floor
# ---------------------------------------------------------------------------

class FloorGrid:
    """Course frame <-> floor texture pixels."""

    def __init__(self, hall):
        self.x_min, self.y_max = hall.x_min, hall.y_max
        self.lx, self.ly = hall.x_max - hall.x_min, hall.y_max - hall.y_min
        self.w = int(round(self.lx * hall.floor_px_per_m))
        self.h = int(round(self.ly * hall.floor_px_per_m))
        self.ppm_x, self.ppm_y = self.w / self.lx, self.h / self.ly

    def px(self, x, y, scale=1.0):
        """Pixel coordinates (pixel centres at integers) of course points, at `scale` x the texture."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        return (x - self.x_min) * self.ppm_x * scale - 0.5, (self.y_max - y) * self.ppm_y * scale - 0.5

    def pixel(self, x, y):
        """Index (row, col) of the texture pixel that holds course point (x, y)."""
        return int(math.floor((self.y_max - y) * self.ppm_y)), int(math.floor((x - self.x_min) * self.ppm_x))


def _noise(rng, h, w, cell_px, amp):
    gh, gw = max(2, int(math.ceil(h / cell_px)) + 1), max(2, int(math.ceil(w / cell_px)) + 1)
    g = rng.standard_normal((gh, gw)).astype(np.float32)
    return cv2.resize(g, (w, h), interpolation=cv2.INTER_CUBIC) * amp


def concrete(rng, h, w, ppm, grey=FLOOR_GREY) -> np.ndarray:
    """Mid-grey, low-contrast concrete, float32 HxW (sRGB levels)."""
    v = np.full((h, w), float(grey), np.float32)
    for cell_m, amp in ((2.0, 4.0), (0.6, 3.0), (0.15, 2.5), (0.04, 2.0)):
        v += _noise(rng, h, w, max(2.0, cell_m * ppm), amp)
    v += rng.standard_normal((h, w)).astype(np.float32) * 2.5      # grain
    # A few faint stains.
    stains = np.zeros((h, w), np.float32)
    for _ in range(int(w * h / (ppm * ppm) / 4) + 1):
        c = (int(rng.integers(0, w)), int(rng.integers(0, h)))
        ax = (int(rng.uniform(0.1, 0.6) * ppm), int(rng.uniform(0.1, 0.4) * ppm))
        cv2.ellipse(stains, c, ax, float(rng.uniform(0, 180)), 0, 360, float(rng.uniform(-6, 4)), -1, cv2.LINE_AA)
    k = int(0.1 * ppm) | 1
    v += cv2.GaussianBlur(stains, (k, k), 0)
    return v


def _stroke(points, half):
    """Outline polygon of a stroke of half width `half` along points (x, y, heading)."""
    left = [(x - half * math.sin(h), y + half * math.cos(h)) for x, y, h in points]
    right = [(x + half * math.sin(h), y - half * math.cos(h)) for x, y, h in points]
    return left + right[::-1]


def paint_coverage(lay, grid: FloorGrid) -> Dict[Tuple[int, int, int], np.ndarray]:
    """Per paint colour: coverage 0..1 (float32 HxW) of the floor texture pixels."""
    by_colour: Dict[Tuple[int, int, int], List] = {}
    for p in lay.paint:
        by_colour.setdefault(tuple(p.rgb), []).append(p)
    out = {}
    S = SUPERSAMPLE
    for rgb, items in by_colour.items():
        mask = np.zeros((grid.h * S, grid.w * S), np.uint8)
        polys = []
        for p in items:
            pts = geo.sample(p.segs)
            for i in range(0, max(1, len(pts) - 1), CHUNK_POINTS):
                chunk = pts[i:i + CHUNK_POINTS + 1]
                if len(chunk) < 2:
                    continue
                poly = _stroke(chunk, p.width / 2.0)
                u, v = grid.px([q[0] for q in poly], [q[1] for q in poly], S)
                polys.append(np.round(np.stack([u, v], 1) * (1 << SHIFT)).astype(np.int32))
        for poly in polys:
            cv2.fillPoly(mask, [poly], 255, cv2.LINE_8, SHIFT)
        cov = cv2.resize(mask, (grid.w, grid.h), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
        out[rgb] = cov
    return out


def floor_texture(lay, grid: FloorGrid) -> np.ndarray:
    """Floor texture, RGB uint8 HxWx3: concrete plus all markings."""
    hall = lay.course.hall
    rng = np.random.default_rng([hall.seed, 1])
    v = concrete(rng, grid.h, grid.w, grid.ppm_x)
    img = np.stack([v + 1.0, v, v - 2.0], -1)    # a slightly warm grey
    for rgb, cov in sorted(paint_coverage(lay, grid).items()):
        a = cov[..., None]
        img = img * (1.0 - a) + np.array(rgb, np.float32) * a
    return np.clip(np.round(img), 0, 255).astype(np.uint8)


def luminance(rgb) -> float:
    """Relative luminance (linear, 0..1) of an sRGB colour."""
    def lin(c):
        c = c / 255.0
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
    r, g, b = (lin(float(c)) for c in rgb)
    return 0.2126 * r + 0.7152 * g + 0.0722 * b


# ---------------------------------------------------------------------------
# Walls and objects
# ---------------------------------------------------------------------------

def _seed(hall, name: str):
    return np.random.default_rng([hall.seed, zlib.crc32(name.encode('utf-8'))])


def _rand_colour(rng, lo=20, hi=235):
    return tuple(int(c) for c in rng.integers(lo, hi, 3))


def feature_texture(rng, w, h, ppm, base, density=14.0) -> np.ndarray:
    """Seeded surface with many shapes of several sizes and contrasts (RTAB-Map features). RGB uint8."""
    v = concrete(rng, h, w, ppm, grey=0)
    img = np.clip(np.stack([v + base[0], v + base[1], v + base[2]], -1), 0, 255).astype(np.uint8)
    n = int(density * (w / ppm) * (h / ppm)) + 4
    for _ in range(n):
        kind = int(rng.integers(0, 6))
        cx, cy = int(rng.integers(0, w)), int(rng.integers(0, h))
        size = int(rng.uniform(0.04, 0.35) * ppm) + 2
        col = _rand_colour(rng)
        if kind == 0:      # filled rectangle with a frame
            x1, y1 = cx + size, cy + int(size * rng.uniform(0.4, 1.6))
            cv2.rectangle(img, (cx, cy), (x1, y1), col, -1, cv2.LINE_AA)
            cv2.rectangle(img, (cx, cy), (x1, y1), _rand_colour(rng), max(1, size // 12), cv2.LINE_AA)
        elif kind == 1:    # disc, sometimes a ring
            cv2.circle(img, (cx, cy), size // 2, col, -1 if rng.random() < 0.6 else max(2, size // 8), cv2.LINE_AA)
        elif kind == 2:    # thick stroke
            ang = rng.uniform(0, math.pi)
            p2 = (int(cx + size * 1.5 * math.cos(ang)), int(cy + size * 1.5 * math.sin(ang)))
            cv2.line(img, (cx, cy), p2, col, max(2, size // 6), cv2.LINE_AA)
        elif kind == 3:    # checker patch
            n_c = int(rng.integers(2, 5))
            c2 = _rand_colour(rng)
            cell = max(2, size // n_c)
            for i in range(n_c):
                for j in range(n_c):
                    cv2.rectangle(img, (cx + i * cell, cy + j * cell), (cx + (i + 1) * cell, cy + (j + 1) * cell),
                                  col if (i + j) % 2 else c2, -1)
        elif kind == 4:    # triangle
            pts = np.array([[cx + int(rng.integers(-size, size)), cy + int(rng.integers(-size, size))]
                            for _ in range(3)], np.int32)
            cv2.fillPoly(img, [pts], col, cv2.LINE_AA)
        else:              # rows of short bars, like printed text
            rows, bar = int(rng.integers(2, 5)), max(2, size // 8)
            for r in range(rows):
                x = cx
                while x < cx + size * 2:
                    ln = int(rng.integers(bar, bar * 5))
                    cv2.rectangle(img, (x, cy + r * bar * 2), (x + ln, cy + r * bar * 2 + bar), col, -1)
                    x += ln + bar
    return img


def wall_texture(hall, name, length_m, height_m) -> np.ndarray:
    rng = _seed(hall, 'wall_' + name)
    ppm = hall.wall_px_per_m
    w, h = int(round(length_m * ppm)), int(round(height_m * ppm))
    base = tuple(int(c) for c in rng.integers(150, 215, 3))
    img = feature_texture(rng, w, h, ppm, base)
    sk = int(0.08 * ppm)    # dark skirting at the floor
    img[h - sk:, :] = (np.asarray(img[h - sk:, :], np.float32) * 0.35).astype(np.uint8)
    return img


def object_atlas(hall, obj) -> np.ndarray:
    """Texture atlas for a box: the four sides in a strip (+x, +y, -x, -y faces), the top below."""
    sx, sy, sz = obj.size
    ppm = OBJECT_PX_PER_M
    w = int(math.ceil(2.0 * (sx + sy) * ppm))
    h = int(math.ceil((sz + sy) * ppm))
    rng = _seed(hall, 'object_' + obj.id)
    if obj.kind == 'crate':
        base = (int(rng.integers(120, 160)), int(rng.integers(80, 110)), int(rng.integers(40, 70)))
        img = feature_texture(rng, w, h, ppm, base, density=10.0)
        for y in range(0, h, max(4, int(0.1 * ppm))):     # plank joints
            cv2.line(img, (0, y), (w, y), (60, 40, 20), 2)
    else:
        img = feature_texture(rng, w, h, ppm, (150, 150, 145), density=12.0)
        band = int(0.25 * ppm)                            # hazard stripes at the bottom of the strip
        top = int(sz * ppm) - band
        stripe = max(4, int(0.06 * ppm))
        for x in range(-band, w + band, 2 * stripe):
            pts = np.array([[x, top + band], [x + stripe, top + band], [x + stripe + band, top], [x + band, top]],
                           np.int32)
            cv2.fillPoly(img, [pts], (230, 190, 30), cv2.LINE_AA)
        cv2.rectangle(img, (0, top), (w, top + band), (20, 20, 20), 2)
    return img


# ---------------------------------------------------------------------------
# Meshes (Wavefront OBJ, texture v up as the format defines it)
# ---------------------------------------------------------------------------

def _obj(name, quads) -> str:
    """quads: [(corners [(x, y, z) x4, counter-clockwise seen from the front], uvs [(u, v) x4], normal)]."""
    lines = [f'# {name}, generated by course_map', f'o {name}']
    for corners, _, _ in quads:
        lines += ['v %.5f %.5f %.5f' % c for c in corners]
    for _, uvs, _ in quads:
        lines += ['vt %.6f %.6f' % t for t in uvs]
    for _, _, n in quads:
        lines.append('vn %.6f %.6f %.6f' % n)
    for i in range(len(quads)):
        a = 4 * i
        lines.append('f ' + ' '.join(f'{a + k + 1}/{a + k + 1}/{i + 1}' for k in range(4)))
    return '\n'.join(lines) + '\n'


def floor_obj(hall) -> str:
    x0, x1, y0, y1 = hall.x_min, hall.x_max, hall.y_min, hall.y_max
    return _obj('floor', [([(x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0)],
                           [(0, 0), (1, 0), (1, 1), (0, 1)], (0.0, 0.0, 1.0))])


def walls(hall):
    """(name, inner face start (x, y), end (x, y), inward normal, collision box centre and size).

    Seen from inside the hall the face runs from its left end (start) to its right end."""
    t = hall.wall_thickness_m
    x0, x1, y0, y1 = hall.x_min, hall.x_max, hall.y_min, hall.y_max
    lx, ly = x1 - x0, y1 - y0
    return [
        ('south', (x1, y0), (x0, y0), (0.0, 1.0), ((x0 + x1) / 2, y0 - t / 2), (lx + 2 * t, t)),
        ('east', (x1, y1), (x1, y0), (-1.0, 0.0), (x1 + t / 2, (y0 + y1) / 2), (t, ly + 2 * t)),
        ('north', (x0, y1), (x1, y1), (0.0, -1.0), ((x0 + x1) / 2, y1 + t / 2), (lx + 2 * t, t)),
        ('west', (x0, y0), (x0, y1), (1.0, 0.0), (x0 - t / 2, (y0 + y1) / 2), (t, ly + 2 * t)),
    ]


def wall_obj(hall, name, a, b, n) -> str:
    """Inner face of a wall: from a (left, seen from inside) to b, height wall_height_m."""
    hgt = hall.wall_height_m
    ax, ay = a[0] + n[0] * WALL_INSET_M, a[1] + n[1] * WALL_INSET_M
    bx, by = b[0] + n[0] * WALL_INSET_M, b[1] + n[1] * WALL_INSET_M
    return _obj('wall_' + name, [([(ax, ay, 0.0), (bx, by, 0.0), (bx, by, hgt), (ax, ay, hgt)],
                                  [(0, 0), (1, 0), (1, 1), (0, 1)], (n[0], n[1], 0.0))])


def box_obj(name, size, atlas_shape) -> str:
    """Box mesh in its own frame (centred in x, y; bottom at z = 0) mapped onto object_atlas."""
    sx, sy, sz = size
    h_px, w_px = atlas_shape[:2]
    ppm = OBJECT_PX_PER_M
    hx, hy = sx / 2.0, sy / 2.0

    def uv(col_m, row_m):   # metres from the atlas' top-left corner -> OBJ uv (v up)
        return (col_m * ppm / w_px, 1.0 - row_m * ppm / h_px)
    quads = []
    # Sides, walking round the box counter-clockwise seen from above; u runs to the viewer's right.
    sides = [((hx, -hy), (hx, hy), (1.0, 0.0), sy), ((hx, hy), (-hx, hy), (0.0, 1.0), sx),
             ((-hx, hy), (-hx, -hy), (-1.0, 0.0), sy), ((-hx, -hy), (hx, -hy), (0.0, -1.0), sx)]
    u0 = 0.0
    for (ax, ay), (bx, by), n, length in sides:
        quads.append(([(ax, ay, 0.0), (bx, by, 0.0), (bx, by, sz), (ax, ay, sz)],
                      [uv(u0, sz), uv(u0 + length, sz), uv(u0 + length, 0.0), uv(u0, 0.0)], (n[0], n[1], 0.0)))
        u0 += length
    # Top, seen from above with +y up in the image, below the strip.
    quads.append(([(-hx, -hy, sz), (hx, -hy, sz), (hx, hy, sz), (-hx, hy, sz)],
                  [uv(0.0, sz + sy), uv(sx, sz + sy), uv(sx, sz), uv(0.0, sz)], (0.0, 0.0, 1.0)))
    return _obj(name, quads)


# ---------------------------------------------------------------------------
# World
# ---------------------------------------------------------------------------

def _f(v):
    s = '%.6f' % v
    s = s.rstrip('0').rstrip('.') if '.' in s else s
    return '0' if s in ('-0', '') else s


def _pose(x=0.0, y=0.0, z=0.0, yaw=0.0):
    return f'{_f(x)} {_f(y)} {_f(z)} 0 0 {_f(geo.wrap(yaw))}'


def _material(texture, roughness=0.9):
    return (f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>'
            f'<pbr><metal><albedo_map>{texture}</albedo_map><roughness>{roughness}</roughness>'
            f'<metalness>0</metalness></metal></pbr></material>')


def _box(size):
    return f'<geometry><box><size>{" ".join(_f(v) for v in size)}</size></box></geometry>'


def hall_models(course) -> List[str]:
    """SDF model elements (strings) of the hall: floor, walls, objects. Mesh and texture paths are
    relative to the world file."""
    hall = course.hall
    wp = course.sim_world_pose
    t, hgt = hall.wall_thickness_m, hall.wall_height_m
    m = 2.0 + t
    parts = [
        f'<model name="course_hall"><static>true</static><pose>{_pose(wp.x, wp.y, 0.0, wp.yaw)}</pose>'
        f'<link name="link">',
        f'<collision name="floor_collision"><pose>{_pose((hall.x_min + hall.x_max) / 2, (hall.y_min + hall.y_max) / 2)}'
        f'</pose><geometry><plane><normal>0 0 1</normal><size>{_f(hall.x_max - hall.x_min + 2 * m)} '
        f'{_f(hall.y_max - hall.y_min + 2 * m)}</size></plane></geometry></collision>',
        '<visual name="floor_visual"><cast_shadows>false</cast_shadows><geometry><mesh><uri>floor.obj</uri></mesh>'
        f'</geometry>{_material("floor.png")}</visual>',
    ]
    plain = ('<material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse>'
             '<specular>0.05 0.05 0.05 1</specular></material>')
    for name, _, _, _, (cx, cy), (bx, by) in walls(hall):
        parts.append(f'<collision name="wall_{name}_collision"><pose>{_pose(cx, cy, hgt / 2)}</pose>'
                     f'{_box((bx, by, hgt))}</collision>')
        parts.append(f'<visual name="wall_{name}_box"><pose>{_pose(cx, cy, hgt / 2)}</pose>'
                     f'{_box((bx, by, hgt))}{plain}</visual>')
        parts.append(f'<visual name="wall_{name}_visual"><geometry><mesh><uri>wall_{name}.obj</uri></mesh></geometry>'
                     f'{_material(f"wall_{name}.png")}</visual>')
    parts.append('</link></model>')
    models = [''.join(parts)]
    for o in hall.objects:
        x, y = wp.apply(o.x, o.y)
        models.append(
            f'<model name="course_object_{o.id}"><static>true</static><pose>{_pose(x, y, 0.0, o.yaw + wp.yaw)}'
            f'</pose><link name="link"><collision name="collision"><pose>{_pose(0, 0, o.size[2] / 2)}</pose>'
            f'{_box(o.size)}</collision><visual name="visual"><geometry><mesh><uri>object_{o.id}.obj</uri>'
            f'</mesh></geometry>{_material(f"object_{o.id}.png", 0.8)}</visual></link></model>')
    return models


def shell(base_world_sdf: str) -> ET.Element:
    """The base world without its models, includes and actors (XML element <sdf>)."""
    root = ET.fromstring(base_world_sdf)
    world = root.find('world')
    if root.tag != 'sdf' or world is None:
        raise ValueError('base world: expected <sdf> with a <world>')
    for child in list(world):
        if child.tag in SKIP_TAGS:
            world.remove(child)
    return root


def hall_world(course, base_world_sdf: str, marker_models: List[str]) -> str:
    """World SDF: the base world's shell, the hall and the markers."""
    root = shell(base_world_sdf)
    world = root.find('world')
    for light in world.findall('light'):
        cs = light.find('cast_shadows')
        if cs is None:
            cs = ET.SubElement(light, 'cast_shadows')
        cs.text = 'true' if course.hall.shadows else 'false'
    world.append(ET.Comment(f' course {course.name}, generated by course_map: hall, objects, markers '))
    for m in hall_models(course) + marker_models:
        world.append(ET.fromstring(m.strip()))
    ET.indent(root, space='  ')
    return '<?xml version="1.0" ?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def write_world(course, lay, base_world_sdf: str, marker_models: List[str], out_dir: str) -> Dict[str, str]:
    """Write the world and its meshes and textures; returns {kind: path}."""
    hall = course.hall
    grid = FloorGrid(hall)
    out = {}

    def png(name, rgb):
        path = os.path.join(out_dir, name)
        if not cv2.imwrite(path, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_PNG_COMPRESSION, 6]):
            raise OSError(f'could not write {path}')
        return path

    def text(name, s):
        path = os.path.join(out_dir, name)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(s)
        return path

    floor = floor_texture(lay, grid)
    out['floor_texture'] = png('floor.png', floor)
    text('floor.obj', floor_obj(hall))
    for name, a, b, n, _, _ in walls(hall):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        png(f'wall_{name}.png', wall_texture(hall, name, length, hall.wall_height_m))
        text(f'wall_{name}.obj', wall_obj(hall, name, a, b, n))
    for o in hall.objects:
        atlas = object_atlas(hall, o)
        png(f'object_{o.id}.png', atlas)
        text(f'object_{o.id}.obj', box_obj(f'object_{o.id}', o.size, atlas.shape))
    out['world'] = text('course_world.sdf', hall_world(course, base_world_sdf, marker_models))
    out['_floor_image'] = floor
    return out


# ---------------------------------------------------------------------------
# Preview
# ---------------------------------------------------------------------------

def _label(img, txt, org, scale=0.42, colour=(20, 20, 20), thick=1):
    org = (int(round(org[0])), int(round(org[1])))
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), thick + 3, cv2.LINE_AA)
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, colour, thick, cv2.LINE_AA)


def preview(lay, floor_rgb=None, width_px=1600) -> np.ndarray:
    """The course from above: floor, lanes with direction and ids, connectors, stop lines, bays,
    places, markers, walls and objects, course axes and a 1 m scale bar. RGB uint8."""
    c = lay.course
    hall = c.hall
    if hall is not None:
        x0, x1, y0, y1 = hall.x_min, hall.x_max, hall.y_min, hall.y_max
    else:
        xs = [x for p in lay.pieces for x, _, _ in geo.sample(p.segs)]
        ys = [y for p in lay.pieces for _, y, _ in geo.sample(p.segs)]
        x0, x1, y0, y1 = min(xs) - 1.0, max(xs) + 1.0, min(ys) - 1.0, max(ys) + 1.0
    margin, top = 50, 95
    k = (width_px - 2 * margin) / (x1 - x0)
    W, H = width_px, int(round((y1 - y0) * k)) + top + margin
    img = np.full((H, W, 3), 245, np.uint8)
    if floor_rgb is not None:
        fl = cv2.resize(floor_rgb, (W - 2 * margin, H - top - margin), interpolation=cv2.INTER_AREA)
        img[top:top + fl.shape[0], margin:margin + fl.shape[1]] = fl

    def P(x, y):
        return int(round(margin + (x - x0) * k)), int(round(top + (y1 - y) * k))

    def poly(points, colour, thick=1, closed=False):
        pts = np.array([P(x, y) for x, y in points], np.int32)
        cv2.polylines(img, [pts], closed, colour, thick, cv2.LINE_AA)

    if hall is not None:
        t = max(3, int(round(hall.wall_thickness_m * k)))
        cv2.rectangle(img, (P(x0, y1)[0] - t, P(x0, y1)[1] - t), (P(x1, y0)[0] + t, P(x1, y0)[1] + t),
                      (70, 70, 70), t)
        for o in hall.objects:
            pts = np.array([P(x, y) for x, y in geo.object_polygon(o)], np.int32)
            cv2.fillPoly(img, [pts], (120, 85, 50) if o.kind == 'crate' else (110, 110, 120), cv2.LINE_AA)
            cv2.polylines(img, [pts], True, (30, 30, 30), 1, cv2.LINE_AA)
            _label(img, o.id, (P(o.x, o.y)[0] - 25, P(o.x, o.y)[1] - int(o.size[1] * k / 2) - 6), 0.38)

    lane_col = {'forward': (30, 90, 200), 'backward': (150, 40, 170)}
    for p in lay.pieces:
        pts = [(x, y) for x, y, _ in geo.sample(p.segs, 0.05)]
        if p.kind == 'lane':
            poly(pts, lane_col[p.direction], 2)
        else:
            for i in range(0, len(pts) - 1, 4):          # dashed
                poly(pts[i:i + 3], (230, 110, 0), 2)
        L = p.length
        jn = next((j for j in lay.junctions if j.id == p.junction), None)
        # The lane next to the side road inside a junction: label near its start, between connectors.
        near = p.kind == 'lane' and jn is not None and p.direction == ('backward' if jn.side == 'left'
                                                                       else 'forward')
        x, y, h = geo.chain_at(p.segs, L * ((0.12 if near else 0.35) if p.kind == 'lane' else 0.5))
        a = P(x - 0.12 * math.cos(h), y - 0.12 * math.sin(h))
        b = P(x + 0.12 * math.cos(h), y + 0.12 * math.sin(h))
        col = lane_col.get(p.direction, (230, 110, 0))
        cv2.arrowedLine(img, a, b, col, 2, cv2.LINE_AA, tipLength=0.6)
        # Id beside the arrow, on the right of the travel direction for lanes (outside the road
        # centre), on the left for connectors.
        if p.kind == 'lane':
            # Right of the travel direction (outside the road), but towards the road centre line
            # inside a junction, where the connectors are on the other side.
            side = -1.0 if near else 1.0
            lx, ly = x + side * 0.13 * math.sin(h), y - side * 0.13 * math.cos(h)
            q = P(lx, ly)
            _label(img, p.id, (q[0] - 4 * len(p.id), q[1] + 4), 0.36, col)
        else:
            # Connectors: short name at a third of the way (see the legend in the title).
            name = SHORT[p.id.split('/', 1)[1]]
            x, y, _ = geo.chain_at(p.segs, L * (0.3 if p.turn == 'left' else 0.5))
            q = P(x, y)
            _label(img, name, (q[0] - 7, q[1] + 4), 0.34, col)

    for s in lay.stop_lines:
        pnt = next(p for p in lay.paint if p.id == s.id)
        pts = [(x, y) for x, y, _ in geo.sample(pnt.segs)]
        poly(pts, (200, 0, 0), max(3, int(pnt.width * k)))
        x, y, _ = geo.chain_at(pnt.segs, 0.0)
        _label(img, f'stop {s.junction}', (P(x, y)[0] - 70, P(x, y)[1] + 4), 0.38, (170, 0, 0))
    for j in lay.junctions:
        # Beyond the far edge line, away from the side road.
        x, y, yaw = j.origin
        d = c.style.lane_width_m + 0.2
        q = P(j.point[0] + d * math.sin(yaw), j.point[1] - d * math.cos(yaw))
        _label(img, j.id, (q[0] - 9, q[1] + 6), 0.5, (0, 0, 0), 1)

    bay_label = {}
    for b in lay.bays:
        poly(b.polygon, (0, 140, 60), 2, closed=True)
        xs, ys = [x for x, _ in b.polygon], [y for _, y in b.polygon]
        lo, hi = P(min(xs), max(ys)), P(max(xs), min(ys))     # top-left, bottom-right in the image
        _label(img, b.id, ((lo[0] + hi[0]) / 2 - 8, lo[1] + 14), 0.38, (0, 110, 40))
        bay_label[b.id] = ((lo[0] + hi[0]) / 2, hi[1] - 4)

    for pl in lay.places:
        x, y, yaw = pl.pose
        q = P(x, y)
        L = 0.3 if pl.kind != 'bay' else 0.15
        cv2.circle(img, q, 4, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.arrowedLine(img, q, P(x + L * math.cos(yaw), y + L * math.sin(yaw)), (0, 0, 0), 2, cv2.LINE_AA,
                        tipLength=0.35)
        if pl.kind == 'bay':
            cx, by = bay_label[pl.bay]
            _label(img, pl.name, (cx - 3.4 * len(pl.name), by), 0.3, (0, 0, 0))
        else:
            _label(img, pl.name, (q[0] + 7, q[1] + 15), 0.4, (0, 0, 0))

    half = c.size_m / 2.0
    for m in c.markers:
        tx, ty = -math.sin(m.facing), math.cos(m.facing)
        a, b = P(m.x - half * tx, m.y - half * ty), P(m.x + half * tx, m.y + half * ty)
        cv2.line(img, a, b, (0, 0, 0), 4, cv2.LINE_AA)
        q = P(m.x, m.y)
        cv2.arrowedLine(img, q, P(m.x + 0.3 * math.cos(m.facing), m.y + 0.3 * math.sin(m.facing)),
                        (200, 0, 120), 2, cv2.LINE_AA, tipLength=0.35)
        _label(img, f'm{m.id}', (q[0] - 10 - 8 * math.cos(m.facing), q[1] + 4 + 14 * math.sin(m.facing)), 0.38,
               (200, 0, 120))

    o = P(0.0, 0.0)
    ax = 0.5   # m
    cv2.arrowedLine(img, o, P(ax, 0.0), (220, 0, 0), 2, cv2.LINE_AA, tipLength=0.2)
    cv2.arrowedLine(img, o, P(0.0, ax), (0, 160, 0), 2, cv2.LINE_AA, tipLength=0.2)
    _label(img, 'x', (P(ax, 0.0)[0] + 4, P(ax, 0.0)[1] + 5), 0.45, (220, 0, 0))
    _label(img, 'y', (P(0.0, ax)[0] - 4, P(0.0, ax)[1] - 6), 0.45, (0, 160, 0))
    _label(img, c.frame_id, (o[0] + 4, o[1] + 16), 0.4, (0, 0, 0))

    sx, sy = margin, H - margin // 2
    cv2.line(img, (sx, sy), (sx + int(round(k)), sy), (0, 0, 0), 3)
    for xx in (sx, sx + int(round(k))):
        cv2.line(img, (xx, sy - 6), (xx, sy + 6), (0, 0, 0), 2)
    _label(img, '1 m', (sx + int(round(k)) + 8, sy + 5), 0.5)
    n_l = sum(p.kind == 'lane' for p in lay.pieces)
    n_c = len(lay.pieces) - n_l
    _label(img, f'course {c.name} ({c.frame_id} frame, metres): {n_l} lane pieces (blue forward, purple '
                f'backward), {n_c} connectors (orange), {len(lay.bays)} bays, {len(c.markers)} markers (m<id>, '
                f'arrow = facing)', (margin, 22), 0.5)
    _label(img, 'connectors: sR / sL = from the side road turning right / left, tR / tL = from the through road '
                'turning right / left; black arrows = places', (margin, 44), 0.45)
    if hall is not None:
        _label(img, f'hall {x1 - x0:.2f} x {y1 - y0:.2f} m; course in the Gazebo world at '
                    f'({c.sim_world_pose.x}, {c.sim_world_pose.y}), yaw {math.degrees(c.sim_world_pose.yaw):.1f} '
                    f'deg', (margin, 64), 0.45)
    return img
