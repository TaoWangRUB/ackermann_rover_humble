"""Generate from one course file:

* the RTAB-Map marker detection settings (ROS parameter file),
* the course_localizer parameters (ROS parameter file): the marker
  positions and the semantic map it publishes (course_map.semantic_map),
* in simulation, a Gazebo world: a base world plus one model per marker,
  or, for a course with a hall (format 2, sim.hall), the base world's shell
  plus the generated hall (course_map.hall) and the markers,
* for a course with roads (format 2), the lane map (course_map.geometry),
* with the world, a preview image of the course from above.

The settings and the lane map need neither OpenCV nor ROS, so they can be
generated on the rover. Only the world and the preview need OpenCV (marker
pattern, textures); it is imported there and nowhere else.
"""

import math
import os
import random
import shlex
from typing import Dict, List, Optional, Tuple

from .course import MARKER_MARGIN_CELLS, Course, load_course

# RTAB-Map settings that do not come from the course file.
FIXED_RTABMAP_PARAMS = {
    'RGBD/MarkerDetection': 'true',
    # No corner refinement. Measured in simulation: subpixel refinement (1)
    # pulls the corners of small markers outward, so beyond 1.5 m they came
    # out 15 to 54 cm too close; without it the error stayed at 1 to 2 cm up
    # to 2.0 m for 0.20 m markers (design.md, D4).
    'Marker/CornerRefinementMethod': '0',
    # Optimizer/LandmarksIgnored is deliberately left at RTAB-Map's default
    # (false): the landmarks are part of the graph. With it true, every
    # re-optimisation (loop closure, proximity link) replaces RTAB-Map's
    # optimised poses with a result that has no landmarks, so they vanish
    # from /labels and the localiser drops to not initialised (measured: at
    # the first proximity link after one turn, and it stayed so while the
    # rover stood still). In the graph, a marker seen again also acts as a
    # loop closure for RTAB-Map's own map (design.md, D4).
    #
    # Landmarks in the graph constrain position only: marker orientation from
    # a small image is unreliable (23 to 81 degrees of disagreement beyond
    # about 1.5 m in the trial).
    'Marker/VarianceOrientationIgnored': 'true',
}


def rtabmap_params(course: Course) -> Dict[str, str]:
    """RTAB-Map parameters (all strings, as RTAB-Map expects them)."""
    p = dict(FIXED_RTABMAP_PARAMS)
    p['Marker/Dictionary'] = str(course.dictionary_index)
    p['Marker/Length'] = _num(course.size_m)
    p['Marker/MaxRange'] = _num(course.max_range_m)
    return p


def localizer_params(course: Course, layout=None) -> Dict[str, object]:
    """course_localizer parameters: the known marker positions in the course
    frame, and the semantic map it publishes (course_map.semantic_map: from
    the lane map when layout, course_map.geometry.build, is given, else the
    markers alone)."""
    from .semantic_map import course_outlines, semantic_map_params
    ms = sorted(course.markers, key=lambda m: m.id)
    p = {
        'course_name': course.name,
        'course_frame': course.frame_id,
        'marker_ids': [m.id for m in ms],
        'marker_x': [float(m.x) for m in ms],
        'marker_y': [float(m.y) for m in ms],
    }
    p.update(semantic_map_params(course_outlines(course, layout)))
    return p


def parse_survey_error(value: str) -> Optional[Tuple[float, int]]:
    """'<sigma_m>[,<seed>]' -> (sigma_m, seed); empty -> None (off). Seed 1 when not given."""
    value = (value or '').strip()
    if not value:
        return None
    parts = [p.strip() for p in value.split(',')]
    if len(parts) > 2 or not parts[0]:
        raise ValueError(f'survey error {value!r}: expected <sigma_m>[,<seed>]')
    sigma = float(parts[0])
    seed = int(parts[1]) if len(parts) == 2 and parts[1] else 1
    if not (sigma >= 0.0 and math.isfinite(sigma)):
        raise ValueError(f'survey error {value!r}: sigma must be a number >= 0')
    return sigma, seed


def survey_error(params: Dict[str, object], sigma_m: float, seed: int) -> Dict[str, object]:
    """TEST SETTING: the known marker positions of localizer_params shifted as
    by a survey with a tape: each marker's x and y by its own normal error
    (sigma_m per axis), fixed by seed, in marker id order. Returns the
    changed marker_x, marker_y and the shifts {id: (dx, dy)}; the course file
    and the simulated world keep the true positions."""
    rng = random.Random(seed)
    xs, ys, shifts = [], [], {}
    for mid, x, y in zip(params['marker_ids'], params['marker_x'], params['marker_y']):
        dx, dy = rng.gauss(0.0, sigma_m), rng.gauss(0.0, sigma_m)
        xs.append(float(x) + dx)
        ys.append(float(y) + dy)
        shifts[int(mid)] = (dx, dy)
    return {'marker_x': xs, 'marker_y': ys, 'shifts': shifts}


def _num(v: float) -> str:
    return repr(float(v))


def _yaml_value(v) -> str:
    if isinstance(v, str):
        return '"' + v.replace('\\', '\\\\').replace('"', '\\"') + '"'
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        return repr(v)
    if isinstance(v, list):
        return '[' + ', '.join(_yaml_value(x) for x in v) + ']'
    raise TypeError(type(v))


def ros_params_yaml(node: str, params: Dict[str, object], header: str = '') -> str:
    lines = [f'# {line}' for line in header.splitlines()] if header else []
    lines += [f'{node}:', '  ros__parameters:']
    for k, v in params.items():
        # RTAB-Map's parameters are strings; !!str keeps "0.2" from turning into a double.
        tag = '!!str ' if isinstance(v, str) and '/' in k else ''
        lines.append(f'    {k}: {tag}{_yaml_value(v)}')
    return '\n'.join(lines) + '\n'


# ---------------------------------------------------------------------------
# Simulation world
# ---------------------------------------------------------------------------

PLATE_T = 0.004   # white plate thickness (m)
CELL_T = 0.001    # black cells stand this far in front of the plate (m)


def marker_world_poses(course: Course) -> List[Tuple[int, float, float, float, float]]:
    """(id, x, y, z, facing) of each marker face in the Gazebo world."""
    if course.sim_world_pose is None:
        raise ValueError(f'course {course.name}: sim.world_pose is needed for a simulation world')
    out = []
    for m in course.markers:
        x, y = course.sim_world_pose.apply(m.x, m.y)
        out.append((m.id, x, y, m.z, m.facing + course.sim_world_pose.yaw))
    return out


def _marker_model(bits, mid: int, size: float, x: float, y: float, z: float, facing: float) -> str:
    """A marker built from plain boxes (no texture): white plate, one black box per black cell.

    Model frame: +x = outward normal of the face, +z = up, origin = centre of
    the black face. Seen from the front, +y of the model is the viewer's right
    and image row 0 is the top.
    """
    cells = len(bits)
    cell = size / cells
    # White margin of MARKER_MARGIN_CELLS (2) cells all round: with 1, OpenCV
    # 4.6 drops the black square (see course.MARKER_MARGIN_CELLS).
    plate = size + 2.0 * MARKER_MARGIN_CELLS * cell
    white = ('<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
             '<specular>0 0 0 1</specular><emissive>0.35 0.35 0.35 1</emissive></material>')
    black = ('<material><ambient>0 0 0 1</ambient><diffuse>0.01 0.01 0.01 1</diffuse>'
             '<specular>0 0 0 1</specular></material>')
    vis = [f'<visual name="plate"><pose>{-CELL_T - PLATE_T / 2:.4f} 0 0 0 0 0</pose>'
           f'<cast_shadows>false</cast_shadows><geometry><box><size>{PLATE_T} {plate:.5f} {plate:.5f}'
           f'</size></box></geometry>{white}</visual>']
    for r in range(cells):
        for c in range(cells):
            if bits[r][c]:
                continue  # white cell
            cy = (c - (cells - 1) / 2.0) * cell
            cz = ((cells - 1) / 2.0 - r) * cell
            vis.append(f'<visual name="c{r}_{c}"><pose>{-CELL_T / 2:.4f} {cy:.5f} {cz:.5f} 0 0 0</pose>'
                       f'<cast_shadows>false</cast_shadows><geometry><box><size>{CELL_T} {cell:.5f} '
                       f'{cell:.5f}</size></box></geometry>{black}</visual>')
    return (f'    <model name="course_marker_{mid}"><static>true</static>'
            f'<pose>{x:.5f} {y:.5f} {z:.5f} 0 0 {facing:.6f}</pose><link name="link">'
            + ''.join(vis) + '</link></model>\n')


def marker_bits(dictionary: str, mid: int) -> List[List[bool]]:
    """Cells of one marker incl. its black border, True = white. Needs OpenCV."""
    import cv2  # only the simulation world needs OpenCV
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    cells = d.markerSize + 2
    if hasattr(cv2.aruco, 'drawMarker'):
        img = cv2.aruco.drawMarker(d, mid, cells)
    else:  # OpenCV >= 4.7
        img = cv2.aruco.generateImageMarker(d, mid, cells)
    return [[bool(img[r, c]) for c in range(cells)] for r in range(cells)]


def sim_world(course: Course, base_world_sdf: str) -> str:
    """The base world with the course's markers added."""
    if '</world>' not in base_world_sdf:
        raise ValueError('base world has no </world>')
    models = ''.join(
        _marker_model(marker_bits(course.dictionary, mid), mid, course.size_m, x, y, z, f)
        for mid, x, y, z, f in marker_world_poses(course))
    head, _, tail = base_world_sdf.rpartition('</world>')
    return head + f'    <!-- markers of course {course.name} (generated by course_map) -->\n' \
        + models + '  </world>' + tail


# ---------------------------------------------------------------------------
# Gazebo arguments
# ---------------------------------------------------------------------------

def split_world_arg(gz_args: str) -> Tuple[List[str], Optional[int]]:
    """Split gz sim arguments; index of the one world file (.sdf/.world) or None."""
    tokens = shlex.split(gz_args)
    idx = [i for i, t in enumerate(tokens) if t.endswith('.sdf') or t.endswith('.world')]
    if len(idx) > 1:
        raise ValueError(f'more than one world file in gazebo arguments: {gz_args!r}')
    return tokens, (idx[0] if idx else None)


def replace_world_arg(gz_args: str, world_path: str) -> str:
    tokens, i = split_world_arg(gz_args)
    if i is None:
        tokens.append(world_path)
    else:
        tokens[i] = world_path
    return shlex.join(tokens)


# ---------------------------------------------------------------------------
# All files at once
# ---------------------------------------------------------------------------

def marker_models(course: Course) -> List[str]:
    """One SDF model (string) per marker, at its pose in the Gazebo world. Needs OpenCV."""
    return [_marker_model(marker_bits(course.dictionary, mid), mid, course.size_m, x, y, z, f)
            for mid, x, y, z, f in marker_world_poses(course)]


def generate(course_path: str, out_dir: str, base_world: Optional[str] = None,
             preview: Optional[bool] = None) -> Dict[str, str]:
    """Write the generated files to out_dir; returns {kind: path}.

    kinds: rtabmap_params, localizer_params; with roads (format 2) lane_map
    and route_graph;
    with base_world, world: for a course with a hall (sim.hall) the base
    world's shell plus the generated hall and the markers (with floor_texture
    and the other meshes and textures beside it), else the base world plus
    the markers. preview (default: when a world is made): preview.
    The settings and the lane map need neither OpenCV nor numpy.
    """
    course = load_course(course_path)
    layout = None
    if course.roads:
        from . import geometry
        layout = geometry.build(course)
    os.makedirs(out_dir, exist_ok=True)
    header = f'Generated by course_map from {os.path.abspath(course_path)}. Do not edit.'
    out = {}
    out['rtabmap_params'] = os.path.join(out_dir, 'rtabmap_markers.yaml')
    with open(out['rtabmap_params'], 'w', encoding='utf-8') as f:
        f.write(ros_params_yaml('/**', rtabmap_params(course), header))
    out['localizer_params'] = os.path.join(out_dir, 'course_localizer.yaml')
    with open(out['localizer_params'], 'w', encoding='utf-8') as f:
        f.write(ros_params_yaml('/**', localizer_params(course, layout), header))
    if layout is not None:
        out['lane_map'] = os.path.join(out_dir, 'lane_map.json')
        lanes = geometry.lane_map(layout)
        with open(out['lane_map'], 'w', encoding='utf-8') as f:
            f.write(geometry.dumps(lanes))
        # The graph for Nav2's route server: drive along the lanes (route_graph).
        from . import route_graph
        out['route_graph'] = os.path.join(out_dir, 'route_graph.geojson')
        with open(out['route_graph'], 'w', encoding='utf-8') as f:
            f.write(route_graph.dumps(route_graph.route_graph(lanes)))
    floor = None
    if base_world:
        with open(base_world, 'r', encoding='utf-8') as f:
            base = f.read()
        if course.hall is not None:
            if course.sim_world_pose is None:
                raise ValueError(f'course {course.name}: sim.world_pose is needed for a simulation world')
            from . import hall
            files = hall.write_world(course, layout, base, marker_models(course), out_dir)
            floor = files.pop('_floor_image')
            out.update(files)
        else:
            out['world'] = os.path.join(out_dir, 'course_world.sdf')
            with open(out['world'], 'w', encoding='utf-8') as f:
                f.write(sim_world(course, base))
    if preview is None:
        preview = bool(base_world)
    if preview and layout is not None:
        from . import hall
        import cv2
        if floor is None and course.hall is not None:
            floor = hall.floor_texture(layout, hall.FloorGrid(course.hall))
        out['preview'] = os.path.join(out_dir, 'preview.png')
        img = hall.preview(layout, floor)
        if not cv2.imwrite(out['preview'], cv2.cvtColor(img, cv2.COLOR_RGB2BGR)):
            raise OSError(f'could not write {out["preview"]}')
    return out
