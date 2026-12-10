// Ego view: turns the rover's motion state (/ws/ego) into what the "Ego view"
// card draws.
//
// Plain functions without React, so the rules run under `node --test`
// (ui/test/ego.test.js).
//
// rover_monitor's ego_probe sends the state (cc/ego.py describes the JSON):
// the last command on /cmd_vel (its turn rate as the drive executes it: on
// the rover angular.z is a steering command and ego_probe sends the yaw rate
// the drive makes of it), the measured velocity from the odometry,
// Nav2's global plan and MPPI's local trajectory, all already transformed
// into base_link on the rover, and the rover's outline from its URDF.
// base_link sits on the rear axle: x forward, y to the left, angles counter-
// clockwise. On screen forward is up and left is left.
//
// Commanded and measured velocity are drawn as the path the rear axle would
// follow if the velocity stayed as it is for PREDICT_HORIZON_S. MPPI plans the
// same 2 s ahead (time_steps 20 x model_dt 0.1 in nav2_params.yaml), so the
// three lines are directly comparable.
//
// Under them lies Nav2's local costmap (/ws/ego_costmap): one class per cell,
// sent compressed and inflated here. It stays in its own frame ("odom"); each
// motion state carries the rover's pose in that frame, so the costmap is
// placed under the rover at the motion state's rate and resent only when Nav2
// changes it.
//
// The plot can be drawn in base_link (forward up, the world turns under the
// rover) or in a fixed frame, odom or map, whose axes stay put while the view
// follows the rover's position: everything is still given in base_link and
// the transform turns it by the rover's heading in that frame. A frame is
// offered while the rover reports its pose in it. The driven trail is kept
// in odom, which is continuous, and re-projected like the rest.
//
// Under everything lies the course map (/ws/ego_semantic_map) when the rover
// was given one: painted lines, lane centres, parking bays, markers and named
// places, in the map's own frame ("course"). Each motion state carries
// base_link's pose in that frame and the id of the map the rover holds, so
// the map is placed like the costmap and drawn only while its id is the one
// the rover reports. A fourth view keeps that frame's axes put; it is drawn
// even while the rover's position on the course is unknown, then without the
// rover.

// The view's reach ahead of the rover, chosen with the zoom buttons.
export const EGO_RANGES_M = [1, 2, 4, 8, 16];
export const DEFAULT_RANGE_M = 2;
// Where base_link sits, as a share of the view's height from the top: more
// room ahead than behind, and still room for reversing.
export const ORIGIN_FRACTION = 0.6;
export const PREDICT_HORIZON_S = 2.0;
// Below this speed the rover counts as standing (ego.moving_speed_mps on the rover).
export const MOVING_SPEED_MPS = 0.02;
// Below this turn rate a command or a measurement counts as straight.
const STRAIGHT_RATE_RADPS = 0.01;

const isNum = (value) => typeof value === 'number' && Number.isFinite(value);
const num = (value, digits) => (isNum(value) ? value.toFixed(digits) : '–');
const sideOf = (value) => (value > 0 ? 'left' : 'right');
const deg = (rad) => (rad * 180) / Math.PI;

// ── Motion ───────────────────────────────────────────────────────────

// The front wheels' angle that turns an Ackermann rover with base_link on the
// rear axle at `wz` while it drives at `vx`: tan(steer) = wheelbase * wz / vx.
// Turning while standing (a yaw rate without speed, Nav2's spin) asks for more
// than the wheels can do: full lock to that side. The rover's command never
// does that: ego_probe sends no turn rate while the command stands, so its
// wheels show straight then. null without a wheelbase (no URDF).
export function kinematicSteer(vx, wz, wheelbaseM, maxSteerRad) {
  if (!isNum(vx) || !isNum(wz) || !isNum(wheelbaseM) || wheelbaseM <= 0) return null;
  const limit = isNum(maxSteerRad) && maxSteerRad > 0 ? maxSteerRad : Math.PI / 2;
  if (Math.abs(vx) < MOVING_SPEED_MPS) {
    if (Math.abs(wz) < STRAIGHT_RATE_RADPS) return { rad: 0, fullLock: false, inPlace: false };
    return { rad: Math.sign(wz) * limit, fullLock: true, inPlace: true };
  }
  const rad = Math.atan((wheelbaseM * wz) / vx);
  if (Math.abs(rad) > limit) return { rad: Math.sign(rad) * limit, fullLock: true, inPlace: false };
  return { rad, fullLock: false, inPlace: false };
}

// Where the rear axle goes in `horizonS` seconds at a constant velocity
// (vx, vy in m/s, wz in rad/s, all in base_link): an arc from the origin.
// Points about `stepM` apart. Empty while the rover would not move.
export function predictArc({ vx = 0, vy = 0, wz = 0 }, horizonS = PREDICT_HORIZON_S, stepM = 0.02) {
  const speed = Math.hypot(vx, vy);
  if (!isNum(speed) || !isNum(wz) || speed < MOVING_SPEED_MPS || !(horizonS > 0)) {
    return { x: [], y: [], lengthM: 0, endHeading: 0 };
  }
  const lengthM = speed * horizonS;
  const count = Math.max(2, Math.min(200, Math.ceil(lengthM / stepM) + 1));
  const x = [];
  const y = [];
  for (let i = 0; i < count; i += 1) {
    const t = (horizonS * i) / (count - 1);
    if (Math.abs(wz) < 1e-6) {
      x.push(vx * t);
      y.push(vy * t);
    } else {
      const s = Math.sin(wz * t);
      const c = 1 - Math.cos(wz * t);
      x.push((vx * s - vy * c) / wz);
      y.push((vx * c + vy * s) / wz);
    }
  }
  // The direction of travel at the end: backwards while reversing.
  const endHeading = Math.atan2(vy, vx) + wz * horizonS;
  return { x, y, lengthM, endHeading };
}

export function pathLength(xs = [], ys = []) {
  let total = 0;
  for (let i = 1; i < Math.min(xs.length, ys.length); i += 1) {
    total += Math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
  }
  return total;
}

// Turning radii above this read as straight: a hundred times the rover's
// smallest radius (0.45 m), and odometry noise while driving straight.
export const STRAIGHT_RADIUS_M = 25;

// The turning radius of the rear axle, as text.
function radiusText(vx, wz) {
  if (!isNum(vx) || !isNum(wz)) return '–';
  const moving = Math.abs(vx) >= MOVING_SPEED_MPS;
  if (!moving) return Math.abs(wz) < STRAIGHT_RATE_RADPS ? '–' : 'in place';
  if (Math.abs(wz) < STRAIGHT_RATE_RADPS) return 'straight';
  const radius = Math.abs(vx / wz);
  if (radius > STRAIGHT_RADIUS_M) return 'straight';
  return `${radius.toFixed(radius < 10 ? 2 : 1)} m ${sideOf(wz * Math.sign(vx))}`;
}

function speedText(vx) {
  if (!isNum(vx)) return '–';
  if (Math.abs(vx) < MOVING_SPEED_MPS) return '0.00 m/s';
  return `${vx.toFixed(2)} m/s ${vx > 0 ? 'forward' : 'reverse'}`;
}

function rateText(wz) {
  if (!isNum(wz)) return '–';
  if (Math.abs(wz) < STRAIGHT_RATE_RADPS) return '0.00 rad/s';
  return `${Math.abs(wz).toFixed(2)} rad/s ${sideOf(wz)}`;
}

function steerText(steer) {
  if (!steer) return '–';
  const degrees = Math.round(Math.abs(deg(steer.rad)));
  if (degrees === 0) return '0°';
  const text = `${degrees}° ${sideOf(steer.rad)}`;
  return steer.fullLock ? `${text} (full lock)` : text;
}

const ageText = (ms) => {
  if (!isNum(ms) || ms < 0) return 'never';
  if (ms < 1000) return `${Math.round(ms)} ms ago`;
  if (ms < 120000) return `${(ms / 1000).toFixed(1)} s ago`;
  return `${Math.round(ms / 60000)} min ago`;
};

// ── Screen ───────────────────────────────────────────────────────────

// How the plot is oriented: 'rover' is base_link with forward up; 'odom',
// 'map' and 'course' (the course map's own frame) keep that frame's axes put
// (x right, y up) while the view follows the rover's position, so the rover
// turns in the middle.
export const EGO_VIEWS = ['rover', 'odom', 'map', 'course'];
export const DEFAULT_VIEW = 'rover';
// The rotation that draws base_link forward up (see makeTransform).
export const ROVER_VIEW_ROTATION = Math.PI / 2;

const snap = (value) => (Math.abs(value) < 1e-12 ? 0 : value);

// base_link metres <-> screen pixels for a view `width` x `height` reaching
// `rangeM` from its anchor point along the screen's up direction. The drawn
// frame has x to the right and y up; `rotation` is the angle of base_link's x
// axis in it: a quarter turn draws forward up (the rover view), the rover's
// yaw in a fixed frame keeps that frame's axes put. The `anchor` is the
// base_link point (x, y) drawn at screen (sx, sy): the rover itself, at
// `originFraction` of the height, unless the view is held elsewhere
// (viewAnchor). (cx, cy) is the anchor on screen, the centre of the range
// rings; (ox, oy) is where the rover is drawn.
export function makeTransform({
  width, height, rangeM, originFraction = ORIGIN_FRACTION, rotation = ROVER_VIEW_ROTATION, anchor = null,
}) {
  const a = anchor ?? { x: 0, y: 0, sx: width / 2, sy: height * originFraction };
  const scale = a.sy / rangeM;
  const c = snap(Math.cos(rotation));
  const s = snap(Math.sin(rotation));
  const ox = a.sx - (c * a.x - s * a.y) * scale;
  const oy = a.sy + (s * a.x + c * a.y) * scale;
  const toScreen = (x, y) => [ox + (c * x - s * y) * scale, oy - (s * x + c * y) * scale];
  const toBase = (sx, sy) => {
    const wx = (sx - ox) / scale;
    const wy = (oy - sy) / scale;
    return [c * wx + s * wy, -s * wx + c * wy];
  };
  // The part of base_link the view shows: exact while forward is up, the box
  // around the four corners of a turned view.
  const corners = [[0, 0], [width, 0], [0, height], [width, height]].map(([sx, sy]) => toBase(sx, sy));
  const bounds = {
    maxX: Math.max(...corners.map(([x]) => x)),
    minX: Math.min(...corners.map(([x]) => x)),
    maxY: Math.max(...corners.map(([, y]) => y)),
    minY: Math.min(...corners.map(([, y]) => y)),
  };
  return {
    width,
    height,
    scale,
    ox,
    oy,
    cx: a.sx,
    cy: a.sy,
    rotation,
    toScreen,
    toBase,
    bounds,
    // Screen angle (radians, SVG: clockwise from +x screen) of a heading in
    // base_link (counter-clockwise from forward).
    angle: (heading) => -heading - rotation,
  };
}

// Distance between range rings: two to four rings up to the top edge.
export function ringStepM(rangeM) {
  const steps = [0.25, 0.5, 1, 2, 5, 10, 20];
  return steps.find((step) => rangeM / step <= 4) ?? steps[steps.length - 1];
}

// Range rings around the view's anchor that cross the view. Each is labelled
// where it crosses the lateral axis on the right, while the label fits on
// screen: the plans and arcs mostly run forward, so the labels stay clear of
// them.
export const RING_LABEL_PX = 34;

export function rangeRings(transform, rangeM) {
  const step = ringStepM(rangeM);
  const { width, height, cx, cy } = transform;
  const farthest = Math.hypot(Math.max(cx, width - cx), Math.max(cy, height - cy)) / transform.scale;
  const rings = [];
  for (let i = 1; i * step <= farthest + 1e-9 && rings.length < 40; i += 1) {
    const radiusM = Math.round(i * step * 1000) / 1000;
    const radiusPx = radiusM * transform.scale;
    rings.push({
      radiusM,
      radiusPx,
      label: radiusPx + RING_LABEL_PX <= transform.width - transform.cx ? `${radiusM} m` : null,
    });
  }
  return rings;
}

// SVG polyline points for a path in base_link; null for fewer than 2 points.
export function svgPoints(xs = [], ys = [], transform) {
  const count = Math.min(xs.length, ys.length);
  if (count < 2) return null;
  const parts = [];
  for (let i = 0; i < count; i += 1) {
    const [sx, sy] = transform.toScreen(xs[i], ys[i]);
    parts.push(`${sx.toFixed(1)},${sy.toFixed(1)}`);
  }
  return parts.join(' ');
}

// Screen angle of a heading in base_link in the rover view (forward up); a
// transform's `angle` answers for any view.
export const screenAngle = (heading) => -heading - ROVER_VIEW_ROTATION;

// A point in base_link placed in the view: where it is, or where the line
// from the view's anchor (the rover, unless the view is held elsewhere) to it
// leaves the view (inset by the margin) when it is off screen, with its
// distance and bearing from the rover and, off screen, the screen angle the
// edge marker points along.
export function placeInView(x, y, transform, marginPx = 16) {
  const distanceM = Math.hypot(x, y);
  const bearingRad = Math.atan2(y, x);
  const [px, py] = transform.toScreen(x, y);
  const { width, height, cx, cy } = transform;
  const inside = px >= marginPx && px <= width - marginPx && py >= marginPx && py <= height - marginPx;
  if (inside) return { inside, sx: px, sy: py, distanceM, bearingRad };
  const dx = px - cx;
  const dy = py - cy;
  const limits = [];
  if (dx > 0) limits.push((width - marginPx - cx) / dx);
  if (dx < 0) limits.push((marginPx - cx) / dx);
  if (dy > 0) limits.push((height - marginPx - cy) / dy);
  if (dy < 0) limits.push((marginPx - cy) / dy);
  const t = Math.max(0, Math.min(...limits));
  return { inside, sx: cx + dx * t, sy: cy + dy * t, distanceM, bearingRad, pointerAngle: Math.atan2(dy, dx) };
}

// The goal, or an arrow on the view's edge pointing at it when it is off screen.
export function goalMarker(goal, transform, marginPx = 16) {
  if (!goal?.valid || !isNum(goal.x) || !isNum(goal.y)) return null;
  const placed = placeInView(goal.x, goal.y, transform, marginPx);
  return { ...placed, heading: placed.inside ? goal.yaw : placed.bearingRad };
}

// The origin of a fixed view's frame: an axes glyph where it is, or a marker
// on the view's edge pointing at it when it is off screen, with its distance
// from the rover. Null in the rover view, where base_link's origin is the
// rover itself.
export function frameOriginMarker(resolved, transform, marginPx = 16) {
  if (!resolved?.pose) return null;
  const origin = frameToBase(resolved.pose, 0, 0);
  const placed = placeInView(origin.x, origin.y, transform, marginPx);
  return {
    ...placed,
    frame: resolved.frame,
    // Screen angles of the frame's x and y axes.
    xAngle: transform.angle(origin.yaw),
    yAngle: transform.angle(origin.yaw + Math.PI / 2),
  };
}

// The rover while the view is held elsewhere: null while it is on screen,
// else a marker on the view's edge pointing at it, with its distance from
// the point the view is held at.
export function roverMarker(transform, marginPx = 16) {
  const placed = placeInView(0, 0, transform, marginPx);
  if (placed.inside) return null;
  const distanceM = Math.hypot(transform.ox - transform.cx, transform.oy - transform.cy) / transform.scale;
  return { ...placed, distanceM };
}

// The rover's outline from the URDF, in screen coordinates: the body and each
// wheel as a rectangle (centre, size, rotation in degrees for SVG). The
// steerable wheels are turned by `steerRad`.
export function roverShapes(geometry, transform, steerRad = 0) {
  if (!geometry) return null;
  const { scale } = transform;
  // Each rectangle is laid out with forward up, then turned (SVG rotate about
  // its centre, degrees clockwise) to where forward points in this view.
  const turnDeg = deg(transform.angle(0) + Math.PI / 2);
  let body = null;
  if (geometry.body) {
    const { minX, maxX, minY, maxY } = geometry.body;
    const [cx, cy] = transform.toScreen((minX + maxX) / 2, (minY + maxY) / 2);
    const width = (maxY - minY) * scale;
    const height = (maxX - minX) * scale;
    body = { x: cx - width / 2, y: cy - height / 2, cx, cy, width, height, rotateDeg: turnDeg };
  }
  const wheels = (geometry.wheels || []).map((wheel) => {
    const [cx, cy] = transform.toScreen(wheel.x, wheel.y);
    return {
      cx,
      cy,
      // A wheel seen from above: its diameter along x (forward), its width across.
      width: Math.max(wheel.width * scale, 2),
      height: Math.max(2 * wheel.radius * scale, 3),
      rotateDeg: turnDeg + (wheel.steerable ? -deg(steerRad) : 0),
      steerable: !!wheel.steerable,
    };
  });
  return { body, wheels };
}

// An arrowhead (SVG polygon points) with its tip at (sx, sy), pointing along
// the screen angle.
export function arrowPoints(sx, sy, angle, length = 10, halfWidth = 4.5) {
  const cos = Math.cos(angle);
  const sin = Math.sin(angle);
  const bx = sx - cos * length;
  const by = sy - sin * length;
  return [
    [sx, sy],
    [bx - sin * halfWidth, by + cos * halfWidth],
    [bx + sin * halfWidth, by - cos * halfWidth],
  ].map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`).join(' ');
}

// The direction of travel (base_link) along the last piece of a path.
export function lastHeading(xs = [], ys = []) {
  const n = Math.min(xs.length, ys.length);
  if (n < 2) return 0;
  return Math.atan2(ys[n - 1] - ys[n - 2], xs[n - 1] - xs[n - 2]);
}

// A label beside the end of a line, to the left or the right of its direction
// on screen. Command and measured take opposite sides, so their labels stay
// apart while the two lines lie on top of each other.
export function tipLabel(line, transform, side, text) {
  const n = Math.min(line?.x?.length ?? 0, line?.y?.length ?? 0);
  if (n < 2) return null;
  const [sx, sy] = transform.toScreen(line.x[n - 1], line.y[n - 1]);
  const heading = isNum(line.endHeading) ? line.endHeading : lastHeading(line.x, line.y);
  const angle = transform.angle(heading);
  const cos = Math.cos(angle);
  const sin = Math.sin(angle);
  const sign = side === 'left' ? 1 : -1;
  const x = sx + cos * 6 + sign * sin * 12;
  const y = sy + sin * 6 - sign * cos * 12;
  const dx = x - sx;
  return { text, x, y, anchor: dx < -3 ? 'end' : dx > 3 ? 'start' : 'middle' };
}

// A marker's label: beside it, or inside the view next to its edge arrow.
export function markerLabel(marker, transform, text) {
  if (!marker) return null;
  if (marker.inside) {
    const right = marker.sx < transform.width - 90;
    return { text, x: marker.sx + (right ? 11 : -11), y: marker.sy, anchor: right ? 'start' : 'end' };
  }
  const angle = marker.pointerAngle ?? transform.angle(marker.bearingRad);
  const x = marker.sx - Math.cos(angle) * 18;
  const y = marker.sy - Math.sin(angle) * 18;
  const anchor = x > transform.width - 80 ? 'end' : x < 80 ? 'start' : 'middle';
  return { text, x, y, anchor };
}

// `from`: what the view is held at (the frame's origin, or the middle of the
// course in the course view).
export function roverMarkerLabel(marker, transform, from = 'origin') {
  if (!marker) return null;
  return markerLabel(marker, transform, `rover ${marker.distanceM.toFixed(1)} m from ${from}`);
}

export function goalLabel(marker, transform) {
  if (!marker) return null;
  return markerLabel(marker, transform, `goal ${marker.distanceM.toFixed(2)} m`);
}

// The frame origin's label: the frame's name below and to the right of the
// glyph, clear of its axes (x right, y up in a fixed view); with the distance,
// next to the edge marker, when the origin is off screen.
export function frameOriginLabel(marker, transform) {
  if (!marker) return null;
  if (!marker.inside) {
    return markerLabel(marker, transform, `${marker.frame} origin ${marker.distanceM.toFixed(1)} m`);
  }
  const right = marker.sx < transform.width - 110;
  return {
    text: `${marker.frame} origin`, x: marker.sx + (right ? 8 : -8), y: marker.sy + 13, anchor: right ? 'start' : 'end',
  };
}

// Keeps the labels that fit on screen without covering one placed before
// them; `candidates` in order of importance. Sizes are estimates for 11 px text.
export function placeLabels(candidates, width, height, charPx = 6.4, heightPx = 13) {
  const placed = [];
  for (const label of candidates) {
    if (!label) continue;
    const w = label.text.length * charPx + 4;
    let x0 = label.anchor === 'end' ? label.x - w : label.anchor === 'middle' ? label.x - w / 2 : label.x;
    // Pushed back inside the view rather than dropped at an edge.
    x0 = Math.max(2, Math.min(width - 2 - w, x0));
    const y = Math.max(2 + heightPx / 2, Math.min(height - 2 - heightPx / 2, label.y));
    const box = { x0, y0: y - heightPx / 2, x1: x0 + w, y1: y + heightPx / 2 };
    const overlaps = placed.some((other) => (
      box.x0 < other.box.x1 && box.x1 > other.box.x0 && box.y0 < other.box.y1 && box.y1 > other.box.y0));
    if (!overlaps) placed.push({ ...label, x: x0, y, anchor: 'start', box });
  }
  return placed;
}

// Nearest drawn point to a screen position, for the pointer readout.
export function nearestPoint(series, sx, sy, transform, maxPx = 14) {
  let best = null;
  for (const item of series) {
    const xs = item.x || [];
    const ys = item.y || [];
    let along = 0;
    for (let i = 0; i < Math.min(xs.length, ys.length); i += 1) {
      if (i > 0) along += Math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
      const [px, py] = transform.toScreen(xs[i], ys[i]);
      const d = Math.hypot(px - sx, py - sy);
      if (d <= maxPx && (!best || d < best.distancePx)) {
        best = { key: item.key, label: item.label, distancePx: d, alongM: along, x: xs[i], y: ys[i] };
      }
    }
  }
  return best;
}

// Where a pointer at (x, y) in base_link is, in words.
export function describePoint(x, y) {
  const ahead = x >= 0 ? `${x.toFixed(2)} m ahead` : `${(-x).toFixed(2)} m behind`;
  const side = Math.abs(y) < 0.005 ? 'centred' : `${Math.abs(y).toFixed(2)} m ${sideOf(y)}`;
  return `${ahead}, ${side} · ${Math.hypot(x, y).toFixed(2)} m away`;
}

// ── Costmap ──────────────────────────────────────────────────────────

// The rover's cell classes (EgoCostmap encoding "zlib-classes-1"), by value.
export const COST_CLASSES = ['free', 'near', 'tooClose', 'obstacle', 'unknown'];
export const COST_CLASS_TEXT = {
  free: 'free',
  near: 'near an obstacle',
  tooClose: 'too close: the rover would touch',
  obstacle: 'obstacle',
  unknown: 'unknown',
};
export const COSTMAP_ENCODING = 'zlib-classes-1';

function bytesFromBase64(text) {
  try {
    return Uint8Array.from(atob(text), (c) => c.charCodeAt(0));
  } catch {
    return null;
  }
}

// zlib (RFC 1950) to bytes with the browser's own inflater; null for bad data.
async function inflate(bytes) {
  if (typeof DecompressionStream === 'undefined') return null;
  try {
    const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('deflate'));
    return new Uint8Array(await new Response(stream).arrayBuffer());
  } catch {
    return null;
  }
}

// The cells of a costmap message (/ws/ego_costmap): one class value per cell,
// row by row from cell (0, 0), x fastest. null when the message is missing,
// uses another encoding, or does not hold width x height cells.
export async function decodeCostmapCells(message) {
  if (!message || message.encoding !== COSTMAP_ENCODING || typeof message.cells !== 'string') return null;
  const { width, height } = message;
  if (!Number.isInteger(width) || !Number.isInteger(height) || width <= 0 || height <= 0) return null;
  const packed = bytesFromBase64(message.cells);
  if (!packed) return null;
  const cells = await inflate(packed);
  if (!cells || cells.length !== width * height) return null;
  return cells;
}

// The costmap's frame <- a point in base_link, given the rover's pose in that frame.
function toCostmapFrame(pose, x, y) {
  const cos = Math.cos(pose.yaw);
  const sin = Math.sin(pose.yaw);
  return [pose.x + cos * x - sin * y, pose.y + sin * x + cos * y];
}

// Continuous cell coordinates of a point in base_link: cell (i, j) spans
// [i, i + 1) x [j, j + 1).
export function cellCoords(costmap, pose, x, y) {
  const [px, py] = toCostmapFrame(pose, x, y);
  const dx = px - costmap.origin.x;
  const dy = py - costmap.origin.y;
  const cos = Math.cos(costmap.origin.yaw);
  const sin = Math.sin(costmap.origin.yaw);
  return [(cos * dx + sin * dy) / costmap.resolution, (-sin * dx + cos * dy) / costmap.resolution];
}

// The class name of the cell under a point in base_link; null outside the costmap.
export function costmapClassAt(costmap, cells, pose, x, y) {
  const [ci, cj] = cellCoords(costmap, pose, x, y);
  const i = Math.floor(ci);
  const j = Math.floor(cj);
  if (i < 0 || j < 0 || i >= costmap.width || j >= costmap.height) return null;
  return COST_CLASSES[cells[j * costmap.width + i]] ?? 'unknown';
}

// Screen <- cell coordinates as an SVG matrix(a b c d e f): the path of the
// cells is written in cell units and the browser places it. The chain is
// cells -> costmap frame (origin, its yaw, the resolution) -> base_link (the
// rover's pose in that frame, inverted) -> screen (makeTransform's toScreen).
export function costmapMatrix(costmap, pose, transform) {
  // The costmap's origin in base_link, and its x axis in the drawn frame
  // (x right, y up): turned by its own yaw, the rover's, and the view's.
  const dx = costmap.origin.x - pose.x;
  const dy = costmap.origin.y - pose.y;
  const cy = Math.cos(pose.yaw);
  const sy = Math.sin(pose.yaw);
  const tx = cy * dx + sy * dy;
  const ty = -sy * dx + cy * dy;
  const theta = costmap.origin.yaw - pose.yaw + transform.rotation;
  const k = costmap.resolution * transform.scale;
  const [e, f] = transform.toScreen(tx, ty);
  return [k * Math.cos(theta), -k * Math.sin(theta), -k * Math.sin(theta), -k * Math.cos(theta), e, f];
}

// The cells the view can show: [i0, i1) x [j0, j1), clamped to the costmap;
// null when the costmap lies entirely off screen.
export function visibleCellBounds(costmap, pose, transform) {
  const { width, height } = transform;
  let i0 = Infinity; let j0 = Infinity; let i1 = -Infinity; let j1 = -Infinity;
  for (const [sx, sy] of [[0, 0], [width, 0], [0, height], [width, height]]) {
    const [x, y] = transform.toBase(sx, sy);
    const [ci, cj] = cellCoords(costmap, pose, x, y);
    i0 = Math.min(i0, ci); i1 = Math.max(i1, ci);
    j0 = Math.min(j0, cj); j1 = Math.max(j1, cj);
  }
  const bounds = {
    i0: Math.max(0, Math.floor(i0)),
    i1: Math.min(costmap.width, Math.ceil(i1)),
    j0: Math.max(0, Math.floor(j0)),
    j1: Math.min(costmap.height, Math.ceil(j1)),
  };
  return bounds.i0 < bounds.i1 && bounds.j0 < bounds.j1 ? bounds : null;
}

// SVG path data per class for the cells inside `bounds` that are not free, in
// cell units: each run of one class along a row is one rectangle. Only the
// classes present are returned.
export function costmapPaths(cells, width, bounds) {
  const parts = {};
  for (let j = bounds.j0; j < bounds.j1; j += 1) {
    const row = j * width;
    let i = bounds.i0;
    while (i < bounds.i1) {
      const value = cells[row + i];
      let n = 1;
      while (i + n < bounds.i1 && cells[row + i + n] === value) n += 1;
      if (value !== 0) {
        const name = COST_CLASSES[value] ?? 'unknown';
        parts[name] = (parts[name] || '') + `M${i} ${j}h${n}v1h-${n}z`;
      }
      i += n;
    }
  }
  return parts;
}

// What the plot draws for a shown costmap layer: the matrix and the paths of
// the cells in view; null when none is in view.
export function costmapDrawing(layer, transform) {
  if (!layer?.shown) return null;
  const bounds = visibleCellBounds(layer.costmap, layer.pose, transform);
  if (!bounds) return null;
  return {
    matrix: costmapMatrix(layer.costmap, layer.pose, transform),
    paths: costmapPaths(layer.cells, layer.costmap.width, bounds),
  };
}

// The card's costmap layer from the motion state and the decoded costmap
// message (its cells inflated; null before one arrived).
export function costmapLayer(ego, costmap) {
  const pose = ego?.costmapPose || {};
  const off = (status, legend, text) => ({ status, shown: false, legend, text });
  if (!pose.frame) {
    return off('none', 'none', 'none: the rover sends no costmap');
  }
  if (!pose.valid) {
    return off('not_placed', 'not shown', 'not shown: Nav2 has not updated its costmap, or the rover has no odom position');
  }
  if (!costmap || !costmap.cells) {
    return off('waiting', 'waiting', 'waiting for the first costmap');
  }
  if (costmap.frameId !== pose.frame) {
    return off('not_placed', 'not shown', `not shown: the costmap is in ${costmap.frameId || 'an unnamed frame'}, the rover is placed in ${pose.frame}`);
  }
  const sizeX = costmap.width * costmap.resolution;
  const sizeY = costmap.height * costmap.resolution;
  return {
    status: 'ok',
    shown: true,
    legend: null,
    text: `${sizeX.toFixed(1)} × ${sizeY.toFixed(1)} m at ${(costmap.resolution * 100).toFixed(0)} cm, in ${pose.frame}`,
    costmap,
    cells: costmap.cells,
    pose,
  };
}

// ── The course map ───────────────────────────────────────────────────
// What the rover was given about the place it drives in (EgoSemanticMap,
// cc/ego.py describes the JSON): outlines in the map's own fixed frame, each
// of one kind. The rover resends the same map every few seconds; its id is a
// checksum of the content, and each motion state names the id of the map the
// rover holds, so a map the rover no longer holds is never drawn.
//
// The outlines are written once per map as SVG paths in the map's metres and
// placed through one matrix per motion state, like the costmap's cells.
// Widths are therefore in metres too: painted lines keep their true width,
// with a floor in pixels so they stay visible when zoomed out.

// Below this scale (pixels per metre) the course's names are left out: at the
// 8 m zoom of a laptop plot they still fit, at 16 m they would only pile up.
export const COURSE_LABEL_MIN_SCALE = 25;
// The thinnest a painted line and a stop line are drawn on screen.
export const PAINT_MIN_PX = 1.5;
export const STOP_LINE_MIN_PX = 3;
// A marker's plate: a thick segment at least this long on screen.
export const MARKER_WIDTH_PX = 4;
export const MARKER_MIN_LENGTH_PX = 9;
// A named place: a dot and a tick along its heading.
export const PLACE_DOT_PX = 3.5;
export const PLACE_TICK_PX = 13;

// The kinds the page knows, bottom to top as drawn; any other kind is drawn
// as a thin neutral line above them.
export const COURSE_KINDS = [
  'floor', 'bay', 'obstacle', 'junction_path', 'lane_centre', 'line', 'stop_line', 'marker', 'place',
];

const KIND_ORDER = Object.fromEntries(COURSE_KINDS.map((kind, index) => [kind, index]));
const AREA_KINDS = new Set(['floor', 'bay', 'obstacle']);
const PAINT_KINDS = new Set(['line', 'stop_line']);

// The map from /ws/ego_semantic_map, or null for anything else (the server
// answers {} before the rover sent one).
export function semanticMapOf(message) {
  if (!message || !Number.isInteger(message.id) || message.id <= 0 || !Array.isArray(message.shapes)) return null;
  return message;
}

const isPoint = (point) => Array.isArray(point) && isNum(point[0]) && isNum(point[1]);
const fmt = (value) => String(Math.round(value * 1000) / 1000);

// Whether an outline is closed (an area): its last point repeats its first.
export function isClosed(points) {
  if (!Array.isArray(points) || points.length < 4) return false;
  const first = points[0];
  const end = points[points.length - 1];
  return first[0] === end[0] && first[1] === end[1];
}

// SVG path data for an outline in the map's metres: a closed one ends with Z
// instead of repeating its first point.
export function outlinePath(points, closed = isClosed(points)) {
  const used = closed ? points.slice(0, -1) : points;
  const parts = used.map(([x, y], index) => `${index ? 'L' : 'M'}${fmt(x)} ${fmt(y)}`);
  return closed ? `${parts.join('')}Z` : parts.join('');
}

function boundsOf(points) {
  let minX = Infinity; let minY = Infinity; let maxX = -Infinity; let maxY = -Infinity;
  for (const [x, y] of points) {
    minX = Math.min(minX, x); maxX = Math.max(maxX, x);
    minY = Math.min(minY, y); maxY = Math.max(maxY, y);
  }
  return { minX, minY, maxX, maxY };
}

// The middle of an outline: the mean of its corners (without the repeated
// one), enough to hang a name on a bay or a pillar.
function middleOf(points, closed) {
  const used = closed ? points.slice(0, -1) : points;
  const sum = used.reduce((acc, [x, y]) => [acc[0] + x, acc[1] + y], [0, 0]);
  return { x: sum[0] / used.length, y: sum[1] / used.length };
}

// Everything about a map that does not depend on where the rover is: its
// outlines in drawing order, as paths, with their middles; how many of each
// kind; its extent; and the point a held course view centres on (the middle
// of the floor, else of everything). Done once per map.
export function prepareCourse(map) {
  if (!semanticMapOf(map)) return null;
  const shapes = [];
  map.shapes.forEach((shape, index) => {
    const points = Array.isArray(shape?.points) ? shape.points.filter(isPoint) : [];
    if (points.length < 2 || points.length !== shape.points.length) return;
    const kind = typeof shape.kind === 'string' ? shape.kind : '';
    const closed = isClosed(points);
    shapes.push({
      key: `${index}`,
      kind,
      known: kind in KIND_ORDER,
      label: typeof shape.label === 'string' ? shape.label : '',
      colour: /^#[0-9a-fA-F]{6}$/.test(shape.colour) ? shape.colour : null,
      width: isNum(shape.width) && shape.width > 0 ? shape.width : 0,
      points,
      closed,
      d: outlinePath(points, closed),
      middle: middleOf(points, closed),
      order: kind in KIND_ORDER ? KIND_ORDER[kind] : COURSE_KINDS.length,
    });
  });
  // Bottom to top; the map's own order within a kind.
  shapes.sort((a, b) => a.order - b.order);
  const counts = {};
  for (const shape of shapes) counts[shape.kind] = (counts[shape.kind] || 0) + 1;
  const all = shapes.flatMap((shape) => shape.points);
  const floors = shapes.filter((shape) => shape.kind === 'floor').flatMap((shape) => shape.points);
  const extent = all.length ? boundsOf(all) : null;
  const held = floors.length ? boundsOf(floors) : extent;
  return {
    id: map.id,
    frame: map.frameId || '',
    shapes,
    counts,
    extent,
    centre: held ? { x: (held.minX + held.maxX) / 2, y: (held.minY + held.maxY) / 2 } : { x: 0, y: 0 },
    name: shapes.find((shape) => shape.kind === 'floor' && shape.label)?.label || '',
  };
}

// The course map in words for the readouts: its name and what it holds.
export function courseSummary(prepared) {
  if (!prepared) return '';
  const count = (...kinds) => kinds.reduce((sum, kind) => sum + (prepared.counts[kind] || 0), 0);
  const parts = [];
  const add = (n, one, many) => { if (n) parts.push(`${n} ${n === 1 ? one : many}`); };
  add(count('line', 'stop_line'), 'painted line', 'painted lines');
  add(count('lane_centre'), 'lane', 'lanes');
  add(count('bay'), 'parking bay', 'parking bays');
  add(count('marker'), 'marker', 'markers');
  add(count('place'), 'named place', 'named places');
  const what = parts.length ? parts.join(', ') : 'nothing to draw';
  return prepared.name ? `${prepared.name}: ${what}` : what;
}

// The card's course map layer from the motion state and the prepared map
// (prepareCourse; null before one arrived): whether the rover holds a map
// (offered: then the switch and the course view are offered), whether the
// page holds the same map (ready), and whether the rover is placed on it.
export function courseLayer(ego, prepared) {
  const pose = ego?.semanticMapPose || {};
  const frame = courseFrameOf(ego);
  const off = (status, legend, text, extra = {}) => ({
    status, offered: !!frame, ready: false, placed: false, legend, text, frame, ...extra,
  });
  if (!frame) return off('none', null, 'none: the rover holds no course map');
  if (!prepared || prepared.id !== pose.id) {
    return off('waiting', 'waiting', 'waiting for the course map from the rover');
  }
  if (prepared.frame !== frame) {
    return off('not_placed', 'not shown', `not shown: the map is in ${prepared.frame || 'an unnamed frame'}, the rover is placed in ${frame}`);
  }
  const summary = courseSummary(prepared);
  if (!pose.valid) {
    return {
      status: 'not_placed', offered: true, ready: true, placed: false, legend: 'position not known yet',
      text: `${summary} · position on it not known yet`, frame, prepared, pose: null,
    };
  }
  return {
    status: 'ok', offered: true, ready: true, placed: true, legend: null,
    text: summary, frame, prepared, pose: { frame, x: pose.x, y: pose.y, yaw: pose.yaw },
  };
}

// The pose the map is drawn with in this view (base_link in the map's frame),
// or null when it is not drawn: it needs the rover's position on the course,
// except in the course view, which shows the map in its own frame without it.
export function coursePoseFor(layer, resolved) {
  if (!layer?.ready) return null;
  if (layer.placed) return layer.pose;
  if (resolved?.mode === 'course' && resolved.roverPlaced === false && resolved.frame === layer.frame) {
    return resolved.pose;
  }
  return null;
}

// Screen <- the frame `pose` (base_link's pose in it) is given in, as an SVG
// matrix(a b c d e f): a point in that frame -> base_link -> screen. The
// costmap's matrix is the same with the costmap's origin and cell size.
export function frameMatrix(pose, transform) {
  const origin = frameToBase(pose, 0, 0);
  const theta = transform.rotation - pose.yaw;
  const k = transform.scale;
  const [e, f] = transform.toScreen(origin.x, origin.y);
  return [k * Math.cos(theta), -k * Math.sin(theta), -k * Math.sin(theta), -k * Math.cos(theta), e, f];
}

// How one outline is drawn at `scale` pixels per metre. Widths and dashes
// are in the map's metres (the matrix scales them); colour is the paint's for
// painted lines, the page's own (by class) for the rest.
//   className  the class (styles.css) that sets the look
//   stroke     the paint colour, or null for the class's colour
//   width      stroke width in metres; dash: stroke-dasharray in metres or null
//   fill       whether the outline is filled (a closed area)
//   casing     painted lines get a thin dark edge so white paint shows on a light floor
export function courseStyle(shape, scale) {
  const px = 1 / scale;
  const style = (className, width, extra = {}) => ({
    className, stroke: null, width, dash: null, fill: false, casing: false, ...extra,
  });
  switch (shape.kind) {
    case 'line':
      return style('ego-course-paint', Math.max(shape.width || 0, PAINT_MIN_PX * px), {
        stroke: shape.colour, casing: true,
      });
    case 'stop_line':
      return style('ego-course-paint ego-course-stop', Math.max(shape.width || 0, STOP_LINE_MIN_PX * px), {
        stroke: shape.colour, casing: true,
      });
    case 'lane_centre':
      return style('ego-course-lane', 1.6 * px, { dash: `${fmtPx(0.1 * px)} ${fmtPx(5 * px)}` });
    case 'junction_path':
      return style('ego-course-junction', 1.4 * px, { dash: `${fmtPx(0.1 * px)} ${fmtPx(5 * px)}` });
    case 'bay':
      return style('ego-course-bay', 1 * px, { fill: shape.closed, dash: `${fmtPx(4 * px)} ${fmtPx(3 * px)}` });
    case 'floor':
      return style('ego-course-floor', 1.5 * px, { fill: shape.closed });
    case 'obstacle':
      return style('ego-course-obstacle', 1 * px, { fill: shape.closed });
    case 'marker':
      return style('ego-course-marker', MARKER_WIDTH_PX * px);
    case 'place':
      return style('ego-course-place', 1.6 * px);
    default:
      return style('ego-course-other', 1 * px);
  }
}

// Short decimals for dash lengths in metres (a pixel at 16 m is 17 mm).
function fmtPx(value) {
  return value.toPrecision(3);
}

// A marker's plate as drawn: its two edges, pushed apart to at least
// MARKER_MIN_LENGTH_PX on screen.
function markerSegment(shape, scale) {
  const [[x0, y0], [x1, y1]] = [shape.points[0], shape.points[shape.points.length - 1]];
  const length = Math.hypot(x1 - x0, y1 - y0);
  const wanted = MARKER_MIN_LENGTH_PX / scale;
  if (length >= wanted || length === 0) return `M${fmt(x0)} ${fmt(y0)}L${fmt(x1)} ${fmt(y1)}`;
  const grow = (wanted - length) / 2 / length;
  const dx = (x1 - x0) * grow;
  const dy = (y1 - y0) * grow;
  return `M${(x0 - dx).toFixed(4)} ${(y0 - dy).toFixed(4)}L${(x1 + dx).toFixed(4)} ${(y1 + dy).toFixed(4)}`;
}

// A place as drawn: a dot at its position and a tick along its heading (to
// its second point), at least PLACE_TICK_PX long on screen.
function placeTick(shape, scale) {
  const [x0, y0] = shape.points[0];
  const [x1, y1] = shape.points[1];
  const length = Math.hypot(x1 - x0, y1 - y0);
  const reach = Math.max(length, PLACE_TICK_PX / scale);
  const ux = length > 0 ? (x1 - x0) / length : 1;
  const uy = length > 0 ? (y1 - y0) / length : 0;
  return {
    circle: { cx: x0, cy: y0, r: PLACE_DOT_PX / scale },
    d: `M${fmt(x0)} ${fmt(y0)}L${(x0 + ux * reach).toFixed(4)} ${(y0 + uy * reach).toFixed(4)}`,
  };
}

// Where a name goes on screen for an outline: beside a marker or a place,
// in the middle of a bay or a pillar, inside the floor's corner that is
// highest on the left; null when there is no name or it is off screen.
// Each is a candidate for placeLabels, after the rover's own labels.
function courseLabelFor(shape, toScreen, width, height) {
  if (!shape.label) return null;
  const inView = (sx, sy) => sx >= 0 && sx <= width && sy >= 0 && sy <= height;
  const base = { className: 'ego-label ego-course-label', key: `course-${shape.key}` };
  if (shape.kind === 'floor') {
    const corners = shape.points.map(([x, y]) => toScreen(x, y)).filter(([sx, sy]) => inView(sx, sy));
    if (!corners.length) return null;
    const [sx, sy] = corners.reduce((best, p) => (p[0] + p[1] < best[0] + best[1] ? p : best));
    return { ...base, text: shape.label, x: sx + 8, y: sy + 12, anchor: 'start', priority: 5 };
  }
  if (shape.kind === 'marker' || shape.kind === 'place') {
    const [x, y] = shape.kind === 'place' ? shape.points[0] : [shape.middle.x, shape.middle.y];
    const [sx, sy] = toScreen(x, y);
    if (!inView(sx, sy)) return null;
    const text = shape.kind === 'marker' ? `marker ${shape.label}` : shape.label;
    return { ...base, text, x: sx + 8, y: sy - 8, anchor: 'start', priority: shape.kind === 'place' ? 1 : 2 };
  }
  const [sx, sy] = toScreen(shape.middle.x, shape.middle.y);
  if (!inView(sx, sy)) return null;
  return { ...base, text: shape.label, x: sx, y: sy, anchor: 'middle', priority: shape.kind === 'bay' ? 3 : 4 };
}

// What the plot draws for the course map with the rover at `pose` in its
// frame (coursePoseFor): the matrix, the outlines in drawing order with their
// look (each painted line preceded by its casing), and the name labels when
// zoomed in enough (in order: places, markers, bays, pillars, the floor).
export function courseDrawing(prepared, pose, transform) {
  if (!prepared || !pose) return null;
  const { scale, width, height } = transform;
  const matrix = frameMatrix(pose, transform);
  const items = [];
  for (const shape of prepared.shapes) {
    const style = courseStyle(shape, scale);
    if (shape.kind === 'marker') {
      items.push({ key: shape.key, ...style, d: markerSegment(shape, scale) });
    } else if (shape.kind === 'place') {
      const tick = placeTick(shape, scale);
      items.push({ key: shape.key, ...style, d: tick.d, circle: tick.circle });
    } else {
      if (style.casing) {
        items.push({
          key: `${shape.key}c`, className: 'ego-course-casing', stroke: null, width: style.width + 2 / scale,
          dash: null, fill: false, casing: false, d: shape.d,
        });
      }
      items.push({ key: shape.key, ...style, d: shape.d });
    }
  }
  const labels = [];
  if (scale >= COURSE_LABEL_MIN_SCALE) {
    const [a, b, c, d, e, f] = matrix;
    const toScreen = (x, y) => [a * x + c * y + e, b * x + d * y + f];
    for (const shape of prepared.shapes) {
      const label = courseLabelFor(shape, toScreen, width, height);
      if (label) labels.push(label);
    }
    labels.sort((p, q) => p.priority - q.priority);
  }
  return { matrix, items, labels };
}

// ── Goals from the plot ──────────────────────────────────────────────
// Like RViz's Nav2 Goal tool: a click on the plot places a goal, a drag sets
// its heading. The goal is fixed in the world the moment it is placed: it is
// kept in "map" (or in the costmap's frame, "odom", while SLAM gives no map
// position), computed from the rover's pose in that frame in the motion state
// shown, and projected back into base_link for drawing as the rover moves.

const wrapAngle = (a) => Math.atan2(Math.sin(a), Math.cos(a));

// The rover's pose in a fixed frame: `preferred` when the rover is placed in
// it now, else map when SLAM gives it, else the odometry's frame; null when
// none is known.
export function fixedFrameOf(ego, preferred = null) {
  if (preferred) {
    const pose = poseIn(ego, preferred);
    if (pose) return pose;
  }
  if (ego?.map?.valid) return { frame: 'map', x: ego.map.x, y: ego.map.y, yaw: ego.map.yaw };
  for (const pose of [ego?.odomPose, ego?.costmapPose]) {
    if (pose?.valid && pose.frame) return { frame: pose.frame, x: pose.x, y: pose.y, yaw: pose.yaw };
  }
  return null;
}

// The rover's pose in `frame` from the motion state; null when not known now.
// The odometry frame is known from the odom pose, or (rover software before
// it) from the costmap pose; the course map's frame from the course pose.
export function poseIn(ego, frame) {
  if (frame === 'map' && ego?.map?.valid) return { frame, x: ego.map.x, y: ego.map.y, yaw: ego.map.yaw };
  for (const pose of [ego?.odomPose, ego?.costmapPose, ego?.semanticMapPose]) {
    if (pose?.valid && pose.frame && pose.frame === frame) return { frame, x: pose.x, y: pose.y, yaw: pose.yaw };
  }
  return null;
}

// A pose in base_link -> the frame the rover's `pose` is given in.
export function baseToFrame(pose, x, y, yaw = 0) {
  const c = Math.cos(pose.yaw);
  const s = Math.sin(pose.yaw);
  return { x: pose.x + c * x - s * y, y: pose.y + s * x + c * y, yaw: wrapAngle(pose.yaw + yaw) };
}

// A pose in the frame the rover's `pose` is given in -> base_link.
export function frameToBase(pose, x, y, yaw = 0) {
  const c = Math.cos(pose.yaw);
  const s = Math.sin(pose.yaw);
  const dx = x - pose.x;
  const dy = y - pose.y;
  return { x: c * dx + s * dy, y: -s * dx + c * dy, yaw: wrapAngle(yaw - pose.yaw) };
}

// Where the pointer went down, fixed in the world (in `preferredFrame`, the
// frame of a fixed view, when the rover is placed in it); null when the
// rover's position in a fixed frame is unknown.
export function goalAnchor(sx, sy, transform, ego, preferredFrame = null) {
  const pose = fixedFrameOf(ego, preferredFrame);
  if (!pose) return null;
  const [bx, by] = transform.toBase(sx, sy);
  const p = baseToFrame(pose, bx, by);
  return { frame: pose.frame, x: p.x, y: p.y };
}

// The pending goal: the anchor with its heading. Dragged at least minDragPx,
// the heading follows the drag; a plain click makes the goal face away from
// the rover, so the rover arrives driving forward. null when the rover's
// position in the anchor's frame is unknown now.
export function goalWithHeading(anchor, down, current, transform, ego, minDragPx = 8) {
  const pose = anchor ? poseIn(ego, anchor.frame) : null;
  if (!pose) return null;
  const dx = current.sx - down.sx;
  const dy = current.sy - down.sy;
  const dragged = Math.hypot(dx, dy) >= minDragPx;
  let yaw;
  if (dragged) {
    // The drag's direction in base_link (whatever way the view is turned),
    // then in the anchor's frame.
    const [x0, y0] = transform.toBase(down.sx, down.sy);
    const [x1, y1] = transform.toBase(current.sx, current.sy);
    yaw = wrapAngle(Math.atan2(y1 - y0, x1 - x0) + pose.yaw);
  } else {
    yaw = Math.atan2(anchor.y - pose.y, anchor.x - pose.x);
  }
  return { frame: anchor.frame, x: anchor.x, y: anchor.y, yaw, dragged };
}

// The pending goal as drawn and described, in base_link for the current
// motion state: the marker stays put in the world while the rover moves.
export function pendingGoalView(goal, ego, transform) {
  if (!goal) return null;
  const pose = poseIn(ego, goal.frame);
  if (!pose) {
    return { placed: false, frame: goal.frame, text: `the rover's position in ${goal.frame} is unknown now` };
  }
  const b = frameToBase(pose, goal.x, goal.y, goal.yaw);
  const [sx, sy] = transform.toScreen(b.x, b.y);
  const inside = sx >= 0 && sx <= transform.width && sy >= 0 && sy <= transform.height;
  const headingDeg = deg(b.yaw);
  const heading = Math.abs(headingDeg) < 0.5
    ? 'facing straight ahead'
    : `facing ${Math.abs(headingDeg).toFixed(0)}° ${sideOf(headingDeg)} of now`;
  return {
    placed: true,
    frame: goal.frame,
    x: b.x,
    y: b.y,
    yaw: b.yaw,
    sx,
    sy,
    inside,
    text: `${describePoint(b.x, b.y)} · ${heading} · in ${goal.frame}`,
  };
}

// The nav_goal command for a pending goal. The command schema names the
// metres latitude and longitude (cc/cmd_gateway.py).
export function goalCommandParams(goal) {
  return {
    latitude: Math.round(goal.x * 1000) / 1000,
    longitude: Math.round(goal.y * 1000) / 1000,
    altitude: 0,
    yaw_deg: Math.round(deg(goal.yaw) * 10) / 10,
    frame_id: goal.frame,
  };
}

// ── Views ────────────────────────────────────────────────────────────

export function savedView(text) {
  return EGO_VIEWS.includes(text) ? text : DEFAULT_VIEW;
}

// The course map's frame the rover reports (EgoState semantic_map_*), when
// it holds a course map: frame "" or id 0 means it holds none, as does every
// rover software before the course map.
export function courseFrameOf(ego) {
  const pose = ego?.semanticMapPose;
  return pose?.frame && pose.id ? pose.frame : null;
}

// The views, in order, and whether each can be drawn now: a fixed frame is
// offered while the rover reports its pose in it (odom from the odometry,
// map from SLAM). The course view is offered while the rover holds a course
// map, also before it is placed on it (the map is then drawn without the
// rover); a course map in the map or odom frame needs no view of its own.
export function viewOptions(ego) {
  const odomFrame = ego?.odomPose?.frame || ego?.costmapPose?.frame || 'odom';
  const option = (mode, frame, label, available, title) => ({ mode, frame, label, available, title });
  const options = [
    option('rover', ego?.baseFrame || 'base_link', 'Rover', true,
      'base_link: forward is up, the world turns under the rover'),
    option('odom', odomFrame, odomFrame, !!poseIn(ego, odomFrame),
      poseIn(ego, odomFrame)
        ? `${odomFrame}: its axes stay put, the view follows the rover`
        : `The rover has no position in ${odomFrame} now (no ${odomFrame} to base_link transform)`),
    option('map', 'map', 'map', !!ego?.map?.valid,
      ego?.map?.valid
        ? 'map: its axes stay put, the view follows the rover; SLAM corrections move everything at once'
        : 'The rover has no map position now (SLAM gives no map to base_link transform)'),
  ];
  const course = courseFrameOf(ego);
  if (course && course !== 'map' && course !== odomFrame) {
    options.push(option('course', course, course, true,
      poseIn(ego, course)
        ? `${course}: the course map stays put, the view follows the rover`
        : `${course}: the course map; the rover's position on it is not known yet, so the rover is not drawn`));
  }
  return options;
}

// The view drawn for the chosen mode: the rover's pose in its frame (null in
// the rover view) and the rotation that keeps the frame's axes put. A frame
// the rover is not placed in falls back, course -> map -> odom -> rover, and
// says so. The course view is the exception: while the rover's position on
// the course is unknown it is still drawn, in the course's own frame (pose =
// the frame's origin, roverPlaced false), and only what is given in that
// frame is drawn.
export function resolveView(mode, ego) {
  const options = viewOptions(ego);
  const wanted = savedView(mode);
  const order = ['course', 'map', 'odom', 'rover'];
  let chosen = wanted;
  while (!options.find((option) => option.mode === chosen)?.available) {
    chosen = order[order.indexOf(chosen) + 1];
  }
  const option = options.find((item) => item.mode === chosen);
  let pose = chosen === 'rover' ? null : poseIn(ego, option.frame);
  const roverPlaced = chosen !== 'course' || !!pose;
  if (!roverPlaced) pose = { frame: option.frame, x: 0, y: 0, yaw: 0 };
  return {
    mode: chosen,
    frame: option.frame,
    pose,
    roverPlaced,
    rotation: pose ? pose.yaw : ROVER_VIEW_ROTATION,
    fallbackFrom: chosen === wanted ? null : wanted,
    options,
  };
}

// The note under the plot when the chosen view cannot be drawn; null when it is.
export function fallbackNote(resolved) {
  if (!resolved?.fallbackFrom) return null;
  const instead = resolved.mode === 'rover' ? 'the rover view' : resolved.frame;
  const option = resolved.options.find((item) => item.mode === resolved.fallbackFrom);
  if (!option) {
    // Only the course view is left out of the options: no course map now.
    return `The course view is not offered: the rover holds no course map now. Showing ${instead} instead.`;
  }
  const why = option.title.charAt(0).toLowerCase() + option.title.slice(1);
  return `The ${option.label} view cannot be drawn: ${why}. Showing ${instead} instead.`;
}

// Whether a fixed view follows the rover (the default) or is held at its
// frame's origin, from the saved setting.
export function savedFollow(text) {
  return text !== 'off';
}

// The view's anchor (makeTransform): following, the rover sits at
// ORIGIN_FRACTION of the height, in every view; held, a fixed view keeps its
// frame's origin (or `holdAt`, a point in that frame: the middle of the
// course in the course view) in the middle of the plot and the rover moves
// through it. The course view without the rover's position is always held.
export function viewAnchor(resolved, follow, width, height, holdAt = null) {
  const following = follow && resolved?.roverPlaced !== false;
  if (following || !resolved?.pose) return { x: 0, y: 0, sx: width / 2, sy: height * ORIGIN_FRACTION };
  const at = holdAt && isNum(holdAt.x) && isNum(holdAt.y) ? holdAt : { x: 0, y: 0 };
  const point = frameToBase(resolved.pose, at.x, at.y);
  return { x: point.x, y: point.y, sx: width / 2, sy: height / 2 };
}

// The axes drawn in the corner: base_link's (x forward, y left) in the rover
// view, the fixed frame's (x right, y up) otherwise. Screen angles.
export function axesKey(transform, resolved) {
  if (resolved.mode === 'rover') {
    return { label: resolved.frame, xAngle: transform.angle(0), yAngle: transform.angle(Math.PI / 2) };
  }
  return { label: resolved.frame, xAngle: 0, yAngle: -Math.PI / 2 };
}

// ── The driven trail ─────────────────────────────────────────────────
// Where the rear axle has been: the rover's recent positions, kept in the
// odometry frame because it is continuous (the map frame jumps when SLAM
// corrects), and drawn in base_link like everything else.

export const TRAIL_MAX_AGE_MS = 60000;
export const TRAIL_MIN_STEP_M = 0.05;
export const TRAIL_MAX_POINTS = 600;
// A larger step between two motion states is a new odometry (the rover
// software restarted): the trail starts over.
export const TRAIL_RESTART_JUMP_M = 2;

// The trail after this motion state at `nowMs`: the same array when nothing
// changed, so the page need not redraw.
export function appendTrail(trail, ego, nowMs) {
  const points = trail || [];
  const kept = points.filter((point) => nowMs - point.t <= TRAIL_MAX_AGE_MS);
  const unchanged = kept.length === points.length ? points : kept;
  const pose = ego?.odomPose;
  if (!pose?.valid || !isNum(pose.x) || !isNum(pose.y)) return unchanged;
  const point = { x: pose.x, y: pose.y, t: nowMs, frame: pose.frame };
  const last = kept[kept.length - 1];
  if (last) {
    const step = Math.hypot(point.x - last.x, point.y - last.y);
    if (last.frame !== point.frame || step > TRAIL_RESTART_JUMP_M) return [point];
    if (step < TRAIL_MIN_STEP_M) return unchanged;
  }
  const grown = [...kept, point];
  return grown.length > TRAIL_MAX_POINTS ? grown.slice(grown.length - TRAIL_MAX_POINTS) : grown;
}

// The trail in base_link for the motion state shown; null without an odom
// pose or below two points.
export function trailInBase(trail, ego) {
  const pose = ego?.odomPose;
  if (!pose?.valid || !trail || trail.length < 2) return null;
  const x = [];
  const y = [];
  for (const point of trail) {
    if (point.frame !== pose.frame) continue;
    const b = frameToBase(pose, point.x, point.y);
    x.push(b.x);
    y.push(b.y);
  }
  return x.length >= 2 ? { x, y } : null;
}

// ── The card ─────────────────────────────────────────────────────────

const PLAN_STATUS_TEXT = {
  global: {
    none: 'no plan',
    no_transform: 'not shown: no map position',
  },
  local: {
    none: 'no trajectory',
    no_transform: 'not shown: no odom transform',
  },
};

function planView(path, which) {
  const status = path?.status || 'none';
  const xs = path?.x || [];
  const ys = path?.y || [];
  const shown = status === 'ok' && Math.min(xs.length, ys.length) >= 2;
  const lengthM = shown ? pathLength(xs, ys) : 0;
  // A plan of one point: the rover is at its end.
  const text = status === 'ok' ? `${lengthM.toFixed(2)} m` : PLAN_STATUS_TEXT[which][status] || status;
  return {
    status,
    shown,
    x: shown ? xs : [],
    y: shown ? ys : [],
    lengthM,
    text,
    age: path && path.ageMs >= 0 ? ageText(path.ageMs) : null,
    frameId: path?.frameId || '',
  };
}

// The note while the rover holds a course map but does not know where on it
// it is: the same words on the plot of the course view.
export const COURSE_NOT_PLACED = 'Position on the course not known yet';

// The card's content for one EgoState (null before any arrived), the page's
// view of the link to it ({ live, everLive, ageS }), the decoded costmap
// message and the prepared course map (prepareCourse; both null before any
// arrived).
export function buildEgoView({ ego, link, costmap = null, course = null }) {
  const hasData = !!ego && isNum(ego.seq);
  if (!hasData) {
    return {
      hasData: false,
      tag: 'NO DATA',
      tagTone: 'idle',
      stale: false,
      notes: [{
        tone: 'idle',
        text: 'Waiting for motion data from the rover. Rover software without the ego view sends none.',
      }],
    };
  }

  const geometry = ego.geometry || null;
  const wheelbase = geometry?.wheelbaseM > 0 ? geometry.wheelbaseM : null;
  const maxSteer = geometry?.maxSteerRad > 0 ? geometry.maxSteerRad : null;
  const cmd = ego.cmd || {};
  const odom = ego.odom || {};

  const cmdSteer = cmd.valid ? kinematicSteer(cmd.vx, cmd.wz, wheelbase, maxSteer) : null;
  const odomSteer = odom.valid && Math.abs(odom.vx) >= MOVING_SPEED_MPS
    ? kinematicSteer(odom.vx, odom.wz, wheelbase, maxSteer) : null;

  const command = {
    valid: !!cmd.valid,
    arc: cmd.valid ? predictArc({ vx: cmd.vx, wz: cmd.wz }) : predictArc({}),
    steer: cmdSteer,
    speed: cmd.valid ? speedText(cmd.vx) : '–',
    rate: cmd.valid ? rateText(cmd.wz) : '–',
    radius: cmd.valid ? radiusText(cmd.vx, cmd.wz) : '–',
    steering: steerText(cmdSteer),
    sideways: '–',
    age: ageText(cmd.ageMs),
    topic: cmd.topic || '',
    standing: !cmd.valid || Math.abs(cmd.vx) < MOVING_SPEED_MPS,
  };
  const measured = {
    valid: !!odom.valid,
    arc: odom.valid ? predictArc({ vx: odom.vx, vy: odom.vy, wz: odom.wz }) : predictArc({}),
    steer: odomSteer,
    speed: odom.valid ? speedText(odom.vx) : '–',
    rate: odom.valid ? rateText(odom.wz) : '–',
    radius: odom.valid ? radiusText(odom.vx, odom.wz) : '–',
    steering: odom.valid ? steerText(odomSteer) : '–',
    sideways: odom.valid ? `${num(odom.vy, 2)} m/s` : '–',
    age: ageText(odom.ageMs),
    topic: odom.topic || '',
    standing: !odom.valid || Math.hypot(odom.vx, odom.vy) < MOVING_SPEED_MPS,
  };

  const globalPlan = planView(ego.globalPlan, 'global');
  const localPlan = planView(ego.localPlan, 'local');
  const goal = ego.goal?.valid ? {
    valid: true,
    x: ego.goal.x,
    y: ego.goal.y,
    yaw: ego.goal.yaw,
    distanceM: Math.hypot(ego.goal.x, ego.goal.y),
    text: `${Math.hypot(ego.goal.x, ego.goal.y).toFixed(2)} m, ${bearingText(ego.goal.x, ego.goal.y)}`,
  } : { valid: false, text: '–' };

  const map = ego.map?.valid
    ? `x ${num(ego.map.x, 2)}  y ${num(ego.map.y, 2)}  ${deg(ego.map.yaw).toFixed(0)}°`
    : 'unknown';
  const odomPose = ego.odomPose;
  const odomPosition = odomPose?.valid
    ? `x ${num(odomPose.x, 2)}  y ${num(odomPose.y, 2)}  ${deg(odomPose.yaw).toFixed(0)}°`
    : 'unknown';

  const notes = [];
  if (!cmd.valid) {
    notes.push({
      tone: 'idle',
      text: cmd.ageMs >= 0
        ? `No command now: the last one on ${cmd.topic || '/cmd_vel'} was ${ageText(cmd.ageMs)}.`
        : `No command received on ${cmd.topic || '/cmd_vel'} yet.`,
    });
  }
  if (!odom.valid) {
    notes.push({
      tone: 'warn',
      text: odom.ageMs >= 0
        ? `Measured velocity is old: the last odometry on ${odom.topic} was ${ageText(odom.ageMs)}.`
        : `No odometry received on ${odom.topic || 'the odometry topic'}: no measured velocity.`,
    });
  }
  if (globalPlan.status === 'no_transform') {
    notes.push({ tone: 'warn', text: 'The global plan is not drawn: the rover has no map position (map to base_link).' });
  }
  if (localPlan.status === 'no_transform') {
    notes.push({ tone: 'warn', text: `The local trajectory is not drawn: no transform from ${localPlan.frameId || 'its frame'} to base_link.` });
  }
  if (!geometry) {
    notes.push({ tone: 'idle', text: 'No rover outline: the rover sent no URDF (/robot_description). base_link is marked instead.' });
  }
  const costmapView = costmapLayer(ego, costmap);
  if (costmapView.status === 'not_placed') {
    notes.push({ tone: 'idle', text: `The costmap is ${costmapView.text}.` });
  }
  const courseView = courseLayer(ego, course);
  if (courseView.status === 'not_placed' && courseView.ready) {
    notes.push({
      tone: 'idle',
      topic: 'course',
      text: `${COURSE_NOT_PLACED}: the rover finds it once it has seen enough of the course's markers. `
        + `Until then the course map is drawn only in the ${courseView.frame} view, without the rover.`,
    });
  }
  const coursePose = ego.semanticMapPose;
  const coursePosition = courseView.offered
    ? (coursePose?.valid
      ? `x ${num(coursePose.x, 2)}  y ${num(coursePose.y, 2)}  ${deg(coursePose.yaw).toFixed(0)}°`
      : 'not known yet')
    : null;

  // Until a new message arrives the state shown may be old (the server replays
  // the last one it has): the card marks it as last known, like the others.
  const live = !!link?.live;
  return {
    hasData: true,
    tag: 'LIVE',
    tagTone: 'ok',
    stale: !live,
    baseFrame: ego.baseFrame || 'base_link',
    geometry,
    command,
    measured,
    globalPlan,
    localPlan,
    goal,
    map,
    odomPosition,
    odomFrame: odomPose?.frame || 'odom',
    costmap: costmapView,
    // The course map layer, and the rover's position on the course in words
    // (null while the rover holds no course map).
    course: courseView,
    coursePosition,
    // The front wheels: as commanded while there is a command, else straight.
    wheelSteerRad: cmdSteer ? cmdSteer.rad : 0,
    notes,
  };
}

function bearingText(x, y) {
  const bearing = deg(Math.atan2(y, x));
  if (Math.abs(bearing) < 0.5) return 'straight ahead';
  if (Math.abs(bearing) > 179.5) return 'straight behind';
  const ahead = Math.abs(bearing) <= 90 ? 'ahead' : 'behind';
  return `${Math.abs(bearing).toFixed(0)}° ${sideOf(bearing)} (${ahead})`;
}

// The zoom steps either side of `rangeM`.
export function zoomIn(rangeM) {
  const index = EGO_RANGES_M.indexOf(rangeM);
  return index > 0 ? EGO_RANGES_M[index - 1] : EGO_RANGES_M[0];
}

export function zoomOut(rangeM) {
  const index = EGO_RANGES_M.indexOf(rangeM);
  if (index < 0) return DEFAULT_RANGE_M;
  return EGO_RANGES_M[Math.min(EGO_RANGES_M.length - 1, index + 1)];
}

export function savedRange(text) {
  const value = Number(text);
  return EGO_RANGES_M.includes(value) ? value : DEFAULT_RANGE_M;
}
