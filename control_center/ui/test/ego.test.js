// Tests of the Ego view card logic (src/ego.js). Run from ui/: node --test
//
// The motion states come from control_center/tests/ego_samples.py, stored as
// the JSON the page really receives on /ws/ego (cc/ego.py), so the backend and
// the page are tested against the same messages.

import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  DEFAULT_RANGE_M, EGO_RANGES_M, PREDICT_HORIZON_S, arrowPoints, buildEgoView, describePoint,
  frameOriginLabel, frameOriginMarker, goalLabel, goalMarker, kinematicSteer, lastHeading, makeTransform,
  nearestPoint, pathLength, placeInView, roverMarker, roverMarkerLabel, savedFollow, viewAnchor,
  placeLabels, predictArc, rangeRings, ringStepM, roverShapes, savedRange, screenAngle, svgPoints,
  tipLabel, zoomIn, zoomOut,
} from '../src/ego.js';

const samples = JSON.parse(
  readFileSync(new URL('../../tests/fixtures/ego_samples.json', import.meta.url), 'utf8'),
);

const LIVE = { live: true, everLive: true, ageS: 0 };
const LOST = { live: false, everLive: true, ageS: 12 };
const NEVER = { live: false, everLive: false, ageS: null };

const ego = (name) => structuredClone(samples[name]);
const view = (name, link = LIVE) => buildEgoView({ ego: ego(name), link });
const close = (actual, expected, tolerance = 1e-6, what = '') => {
  assert.ok(Math.abs(actual - expected) <= tolerance, `${what} ${actual} is not ${expected} (±${tolerance})`);
};
const last = (list) => list[list.length - 1];
// The rover in the samples: URDF wheelbase 0.174 m, steering limit 0.6 rad.
const WHEELBASE = 0.174;
const MAX_STEER = 0.6;
// A plot as wide as the card's plot column on a laptop.
const plot = (rangeM = DEFAULT_RANGE_M) => makeTransform({ width: 600, height: 400, rangeM });

describe('the fixtures are the messages the backend sends', () => {
  test('every sample is there', () => {
    assert.deepEqual(Object.keys(samples).sort(),
      ['costmap_gone', 'course_not_placed', 'idle', 'just_started', 'navigating', 'no_map_position', 'no_urdf',
        'on_course', 'reversing']);
  });

  test('every sample makes a card without errors, live or not', () => {
    for (const name of Object.keys(samples)) {
      for (const link of [LIVE, LOST, NEVER]) {
        const card = view(name, link);
        assert.equal(card.hasData, true, name);
        assert.ok(Array.isArray(card.notes), name);
      }
    }
  });
});

describe('what the card says', () => {
  test('before the rover sent anything: waiting, and why it may stay empty', () => {
    for (const message of [null, undefined, {}]) {
      const card = buildEgoView({ ego: message, link: NEVER });
      assert.equal(card.hasData, false);
      assert.equal(card.tag, 'NO DATA');
      assert.equal(card.stale, false);
      assert.match(card.notes[0].text, /Waiting for motion data/);
      assert.match(card.notes[0].text, /without the ego view sends none/);
    }
  });

  test('while new messages arrive it is live; otherwise its values are the last known', () => {
    assert.equal(view('navigating').stale, false);
    assert.equal(view('navigating').tag, 'LIVE');
    assert.equal(view('navigating', LOST).stale, true);
    // The state the server replays on connect may be old until a new one arrives.
    assert.equal(view('navigating', NEVER).stale, true);
  });

  test('navigating: command and measured side by side, in words', () => {
    const card = view('navigating');
    assert.equal(card.command.speed, '0.45 m/s forward');
    assert.equal(card.command.rate, '0.30 rad/s left');
    assert.equal(card.command.radius, '1.50 m left');
    // atan(0.174 * 0.3 / 0.45) = 6.6 degrees
    assert.equal(card.command.steering, '7° left');
    assert.equal(card.command.sideways, '–');
    assert.equal(card.command.age, '64 ms ago');
    assert.equal(card.measured.speed, '0.41 m/s forward');
    assert.equal(card.measured.rate, '0.26 rad/s left');
    assert.equal(card.measured.radius, '1.58 m left');
    assert.equal(card.measured.steering, '6° left');
    assert.equal(card.measured.sideways, '0.00 m/s');
    assert.equal(card.measured.age, '21 ms ago');
    assert.equal(card.command.topic, '/cmd_vel');
    assert.equal(card.measured.topic, '/t265/odom_base');
  });

  test('navigating: both plans drawn, their length and age, the goal in base_link', () => {
    const card = view('navigating');
    assert.equal(card.globalPlan.shown, true);
    assert.equal(card.globalPlan.text, '3.40 m');
    assert.equal(card.globalPlan.age, '380 ms ago');
    assert.equal(card.localPlan.shown, true);
    assert.equal(card.localPlan.text, '0.90 m');
    assert.equal(card.localPlan.age, '70 ms ago');
    assert.equal(card.localPlan.frameId, 'odom');
    // The end of a 3.4 m arc of radius 4 m: 3.30 m away, half the turn (24 degrees) to the left.
    assert.equal(card.goal.text, '3.30 m, 24° left (ahead)');
    assert.equal(card.map, 'x 1.25  y -0.40  30°');
    assert.deepEqual(card.notes, []);
  });

  test('the front wheels turn as commanded', () => {
    close(view('navigating').wheelSteerRad, Math.atan((WHEELBASE * 0.3) / 0.45), 1e-3);
    assert.equal(view('idle').wheelSteerRad, 0);
  });

  test('parked: no command now, standing, no plan', () => {
    const card = view('idle');
    assert.equal(card.command.valid, false);
    assert.equal(card.command.speed, '–');
    assert.equal(card.command.arc.x.length, 0);
    assert.equal(card.command.age, '12.0 s ago');
    assert.equal(card.measured.speed, '0.00 m/s');
    assert.equal(card.measured.radius, '–');
    assert.equal(card.measured.standing, true);
    assert.equal(card.measured.arc.x.length, 0);
    assert.equal(card.globalPlan.shown, false);
    assert.equal(card.globalPlan.text, 'no plan');
    assert.equal(card.globalPlan.age, '61.0 s ago');
    assert.equal(card.localPlan.text, 'no trajectory');
    assert.equal(card.goal.valid, false);
    assert.equal(card.goal.text, '–');
    assert.deepEqual(card.notes, [
      { tone: 'idle', text: 'No command now: the last one on /cmd_vel was 12.0 s ago.' },
    ]);
  });

  test('reversing: speed, turn and steering read as a driver would say them', () => {
    const card = view('reversing');
    assert.equal(card.command.speed, '-0.30 m/s reverse');
    assert.equal(card.command.rate, '0.20 rad/s left');
    // Turning counter-clockwise while backing up: the turn centre is on the right.
    assert.equal(card.command.radius, '1.50 m right');
    assert.equal(card.command.steering, '7° right');
    assert.ok(last(card.command.arc.x) < 0, 'the arc runs behind the rover');
    assert.ok(last(card.measured.arc.x) < 0);
  });

  test('a plan without a map position is not drawn, and the card says why', () => {
    const card = view('no_map_position');
    assert.equal(card.globalPlan.shown, false);
    assert.equal(card.globalPlan.text, 'not shown: no map position');
    assert.equal(card.localPlan.shown, true);
    assert.equal(card.goal.valid, false);
    assert.equal(card.map, 'unknown');
    assert.deepEqual(card.notes, [
      { tone: 'warn', text: 'The global plan is not drawn: the rover has no map position (map to base_link).' },
    ]);
  });

  test('a local trajectory without its transform is not drawn either', () => {
    const message = ego('navigating');
    message.localPlan = { status: 'no_transform', ageMs: 50, frameId: 'odom', x: [], y: [] };
    const card = buildEgoView({ ego: message, link: LIVE });
    assert.equal(card.localPlan.shown, false);
    assert.equal(card.localPlan.text, 'not shown: no odom transform');
    assert.deepEqual(card.notes, [
      { tone: 'warn', text: 'The local trajectory is not drawn: no transform from odom to base_link.' },
    ]);
  });

  test('without a URDF: no outline, no steering angle, base_link marked instead', () => {
    const card = view('no_urdf');
    assert.equal(card.geometry, null);
    assert.equal(card.command.steering, '–');
    assert.equal(card.measured.steering, '–');
    assert.equal(card.wheelSteerRad, 0);
    // Speed and turn still read normally.
    assert.equal(card.command.speed, '-0.30 m/s reverse');
    assert.deepEqual(card.notes, [
      { tone: 'idle', text: 'No rover outline: the rover sent no URDF (/robot_description). base_link is marked instead.' },
    ]);
  });

  test('just started: nothing heard yet, and odometry missing is a warning', () => {
    const card = view('just_started');
    assert.equal(card.command.age, 'never');
    assert.equal(card.measured.age, 'never');
    assert.equal(card.measured.speed, '–');
    assert.deepEqual(card.notes, [
      { tone: 'idle', text: 'No command received on /cmd_vel yet.' },
      { tone: 'warn', text: 'No odometry received on /t265/odom_base: no measured velocity.' },
      { tone: 'idle', text: 'No rover outline: the rover sent no URDF (/robot_description). base_link is marked instead.' },
    ]);
  });

  test('odometry that stopped coming: the card says how old it is', () => {
    const message = ego('navigating');
    message.odom.valid = false;
    message.odom.ageMs = 2500;
    const card = buildEgoView({ ego: message, link: LIVE });
    assert.equal(card.measured.speed, '–');
    assert.equal(card.measured.arc.x.length, 0);
    assert.deepEqual(card.notes, [
      { tone: 'warn', text: 'Measured velocity is old: the last odometry on /t265/odom_base was 2.5 s ago.' },
    ]);
  });

  test('nearly straight reads as straight, a small angle as 0°', () => {
    // Seen in the sim: Nav2 driving straight at 0.76 m/s with 0.02 rad/s of noise.
    const message = ego('navigating');
    message.cmd = { ...message.cmd, vx: 0.76, wz: -0.02 };
    message.odom = { ...message.odom, vx: 0.39, vy: 0.0, wz: -0.01 };
    const card = buildEgoView({ ego: message, link: LIVE });
    assert.equal(card.command.radius, 'straight');
    assert.equal(card.command.steering, '0°');
    assert.equal(card.measured.radius, 'straight');
    assert.equal(card.measured.steering, '0°');
    // A wide turn keeps its radius, with one decimal from 10 m on.
    message.cmd = { ...message.cmd, vx: 0.5, wz: 0.04 };
    assert.equal(buildEgoView({ ego: message, link: LIVE }).command.radius, '12.5 m left');
  });

  test('a plan of one point: the rover is at its end', () => {
    const message = ego('navigating');
    message.globalPlan.x = [0.01];
    message.globalPlan.y = [0.0];
    const card = buildEgoView({ ego: message, link: LIVE });
    assert.equal(card.globalPlan.shown, false);
    assert.equal(card.globalPlan.text, '0.00 m');
  });
});

describe('steering of an Ackermann rover', () => {
  test('tan(steer) = wheelbase * turn rate / speed', () => {
    const steer = kinematicSteer(0.5, 0.4, WHEELBASE, MAX_STEER);
    close(steer.rad, Math.atan((WHEELBASE * 0.4) / 0.5));
    assert.equal(steer.fullLock, false);
    assert.equal(steer.inPlace, false);
  });

  test('more turn than the wheels allow: full lock to that side', () => {
    const steer = kinematicSteer(0.1, -2.0, WHEELBASE, MAX_STEER);
    assert.equal(steer.rad, -MAX_STEER);
    assert.equal(steer.fullLock, true);
  });

  test('turning on the spot (Nav2 spin): full lock, flagged as in place', () => {
    const steer = kinematicSteer(0.0, 0.5, WHEELBASE, MAX_STEER);
    assert.equal(steer.rad, MAX_STEER);
    assert.equal(steer.fullLock, true);
    assert.equal(steer.inPlace, true);
    assert.deepEqual(kinematicSteer(0.0, 0.0, WHEELBASE, MAX_STEER), { rad: 0, fullLock: false, inPlace: false });
  });

  test('backing up turns the wheels the other way for the same turn rate', () => {
    const forward = kinematicSteer(0.3, 0.2, WHEELBASE, MAX_STEER);
    const backward = kinematicSteer(-0.3, 0.2, WHEELBASE, MAX_STEER);
    close(backward.rad, -forward.rad);
  });

  test('no wheelbase (no URDF): unknown', () => {
    assert.equal(kinematicSteer(0.3, 0.2, null, MAX_STEER), null);
    assert.equal(kinematicSteer(0.3, 0.2, 0, MAX_STEER), null);
    assert.equal(kinematicSteer(Number.NaN, 0.2, WHEELBASE, MAX_STEER), null);
  });
});

describe('the predicted arcs', () => {
  test('straight ahead: as far as the speed goes in the horizon', () => {
    const arc = predictArc({ vx: 0.5, wz: 0 });
    close(last(arc.x), 0.5 * PREDICT_HORIZON_S);
    close(last(arc.y), 0);
    close(arc.lengthM, 1.0);
    close(arc.endHeading, 0);
  });

  test('turning left: every point on the circle around the turn centre', () => {
    const vx = 0.45;
    const wz = 0.3;
    const radius = vx / wz;
    const arc = predictArc({ vx, wz });
    for (let i = 0; i < arc.x.length; i += 1) {
      close(Math.hypot(arc.x[i], arc.y[i] - radius), radius, 1e-9, `point ${i}`);
    }
    assert.ok(last(arc.y) > 0);
    close(pathLength(arc.x, arc.y), vx * PREDICT_HORIZON_S, 0.01);
    close(arc.endHeading, wz * PREDICT_HORIZON_S);
  });

  test('reversing: the arc runs behind, the arrow points backwards', () => {
    const arc = predictArc({ vx: -0.3, wz: 0 });
    close(last(arc.x), -0.6);
    close(Math.abs(arc.endHeading), Math.PI);
  });

  test('sideways slip from the odometry bends the arc sideways', () => {
    const arc = predictArc({ vx: 0.4, vy: 0.1, wz: 0 });
    close(last(arc.y), 0.2);
    close(arc.lengthM, Math.hypot(0.4, 0.1) * PREDICT_HORIZON_S);
  });

  test('standing still, also when only turning: no arc', () => {
    assert.deepEqual(predictArc({ vx: 0.01, wz: 0 }).x, []);
    assert.deepEqual(predictArc({ vx: 0, wz: 0.8 }).x, []);
    assert.deepEqual(predictArc({}).x, []);
  });

  test('points about 2 cm apart, at most 200', () => {
    assert.equal(predictArc({ vx: 0.5, wz: 0 }).x.length, 51);
    assert.equal(predictArc({ vx: 2.0, wz: 0 }).x.length, 200);
  });
});

describe('base_link on screen', () => {
  test('forward is up, left is left, and back again', () => {
    const t = plot();
    const [ax, ay] = t.toScreen(1, 0);
    assert.equal(ax, t.ox);
    assert.ok(ay < t.oy);
    const [lx, ly] = t.toScreen(0, 1);
    assert.ok(lx < t.ox);
    assert.equal(ly, t.oy);
    const [x, y] = t.toBase(...t.toScreen(0.7, -0.3));
    close(x, 0.7);
    close(y, -0.3);
  });

  test('the view reaches the chosen range ahead, less behind', () => {
    const t = plot(2);
    close(t.bounds.maxX, 2);
    close(t.bounds.minX, -2 * (0.4 / 0.6));
    close(t.bounds.maxY, -t.bounds.minY);
  });

  test('screen angle of a heading: forward points up, left points left', () => {
    close(screenAngle(0), -Math.PI / 2);
    close(Math.cos(screenAngle(Math.PI / 2)), -1);
    close(Math.sin(screenAngle(Math.PI / 2)), 0);
  });

  test('two to four range rings up to the top edge, each zoom step', () => {
    assert.deepEqual(EGO_RANGES_M.map(ringStepM), [0.25, 0.5, 1, 2, 5]);
    for (const rangeM of EGO_RANGES_M) {
      const count = Math.floor(rangeM / ringStepM(rangeM));
      assert.ok(count >= 2 && count <= 4, `${rangeM} m: ${count} rings ahead`);
    }
  });

  test('rings fill the view; only rings whose label fits are labelled', () => {
    const t = plot(2);
    const rings = rangeRings(t, 2);
    assert.equal(rings[0].radiusM, 0.5);
    assert.ok(last(rings).radiusPx >= Math.hypot(t.ox, t.oy) - t.scale * 0.5);
    for (const ring of rings) {
      if (ring.label) assert.ok(ring.radiusPx + 30 <= t.width - t.ox, ring.label);
    }
    assert.deepEqual(rings.filter((ring) => ring.label).map((ring) => ring.label), ['0.5 m', '1 m', '1.5 m', '2 m']);
  });

  test('a path as SVG points; nothing to draw below two points', () => {
    const t = plot();
    assert.equal(svgPoints([0], [0], t), null);
    assert.equal(svgPoints([], [], t), null);
    assert.equal(svgPoints([0, 1], [0, 0], t), `${t.ox.toFixed(1)},${t.oy.toFixed(1)} ${t.ox.toFixed(1)},${(t.oy - t.scale).toFixed(1)}`);
  });
});

describe('the goal', () => {
  test('in view: drawn where it is, with its heading', () => {
    const t = plot(4);
    const marker = goalMarker({ valid: true, x: 1.0, y: 0.5, yaw: 0.3 }, t);
    assert.equal(marker.inside, true);
    const [sx, sy] = t.toScreen(1.0, 0.5);
    assert.equal(marker.sx, sx);
    assert.equal(marker.sy, sy);
    assert.equal(marker.heading, 0.3);
    close(marker.distanceM, Math.hypot(1.0, 0.5));
  });

  test('out of view: an arrow on the edge, on the line from the rover to the goal', () => {
    const t = plot(2);
    const marker = goalMarker({ valid: true, x: 9.0, y: 3.0, yaw: 0 }, t);
    assert.equal(marker.inside, false);
    close(marker.sy, 16, 1e-9, 'top edge, inset by the margin');
    // Same direction as the goal.
    const [gx, gy] = t.toScreen(9.0, 3.0);
    close((marker.sx - t.ox) * (gy - t.oy), (marker.sy - t.oy) * (gx - t.ox), 1e-6, 'collinear');
    close(marker.bearingRad, Math.atan2(3, 9));
    const label = goalLabel(marker, t);
    assert.equal(label.text, 'goal 9.49 m');
    assert.ok(label.y > marker.sy, 'the label sits inside the view');
  });

  test('a goal behind the rover points down', () => {
    const t = plot(2);
    const marker = goalMarker({ valid: true, x: -6.0, y: 0.0, yaw: 0 }, t);
    assert.equal(marker.inside, false);
    close(marker.sy, t.height - 16);
    close(marker.sx, t.ox);
  });

  test('no goal: no marker', () => {
    assert.equal(goalMarker({ valid: false, x: 0, y: 0, yaw: 0 }, plot()), null);
    assert.equal(goalMarker(undefined, plot()), null);
    assert.equal(goalLabel(null, plot()), null);
  });
});

describe('the rover outline from the URDF', () => {
  test('body and wheels to scale, front wheels turned by the steering', () => {
    const t = plot(1);
    const geometry = ego('navigating').geometry;
    const shapes = roverShapes(geometry, t, 0.3);
    const [left, top] = t.toScreen(0.237, 0.045);
    close(shapes.body.x, left);
    close(shapes.body.y, top);
    close(shapes.body.width, 0.09 * t.scale, 1e-9);
    close(shapes.body.height, 0.3 * t.scale, 1e-9);
    assert.equal(shapes.wheels.length, 4);
    const [front, , rear] = shapes.wheels;
    close(front.height, 0.077 * t.scale, 1e-9);
    close(front.width, 0.03 * t.scale, 1e-9);
    // Steering left turns the wheel counter-clockwise on screen: a negative SVG rotation.
    close(front.rotateDeg, -(0.3 * 180) / Math.PI);
    assert.equal(rear.rotateDeg, 0);
    const [fx, fy] = t.toScreen(0.174, 0.072);
    close(front.cx, fx);
    close(front.cy, fy);
  });

  test('no URDF: no shapes; no body boxes: wheels only', () => {
    assert.equal(roverShapes(null, plot()), null);
    const geometry = { ...ego('navigating').geometry, body: null };
    const shapes = roverShapes(geometry, plot());
    assert.equal(shapes.body, null);
    assert.equal(shapes.wheels.length, 4);
  });

  test('zoomed far out the wheels stay visible', () => {
    const t = plot(16);
    const shapes = roverShapes(ego('navigating').geometry, t);
    assert.ok(shapes.wheels.every((wheel) => wheel.width >= 2 && wheel.height >= 3));
  });
});

describe('labels and arrows', () => {
  test('an arrowhead has its tip at the end of the line', () => {
    const points = arrowPoints(100, 50, -Math.PI / 2, 10, 4).split(' ').map((p) => p.split(',').map(Number));
    assert.deepEqual(points[0], [100, 50]);
    // Pointing up: the base is 10 px lower, 4 px either side.
    assert.deepEqual(points.slice(1).sort((a, b) => a[0] - b[0]), [[96, 60], [104, 60]]);
  });

  test('command and measured labels take opposite sides of lines on top of each other', () => {
    const t = plot();
    const arc = predictArc({ vx: 0.45, wz: 0.3 });
    const placed = placeLabels([tipLabel(arc, t, 'left', 'cmd'), tipLabel(arc, t, 'right', 'meas')], t.width, t.height);
    assert.deepEqual(placed.map((label) => label.text), ['cmd', 'meas']);
  });

  test('a label that would cover one placed before it is left out', () => {
    const placed = placeLabels([
      { text: 'cmd', x: 100, y: 100, anchor: 'start' },
      { text: 'local', x: 105, y: 102, anchor: 'start' },
      { text: 'goal 3.30 m', x: 300, y: 100, anchor: 'start' },
    ], 600, 400);
    assert.deepEqual(placed.map((label) => label.text), ['cmd', 'goal 3.30 m']);
  });

  test('labels at the edge are pushed back into the view', () => {
    const [label] = placeLabels([{ text: 'goal 9.49 m', x: 598, y: 1, anchor: 'start' }], 600, 400);
    assert.ok(label.box.x1 <= 598 && label.box.y0 >= 2);
  });

  test('nothing to label: nothing placed', () => {
    assert.deepEqual(placeLabels([null, tipLabel({ x: [], y: [] }, plot(), 'left', 'cmd')], 600, 400), []);
  });

  test('the direction at the end of a path', () => {
    close(lastHeading([0, 1, 1], [0, 0, 1]), Math.PI / 2);
    assert.equal(lastHeading([0], [0]), 0);
  });
});

describe('the pointer readout', () => {
  test('names the nearest drawn point and how far along its line it is', () => {
    const t = plot(2);
    const series = [
      { key: 'local', label: 'Local trajectory', x: [0, 0.5, 1.0], y: [0, 0, 0] },
      { key: 'cmd', label: 'Command, next 2 s', x: [0, 0.5], y: [0, 0.3] },
    ];
    const [sx, sy] = t.toScreen(1.0, 0.02);
    const near = nearestPoint(series, sx, sy, t);
    assert.equal(near.key, 'local');
    close(near.alongM, 1.0);
    const [fx, fy] = t.toScreen(1.0, 1.0);
    assert.equal(nearestPoint(series, fx, fy, t), null);
  });

  test('where the pointer is, in base_link words', () => {
    assert.equal(describePoint(1.2, -0.35), '1.20 m ahead, 0.35 m right · 1.25 m away');
    assert.equal(describePoint(-0.5, 0.001), '0.50 m behind, centred · 0.50 m away');
  });
});

describe('zoom', () => {
  test('steps through the ranges and stops at both ends', () => {
    assert.equal(zoomIn(2), 1);
    assert.equal(zoomIn(1), 1);
    assert.equal(zoomOut(2), 4);
    assert.equal(zoomOut(16), 16);
    assert.equal(zoomOut(3), DEFAULT_RANGE_M);
  });

  test('a saved range is used only when it is one of the steps', () => {
    assert.equal(savedRange('8'), 8);
    assert.equal(savedRange('3'), DEFAULT_RANGE_M);
    assert.equal(savedRange(null), DEFAULT_RANGE_M);
    assert.equal(savedRange('nonsense'), DEFAULT_RANGE_M);
  });
});

// ── Costmap ──────────────────────────────────────────────────────────

import {
  COST_CLASSES, cellCoords, costmapClassAt, costmapDrawing, costmapLayer, costmapMatrix,
  costmapPaths, decodeCostmapCells, visibleCellBounds,
} from '../src/ego.js';

const costmaps = JSON.parse(
  readFileSync(new URL('../../tests/fixtures/ego_costmap_samples.json', import.meta.url), 'utf8'),
);
const costmap = (name) => structuredClone(costmaps[name]);
// A costmap message with its cells inflated, as the page keeps it.
const decoded = async (name) => ({ ...costmap(name), cells: await decodeCostmapCells(costmap(name)) });
// The rover's pose in "odom" in the navigating sample, and its cell: Nav2's
// rolling window is centred on the rover.
const POSE = { valid: true, frame: 'odom', x: 2.1, y: -0.7, yaw: 0.52 };
const applyMatrix = ([a, b, c, d, e, f], x, y) => [a * x + c * y + e, b * x + d * y + f];

describe('the costmap fixtures are the messages the backend sends', () => {
  test('both samples are there', () => {
    assert.deepEqual(Object.keys(costmaps).sort(), ['open_floor', 'warehouse']);
  });
  test('the navigating rover is placed in the costmap frame', () => {
    assert.deepEqual(ego('navigating').costmapPose, POSE);
    assert.equal(ego('just_started').costmapPose.frame, '');
    assert.equal(ego('costmap_gone').costmapPose.valid, false);
  });
});

describe('decodeCostmapCells', () => {
  test('inflates the rover zlib into one class per cell', async () => {
    const cells = await decodeCostmapCells(costmap('warehouse'));
    assert.equal(cells.length, 160 * 160);
    assert.equal(COST_CLASSES[cells[0]], 'obstacle');       // the wall at cell (0, 0)
    assert.equal(COST_CLASSES[cells[2]], 'tooClose');
    assert.equal(COST_CLASSES[cells[5]], 'near');
    assert.equal(COST_CLASSES[cells[80 * 160 + 80]], 'free'); // under the rover
    assert.equal(COST_CLASSES[cells[100 * 160 + 96]], 'obstacle');
    assert.equal(COST_CLASSES[cells[159 * 160 + 159]], 'unknown');
  });
  test('an open floor is all free', async () => {
    const cells = await decodeCostmapCells(costmap('open_floor'));
    assert.equal(cells.length, 25600);
    assert.ok(cells.every((value) => value === 0));
  });
  test('refuses what it cannot read', async () => {
    assert.equal(await decodeCostmapCells(null), null);
    assert.equal(await decodeCostmapCells({}), null);
    assert.equal(await decodeCostmapCells({ ...costmap('warehouse'), encoding: 'raw' }), null);
    assert.equal(await decodeCostmapCells({ ...costmap('warehouse'), cells: '!!not base64!!' }), null);
    assert.equal(await decodeCostmapCells({ ...costmap('warehouse'), cells: 'AAAA' }), null);
    assert.equal(await decodeCostmapCells({ ...costmap('warehouse'), width: 159 }), null);
  });
});

describe('placing the costmap under the rover', () => {
  test('the rover stands in the middle cell of its rolling window', () => {
    const [i, j] = cellCoords(costmap('warehouse'), POSE, 0, 0);
    close(i, 80, 1e-9, 'i');
    close(j, 80, 1e-9, 'j');
  });
  test('a point ahead of the rover follows its heading in odom', () => {
    // 1 m ahead in base_link is 1 m along the heading 0.52 rad in odom.
    const [i, j] = cellCoords(costmap('warehouse'), POSE, 1, 0);
    close(i, 80 + Math.cos(0.52) / 0.05, 1e-9, 'i');
    close(j, 80 + Math.sin(0.52) / 0.05, 1e-9, 'j');
  });
  test('the matrix puts cell corners where toScreen puts the same points', () => {
    const t = plot();
    const map = costmap('warehouse');
    const m = costmapMatrix(map, POSE, t);
    // The rover's own cell corner is the origin of the view.
    const [sx, sy] = applyMatrix(m, 80, 80);
    close(sx, t.ox, 1e-6, 'sx');
    close(sy, t.oy, 1e-6, 'sy');
    // Any cell: through the matrix, or by hand through the frames.
    for (const [i, j] of [[0, 0], [160, 160], [100, 40], [3, 157]]) {
      const ox = map.origin.x + i * map.resolution;
      const oy = map.origin.y + j * map.resolution;
      const dx = ox - POSE.x;
      const dy = oy - POSE.y;
      const bx = Math.cos(POSE.yaw) * dx + Math.sin(POSE.yaw) * dy;
      const by = -Math.sin(POSE.yaw) * dx + Math.cos(POSE.yaw) * dy;
      const [ex, ey] = t.toScreen(bx, by);
      const [mx, my] = applyMatrix(m, i, j);
      close(mx, ex, 1e-6, `x of cell ${i},${j}`);
      close(my, ey, 1e-6, `y of cell ${i},${j}`);
    }
  });
  test('a turned costmap origin is honoured', () => {
    const t = plot();
    const map = { ...costmap('warehouse'), origin: { x: 0, y: 0, yaw: Math.PI / 2 } };
    const pose = { valid: true, frame: 'odom', x: 0, y: 0, yaw: 0 };
    // Cell x runs along the frame's +y with the origin turned a quarter: cell
    // (1, 0) at 5 cm is 5 cm to the rover's left, 1 px per cm at this scale.
    const [sx, sy] = applyMatrix(costmapMatrix(map, pose, t), 1, 0);
    const [ex, ey] = t.toScreen(0, 0.05);
    close(sx, ex, 1e-6, 'sx');
    close(sy, ey, 1e-6, 'sy');
  });
  test('the class under a point in base_link', async () => {
    const map = await decoded('warehouse');
    assert.equal(costmapClassAt(map, map.cells, POSE, 0, 0), 'free');
    // The box: cells x 92-100, y 96-104; the centre of cell (96, 100) in base_link.
    const ox = map.origin.x + 96.5 * map.resolution - POSE.x;
    const oy = map.origin.y + 100.5 * map.resolution - POSE.y;
    const bx = Math.cos(POSE.yaw) * ox + Math.sin(POSE.yaw) * oy;
    const by = -Math.sin(POSE.yaw) * ox + Math.cos(POSE.yaw) * oy;
    assert.equal(costmapClassAt(map, map.cells, POSE, bx, by), 'obstacle');
    assert.equal(costmapClassAt(map, map.cells, POSE, 40, 0), null);  // off the costmap
  });
});

describe('what the plot draws', () => {
  test('the view at 2 m shows part of the costmap, at 16 m all of it', () => {
    const map = costmap('warehouse');
    const near = visibleCellBounds(map, POSE, plot(2));
    assert.ok(near.i0 > 0 && near.i1 < 160 && near.j0 > 0 && near.j1 < 160, JSON.stringify(near));
    assert.ok(near.i0 < 80 && near.i1 > 80 && near.j0 < 80 && near.j1 > 80);
    assert.deepEqual(visibleCellBounds(map, POSE, plot(16)), { i0: 0, i1: 160, j0: 0, j1: 160 });
  });
  test('a costmap far away is not in view', () => {
    const map = { ...costmap('warehouse'), origin: { x: 500, y: 500, yaw: 0 } };
    assert.equal(visibleCellBounds(map, POSE, plot(2)), null);
  });
  test('runs of one class along a row become one rectangle each, free cells none', () => {
    const cells = Uint8Array.from([
      0, 3, 3, 0,
      1, 1, 0, 4,
    ]);
    const paths = costmapPaths(cells, 4, { i0: 0, i1: 4, j0: 0, j1: 2 });
    assert.deepEqual(paths, { obstacle: 'M1 0h2v1h-2z', near: 'M0 1h2v1h-2z', unknown: 'M3 1h1v1h-1z' });
    // Only the cells inside the bounds.
    assert.deepEqual(costmapPaths(cells, 4, { i0: 2, i1: 4, j0: 0, j1: 1 }), { obstacle: 'M2 0h1v1h-1z' });
  });
  test('the warehouse at 2 m draws the box and nothing free', async () => {
    const layer = costmapLayer(ego('navigating'), await decoded('warehouse'));
    const drawing = costmapDrawing(layer, plot(2));
    assert.ok(drawing.matrix.length === 6);
    assert.ok(drawing.paths.obstacle.includes('M92 96h9v1h-9z'), drawing.paths.obstacle.slice(0, 80));
    assert.equal(drawing.paths.free, undefined);
    assert.equal(costmapDrawing({ shown: false }, plot(2)), null);
  });
});

describe('the costmap layer of the card', () => {
  test('is drawn when the rover is placed in the costmap it sent', async () => {
    const layer = costmapLayer(ego('navigating'), await decoded('warehouse'));
    assert.equal(layer.status, 'ok');
    assert.equal(layer.shown, true);
    assert.equal(layer.text, '8.0 × 8.0 m at 5 cm, in odom');
    assert.equal(layer.cells.length, 25600);
  });
  test('says so when the rover sends none, waits for the first, and hides a stale one', async () => {
    assert.equal(costmapLayer(ego('just_started'), await decoded('warehouse')).status, 'none');
    assert.equal(costmapLayer(ego('navigating'), null).status, 'waiting');
    const gone = costmapLayer(ego('costmap_gone'), await decoded('warehouse'));
    assert.equal(gone.status, 'not_placed');
    assert.match(gone.text, /Nav2 has not updated/);
  });
  test('does not place a costmap from another frame', async () => {
    const map = { ...(await decoded('warehouse')), frameId: 'map' };
    const layer = costmapLayer(ego('navigating'), map);
    assert.equal(layer.status, 'not_placed');
    assert.match(layer.text, /in map, the rover is placed in odom/);
  });
  test('reaches the view, with a note only when the costmap is hidden', async () => {
    const shown = buildEgoView({ ego: ego('navigating'), link: LIVE, costmap: await decoded('warehouse') });
    assert.equal(shown.costmap.shown, true);
    assert.ok(!shown.notes.some((note) => /costmap/i.test(note.text)));
    const hidden = buildEgoView({ ego: ego('costmap_gone'), link: LIVE, costmap: await decoded('warehouse') });
    assert.equal(hidden.costmap.shown, false);
    assert.ok(hidden.notes.some((note) => /costmap is not shown: Nav2/.test(note.text)));
    const none = buildEgoView({ ego: ego('just_started'), link: LIVE });
    assert.equal(none.costmap.status, 'none');
  });
});

// ── Goals from the plot ──────────────────────────────────────────────

import {
  baseToFrame, fixedFrameOf, frameToBase, goalAnchor, goalCommandParams, goalWithHeading,
  pendingGoalView, poseIn,
} from '../src/ego.js';

describe('the frame a goal is fixed in', () => {
  test('map when SLAM gives a map position, else the costmap frame, else none', () => {
    assert.deepEqual(fixedFrameOf(ego('navigating')), { frame: 'map', x: 1.25, y: -0.4, yaw: 0.52 });
    const noMap = ego('no_map_position');
    assert.deepEqual(fixedFrameOf(noMap), { frame: 'odom', x: 2.1, y: -0.7, yaw: 0.52 });
    assert.equal(fixedFrameOf(ego('just_started')), null);
    assert.equal(fixedFrameOf(null), null);
  });
  test('poseIn answers for the frame asked, not another', () => {
    assert.equal(poseIn(ego('navigating'), 'odom').frame, 'odom');
    assert.equal(poseIn(ego('no_map_position'), 'map'), null);
    assert.equal(poseIn(ego('navigating'), 'earth'), null);
  });
  test('base_link <-> frame round trip', () => {
    const pose = { frame: 'map', x: 1.25, y: -0.4, yaw: 0.52 };
    const f = baseToFrame(pose, 2, -0.5, 0.3);
    // 2 m ahead, 0.5 m right of a rover heading 0.52 rad
    close(f.x, 1.25 + 2 * Math.cos(0.52) + 0.5 * Math.sin(0.52), 1e-9, 'x');
    close(f.y, -0.4 + 2 * Math.sin(0.52) - 0.5 * Math.cos(0.52), 1e-9, 'y');
    close(f.yaw, 0.82, 1e-9, 'yaw');
    const b = frameToBase(pose, f.x, f.y, f.yaw);
    close(b.x, 2, 1e-9); close(b.y, -0.5, 1e-9); close(b.yaw, 0.3, 1e-9);
  });
});

describe('placing a goal with the pointer', () => {
  const t = plot();
  test('a click fixes the point under the pointer in the world', () => {
    // 1 m ahead of the rover on screen.
    const [sx, sy] = t.toScreen(1, 0);
    const anchor = goalAnchor(sx, sy, t, ego('navigating'));
    assert.equal(anchor.frame, 'map');
    close(anchor.x, 1.25 + Math.cos(0.52), 1e-9, 'x');
    close(anchor.y, -0.4 + Math.sin(0.52), 1e-9, 'y');
    assert.equal(goalAnchor(sx, sy, t, ego('just_started')), null);
  });
  test('without a drag the goal faces away from the rover', () => {
    const [sx, sy] = t.toScreen(1, 1);  // ahead and to the left
    const anchor = goalAnchor(sx, sy, t, ego('navigating'));
    const goal = goalWithHeading(anchor, { sx, sy }, { sx: sx + 3, sy: sy - 2 }, t, ego('navigating'));
    assert.equal(goal.dragged, false);
    close(goal.yaw, 0.52 + Math.PI / 4, 1e-9, 'yaw');  // 45 deg left of the rover's heading, in map
  });
  test('a drag sets the heading along the drag, in the world', () => {
    const [sx, sy] = t.toScreen(1, 0);
    const anchor = goalAnchor(sx, sy, t, ego('navigating'));
    // Dragged straight to the left on screen: the goal faces the rover's left.
    const left = goalWithHeading(anchor, { sx, sy }, { sx: sx - 40, sy }, t, ego('navigating'));
    assert.equal(left.dragged, true);
    close(left.yaw, 0.52 + Math.PI / 2, 1e-9, 'left');
    // Dragged up: straight ahead of the rover.
    const up = goalWithHeading(anchor, { sx, sy }, { sx, sy: sy - 40 }, t, ego('navigating'));
    close(up.yaw, 0.52, 1e-9, 'up');
    // Dragged down: facing back.
    const down = goalWithHeading(anchor, { sx, sy }, { sx, sy: sy + 40 }, t, ego('navigating'));
    close(Math.abs(down.yaw), Math.PI - 0.52, 1e-9, 'down');
  });
  test('needs the rover placed in the anchor frame', () => {
    const anchor = { frame: 'map', x: 2, y: 0 };
    assert.equal(goalWithHeading(anchor, { sx: 0, sy: 0 }, { sx: 0, sy: 0 }, t, ego('no_map_position')), null);
    assert.equal(goalWithHeading(null, { sx: 0, sy: 0 }, { sx: 0, sy: 0 }, t, ego('navigating')), null);
  });
});

describe('the pending goal as drawn', () => {
  const t = plot();
  test('stays put in the world while the rover moves', () => {
    const before = ego('navigating');
    const [sx, sy] = t.toScreen(1.5, 0);
    const goal = goalWithHeading(goalAnchor(sx, sy, t, before), { sx, sy }, { sx, sy }, t, before);
    const shown = pendingGoalView(goal, before, t);
    close(shown.x, 1.5, 1e-9); close(shown.y, 0, 1e-9); close(shown.yaw, 0, 1e-9);
    assert.ok(shown.inside);
    assert.equal(shown.text, '1.50 m ahead, centred · 1.50 m away · facing straight ahead · in map');
    // The rover drove 0.5 m ahead and turned 10 degrees left: the goal is now
    // 1 m ahead, a little to the right, and faces 10 degrees right of the new heading.
    const after = ego('navigating');
    after.map.x += 0.5 * Math.cos(0.52);
    after.map.y += 0.5 * Math.sin(0.52);
    after.map.yaw += Math.PI / 18;
    const moved = pendingGoalView(goal, after, t);
    close(moved.x, Math.cos(Math.PI / 18), 1e-9, 'x');
    close(moved.y, -Math.sin(Math.PI / 18), 1e-9, 'y');
    close(moved.yaw, -Math.PI / 18, 1e-9, 'yaw');
    assert.match(moved.text, /facing 10° right of now · in map/);
  });
  test('says when the rover cannot be placed in the goal frame any more', () => {
    const goal = { frame: 'map', x: 2, y: 0, yaw: 0 };
    const view = pendingGoalView(goal, ego('no_map_position'), t);
    assert.equal(view.placed, false);
    assert.match(view.text, /position in map is unknown/);
    assert.equal(pendingGoalView(null, ego('navigating'), t), null);
  });
  test('becomes the nav_goal command in the goal frame', () => {
    const goal = { frame: 'odom', x: 2.12345, y: -0.5, yaw: Math.PI / 4, dragged: true };
    assert.deepEqual(goalCommandParams(goal),
      { latitude: 2.123, longitude: -0.5, altitude: 0, yaw_deg: 45, frame_id: 'odom' });
  });
});

// ── Views: rover, odom, map ──────────────────────────────────────────

import {
  DEFAULT_VIEW, EGO_VIEWS, ROVER_VIEW_ROTATION, TRAIL_MAX_AGE_MS, TRAIL_MIN_STEP_M, TRAIL_RESTART_JUMP_M,
  appendTrail, axesKey, resolveView, roverShapes as outline, savedView, trailInBase, viewOptions,
} from '../src/ego.js';

const turned = (rotation, rangeM = 2) => makeTransform({ width: 600, height: 400, rangeM, rotation });

describe('which views the rover allows', () => {
  test('the rover view is the default; a saved choice counts only when known', () => {
    assert.deepEqual(EGO_VIEWS, ['rover', 'odom', 'map', 'course']);
    assert.equal(savedView('map'), 'map');
    assert.equal(savedView('sideways'), DEFAULT_VIEW);
    assert.equal(savedView(null), 'rover');
  });
  test('a frame is offered while the rover reports its pose in it', () => {
    const all = viewOptions(ego('navigating'));
    assert.deepEqual(all.map((option) => [option.mode, option.available]), [['rover', true], ['odom', true], ['map', true]]);
    assert.deepEqual(all.map((option) => option.frame), ['ackermann/base_link', 'odom', 'map']);
    const noMap = viewOptions(ego('no_map_position'));
    assert.deepEqual(noMap.map((option) => option.available), [true, true, false]);
    assert.match(noMap[2].title, /no map position/);
    assert.deepEqual(viewOptions(ego('just_started')).map((option) => option.available), [true, false, false]);
    assert.deepEqual(viewOptions(null).map((option) => option.available), [true, false, false]);
  });
  test('the odom view does not need the costmap', () => {
    const gone = ego('costmap_gone');
    assert.equal(gone.costmapPose.valid, false);
    assert.equal(viewOptions(gone)[1].available, true);
  });
  test('rover software without the odom pose still offers odom through the costmap pose', () => {
    const old = ego('no_map_position');
    delete old.odomPose;
    assert.equal(viewOptions(old)[1].available, true);
    assert.equal(resolveView('odom', old).pose.x, 2.1);
  });
  test('a chosen frame the rover is not placed in falls back map -> odom -> rover, and says so', () => {
    const map = resolveView('map', ego('navigating'));
    assert.equal(map.mode, 'map');
    assert.equal(map.frame, 'map');
    close(map.rotation, 0.52);
    assert.equal(map.fallbackFrom, null);
    const toOdom = resolveView('map', ego('no_map_position'));
    assert.equal(toOdom.mode, 'odom');
    assert.equal(toOdom.fallbackFrom, 'map');
    close(toOdom.rotation, 0.52);
    const toRover = resolveView('map', ego('just_started'));
    assert.equal(toRover.mode, 'rover');
    assert.equal(toRover.pose, null);
    assert.equal(toRover.rotation, ROVER_VIEW_ROTATION);
    assert.equal(toRover.fallbackFrom, 'map');
    assert.equal(resolveView('rover', ego('navigating')).fallbackFrom, null);
    assert.equal(resolveView('bogus', ego('navigating')).mode, 'rover');
  });
});

describe('a turned view', () => {
  test('the rover view is a quarter turn: forward up, exactly as before', () => {
    const [sx, sy] = turned(ROVER_VIEW_ROTATION).toScreen(1, 0.3);
    const [ex, ey] = plot().toScreen(1, 0.3);
    assert.equal(sx, ex);
    assert.equal(sy, ey);
  });
  test('with no turn the fixed frame\'s axes stay put: x right, y up', () => {
    // A rover heading along the frame's x: forward draws to the right, its left up.
    const t = turned(0);
    const [fx, fy] = t.toScreen(1, 0);
    close(fx, t.ox + t.scale); close(fy, t.oy);
    const [lx, ly] = t.toScreen(0, 1);
    close(lx, t.ox); close(ly, t.oy - t.scale);
    close(t.angle(0), 0, 1e-9, 'forward points right');
    close(t.angle(Math.PI / 2), -Math.PI / 2, 1e-9, 'left points up');
  });
  test('a rover heading 90° in the frame draws forward up again, and back again', () => {
    const t = turned(Math.PI / 2 + 0.4);
    const [x, y] = t.toBase(...t.toScreen(0.7, -0.3));
    close(x, 0.7); close(y, -0.3);
    const [ax, ay] = t.toScreen(1, 0);
    // Forward is 0.4 rad left of up on screen.
    close(Math.atan2(t.oy - ay, ax - t.ox), Math.PI / 2 + 0.4);
  });
  test('the view still reaches the range along the screen\'s up direction', () => {
    const t = turned(0.52, 4);
    assert.ok(t.bounds.maxX >= 4 && t.bounds.maxY >= 4, JSON.stringify(t.bounds));
    assert.ok(rangeRings(t, 4).length >= rangeRings(plot(4), 4).length - 1);
  });
  test('the outline turns with the view and the front wheels still steer', () => {
    const geometry = ego('navigating').geometry;
    const ahead = outline(geometry, turned(0), 0.3);
    close(ahead.body.rotateDeg, 90, 1e-9, 'forward to the right is a quarter turn clockwise');
    const [front, , rear] = ahead.wheels;
    close(front.rotateDeg, 90 - (0.3 * 180) / Math.PI, 1e-9);
    close(rear.rotateDeg, 90, 1e-9);
    const [cx, cy] = turned(0).toScreen(0.174, 0.072);
    close(front.cx, cx); close(front.cy, cy);
    assert.equal(outline(geometry, plot(), 0).body.rotateDeg, 0);
  });
  test('the costmap matrix agrees with toScreen in a turned view', () => {
    const t = turned(0.52);
    const map = costmap('warehouse');
    const m = costmapMatrix(map, POSE, t);
    for (const [i, j] of [[80, 80], [0, 0], [160, 160], [100, 40]]) {
      const dx = map.origin.x + i * map.resolution - POSE.x;
      const dy = map.origin.y + j * map.resolution - POSE.y;
      const bx = Math.cos(POSE.yaw) * dx + Math.sin(POSE.yaw) * dy;
      const by = -Math.sin(POSE.yaw) * dx + Math.cos(POSE.yaw) * dy;
      const [ex, ey] = t.toScreen(bx, by);
      const [mx, my] = applyMatrix(m, i, j);
      close(mx, ex, 1e-6, `x of cell ${i},${j}`);
      close(my, ey, 1e-6, `y of cell ${i},${j}`);
    }
    // In the odom view the costmap's x axis runs along the screen's x: no shear.
    close(m[1], 0, 1e-9); close(m[2], 0, 1e-9);
  });
  test('a drag sets the heading in the world whatever way the view is turned', () => {
    const state = ego('no_map_position');  // placed in odom at yaw 0.52
    const t = turned(resolveView('odom', state).rotation);
    const [sx, sy] = t.toScreen(1, 0);
    const anchor = goalAnchor(sx, sy, t, state, 'odom');
    assert.equal(anchor.frame, 'odom');
    const right = goalWithHeading(anchor, { sx, sy }, { sx: sx + 40, sy }, t, state);
    close(right.yaw, 0, 1e-9, 'dragged along the screen\'s x: along odom x');
    const up = goalWithHeading(anchor, { sx, sy }, { sx, sy: sy - 40 }, t, state);
    close(up.yaw, Math.PI / 2, 1e-9, 'dragged up: along odom y');
  });
  test('a goal from a fixed view is fixed in that view\'s frame', () => {
    const t = plot();
    const state = ego('navigating');
    assert.equal(goalAnchor(t.ox, t.oy, t, state, 'odom').frame, 'odom');
    assert.equal(goalAnchor(t.ox, t.oy, t, state, null).frame, 'map');
    assert.equal(goalAnchor(t.ox, t.oy, t, state, 'earth').frame, 'map');
  });
});

describe('the axes key in the corner', () => {
  test('base_link\'s axes in the rover view, the fixed frame\'s otherwise', () => {
    const rover = axesKey(plot(), resolveView('rover', ego('navigating')));
    assert.equal(rover.label, 'ackermann/base_link');
    close(rover.xAngle, -Math.PI / 2); close(Math.cos(rover.yAngle), -1);
    const odom = axesKey(turned(0.52), resolveView('odom', ego('navigating')));
    assert.equal(odom.label, 'odom');
    assert.equal(odom.xAngle, 0);
    close(odom.yAngle, -Math.PI / 2);
  });
});

describe('the origin of the view\'s frame', () => {
  test('not in the rover view: base_link\'s origin is the rover', () => {
    assert.equal(frameOriginMarker(resolveView('rover', ego('navigating')), plot()), null);
    assert.equal(frameOriginMarker(null, plot()), null);
    assert.equal(frameOriginLabel(null, plot()), null);
  });

  test('in view: an axes glyph where the origin is, x right and y up, named', () => {
    // The rover stands at odom (2.1, -0.7) heading 0.52 rad.
    const resolved = resolveView('odom', ego('navigating'));
    const t = turned(resolved.rotation, 4);
    const marker = frameOriginMarker(resolved, t);
    assert.equal(marker.inside, true);
    assert.equal(marker.frame, 'odom');
    // On screen the origin is 2.1 m to the left of the rover and 0.7 m above it.
    close(marker.sx, t.ox - 2.1 * t.scale, 1e-6, 'left');
    close(marker.sy, t.oy - 0.7 * t.scale, 1e-6, 'up');
    close(Math.cos(marker.xAngle), 1, 1e-9, 'x axis right');
    close(Math.sin(marker.yAngle), -1, 1e-9, 'y axis up');
    close(marker.distanceM, Math.hypot(2.1, 0.7));
    const label = frameOriginLabel(marker, t);
    assert.equal(label.text, 'odom origin');
    assert.ok(label.y > marker.sy && label.x > marker.sx, 'below and right of the glyph, clear of its axes');
  });

  test('out of view: a marker on the edge pointing at the origin, with the distance', () => {
    const resolved = resolveView('odom', ego('navigating'));
    const t = turned(resolved.rotation, 1);
    const marker = frameOriginMarker(resolved, t);
    assert.equal(marker.inside, false);
    close(marker.sx, 16, 1e-9, 'left edge, inset by the margin');
    assert.ok(Math.cos(marker.pointerAngle) < -0.9, 'points left, at the origin');
    const label = frameOriginLabel(marker, t);
    assert.equal(label.text, 'odom origin 2.2 m');
    assert.ok(label.x > marker.sx, 'the label sits inside the view');
  });

  test('the map origin in the map view', () => {
    // The rover stands at map (1.25, -0.4).
    const resolved = resolveView('map', ego('navigating'));
    const marker = frameOriginMarker(resolved, turned(resolved.rotation, 4));
    assert.equal(marker.frame, 'map');
    assert.equal(marker.inside, true);
    close(marker.distanceM, Math.hypot(1.25, 0.4));
    assert.equal(frameOriginLabel(marker, turned(resolved.rotation, 4)).text, 'map origin');
  });

  test('placing a point: the goal marker is the same as before', () => {
    const t = plot(2);
    const placed = placeInView(9.0, 3.0, t);
    const marker = goalMarker({ valid: true, x: 9.0, y: 3.0, yaw: 0 }, t);
    assert.equal(placed.inside, false);
    assert.equal(placed.sx, marker.sx);
    assert.equal(placed.sy, marker.sy);
    assert.equal(placeInView(0.5, 0.2, t).inside, true);
  });
});

describe('holding the view at the frame origin', () => {
  // The rover stands at odom (2.1, -0.7) heading 0.52 rad.
  const odom = () => resolveView('odom', ego('navigating'));
  const heldPlot = (rangeM) => makeTransform({ width: 600, height: 400, rangeM, rotation: odom().rotation, anchor: viewAnchor(odom(), false, 600, 400) });

  test('the setting: following unless saved off', () => {
    assert.equal(savedFollow(null), true);
    assert.equal(savedFollow('on'), true);
    assert.equal(savedFollow('off'), false);
  });

  test('following, the rover sits at the plot\'s anchor point in every view', () => {
    const following = { x: 0, y: 0, sx: 300, sy: 240 };
    assert.deepEqual(viewAnchor(odom(), true, 600, 400), following);
    assert.deepEqual(viewAnchor(resolveView('rover', ego('navigating')), false, 600, 400), following, 'the rover view cannot be held');
    assert.deepEqual(viewAnchor(resolveView('odom', ego('just_started')), false, 600, 400), following, 'no pose: nothing to hold at');
  });

  test('held, the frame origin is in the middle and the rover is drawn where it stands', () => {
    const anchor = viewAnchor(odom(), false, 600, 400);
    assert.equal(anchor.sx, 300); assert.equal(anchor.sy, 200);
    const t = heldPlot(4);
    assert.equal(t.cx, 300); assert.equal(t.cy, 200);
    close(t.scale, 50, 1e-9, 'the range reaches the top edge from the middle');
    const [osx, osy] = t.toScreen(anchor.x, anchor.y);
    close(osx, 300, 1e-6); close(osy, 200, 1e-6);
    // The rover is 2.1 m right of and 0.7 m below the origin on screen.
    close(t.ox, 300 + 2.1 * 50, 1e-6); close(t.oy, 200 + 0.7 * 50, 1e-6);
    const [rx, ry] = t.toScreen(0, 0);
    close(rx, t.ox, 1e-6); close(ry, t.oy, 1e-6);
    const origin = frameOriginMarker(odom(), t);
    assert.equal(origin.inside, true);
    close(origin.sx, 300, 1e-6); close(origin.sy, 200, 1e-6);
    assert.equal(roverMarker(t), null, 'the rover is on screen');
  });

  test('a transform without an anchor is the rover view as before', () => {
    const t = plot(2);
    assert.equal(t.cx, t.ox); assert.equal(t.cy, t.oy);
    assert.equal(t.ox, 300); assert.equal(t.oy, 240);
  });

  test('held and zoomed in, the rover off screen gets an edge marker with its distance from the origin', () => {
    const t = heldPlot(1);
    const marker = roverMarker(t);
    assert.equal(marker.inside, false);
    close(marker.sx, 584, 1e-9, 'right edge, inset by the margin');
    assert.ok(Math.cos(marker.pointerAngle) > 0.9, 'points right, at the rover');
    close(marker.distanceM, Math.hypot(2.1, 0.7));
    const label = roverMarkerLabel(marker, t);
    assert.equal(label.text, 'rover 2.2 m from origin');
    assert.ok(label.x < marker.sx, 'the label sits inside the view');
    assert.equal(roverMarkerLabel(null, t), null);
  });

  test('held, an off-screen goal\'s edge arrow lies on the line from the middle of the view', () => {
    const t = heldPlot(1);
    const marker = goalMarker({ valid: true, x: 3.0, y: 4.0, yaw: 0 }, t);
    assert.equal(marker.inside, false);
    const [gx, gy] = t.toScreen(3.0, 4.0);
    close((marker.sx - t.cx) * (gy - t.cy), (marker.sy - t.cy) * (gx - t.cx), 1e-6, 'collinear with the centre');
    close(marker.pointerAngle, Math.atan2(gy - t.cy, gx - t.cx));
    // Following, the pointer angle is the goal's bearing as drawn, as before.
    const following = goalMarker({ valid: true, x: 9.0, y: 3.0, yaw: 0 }, plot(2));
    close(Math.cos(following.pointerAngle), Math.cos(plot(2).angle(following.bearingRad)));
    close(Math.sin(following.pointerAngle), Math.sin(plot(2).angle(following.bearingRad)));
  });

  test('the range rings are around the middle of a held view', () => {
    // From the middle of 600 x 400 at 50 px/m the far corner is 7.2 m away: seven 1 m rings.
    assert.equal(rangeRings(heldPlot(4), 4).length, 7);
    assert.equal(rangeRings(plot(4), 4).length, 6);
  });
});

describe('the driven trail', () => {
  const at = (x, y, yaw = 0) => {
    const state = ego('navigating');
    state.odomPose = { valid: true, frame: 'odom', x, y, yaw };
    return state;
  };
  test('grows by steps of at least 5 cm, in odom', () => {
    let trail = appendTrail([], at(0, 0), 1000);
    assert.equal(trail.length, 1);
    const same = appendTrail(trail, at(TRAIL_MIN_STEP_M / 2, 0), 1200);
    assert.equal(same, trail, 'the same array when nothing changed');
    trail = appendTrail(trail, at(0.2, 0), 1400);
    trail = appendTrail(trail, at(0.4, 0.1), 1600);
    assert.deepEqual(trail.map((p) => [p.x, p.y, p.t, p.frame]), [[0, 0, 1000, 'odom'], [0.2, 0, 1400, 'odom'], [0.4, 0.1, 1600, 'odom']]);
  });
  test('forgets points older than a minute, starts over after a jump or a new frame', () => {
    let trail = appendTrail([], at(0, 0), 0);
    trail = appendTrail(trail, at(1, 0), 1000);
    trail = appendTrail(trail, at(2, 0), TRAIL_MAX_AGE_MS + 500);
    assert.deepEqual(trail.map((p) => p.x), [1, 2]);
    assert.deepEqual(appendTrail(trail, at(2 + TRAIL_RESTART_JUMP_M + 0.1, 0), TRAIL_MAX_AGE_MS + 600).map((p) => p.x), [4.1]);
    const other = at(2.1, 0);
    other.odomPose.frame = 'odom_2';
    assert.deepEqual(appendTrail(trail, other, TRAIL_MAX_AGE_MS + 600).map((p) => p.frame), ['odom_2']);
  });
  test('without an odom pose nothing is added and nothing is drawn', () => {
    const trail = appendTrail([], at(0, 0), 0);
    assert.equal(appendTrail(trail, ego('just_started'), 100), trail);
    assert.equal(appendTrail(trail, null, 100), trail);
    assert.equal(trailInBase(trail, ego('just_started')), null);
    assert.equal(trailInBase(trail, at(0, 0)), null, 'one point is no line');
  });
  test('is drawn in base_link, behind a rover that drove straight on', () => {
    let trail = appendTrail([], at(0, 0, 0.52), 0);
    trail = appendTrail(trail, at(Math.cos(0.52), Math.sin(0.52), 0.52), 1000);
    const now = at(2 * Math.cos(0.52), 2 * Math.sin(0.52), 0.52);
    const line = trailInBase(trail, now);
    close(line.x[0], -2, 1e-9); close(line.y[0], 0, 1e-9);
    close(line.x[1], -1, 1e-9); close(line.y[1], 0, 1e-9);
  });
});

describe('the odom position in the readouts', () => {
  test('is shown with its frame, or unknown', () => {
    assert.equal(view('navigating').odomPosition, 'x 2.10  y -0.70  30°');
    assert.equal(view('navigating').odomFrame, 'odom');
    assert.equal(view('just_started').odomPosition, 'unknown');
  });
});

// ── The course map (semantic map) ────────────────────────────────────

import {
  COURSE_KINDS, COURSE_LABEL_MIN_SCALE, COURSE_NOT_PLACED, PAINT_MIN_PX, STOP_LINE_MIN_PX, courseDrawing, courseFrameOf,
  courseLayer, coursePoseFor, courseStyle, courseSummary, fallbackNote, frameMatrix, isClosed, outlinePath,
  prepareCourse, semanticMapOf,
} from '../src/ego.js';

const semanticMaps = JSON.parse(
  readFileSync(new URL('../../tests/fixtures/ego_semantic_map_samples.json', import.meta.url), 'utf8'),
);
const hall = () => structuredClone(semanticMaps.hall_course);
const prepared = () => prepareCourse(hall());
// The sample rover on the course: course (3.6, -1.905, 0.524 rad), map and
// odom (5.553, -1.563, 0.869 rad): map -> course = (1.52, -0.99, 19.8 deg).
const COURSE_ID = 2865183022;
// J1's stop line starts at course (0.6, -1.08): 3.0 m back along the course's
// x axis and 0.825 m up its y axis from the rover.
const STOP = [0.6, -1.08];

describe('the course map fixtures are the messages the backend sends', () => {
  test('one map, and the rover samples that hold it', () => {
    assert.deepEqual(Object.keys(semanticMaps), ['hall_course']);
    assert.equal(hall().id, COURSE_ID);
    assert.equal(hall().frameId, 'course');
    assert.deepEqual(ego('on_course').semanticMapPose,
      { valid: true, frame: 'course', id: COURSE_ID, x: 3.6, y: -1.905, yaw: 0.524 });
    assert.deepEqual(ego('course_not_placed').semanticMapPose,
      { valid: false, frame: 'course', id: COURSE_ID, x: 0, y: 0, yaw: 0 });
    // Older rover software (and a rover without a map): frame "" and id 0.
    assert.deepEqual(ego('navigating').semanticMapPose, { valid: false, frame: '', id: 0, x: 0, y: 0, yaw: 0 });
  });
  test('only a map with an id is a map', () => {
    assert.equal(semanticMapOf({}), null);
    assert.equal(semanticMapOf(null), null);
    assert.equal(semanticMapOf({ id: 0, shapes: [] }), null);
    assert.equal(semanticMapOf({ id: 7 }), null);
    assert.equal(semanticMapOf(hall()).id, COURSE_ID);
  });
});

describe('the course map, prepared once per map', () => {
  test('closed outlines end with Z, open ones do not', () => {
    assert.equal(isClosed([[0, 0], [1, 0], [1, 1], [0, 0]]), true);
    assert.equal(isClosed([[0, 0], [1, 0], [0, 0]]), false, 'three points are not an area');
    assert.equal(isClosed([[0, 0], [1, 0], [1, 1], [0, 1]]), false);
    assert.equal(outlinePath([[0, 0], [1, 0], [1, 1], [0, 0]]), 'M0 0L1 0L1 1Z');
    assert.equal(outlinePath([[-2.5, -2.4], [2.5, -2.4]]), 'M-2.5 -2.4L2.5 -2.4');
    const course = prepared();
    const floor = course.shapes.find((shape) => shape.kind === 'floor');
    assert.equal(floor.closed, true);
    assert.equal(floor.d, 'M-5.9 -3.45L5.9 -3.45L5.9 4L-5.9 4Z');
    assert.equal(course.shapes.find((shape) => shape.kind === 'bay').closed, true);
    assert.equal(course.shapes.find((shape) => shape.kind === 'lane_centre').closed, false);
  });
  test('drawn bottom to top by kind; an unknown kind last', () => {
    const kinds = prepared().shapes.map((shape) => shape.kind);
    assert.deepEqual(kinds, ['floor', 'bay', 'obstacle', 'junction_path', 'lane_centre', 'line', 'line', 'stop_line',
      'marker', 'place', 'speed_bump']);
    assert.deepEqual(COURSE_KINDS.slice(0, 3), ['floor', 'bay', 'obstacle']);
  });
  test('the middle of the floor, the name and what the map holds', () => {
    const course = prepared();
    close(course.centre.x, 0, 1e-9, 'x');
    close(course.centre.y, 0.275, 1e-9, 'y');
    assert.equal(course.name, 'hall');
    assert.equal(courseSummary(course), 'hall: 3 painted lines, 1 lane, 1 parking bay, 1 marker, 1 named place');
    assert.deepEqual(course.extent, { minX: -5.9, minY: -3.45, maxX: 5.9, maxY: 4 });
  });
  test('an outline the page cannot draw is left out, the rest stays', () => {
    const map = hall();
    map.shapes.push({ kind: 'line', label: '', colour: '#ffffff', width: 0.02, points: [[1, 2]] });
    map.shapes.push({ kind: 'line', label: '', colour: '#ffffff', width: 0.02, points: [[1, 2], [null, 3]] });
    map.shapes.push({ kind: 'line', label: '', colour: 'white', width: -1, points: [[1, 2], [3, 4]] });
    const course = prepareCourse(map);
    assert.equal(course.shapes.length, 12);
    const odd = course.shapes.find((shape) => shape.points[0][0] === 1 && shape.points[1][0] === 3);
    assert.equal(odd.colour, null, 'not a #rrggbb colour');
    assert.equal(odd.width, 0);
    assert.equal(prepareCourse({}), null);
  });
});

describe('when the course map is drawn', () => {
  test('the rover holds the map the page has and is placed on it: drawn', () => {
    const layer = courseLayer(ego('on_course'), prepared());
    assert.equal(layer.status, 'ok');
    assert.equal(layer.offered, true);
    assert.equal(layer.ready, true);
    assert.equal(layer.placed, true);
    assert.deepEqual(layer.pose, { frame: 'course', x: 3.6, y: -1.905, yaw: 0.524 });
    assert.equal(layer.text, 'hall: 3 painted lines, 1 lane, 1 parking bay, 1 marker, 1 named place');
    for (const mode of ['rover', 'odom', 'map', 'course']) {
      assert.deepEqual(coursePoseFor(layer, resolveView(mode, ego('on_course'))), layer.pose, mode);
    }
  });
  test('a map with another id than the rover reports is never drawn', () => {
    const other = prepareCourse({ ...hall(), id: 99 });
    const layer = courseLayer(ego('on_course'), other);
    assert.equal(layer.status, 'waiting');
    assert.equal(layer.ready, false);
    assert.equal(layer.offered, true, 'the rover holds a map: switch and view stay offered');
    for (const mode of ['rover', 'map', 'course']) {
      assert.equal(coursePoseFor(layer, resolveView(mode, ego('on_course'))), null, mode);
    }
    assert.equal(courseLayer(ego('on_course'), null).status, 'waiting');
  });
  test('a rover that reports no map shows none, also when the page still holds one', () => {
    for (const name of ['navigating', 'just_started', 'no_urdf']) {
      const layer = courseLayer(ego(name), prepared());
      assert.equal(layer.status, 'none', name);
      assert.equal(layer.offered, false, name);
      assert.equal(coursePoseFor(layer, resolveView('map', ego(name))), null, name);
    }
    // A frame without an id is no map either.
    const noId = ego('on_course');
    noId.semanticMapPose.id = 0;
    assert.equal(courseLayer(noId, prepared()).status, 'none');
    assert.equal(courseFrameOf(noId), null);
  });
  test('not placed yet: only the course view draws the map, in its own frame', () => {
    const layer = courseLayer(ego('course_not_placed'), prepared());
    assert.equal(layer.status, 'not_placed');
    assert.equal(layer.ready, true);
    assert.equal(layer.placed, false);
    assert.equal(layer.legend, 'position not known yet');
    for (const mode of ['rover', 'odom', 'map']) {
      assert.equal(coursePoseFor(layer, resolveView(mode, ego('course_not_placed'))), null, mode);
    }
    const resolved = resolveView('course', ego('course_not_placed'));
    assert.deepEqual(coursePoseFor(layer, resolved), { frame: 'course', x: 0, y: 0, yaw: 0 });
  });
  test('a map in another frame than the rover reports is not placed', () => {
    const layer = courseLayer(ego('on_course'), prepareCourse({ ...hall(), frameId: 'track' }));
    assert.equal(layer.status, 'not_placed');
    assert.equal(layer.ready, false);
    assert.match(layer.text, /the map is in track, the rover is placed in course/);
  });
});

describe('placing the course map in each view', () => {
  // A 600 x 400 plot at the 4 m zoom: 60 px per metre, the rover at (300, 240).
  const at = (mode, state = ego('on_course')) => {
    const resolved = resolveView(mode, state);
    const t = makeTransform({ width: 600, height: 400, rangeM: 4, rotation: resolved.rotation });
    const layer = courseLayer(state, prepared());
    return { t, resolved, pose: coursePoseFor(layer, resolved) };
  };
  const onScreen = ({ t, pose }, [x, y]) => {
    const b = frameToBase(pose, x, y);
    return t.toScreen(b.x, b.y);
  };
  const viaMatrix = ({ t, pose }, [x, y]) => applyMatrix(frameMatrix(pose, t), x, y);

  test('course view: the course is drawn as it is, x right and y up', () => {
    // 3.0 m left of the rover and 0.825 m above it, at 60 px per metre.
    const view = at('course');
    const [sx, sy] = onScreen(view, STOP);
    close(sx, 300 - 3.0 * 60, 1e-6, 'sx');
    close(sy, 240 - 0.825 * 60, 1e-6, 'sy');
    const [mx, my] = viaMatrix(view, STOP);
    close(mx, 120, 1e-6); close(my, 190.5, 1e-6);
    const m = frameMatrix(view.pose, view.t);
    close(m[1], 0, 1e-9, 'no turn'); close(m[2], 0, 1e-9, 'no turn');
  });
  test('rover view: the same point behind and to the left of the rover', () => {
    // In base_link: 2.185 m behind, 2.215 m left (the rover heads 0.524 rad on the course).
    const view = at('rover');
    const [mx, my] = viaMatrix(view, STOP);
    close(mx, 167.079, 1e-3, 'sx: 2.215 m left of the rover');
    close(my, 371.081, 1e-3, 'sy: 2.185 m behind it');
  });
  test('map view: the course turned by about 20 degrees', () => {
    const view = at('map');
    const [mx, my] = viaMatrix(view, STOP);
    close(mx, 113.866, 1e-3, 'sx');
    close(my, 254.292, 1e-3, 'sy');
    // The same as the course offset turned by map -> course's 19.8 degrees,
    // within the poses' rounding to a millimetre and a milliradian.
    const angle = (19.8 * Math.PI) / 180;
    const dx = Math.cos(angle) * -3.0 - Math.sin(angle) * 0.825;
    const dy = Math.sin(angle) * -3.0 + Math.cos(angle) * 0.825;
    close(mx, 300 + dx * 60, 0.5, 'turned by 19.8 degrees');
    close(my, 240 - dy * 60, 0.5, 'turned by 19.8 degrees');
    // The course's x axis points 19.8 degrees above the screen's x axis.
    const m = frameMatrix(view.pose, view.t);
    close(Math.atan2(-m[1], m[0]), angle, 1e-3, 'turn');
    // Not mirrored: the course's y axis is its x axis turned a quarter left.
    const cross = m[0] * -m[3] - -m[1] * m[2];
    assert.ok(cross > 0, 'y is left of x on screen');
  });
  test('odom view: odom = map in this sample, so the same as the map view', () => {
    const [ox, oy] = viaMatrix(at('odom'), STOP);
    const [mx, my] = viaMatrix(at('map'), STOP);
    close(ox, mx, 1e-9); close(oy, my, 1e-9);
  });
  test('the matrix puts every outline point where toScreen does, in every view', () => {
    for (const mode of ['rover', 'odom', 'map', 'course']) {
      const view = at(mode);
      for (const shape of prepared().shapes) {
        for (const point of shape.points) {
          const [ex, ey] = onScreen(view, point);
          const [mx, my] = viaMatrix(view, point);
          close(mx, ex, 1e-6, `${mode} x`);
          close(my, ey, 1e-6, `${mode} y`);
        }
      }
    }
  });
  test('the rover sits on the same spot of the course in every view', () => {
    // The rover's own point (base_link origin) is its course position.
    for (const mode of ['rover', 'odom', 'map', 'course']) {
      const view = at(mode);
      const [mx, my] = viaMatrix(view, [3.6, -1.905]);
      close(mx, view.t.ox, 1e-6, mode); close(my, view.t.oy, 1e-6, mode);
    }
  });
  test('course view without the rover\'s position: the course in its own frame, held over its middle', () => {
    const state = ego('course_not_placed');
    const resolved = resolveView('course', state);
    const course = prepared();
    const anchor = viewAnchor(resolved, true, 600, 400, course.centre);
    assert.deepEqual([anchor.sx, anchor.sy], [300, 200], 'held, even with Follow rover on');
    const t = makeTransform({ width: 600, height: 400, rangeM: 4, rotation: resolved.rotation, anchor });
    close(t.scale, 50, 1e-9);
    const pose = coursePoseFor(courseLayer(state, course), resolved);
    const [cx, cy] = applyMatrix(frameMatrix(pose, t), course.centre.x, course.centre.y);
    close(cx, 300, 1e-9); close(cy, 200, 1e-9);
    // The hall's corner (5.9, 4.0): 5.9 m right of the middle, 3.725 m above it.
    const [hx, hy] = applyMatrix(frameMatrix(pose, t), 5.9, 4.0);
    close(hx, 300 + 5.9 * 50, 1e-9); close(hy, 200 - 3.725 * 50, 1e-9);
  });
  test('course view held with the rover placed: the middle of the course stays put', () => {
    const state = ego('on_course');
    const resolved = resolveView('course', state);
    const anchor = viewAnchor(resolved, false, 600, 400, prepared().centre);
    const t = makeTransform({ width: 600, height: 400, rangeM: 4, rotation: resolved.rotation, anchor });
    const [cx, cy] = applyMatrix(frameMatrix(resolved.pose, t), 0, 0.275);
    close(cx, 300, 1e-6); close(cy, 200, 1e-6);
    // The rover is drawn where it stands: 3.6 m right of the middle, 2.18 m below it.
    close(t.ox, 300 + 3.6 * 50, 1e-6); close(t.oy, 200 + (1.905 + 0.275) * 50, 1e-6);
    // Following, the rover sits at the usual spot.
    assert.deepEqual(viewAnchor(resolved, true, 600, 400, prepared().centre), { x: 0, y: 0, sx: 300, sy: 240 });
  });
});

describe('how each kind of outline looks', () => {
  const shape = (kind, extra = {}) => ({ kind, colour: '#ebebe6', width: 0, closed: false, ...extra });
  test('painted lines in their paint colour and true width, never thinner than the floor in pixels', () => {
    const near = courseStyle(shape('line', { width: 0.02 }), 200);
    assert.equal(near.stroke, '#ebebe6');
    close(near.width, 0.02, 1e-12, 'true width at 200 px/m: 4 px');
    assert.equal(near.casing, true);
    const far = courseStyle(shape('line', { width: 0.02 }), 15);
    close(far.width, PAINT_MIN_PX / 15, 1e-12, 'zoomed out: the floor in pixels');
    const stop = courseStyle(shape('stop_line', { colour: '#d72d28', width: 0.04 }), 60);
    assert.equal(stop.stroke, '#d72d28');
    close(stop.width, STOP_LINE_MIN_PX / 60, 1e-12, '0.04 m is 2.4 px at 60 px/m: 3 px');
    close(courseStyle(shape('stop_line', { width: 0.04 }), 200).width, 0.04, 1e-12);
    assert.match(stop.className, /ego-course-stop/);
  });
  test('lane centres faint and dotted, turns through a junction fainter, in the page\'s colour', () => {
    const lane = courseStyle(shape('lane_centre'), 60);
    const turn = courseStyle(shape('junction_path'), 60);
    assert.equal(lane.className, 'ego-course-lane');
    assert.equal(turn.className, 'ego-course-junction');
    assert.equal(lane.stroke, null);
    assert.ok(lane.dash && turn.dash, 'dotted');
    assert.equal(lane.fill, false);
    // 1.6 px wide at any zoom.
    close(lane.width * 60, 1.6, 1e-9);
    close(courseStyle(shape('lane_centre'), 15).width * 15, 1.6, 1e-9);
  });
  test('bays, the floor and pillars are areas when closed', () => {
    for (const kind of ['bay', 'floor', 'obstacle']) {
      assert.equal(courseStyle(shape(kind, { closed: true }), 60).fill, true, kind);
      assert.equal(courseStyle(shape(kind, { closed: false }), 60).fill, false, `${kind} open`);
      assert.equal(courseStyle(shape(kind, { closed: true }), 60).stroke, null, `${kind}: the page's colour`);
    }
    assert.equal(courseStyle(shape('floor', { closed: true }), 60).className, 'ego-course-floor');
    assert.ok(courseStyle(shape('bay', { closed: true }), 60).dash, 'a bay\'s edge is dashed');
  });
  test('markers thick, places as a dot with a tick, an unknown kind as a thin neutral line', () => {
    close(courseStyle(shape('marker'), 60).width * 60, 4, 1e-9);
    assert.equal(courseStyle(shape('place'), 60).className, 'ego-course-place');
    const other = courseStyle(shape('speed_bump'), 60);
    assert.equal(other.className, 'ego-course-other');
    close(other.width * 60, 1, 1e-9);
    assert.equal(other.stroke, null);
    assert.equal(other.casing, false);
  });
});

describe('what the plot draws for the course map', () => {
  const drawing = (rangeM, mode = 'course') => {
    const state = ego('on_course');
    const resolved = resolveView(mode, state);
    const t = makeTransform({ width: 600, height: 400, rangeM, rotation: resolved.rotation });
    return courseDrawing(prepared(), coursePoseFor(courseLayer(state, prepared()), resolved), t);
  };
  test('every outline, painted ones with a casing under them, a dot for the place', () => {
    const { items } = drawing(4);
    const classes = items.map((item) => item.className.split(' ')[0]);
    assert.equal(classes.filter((name) => name === 'ego-course-casing').length, 3, 'two lines and the stop line');
    assert.equal(classes[0], 'ego-course-floor', 'the floor at the bottom');
    const casing = items.findIndex((item) => item.className === 'ego-course-casing');
    assert.equal(items[casing + 1].className, 'ego-course-paint', 'the paint right above its casing');
    close(items[casing].width - items[casing + 1].width, 2 / 60, 1e-12, 'one pixel either side');
    const place = items.find((item) => item.className === 'ego-course-place');
    assert.deepEqual([place.circle.cx, place.circle.cy], [-2.3, -2.2]);
    close(place.circle.r * 60, 3.5, 1e-9);
  });
  test('a marker plate shorter than a few pixels is drawn longer, centred on it', () => {
    const far = drawing(16);
    const marker = far.items.find((item) => item.className === 'ego-course-marker');
    const [x0, y0, x1, y1] = marker.d.replace('M', '').split(/L| /).map(Number);
    const t = makeTransform({ width: 600, height: 400, rangeM: 16, rotation: 0 });
    close(Math.hypot(x1 - x0, y1 - y0) * t.scale, 9, 1e-3, 'at least 9 px');
    close((x0 + x1) / 2, -1.0, 1e-3); close((y0 + y1) / 2, 3.05, 1e-3);
  });
  test('names only when zoomed in enough, places and markers first, through the page\'s label placement', () => {
    // The course view held over the whole hall at 4 m: 50 px per metre.
    const state = ego('on_course');
    const resolved = resolveView('course', state);
    const anchor = viewAnchor(resolved, false, 600, 400, prepared().centre);
    const t = makeTransform({ width: 600, height: 400, rangeM: 4, rotation: resolved.rotation, anchor });
    const { labels } = courseDrawing(prepared(), resolved.pose, t);
    assert.deepEqual(labels.map((label) => label.text), ['start', 'marker 7', 'P1', 'pillar_c', 'bump', 'hall']);
    assert.ok(labels.every((label) => label.className.includes('ego-course-label')));
    const placed = placeLabels(labels, 600, 400);
    assert.ok(placed.length >= 5, placed.map((label) => label.text).join());
    // Zoomed out to 16 m (15 px per metre) the names are left out.
    assert.ok(t.scale >= COURSE_LABEL_MIN_SCALE);
    assert.deepEqual(drawing(16).labels, []);
  });
  test('nothing without a pose or a map', () => {
    const t = plot(4);
    assert.equal(courseDrawing(null, { x: 0, y: 0, yaw: 0 }, t), null);
    assert.equal(courseDrawing(prepared(), null, t), null);
  });
});

describe('the course view in the view switch', () => {
  test('offered only while the rover holds a course map', () => {
    assert.deepEqual(viewOptions(ego('navigating')).map((option) => option.mode), ['rover', 'odom', 'map']);
    const options = viewOptions(ego('on_course'));
    assert.deepEqual(options.map((option) => option.mode), ['rover', 'odom', 'map', 'course']);
    assert.deepEqual(options[3], {
      mode: 'course', frame: 'course', label: 'course', available: true,
      title: 'course: the course map stays put, the view follows the rover',
    });
    const unplaced = viewOptions(ego('course_not_placed'))[3];
    assert.equal(unplaced.available, true, 'drawn without the rover');
    assert.match(unplaced.title, /position on it is not known yet/);
  });
  test('a course map in the map or odom frame gets no view of its own', () => {
    const inMap = ego('on_course');
    inMap.semanticMapPose.frame = 'map';
    assert.equal(viewOptions(inMap).length, 3);
    inMap.semanticMapPose.frame = 'odom';
    assert.equal(viewOptions(inMap).length, 3);
  });
  test('the course view: the rover placed, or the course in its own frame without it', () => {
    const placed = resolveView('course', ego('on_course'));
    assert.equal(placed.mode, 'course');
    assert.equal(placed.frame, 'course');
    assert.equal(placed.roverPlaced, true);
    assert.deepEqual(placed.pose, { frame: 'course', x: 3.6, y: -1.905, yaw: 0.524 });
    close(placed.rotation, 0.524);
    const unplaced = resolveView('course', ego('course_not_placed'));
    assert.equal(unplaced.mode, 'course');
    assert.equal(unplaced.roverPlaced, false);
    assert.deepEqual(unplaced.pose, { frame: 'course', x: 0, y: 0, yaw: 0 });
    assert.equal(unplaced.rotation, 0);
    assert.equal(unplaced.fallbackFrom, null);
    // The other views always have the rover placed.
    assert.equal(resolveView('map', ego('on_course')).roverPlaced, true);
    assert.equal(resolveView('rover', ego('on_course')).roverPlaced, true);
  });
  test('without a course map the course view falls back to map and says so', () => {
    const resolved = resolveView('course', ego('navigating'));
    assert.equal(resolved.mode, 'map');
    assert.equal(resolved.fallbackFrom, 'course');
    assert.equal(fallbackNote(resolved),
      'The course view is not offered: the rover holds no course map now. Showing map instead.');
    assert.equal(resolveView('course', ego('just_started')).mode, 'rover');
    assert.equal(savedView('course'), 'course');
  });
  test('the fall-back note of the other views reads as before', () => {
    assert.equal(fallbackNote(resolveView('map', ego('no_map_position'))),
      'The map view cannot be drawn: the rover has no map position now (SLAM gives no map to base_link transform). '
      + 'Showing odom instead.');
    assert.equal(fallbackNote(resolveView('map', ego('navigating'))), null);
  });
  test('the axes key, the origin glyph and the rover marker in the course view', () => {
    const resolved = resolveView('course', ego('on_course'));
    const t = turned(resolved.rotation, 8);
    assert.deepEqual(axesKey(t, resolved), { label: 'course', xAngle: 0, yAngle: -Math.PI / 2 });
    const origin = frameOriginMarker(resolved, t);
    assert.equal(origin.frame, 'course');
    assert.equal(origin.inside, true);
    // The course origin is 3.6 m left of the rover and 1.905 m above it.
    close(origin.sx, t.ox - 3.6 * t.scale, 1e-6); close(origin.sy, t.oy - 1.905 * t.scale, 1e-6);
    assert.equal(roverMarkerLabel({ inside: false, sx: 10, sy: 10, distanceM: 2.5, pointerAngle: Math.PI }, t, 'the middle').text,
      'rover 2.5 m from the middle');
  });
  test('the driven trail and the costmap are placed in the course view like in any other', () => {
    const state = ego('on_course');
    const resolved = resolveView('course', state);
    const t = turned(resolved.rotation, 4);
    // The trail is kept in odom and drawn in base_link: a point 1 m behind
    // the rover in odom is drawn 1 m behind it, along its course heading.
    const behind = { ...state.odomPose };
    behind.x -= Math.cos(behind.yaw);
    behind.y -= Math.sin(behind.yaw);
    const line = trailInBase([{ ...behind, t: 0 }, { ...state.odomPose, t: 1 }], state);
    const [sx, sy] = t.toScreen(line.x[0], line.y[0]);
    close(sx, t.ox - Math.cos(0.524) * t.scale, 1e-3); close(sy, t.oy + Math.sin(0.524) * t.scale, 1e-3);
  });
});

describe('goals in the course view', () => {
  const state = () => ego('on_course');
  const courseView = () => {
    const resolved = resolveView('course', state());
    return { resolved, t: makeTransform({ width: 600, height: 400, rangeM: 4, rotation: resolved.rotation }) };
  };
  test('a click fixes the goal in the course frame, and it goes out in that frame', () => {
    const { t } = courseView();
    // The stop line's start on screen: (120, 190.5).
    const anchor = goalAnchor(120, 190.5, t, state(), 'course');
    assert.equal(anchor.frame, 'course');
    close(anchor.x, 0.6, 1e-9); close(anchor.y, -1.08, 1e-9);
    // Dragged to the right on screen: facing along the course's x axis.
    const goal = goalWithHeading(anchor, { sx: 120, sy: 190.5 }, { sx: 160, sy: 190.5 }, t, state());
    close(goal.yaw, 0, 1e-9);
    // As it goes over the wire (JSON has no -0).
    assert.deepEqual(JSON.parse(JSON.stringify(goalCommandParams(goal))),
      { latitude: 0.6, longitude: -1.08, altitude: 0, yaw_deg: 0, frame_id: 'course' });
    const shown = pendingGoalView(goal, state(), t);
    assert.equal(shown.placed, true);
    close(shown.sx, 120, 1e-6); close(shown.sy, 190.5, 1e-6);
    assert.match(shown.text, / · in course$/);
  });
  test('the frame each view sends goals in', () => {
    const t = plot();
    const s = state();
    assert.equal(fixedFrameOf(s, null).frame, 'map', 'rover view: map');
    assert.equal(fixedFrameOf(s, 'odom').frame, 'odom');
    assert.equal(fixedFrameOf(s, 'map').frame, 'map');
    assert.equal(fixedFrameOf(s, 'course').frame, 'course');
    assert.equal(goalAnchor(t.ox, t.oy, t, s, 'course').frame, 'course');
  });
  test('without the rover\'s position on the course there is no course goal', () => {
    const s = ego('course_not_placed');
    assert.equal(poseIn(s, 'course'), null);
    // fixedFrameOf would fall back to map: the page keeps the goal tool off
    // in this view (resolveView says the rover is not placed).
    assert.equal(resolveView('course', s).roverPlaced, false);
    const goal = { frame: 'course', x: 0.6, y: -1.08, yaw: 0 };
    const shown = pendingGoalView(goal, s, plot());
    assert.equal(shown.placed, false);
    assert.match(shown.text, /position in course is unknown now/);
  });
});

describe('the card with a course map', () => {
  test('placed: the course position and the map in the readouts, no note', () => {
    const card = buildEgoView({ ego: ego('on_course'), link: LIVE, course: prepared() });
    assert.equal(card.course.status, 'ok');
    assert.equal(card.coursePosition, 'x 3.60  y -1.91  30°');
    assert.ok(!card.notes.some((note) => note.topic === 'course'));
  });
  test('not placed yet: a plain note', () => {
    const card = buildEgoView({ ego: ego('course_not_placed'), link: LIVE, course: prepared() });
    assert.equal(card.coursePosition, 'not known yet');
    const note = card.notes.find((item) => item.topic === 'course');
    assert.equal(note.tone, 'idle');
    assert.ok(note.text.startsWith(`${COURSE_NOT_PLACED}:`), note.text);
    assert.match(note.text, /drawn only in the course view, without the rover/);
    // Before the page has the map there is nothing to say about it yet.
    assert.ok(!buildEgoView({ ego: ego('course_not_placed'), link: LIVE }).notes.some((item) => item.topic));
  });
  test('a rover without a course map: the card is as before', () => {
    for (const name of Object.keys(samples).filter((key) => !key.startsWith('on_course') && !key.startsWith('course_'))) {
      const card = buildEgoView({ ego: ego(name), link: LIVE, course: prepared() });
      assert.equal(card.course.offered, false, name);
      assert.equal(card.coursePosition, null, name);
      assert.deepEqual(card.notes, view(name).notes, name);
    }
  });
});
