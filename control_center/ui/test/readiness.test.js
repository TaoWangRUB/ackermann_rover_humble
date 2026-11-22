// Tests of the Drive readiness logic (src/readiness.js). Run from ui/: node --test
//
// The health messages come from control_center/tests/health_samples.py, stored
// as the JSON the page really receives (proto3 JSON from the backend) together
// with the backend arm gate's answer to each message.

import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  armAllowed, buildReadinessView, cameraBrightness, getReadiness, isExternalMode, isTooDark,
} from '../src/readiness.js';

const samples = JSON.parse(
  readFileSync(new URL('../../tests/fixtures/health_samples.json', import.meta.url), 'utf8'),
);

const LIVE = { live: true, everLive: true, ageS: 0 };
const LOST = { live: false, everLive: true, ageS: 12 };
const NEVER = { live: false, everLive: false, ageS: null };

const health = (name) => structuredClone(samples[name].health);
const viewOf = (message, link = LIVE) => buildReadinessView({ health: message, link });
const view = (name, link = LIVE) => viewOf(health(name), link);
const step = (v, key) => v.steps.find((s) => s.key === key);
const marks = (v) => v.steps.map((s) => s.mark);
const actions = (v) => v.steps.filter((s) => s.action).map((s) => `${s.key}:${s.action.type}`);

describe('the Arm button follows the backend arm gate', () => {
  // Where the page is stricter than the gate, and why.
  const PAGE_IS_STRICTER = {
    legacy_hold: 'the page wants an active drive mode before it offers Arm, as it always did',
    legacy_armed: 'an armed rover gets Disarm on the page, not Arm',
  };

  for (const [name, sample] of Object.entries(samples)) {
    test(`${name}: gate ${sample.arm.allowed ? 'accepts' : 'refuses'}`, () => {
      const v = view(name);
      if (name in PAGE_IS_STRICTER) {
        assert.equal(sample.arm.allowed, true);
        assert.equal(v.canArm, false, PAGE_IS_STRICTER[name]);
      } else {
        assert.equal(v.canArm, sample.arm.allowed);
      }
      // The Arm button exists exactly when canArm says so.
      assert.equal(actions(v).includes('arm:arm'), v.canArm);
    });
  }

  test('Arm is never offered where the gate refuses', () => {
    for (const [name, sample] of Object.entries(samples)) {
      if (!sample.arm.allowed) assert.equal(view(name).canArm, false, name);
    }
  });

  test('Arm is never offered without live telemetry', () => {
    for (const name of Object.keys(samples)) {
      assert.equal(view(name, LOST).canArm, false, name);
      assert.equal(view(name, NEVER).canArm, false, name);
    }
  });

  test('a listed blocker refuses even if readyToArm is set', () => {
    const message = health('check_battery_dark');
    message.readiness.state = 'READY';
    message.readiness.readyToArm = true;
    assert.equal(armAllowed(message.readiness), false);
    assert.equal(viewOf(message).canArm, false);
  });

  test('readyToArm left out of the JSON means not ready', () => {
    const message = health('ready');
    delete message.readiness.readyToArm;
    assert.equal(armAllowed(message.readiness), false);
    const v = viewOf(message);
    assert.equal(v.canArm, false);
    assert.equal(step(v, 'checks').text, 'The rover reports that it is not ready to arm.');
    assert.equal(v.banner.state, 'Not ready');
  });

  test('never in a mode that is not a drive mode, whatever the verdict says', () => {
    const message = health('ready');
    message.px4.navState = 0;
    message.px4.navStateLabel = 'MANUAL';
    message.readiness.driveModeState = 'operator';
    const v = viewOf(message);
    assert.equal(v.canArm, false);
    assert.equal(v.banner.state, 'Not ready');
    assert.equal(v.banner.text, 'Next: drive mode.');
  });

  test('never while the flight controller is not connected', () => {
    const message = health('ready');
    delete message.px4.connected;
    assert.equal(viewOf(message).canArm, false);
  });
});

describe('banner', () => {
  test('STARTING: how many parts are still starting', () => {
    assert.deepEqual(view('starting').banner, {
      tone: 'accent',
      state: 'Starting up',
      text: '5 parts are still starting: Drive mode, Flight controller, Depth camera, Map, Navigation.',
      disarm: false,
    });
  });

  test('STARTING with one part, and with none listed', () => {
    const message = health('starting');
    message.readiness.items = message.readiness.items.slice(0, 1);
    assert.equal(viewOf(message).banner.text, '1 part is still starting: Drive mode.');
    delete message.readiness.items;
    assert.equal(viewOf(message).banner.text, 'The rover is still starting.');
  });

  test('READY', () => {
    assert.deepEqual(view('ready').banner, {
      tone: 'ok',
      state: 'Ready to arm',
      text: 'Arm only while someone is watching the rover.',
      disarm: false,
    });
  });

  test('CHECK: the first part, what is wrong, what to do, and how many more', () => {
    assert.deepEqual(view('check_battery_dark').banner, {
      tone: 'warn',
      state: 'Check needed · Battery',
      text: 'The drive battery is empty or not connected. Connect a charged battery. 1 more below.',
      disarm: false,
    });
  });

  test('CHECK names the blocker that needs the operator, not the one being fixed', () => {
    // The part being restarted is first in the message.
    assert.equal(samples.check_with_recovery.health.readiness.items[0].healing, true);
    const banner = view('check_with_recovery').banner;
    assert.equal(banner.state, 'Check needed · Battery');
    assert.equal(banner.text, 'The drive battery is empty or not connected. Connect a charged battery.');
  });

  test('RECOVERING: what the rover is fixing', () => {
    assert.deepEqual(view('recovering').banner, {
      tone: 'accent',
      state: 'Please wait · Depth camera',
      text: 'The rover is restarting the depth camera. No action is needed. Wait until it is ready.',
      disarm: false,
    });
  });

  test('RECOVERING without an item', () => {
    const message = health('recovering');
    delete message.readiness.items;
    const v = viewOf(message);
    assert.equal(v.banner.state, 'Please wait');
    assert.equal(v.banner.text, 'The rover is fixing a problem by itself.');
    assert.equal(step(v, 'checks').text, 'The rover is fixing a problem by itself.');
    assert.equal(step(v, 'checks').mark, 'WAIT');
  });

  test('ARMED', () => {
    assert.deepEqual(view('armed_with_warning').banner, {
      tone: 'warn',
      state: 'Armed · ready to drive',
      text: 'Send a goal or enable manual drive. Disarm when you are done.',
      disarm: false,
    });
  });

  test('armed in a mode this page cannot drive', () => {
    const banner = view('armed_in_manual').banner;
    assert.equal(banner.state, 'Armed');
    assert.equal(banner.text,
      'The rover is armed in Manual. This page cannot drive it in that mode. Disarm when you are done.');
  });

  test('the banner and the gate name the same reason', () => {
    for (const [name, sample] of Object.entries(samples)) {
      const v = view(name);
      if (!v.banner.state.startsWith('Check needed · ') || !sample.health.px4.connected) continue;
      const part = v.banner.state.replace('Check needed · ', '');
      const text = v.banner.text.replace(/ \d+ more below\.$/, '');
      assert.equal(`${part}: ${text}`, sample.arm.reason, name);
    }
  });

  test('link lost while armed stays exactly as it was', () => {
    for (const name of ['armed_with_warning', 'armed_in_manual', 'legacy_armed']) {
      assert.deepEqual(view(name, LOST).banner, {
        tone: 'crit',
        state: 'Link lost · last state armed',
        text: 'The rover may still be armed. E-STOP and Disarm are still sent if the network allows.',
        disarm: true,
      }, name);
    }
  });
});

describe('steps', () => {
  test('ready: four checks done, Arm is next', () => {
    const v = view('ready');
    assert.deepEqual(marks(v), ['OK', 'OK', 'OK', 'OK', 'NEXT']);
    assert.deepEqual(v.steps.map((s) => s.name),
      ['Telemetry link', 'Flight controller', 'Drive mode', 'Pre-arm checks', 'Arm']);
    assert.deepEqual(actions(v), ['arm:arm']);
    assert.equal(step(v, 'mode').text, 'RoverManual is active.');
    assert.equal(step(v, 'checks').text, 'All checks pass.');
  });

  test('pre-arm checks list every blocker with part, message and action', () => {
    const v = view('check_battery_dark');
    assert.deepEqual(marks(v), ['OK', 'OK', 'OK', 'CHECK', '···']);
    const checks = step(v, 'checks');
    assert.equal(checks.tone, 'warn');
    assert.deepEqual(checks.items.map(({ part, message, action }) => ({ part, message, action })), [
      {
        part: 'Battery',
        message: 'The drive battery is empty or not connected.',
        action: 'Connect a charged battery.',
      },
      {
        part: 'Lighting',
        message: 'It is too dark for the cameras.',
        action: 'Switch on a light or move the rover into the light.',
      },
    ]);
    assert.deepEqual(actions(v), []);
  });

  test('a blocker without an action is listed with part and message', () => {
    const [item] = step(view('check_px4_preflight'), 'checks').items;
    assert.equal(item.part, 'Flight controller');
    assert.equal(item.action, '');
  });

  test('blockers that need the operator come before the ones being fixed', () => {
    const checks = step(view('check_with_recovery'), 'checks');
    assert.equal(checks.mark, 'CHECK');
    assert.deepEqual(checks.items.map((item) => [item.part, item.healing]),
      [['Battery', false], ['Depth camera', true]]);
  });

  test('only blockers being fixed: wait, nothing to check', () => {
    const v = view('recovering');
    assert.deepEqual(marks(v), ['OK', 'OK', 'OK', 'WAIT', '···']);
    assert.equal(step(v, 'checks').tone, 'accent');
    assert.equal(step(v, 'checks').items[0].action, 'No action is needed. Wait until it is ready.');
  });

  test('a blocker being fixed says so even when the rover sent no action', () => {
    const message = health('recovering');
    delete message.readiness.items[0].action;
    assert.equal(step(viewOf(message), 'checks').items[0].action, 'The rover is fixing this by itself.');
  });

  test('starting: the parts are listed, what to do is said once', () => {
    const v = view('starting');
    assert.deepEqual(marks(v), ['OK', 'OK', 'WAIT', 'WAIT', '···']);
    const checks = step(v, 'checks');
    assert.equal(checks.text, 'No action is needed. Starting takes a few minutes after power-on.');
    assert.deepEqual(checks.items.map((item) => item.part),
      ['Drive mode', 'Flight controller', 'Depth camera', 'Map', 'Navigation']);
    assert.ok(checks.items.every((item) => item.starting && item.action === ''));
    assert.deepEqual(v.notes, []);
  });

  test('flight controller not connected', () => {
    const v = view('check_px4_link');
    assert.deepEqual(marks(v), ['OK', 'CHECK', 'WAIT', 'CHECK', '···']);
    assert.equal(step(v, 'px4').text, 'The flight controller is not connected.');
    assert.equal(step(v, 'mode').text, 'Waiting for the flight controller.');
    assert.equal(step(v, 'checks').items[0].part, 'Flight controller');
    assert.deepEqual(actions(v), []);
  });

  test('flight controller not connected yet while the rover starts', () => {
    const message = health('starting');
    delete message.px4.connected;
    const px4 = step(viewOf(message), 'px4');
    assert.equal(px4.mark, 'WAIT');
    assert.equal(px4.text, 'The flight controller is not connected yet.');
  });

  test('armed: Disarm instead of Arm, blockers still listed', () => {
    const v = view('armed_with_warning');
    assert.deepEqual(marks(v), ['OK', 'OK', 'OK', 'OK', 'OK']);
    assert.deepEqual(actions(v), ['arm:disarm']);
    assert.equal(step(v, 'arm').text, 'Armed. The motor is live.');

    const manual = view('armed_in_manual');
    assert.deepEqual(marks(manual), ['OK', 'OK', 'CHECK', 'CHECK', 'OK']);
    assert.deepEqual(actions(manual), ['arm:disarm']);
    assert.equal(step(manual, 'checks').items[0].action, 'Disarm before driving from the Control Center.');
  });
});

describe('drive mode step', () => {
  const mode = (name) => step(view(name), 'mode');

  test('active', () => {
    assert.deepEqual([mode('ready').mark, mode('ready').text], ['OK', 'RoverManual is active.']);
  });

  test('another external mode shows under the name PX4 gives it', () => {
    const message = health('ready');
    message.px4.navState = 24;
    message.px4.navStateLabel = 'EXTERNAL2';
    message.readiness.driveModeState = 'operator';
    assert.equal(step(viewOf(message), 'mode').text, 'EXTERNAL2 is active.');
  });

  test('selecting: no click', () => {
    const selecting = mode('drive_mode_selecting');
    assert.deepEqual([selecting.mark, selecting.tone, selecting.text, selecting.action],
      ['WAIT', 'accent', 'The rover is selecting RoverManual.', null]);
  });

  test('rc: the mode switch chooses', () => {
    const rc = mode('drive_mode_rc');
    assert.deepEqual([rc.mark, rc.tone, rc.action], ['CHECK', 'warn', null]);
    assert.equal(rc.text,
      "The remote control's mode switch chooses the drive mode. Put it in the middle position.");
  });

  test('rc without a remote control: Activate is offered', () => {
    const message = health('drive_mode_rc');
    delete message.px4.rcConnected;
    const rc = step(viewOf(message), 'mode');
    assert.equal(rc.text,
      'The rover leaves the drive mode to the remote control, but it receives none. Activate RoverManual here.');
    assert.deepEqual(rc.action, { type: 'activate', mode: 'RoverManual' });
  });

  test('operator: a mode chosen by hand is left alone', () => {
    const operator = mode('drive_mode_operator');
    assert.deepEqual([operator.mark, operator.action], ['CHECK', null]);
    assert.equal(operator.text, 'Manual was chosen by hand or with the remote control. The rover leaves it alone.');
  });

  test('armed in another mode', () => {
    const armed = mode('armed_in_manual');
    assert.deepEqual([armed.mark, armed.action], ['CHECK', null]);
    assert.equal(armed.text, 'Armed in Manual. The rover does not change the mode while armed.');
  });

  test('waiting for the flight controller', () => {
    const message = health('drive_mode_selecting');
    message.readiness.driveModeState = 'waiting';
    const waiting = step(viewOf(message), 'mode');
    assert.deepEqual([waiting.mark, waiting.text, waiting.action],
      ['WAIT', 'Waiting for the flight controller.', null]);
  });

  test('failed: Activate as a fallback, the rover\'s detail only on hover', () => {
    const failed = mode('drive_mode_failed');
    assert.equal(failed.mark, 'CHECK');
    assert.equal(failed.text, 'The rover could not select RoverManual. It keeps trying. You can also activate it here.');
    assert.equal(failed.detail, 'attempt 11, no effect, retrying every 10 s, PX4 answered: denied');
    assert.deepEqual(failed.action, { type: 'activate', mode: 'RoverManual' });
  });

  test('off: Activate as a fallback', () => {
    const off = mode('drive_mode_off');
    assert.equal(off.mark, 'NEXT');
    assert.equal(off.text, 'This rover does not select its drive mode by itself. Activate RoverManual here.');
    assert.deepEqual(off.action, { type: 'activate', mode: 'RoverManual' });
  });

  test('nothing reported: Activate as a fallback', () => {
    const silent = mode('drive_mode_not_reported');
    assert.equal(silent.mark, 'NEXT');
    assert.equal(silent.text,
      'No drive mode is active: the flight controller is in Hold. Activate RoverManual here.');
    assert.deepEqual(silent.action, { type: 'activate', mode: 'RoverManual' });
  });

  test('the fallback activates the mode the rover names', () => {
    const message = health('drive_mode_off');
    message.readiness.driveMode = 'Rover Speed Steering';
    assert.deepEqual(step(viewOf(message), 'mode').action, { type: 'activate', mode: 'Rover Speed Steering' });
  });

  test('Activate is offered in no other state', () => {
    const withButton = Object.keys(samples).filter((name) => actions(view(name)).includes('mode:activate'));
    assert.deepEqual(withButton.sort(),
      ['drive_mode_failed', 'drive_mode_not_reported', 'drive_mode_off', 'legacy_hold']);
  });
});

describe('below the steps', () => {
  test('warnings do not block and are shown with what to do', () => {
    const v = view('ready_with_warning');
    assert.equal(v.canArm, true);
    assert.deepEqual(v.notes, [{
      kind: 'warning',
      tone: 'warn',
      code: 'NAVIGATION',
      part: 'Navigation',
      text: 'The rover cannot drive to a goal by itself. Wait a few minutes. '
        + 'If this stays, switch the rover off, wait 10 seconds and switch it on again.',
    }]);
  });

  test('warnings stay visible when armed', () => {
    assert.deepEqual(view('armed_with_warning').notes.map((note) => [note.kind, note.part]),
      [['warning', 'Navigation']]);
  });

  test('warnings are shown next to blockers', () => {
    assert.deepEqual(view('recovering').notes.map((note) => note.part), ['Map', 'Navigation']);
  });

  test('a part still starting that does not block is shown as such', () => {
    const v = view('ready_still_starting');
    assert.equal(v.canArm, true);
    assert.deepEqual(v.notes, [{
      kind: 'starting', tone: 'idle', code: 'NAVIGATION', part: 'Navigation', text: 'Navigation is still starting.',
    }]);
  });

  test('a severity this page does not know is shown and does not block', () => {
    const message = health('ready');
    message.readiness.items = [{ code: 'NEW', severity: 'notice', part: 'Rover', message: 'Something new.' }];
    const v = viewOf(message);
    assert.equal(v.canArm, true);
    assert.deepEqual(v.notes.map((note) => [note.kind, note.text]), [['warning', 'Something new.']]);
  });

  test('bench mode', () => {
    const v = view('ready_bench');
    assert.equal(v.benchMode, true);
    assert.equal(v.canArm, true);
    assert.deepEqual(v.notes.map((note) => [note.kind, note.part]), [['warning', 'Battery'], ['warning', 'Lighting']]);
    assert.equal(view('ready').benchMode, false);
  });
});

describe('rover without a readiness verdict (older software)', () => {
  test('ready to arm: as before', () => {
    const v = view('legacy_ready');
    assert.equal(v.legacy, true);
    assert.deepEqual(marks(v), ['OK', 'OK', 'OK', 'OK', 'NEXT']);
    assert.deepEqual(v.steps.map((s) => s.text), [
      'Rover telemetry is arriving.',
      'PX4 connected, heartbeat 120 ms old.',
      'EXTERNAL1 is active.',
      'PX4 reports ready to arm.',
      'Arm only while someone is watching the rover.',
    ]);
    assert.deepEqual(v.banner, { tone: 'idle', state: 'Not ready', text: 'Next: arm.', disarm: false });
    assert.deepEqual(actions(v), ['arm:arm']);
    assert.deepEqual(v.notes, []);
    assert.equal(v.benchMode, false);
  });

  test('no drive mode: Activate, later steps wait', () => {
    const v = view('legacy_hold');
    assert.deepEqual(marks(v), ['OK', 'OK', 'NEXT', '···', '···']);
    assert.equal(step(v, 'mode').text, 'PX4 is in AUTO_LOITER. Activate a rover mode.');
    assert.deepEqual(step(v, 'mode').action, { type: 'activate', mode: 'RoverManual' });
    assert.equal(v.banner.text, 'Next: drive mode.');
    assert.deepEqual(v.steps.map((s) => s.status), ['done', 'done', 'current', 'pending', 'pending']);
  });

  test('pre-arm checks failing: one line, PX4 gives no reason', () => {
    const v = view('legacy_checks_failing');
    assert.deepEqual(marks(v), ['OK', 'OK', 'OK', 'NEXT', '···']);
    assert.equal(step(v, 'checks').text, 'PX4 pre-arm checks are failing.');
    assert.deepEqual(step(v, 'checks').items, []);

    const message = health('legacy_checks_failing');
    message.px4.errorMsg = 'Battery low';
    assert.equal(step(viewOf(message), 'checks').text, 'Battery low');
  });

  test('flight controller not connected', () => {
    const message = health('legacy_ready');
    delete message.px4.connected;
    const v = viewOf(message);
    assert.deepEqual(marks(v), ['OK', 'NEXT', '···', '···', '···']);
    assert.equal(step(v, 'px4').text, 'PX4 not connected. Check the XRCE agent pane and the serial cable.');
  });

  test('armed', () => {
    const v = view('legacy_armed');
    assert.deepEqual(marks(v), ['OK', 'OK', 'OK', 'OK', 'OK']);
    assert.equal(v.banner.state, 'Armed · ready to drive');
    assert.deepEqual(actions(v), ['arm:disarm']);
  });

  test('a verdict without a state counts as none', () => {
    assert.deepEqual(samples.empty_readiness.health.readiness, {});
    assert.equal(getReadiness(samples.empty_readiness.health), null);
    assert.equal(view('empty_readiness').legacy, true);
    assert.deepEqual(view('empty_readiness').steps, view('legacy_ready').steps);
  });
});

describe('telemetry not arriving', () => {
  test('nothing received yet', () => {
    for (const message of [null, {}]) {
      const v = viewOf(message, NEVER);
      assert.deepEqual(marks(v), ['NEXT', '···', '···', '···', '···']);
      assert.equal(step(v, 'link').text,
        'Waiting for the rover. After switching on it needs a few minutes. If nothing arrives, check the network.');
      assert.deepEqual(v.banner, { tone: 'idle', state: 'Not ready', text: 'Next: telemetry link.', disarm: false });
      assert.deepEqual(actions(v), []);
    }
  });

  test('lost: the last verdict is old and is not shown as current', () => {
    const v = view('ready_with_warning', LOST);
    assert.deepEqual(marks(v), ['NEXT', '···', '···', '···', '···']);
    assert.equal(step(v, 'link').text,
      'No telemetry for 12 s. Check that the rover is switched on and in network range.');
    assert.equal(v.banner.state, 'Not ready');
    assert.deepEqual(v.notes, []);
    assert.deepEqual(actions(v), []);
    assert.equal(v.legacy, false);
  });

  test('lost with blockers: none of them is listed as current', () => {
    const v = view('check_battery_dark', LOST);
    assert.ok(v.steps.every((s) => s.items.length === 0));
    assert.equal(step(v, 'checks').status, 'pending');
  });
});

describe('camera brightness', () => {
  const camera = (name, id) => samples[name].health.cameras.find((cam) => cam.cameraId === id);

  test('measured by a rover that sends the verdict', () => {
    assert.equal(cameraBrightness(samples.ready.health, camera('ready', 'd435i')), 26);
    assert.equal(cameraBrightness(samples.check_battery_dark.health, camera('check_battery_dark', 'd435i')), 0.25);
  });

  test('-1 is "not measured"', () => {
    assert.equal(camera('ready', 't265').brightness, -1);
    assert.equal(cameraBrightness(samples.ready.health, camera('ready', 't265')), null);
  });

  test('a black image is 0, which the JSON leaves out', () => {
    const message = health('check_battery_dark');
    delete message.cameras[0].brightness;
    assert.equal(cameraBrightness(message, message.cameras[0]), 0);
  });

  test('older rover software does not measure it', () => {
    assert.equal(cameraBrightness(samples.legacy_ready.health, camera('legacy_ready', 'd435i')), null);
  });

  test('too dark, as a blocker or as a warning in bench mode', () => {
    assert.equal(isTooDark(samples.check_battery_dark.health), true);
    assert.equal(isTooDark(samples.ready_bench.health), true);
    assert.equal(isTooDark(samples.ready.health), false);
    assert.equal(isTooDark(samples.legacy_ready.health), false);
    assert.equal(isTooDark(null), false);
  });
});

describe('external modes', () => {
  test('nav_state 23 to 30', () => {
    assert.equal(isExternalMode({ navState: 22 }), false);
    assert.equal(isExternalMode({ navState: 23 }), true);
    assert.equal(isExternalMode({ navState: 30 }), true);
    assert.equal(isExternalMode({ navState: 31 }), false);
    // nav_state 0 (Manual) is left out of the JSON.
    assert.equal(isExternalMode({}), false);
    assert.equal(isExternalMode(undefined), false);
  });
});
