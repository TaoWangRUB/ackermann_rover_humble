// Tests of the Network card logic (src/network.js). Run from ui/: node --test
//
// The health messages come from control_center/tests/health_samples.py, stored
// as the JSON the page really receives (proto3 JSON from the backend) together
// with the backend gate's answer to a change of the Wi-Fi mode.

import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { describe, test } from 'node:test';

import {
  NETWORK_CHOICES, ROVER_PAGE_URL, buildNetworkView, confirmFor, getNetwork,
} from '../src/network.js';

const samples = JSON.parse(
  readFileSync(new URL('../../tests/fixtures/health_samples.json', import.meta.url), 'utf8'),
);

const LIVE = { live: true, everLive: true, ageS: 0 };
const LOST = { live: false, everLive: true, ageS: 12 };
const NEVER = { live: false, everLive: false, ageS: null };

const health = (name) => structuredClone(samples[name].health);
const viewOf = (message, link = LIVE) => buildNetworkView({ health: message, link });
const view = (name, link = LIVE) => viewOf(health(name), link);
// A message with the network state replaced (the rest from a disarmed rover).
const withNetwork = (network) => ({ ...health('network_home'), network });

const ARMED = 'Disarm before changing the Wi-Fi: the page loses its connection while the rover switches.';
const NOT_LIVE = 'Available once telemetry from the rover is live.';

describe('the card is there only when the rover reports its network', () => {
  test('older rover software and a rover without the network service: no card', () => {
    const withoutNetwork = Object.keys(samples).filter((name) => !('network' in samples[name].health));
    assert.ok(withoutNetwork.includes('legacy_ready') && withoutNetwork.includes('ready'));
    for (const name of withoutNetwork) {
      assert.equal(view(name), null, name);
      assert.equal(view(name, LOST), null, name);
    }
  });

  test('a network state without content counts as none', () => {
    assert.deepEqual(samples.network_empty.health.network, {});
    assert.equal(getNetwork(samples.network_empty.health), null);
    assert.equal(view('network_empty'), null);
  });

  test('nothing received yet', () => {
    assert.equal(viewOf(null, NEVER), null);
    assert.equal(viewOf({}, NEVER), null);
  });

  test('a state with only the mode or only the active network is shown', () => {
    assert.notEqual(viewOf(withNetwork({ mode: 'auto' })), null);
    assert.notEqual(viewOf(withNetwork({ active: 'none' })), null);
  });

  test('the card stays with the last known state when telemetry stops', () => {
    const v = view('network_home', LOST);
    assert.equal(v.state.text, 'Home Wi-Fi HomeNet (192.168.0.42)');
    assert.equal(v.canChoose, false);
  });
});

describe('which network the rover is on', () => {
  test('home Wi-Fi with its name and the rover\'s address on it', () => {
    const v = view('network_home');
    assert.deepEqual(v.state, { tone: 'ok', text: 'Home Wi-Fi HomeNet (192.168.0.42)' });
    assert.deepEqual([v.tag, v.tagTone], ['HOME WI-FI', 'ok']);
  });

  test('home Wi-Fi without a name or an address', () => {
    assert.equal(viewOf(withNetwork({ mode: 'auto', active: 'home' })).state.text, 'Home Wi-Fi');
  });

  test('rover network with one device joined', () => {
    const v = view('network_rover');
    assert.deepEqual(v.state, { tone: 'ok', text: 'Rover network "rover" (10.43.0.1), 1 device joined' });
    assert.equal(v.tag, 'ROVER NETWORK');
  });

  test('rover network: no device (0 is left out of the JSON) and several', () => {
    assert.equal(view('network_waiting_for_device').state.text, 'Rover network "rover" (10.43.0.1), 0 devices joined');
    const several = withNetwork({ mode: 'rover', active: 'rover', ssid: 'rover', address: '10.43.0.1', clients: 3 });
    assert.equal(viewOf(several).state.text, 'Rover network "rover" (10.43.0.1), 3 devices joined');
  });

  test('rover network without an address shows the one it always has', () => {
    assert.equal(viewOf(withNetwork({ mode: 'rover', active: 'rover' })).state.text,
      'Rover network (10.43.0.1), 0 devices joined');
  });

  test('switching', () => {
    const v = view('network_switching');
    assert.deepEqual(v.state, { tone: 'accent', text: 'Switching...' });
    assert.equal(v.tag, 'SWITCHING');
  });

  test('no Wi-Fi', () => {
    const v = view('network_none');
    assert.deepEqual(v.state, { tone: 'warn', text: 'No Wi-Fi' });
    assert.equal(v.tag, 'NO WI-FI');
  });

  test('a state this page does not know', () => {
    const v = viewOf(withNetwork({ mode: 'auto', active: 'something-new' }));
    assert.deepEqual(v.state, { tone: 'idle', text: 'Wi-Fi state unknown' });
    assert.equal(v.tag, null);
  });
});

describe('mode, detail, countdown, last result', () => {
  test('the mode and the rover\'s detail', () => {
    const v = view('network_rover');
    assert.equal(v.mode, 'rover');
    assert.equal(v.modeLabel, 'Rover network');
    assert.equal(v.detail, 'The rover offers its own network.');
    assert.equal(view('network_home').modeLabel, 'Automatic');
    assert.equal(view('network_none').modeLabel, 'Home Wi-Fi only');
    assert.equal(view('network_home').detail, '');
  });

  test('a mode this page does not know is shown as sent; none sent is a dash', () => {
    assert.equal(viewOf(withNetwork({ mode: 'test', active: 'home' })).modeLabel, 'test');
    assert.equal(viewOf(withNetwork({ active: 'home' })).modeLabel, '–');
  });

  test('countdown on the rover network: a device joining keeps it', () => {
    assert.equal(view('network_waiting_for_device').countdown,
      'Switching back in 170 s unless a device joins.');
  });

  test('countdown on the way to the home Wi-Fi: the home Wi-Fi connecting keeps it', () => {
    assert.equal(view('network_switching').countdown,
      'Switching back in 85 s unless the home Wi-Fi connects.');
  });

  test('countdown while still switching to the rover network', () => {
    const message = withNetwork({ mode: 'rover', active: 'switching', revertInS: 178 });
    assert.equal(viewOf(message).countdown, 'Switching back in 178 s unless a device joins.');
  });

  test('no countdown when revertInS is 0 (left out of the JSON)', () => {
    for (const name of ['network_home', 'network_rover', 'network_reverted', 'network_none']) {
      assert.equal('revertInS' in samples[name].health.network, false, name);
      assert.equal(view(name).countdown, '', name);
    }
  });

  test('last result: reverted, failed and refused are shown', () => {
    assert.deepEqual(view('network_reverted').lastResult,
      { tone: 'warn', text: 'The last change was undone: the rover went back by itself.' });
    const failed = withNetwork({ mode: 'auto', active: 'home', lastResult: 'failed' });
    assert.deepEqual(viewOf(failed).lastResult, { tone: 'crit', text: 'The last change failed.' });
    const refused = withNetwork({ mode: 'auto', active: 'home', lastResult: 'refused' });
    assert.deepEqual(viewOf(refused).lastResult, { tone: 'warn', text: 'The rover refused the last change.' });
  });

  test('last result: ok and none are not shown', () => {
    assert.equal(samples.network_rover.health.network.lastResult, 'ok');
    assert.equal(view('network_rover').lastResult, null);
    assert.equal(view('network_home').lastResult, null);
  });
});

describe('the three choices', () => {
  test('Automatic, Rover network, Home Wi-Fi only, in this order', () => {
    assert.deepEqual(view('network_home').choices.map((c) => [c.mode, c.label]),
      [['auto', 'Automatic'], ['rover', 'Rover network'], ['home', 'Home Wi-Fi only']]);
    assert.deepEqual(NETWORK_CHOICES.map((c) => c.text), [
      "The default. Home Wi-Fi when it is in range, otherwise the rover's own network.",
      "Always the rover's own network.",
      "Never the rover's own network.",
    ]);
  });

  test('the current mode is marked, and only that one', () => {
    const current = (name) => view(name).choices.filter((c) => c.current).map((c) => c.mode);
    assert.deepEqual(current('network_home'), ['auto']);
    assert.deepEqual(current('network_rover'), ['rover']);
    assert.deepEqual(current('network_none'), ['home']);
    assert.deepEqual(viewOf(withNetwork({ active: 'home' })).choices.filter((c) => c.current), []);
  });
});

describe('confirm step: what happens and where to reconnect', () => {
  const confirm = (name, mode) => view(name).choices.find((c) => c.mode === mode).confirm;

  test('to the rover network from the home Wi-Fi', () => {
    assert.deepEqual(confirm('network_home', 'rover'), {
      interrupts: true,
      text: 'The page loses its connection. Join the rover\'s own Wi-Fi and open http://10.43.0.1:8080. '
        + 'If no device joins within 3 minutes, the rover goes back by itself.',
    });
    assert.equal(ROVER_PAGE_URL, 'http://10.43.0.1:8080');
  });

  test('to the home Wi-Fi from the rover network', () => {
    assert.deepEqual(confirm('network_rover', 'home'), {
      interrupts: true,
      text: 'The page loses its connection. Open it again over the home Wi-Fi / Tailscale. '
        + 'If the rover cannot join the home Wi-Fi within 90 seconds, it starts its own network again.',
    });
  });

  test('automatic while on the home Wi-Fi: no interruption expected', () => {
    assert.deepEqual(confirm('network_reverted', 'auto'), {
      interrupts: false,
      text: 'No interruption expected: the rover stays on the home Wi-Fi. '
        + 'If the home Wi-Fi is gone for a minute, it starts its own network.',
    });
  });

  test('automatic while on the rover network: it stays while a device is joined', () => {
    const { interrupts, text } = confirm('network_rover', 'auto');
    assert.equal(interrupts, false);
    assert.match(text, /^No interruption expected: the rover keeps its own network while a device is joined\./);
  });

  test('the network the rover is already on: no interruption', () => {
    const toRover = confirm('network_waiting_for_device', 'rover');
    assert.equal(toRover.interrupts, false);
    assert.match(toRover.text, /^No interruption expected: the rover stays on its own network\./);
    const toHome = confirm('network_home', 'home');
    assert.equal(toHome.interrupts, false);
    assert.equal(toHome.text, 'No interruption expected: the rover stays on the home Wi-Fi. '
      + 'It no longer starts its own network when the home Wi-Fi is gone.');
  });

  test('while switching: the page may lose its connection either way', () => {
    assert.equal(confirm('network_switching', 'rover').interrupts, true);
    assert.deepEqual(confirm('network_switching', 'home'), {
      interrupts: true,
      text: 'The page loses its connection. Open it again over the home Wi-Fi / Tailscale.',
    });
  });

  test('with no Wi-Fi the page is not on the Wi-Fi, so nothing cuts it off', () => {
    assert.deepEqual(confirm('network_none', 'rover'), {
      interrupts: false,
      text: 'The rover starts its own network. Join the rover\'s own Wi-Fi and open http://10.43.0.1:8080. '
        + 'If no device joins within 3 minutes, the rover goes back by itself.',
    });
    assert.equal(confirm('network_none', 'auto').interrupts, false);
  });

  test('every choice that cuts the connection says where to reconnect', () => {
    for (const name of Object.keys(samples)) {
      const v = view(name);
      if (!v) continue;
      for (const choice of v.choices) {
        if (!choice.confirm.interrupts) continue;
        assert.match(choice.confirm.text, /^The page loses its connection\. /, `${name} ${choice.mode}`);
        assert.match(choice.confirm.text, /http:\/\/10\.43\.0\.1:8080|home Wi-Fi \/ Tailscale/, `${name} ${choice.mode}`);
      }
    }
  });

  test('an unknown mode gets no text', () => {
    assert.deepEqual(confirmFor({ active: 'home' }, 'ap'), { interrupts: false, text: '' });
  });
});

describe('choosing is refused where the backend gate refuses', () => {
  test('disarmed with live telemetry: choosing is possible', () => {
    const v = view('network_home');
    assert.equal(v.canChoose, true);
    assert.equal(v.disabledReason, '');
  });

  test('armed: disabled, with the reason', () => {
    const v = view('network_armed');
    assert.equal(v.canChoose, false);
    assert.equal(v.disabledReason, ARMED);
    assert.equal(v.disabledReason, samples.network_armed.set_network_mode.reason);
  });

  test('without live telemetry: disabled, with the reason, before armed (as the gate)', () => {
    for (const link of [LOST, NEVER]) {
      for (const name of ['network_home', 'network_armed']) {
        const v = view(name, link);
        assert.equal(v.canChoose, false, name);
        assert.equal(v.disabledReason, NOT_LIVE, name);
      }
    }
  });

  test('every sample with a network: the card agrees with the gate', () => {
    const withNetwork = Object.entries(samples).filter(([name]) => view(name) !== null);
    assert.ok(withNetwork.length >= 6);
    for (const [name, sample] of withNetwork) {
      assert.equal(view(name).canChoose, sample.set_network_mode.allowed, name);
    }
  });
});
