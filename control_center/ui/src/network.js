// Rover network: turns a health message into what the "Network" card shows.
//
// Plain functions without React, so the rules run under `node --test`
// (ui/test/network.test.js).
//
// The rover is on its home Wi-Fi or on its own network (design D6).
// rover-network.service on the rover decides which; the operator only chooses
// the mode, and the rover reports both as health.network. Older rover software
// sends no health.network, and neither does a rover whose network service
// reports nothing: the page then shows no Network card.
//
// A change of network cuts the page's connection to the rover for a while,
// E-STOP and Disarm included. So a mode can only be chosen while the rover is
// disarmed and telemetry is live (the backend's gate refuses the same,
// cc/safety_gate.py), and only after a confirm step that says what happens and
// where to reconnect.
//
// health.network is proto3 JSON: a field that is "" or 0 is not sent at all.

// The rover's own network (NetworkManager profile rover-ap, 10.43.0.1/24) and
// the Control Center the rover serves on it.
export const ROVER_NETWORK_ADDRESS = '10.43.0.1';
export const ROVER_PAGE_URL = `http://${ROVER_NETWORK_ADDRESS}:8080`;

// The operator's choices (SetNetworkMode.mode), in the order shown.
export const NETWORK_CHOICES = [
  { mode: 'auto', label: 'Automatic', text: "The default. Home Wi-Fi when it is in range, otherwise the rover's own network." },
  { mode: 'rover', label: 'Rover network', text: "Always the rover's own network." },
  { mode: 'home', label: 'Home Wi-Fi only', text: "Never the rover's own network." },
];

const NOT_LIVE = 'Available once telemetry from the rover is live.';
// Same words as the backend's refusal.
const ARMED = 'Disarm before changing the Wi-Fi: the page loses its connection while the rover switches.';

// The last request's outcome, where it needs a look ("ok" and "" do not).
const LAST_RESULTS = {
  reverted: { tone: 'warn', text: 'The last change was undone: the rover went back by itself.' },
  failed: { tone: 'crit', text: 'The last change failed.' },
  refused: { tone: 'warn', text: 'The rover refused the last change.' },
};

// Pieces of the confirm texts.
const LOSES_CONNECTION = 'The page loses its connection.';
// The proto names the rover's own network only while the rover is on it, so
// before a change to it the page cannot give its name.
const JOIN_ROVER = `Join the rover's own Wi-Fi and open ${ROVER_PAGE_URL}.`;
const ROVER_TRIAL = 'If no device joins within 3 minutes, the rover goes back by itself.';
const OPEN_AT_HOME = 'Open it again over the home Wi-Fi / Tailscale.';
const HOME_TRIAL = 'If the rover cannot join the home Wi-Fi within 90 seconds, it starts its own network again.';

const countOf = (n, word) => `${n} ${word}${n === 1 ? '' : 's'}`;

// The rover's network state, or null when it reports none: older software,
// no network service, or a state that names neither the mode nor the active
// network (same rule as the backend, cc/network.py).
export function getNetwork(health) {
  const network = health?.network;
  if (!network || typeof network !== 'object') return null;
  return network.mode || network.active ? network : null;
}

// The network the rover is on, as one line.
function stateOf(network) {
  const ssid = network.ssid || '';
  const address = network.address || '';
  switch (network.active) {
    case 'home':
      return {
        tone: 'ok',
        tag: 'HOME WI-FI',
        text: `Home Wi-Fi${ssid ? ` ${ssid}` : ''}${address ? ` (${address})` : ''}`,
      };
    case 'rover':
      return {
        tone: 'ok',
        tag: 'ROVER NETWORK',
        text: `Rover network${ssid ? ` "${ssid}"` : ''} (${address || ROVER_NETWORK_ADDRESS}), `
          + `${countOf(network.clients ?? 0, 'device')} joined`,
      };
    case 'switching':
      return { tone: 'accent', tag: 'SWITCHING', text: 'Switching...' };
    case 'none':
      return { tone: 'warn', tag: 'NO WI-FI', text: 'No Wi-Fi' };
    default:
      return { tone: 'idle', tag: null, text: 'Wi-Fi state unknown' };
  }
}

// After a change the rover goes back by itself unless the change holds: a
// device joins its own network, or the home Wi-Fi connects. Which one depends
// on where the change leads, also while the rover is still switching.
function countdownOf(network) {
  const seconds = network.revertInS ?? 0;
  if (!(seconds > 0)) return '';
  const toRoverNetwork = network.active === 'rover'
    || (network.active === 'switching' && network.mode === 'rover');
  const unless = toRoverNetwork ? 'a device joins' : 'the home Wi-Fi connects';
  return `Switching back in ${seconds} s unless ${unless}.`;
}

// What choosing `mode` does, for the confirm step: { interrupts, text }.
// interrupts: the page loses its connection. The page reaches the rover over
// the network that is active; with none active it reaches the rover some
// other way (a cable), which a change of Wi-Fi does not cut.
export function confirmFor(network, mode) {
  const active = network?.active || '';
  const say = (interrupts, ...sentences) => ({ interrupts, text: sentences.join(' ') });

  if (mode === 'auto') {
    if (active === 'home') {
      return say(false, 'No interruption expected: the rover stays on the home Wi-Fi.',
        'If the home Wi-Fi is gone for a minute, it starts its own network.');
    }
    if (active === 'rover') {
      return say(false, 'No interruption expected: the rover keeps its own network while a device is joined.',
        'With no device joined, it changes to the home Wi-Fi when that is in range.');
    }
    return say(false, 'The rover joins the home Wi-Fi when it is in range, otherwise it starts its own network.');
  }
  if (mode === 'rover') {
    if (active === 'rover') {
      return say(false, 'No interruption expected: the rover stays on its own network.',
        'It no longer changes to the home Wi-Fi by itself.');
    }
    if (active === 'none') return say(false, 'The rover starts its own network.', JOIN_ROVER, ROVER_TRIAL);
    return say(true, LOSES_CONNECTION, JOIN_ROVER, ROVER_TRIAL);
  }
  if (mode === 'home') {
    if (active === 'home') {
      return say(false, 'No interruption expected: the rover stays on the home Wi-Fi.',
        'It no longer starts its own network when the home Wi-Fi is gone.');
    }
    if (active === 'none') {
      return say(false, 'The rover joins the home Wi-Fi when it is in range. It does not start its own network.');
    }
    // Leaving its own network is on trial: the rover comes back to it.
    return say(true, LOSES_CONNECTION, OPEN_AT_HOME, ...(active === 'rover' ? [HOME_TRIAL] : []));
  }
  return say(false, '');
}

// What the "Network" card shows for a health message, or null for no card.
//   health  the latest health message from /ws/health (or null)
//   link    { live, everLive, ageS }: whether telemetry is arriving right now
// Returns { state, tag, tagTone, mode, modeLabel, detail, countdown,
//           lastResult, choices, canChoose, disabledReason }.
export function buildNetworkView({ health, link }) {
  const network = getNetwork(health);
  if (!network) return null;

  const state = stateOf(network);
  const mode = network.mode || '';
  const current = NETWORK_CHOICES.find((choice) => choice.mode === mode);

  // Same order as the backend's gate: telemetry first, then armed.
  let disabledReason = '';
  if (!link?.live) disabledReason = NOT_LIVE;
  else if (health?.px4?.armed) disabledReason = ARMED;

  return {
    state: { tone: state.tone, text: state.text },
    tag: state.tag,
    tagTone: state.tone,
    mode,
    modeLabel: current ? current.label : (mode || '–'),
    detail: network.detail || '',
    countdown: countdownOf(network),
    lastResult: LAST_RESULTS[network.lastResult] || null,
    choices: NETWORK_CHOICES.map((choice) => ({
      ...choice,
      current: choice.mode === mode,
      confirm: confirmFor(network, choice.mode),
    })),
    canChoose: disabledReason === '',
    disabledReason,
  };
}
