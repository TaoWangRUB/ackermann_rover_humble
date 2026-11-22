// Drive readiness: turns a health message into what the "Drive readiness" card shows.
//
// Plain functions without React, so the rules run under `node --test`
// (ui/test/readiness.test.js).
//
// A rover with current software sends its own verdict (health.readiness): a
// state, readyToArm and a list of reasons in plain words. The page shows that
// verdict. A rover with older software sends none, and the page then checks
// the same things as before the verdict existed.
//
// The health object is proto3 JSON: a field that is false, 0, "" or an empty
// list is not sent at all, so every read here has to cope with a missing key.

// PX4 nav_state values of the external (ROS 2) modes, EXTERNAL1..EXTERNAL8.
export const EXTERNAL_MODE_MIN = 23;
export const EXTERNAL_MODE_MAX = 30;
// Drive mode of the rover when it does not name one itself.
export const DEFAULT_MODE = 'RoverManual';

const BLOCKER = 'blocker';
const STARTING = 'starting';

const STEP_NAMES = {
  link: 'Telemetry link',
  px4: 'Flight controller',
  mode: 'Drive mode',
  checks: 'Pre-arm checks',
  arm: 'Arm',
};

// What a step is about, shown while it waits for an earlier step.
const STEP_HINTS = {
  link: 'Telemetry from the rover.',
  px4: 'The flight controller is connected.',
  mode: 'A rover drive mode is active.',
  checks: 'Nothing blocks arming.',
  arm: 'Arm only while someone is watching the rover.',
};

// A step that is not done yet is one of three kinds:
//   next   the operator's next step
//   check  something the operator has to look at
//   wait   the rover is working on it
const KINDS = {
  next: { tone: 'accent', mark: 'NEXT' },
  check: { tone: 'warn', mark: 'CHECK' },
  wait: { tone: 'accent', mark: 'WAIT' },
};

const ARM_TEXT = 'Arm only while someone is watching the rover.';
const ARMED_TEXT = 'Armed. The motor is live.';

const doneStep = (key, text, action = null) => ({
  key, name: STEP_NAMES[key], status: 'done', tone: 'ok', mark: 'OK', text, items: [], action,
});
const pendingStep = (key) => ({
  key, name: STEP_NAMES[key], status: 'pending', tone: 'idle', mark: '···', text: STEP_HINTS[key], items: [], action: null,
});
// detail: technical detail for whoever looks after the rover, shown on hover.
const currentStep = (key, kind, text, extra = {}) => ({
  key, name: STEP_NAMES[key], status: 'current', ...KINDS[kind], text, items: [], action: null, detail: '', ...extra,
});

export function isExternalMode(px4) {
  const navState = px4?.navState ?? 0;
  return navState >= EXTERNAL_MODE_MIN && navState <= EXTERNAL_MODE_MAX;
}

// The rover's verdict, or null when the rover sends none (older software) or
// one without a state.
export function getReadiness(health) {
  const readiness = health?.readiness;
  return readiness && typeof readiness.state === 'string' && readiness.state !== '' ? readiness : null;
}

function normaliseItem(item) {
  return {
    code: item?.code || '',
    severity: item?.severity || '',
    part: item?.part || '',
    message: item?.message || '',
    action: item?.action || '',
    healing: !!item?.healing,
  };
}

function itemsOf(readiness) {
  return Array.isArray(readiness?.items) ? readiness.items.map(normaliseItem) : [];
}

// Blockers in the order the operator should read them: the ones that need the
// operator first, then the ones the rover is fixing itself (healing).
function orderedBlockers(items) {
  const found = items.filter((item) => item.severity === BLOCKER);
  return [...found.filter((item) => !item.healing), ...found.filter((item) => item.healing)];
}

// Same rule as the backend's arm gate (cc/readiness.py, arm_allowed): the
// rover says it is ready, and it lists no blocker.
export function armAllowed(readiness) {
  return readiness?.readyToArm === true && orderedBlockers(itemsOf(readiness)).length === 0;
}

// "<message> <action>" without the empty pieces.
const sentence = (item) => [item.message, item.action].filter(Boolean).join(' ');

// Plain names for the PX4 modes an operator can run into.
const MODE_LABELS = { MANUAL: 'Manual', AUTO_LOITER: 'Hold', OFFBOARD: 'Offboard' };
const modeLabel = (px4) => MODE_LABELS[px4.navStateLabel] || px4.navStateLabel || 'an unknown mode';

function linkText(link) {
  if (link.live) return 'Rover telemetry is arriving.';
  if (link.everLive) {
    return `No telemetry for ${link.ageS} s. Check that the rover is switched on and in network range.`;
  }
  return 'Waiting for the rover. After switching on it needs a few minutes. If nothing arrives, check the network.';
}

// Image brightness (0..255) of a camera, or null when it is not measured.
// A rover that sends the verdict measures it and sends -1 for a camera it
// cannot measure; an exact 0 is not sent at all (proto3 JSON), so a missing
// value is a black image there. Older rover software sends nothing.
export function cameraBrightness(health, camera) {
  if (!getReadiness(health)) return null;
  const value = camera?.brightness ?? 0;
  return typeof value === 'number' && value >= 0 ? value : null;
}

// True when the rover reports that it is too dark (as a blocker or a warning).
export function isTooDark(health) {
  return itemsOf(getReadiness(health)).some((item) => item.code === 'TOO_DARK');
}

// ── Banners ──────────────────────────────────────────────────────────

// Losing the link while armed is the one case the operator must not miss.
function lostWhileArmedBanner(link, px4) {
  if (link.live || !px4.armed) return null;
  return {
    tone: 'crit',
    state: 'Link lost · last state armed',
    text: 'The rover may still be armed. E-STOP and Disarm are still sent if the network allows.',
    disarm: true,
  };
}

function armedBanner(inDriveMode, px4) {
  if (inDriveMode) {
    return {
      tone: 'warn',
      state: 'Armed · ready to drive',
      text: 'Send a goal or enable manual drive. Disarm when you are done.',
      disarm: false,
    };
  }
  return {
    tone: 'warn',
    state: 'Armed',
    text: `The rover is armed in ${modeLabel(px4)}. This page cannot drive it in that mode. Disarm when you are done.`,
    disarm: false,
  };
}

function notReadyBanner(steps) {
  const next = steps.find((step) => step.status !== 'done');
  return {
    tone: 'idle',
    state: 'Not ready',
    text: next ? `Next: ${next.name.toLowerCase()}.` : '',
    disarm: false,
  };
}

function startingBanner(starting) {
  const parts = [...new Set(starting.map((item) => item.part).filter(Boolean))];
  let text = 'The rover is still starting.';
  if (parts.length === 1) text = `1 part is still starting: ${parts[0]}.`;
  if (parts.length > 1) text = `${parts.length} parts are still starting: ${parts.join(', ')}.`;
  return { tone: 'accent', state: 'Starting up', text, disarm: false };
}

// ── The sequence: one step after the other ───────────────────────────
// Used for a rover without a verdict, and whenever telemetry is not arriving
// (the last verdict is then old, and the sequence stops at the first step).

function sequenceView({ link, px4, extMode, readiness }) {
  const checks = [
    { key: 'link', ok: link.live, text: linkText(link) },
    {
      key: 'px4',
      ok: !!px4.connected,
      text: px4.connected
        ? `PX4 connected, heartbeat ${px4.heartbeatAgeMs ?? 0} ms old.`
        : 'PX4 not connected. Check the XRCE agent pane and the serial cable.',
    },
    {
      key: 'mode',
      ok: extMode,
      text: extMode
        ? `${px4.navStateLabel} is active.`
        : `PX4 is in ${px4.navStateLabel || 'an unknown mode'}. Activate a rover mode.`,
      action: { type: 'activate', mode: DEFAULT_MODE },
    },
    {
      key: 'checks',
      ok: !!px4.armable || !!px4.armed,
      text: (px4.armable || px4.armed)
        ? 'PX4 reports ready to arm.'
        : (px4.errorMsg || 'PX4 pre-arm checks are failing.'),
    },
    {
      key: 'arm',
      ok: !!px4.armed,
      text: px4.armed ? ARMED_TEXT : ARM_TEXT,
      action: { type: 'arm' },
    },
  ];
  const currentIndex = checks.findIndex((check) => !check.ok);
  const ready = currentIndex === -1;

  const steps = checks.map((check, index) => {
    if (ready || index < currentIndex) {
      return doneStep(check.key, check.text, check.key === 'arm' ? { type: 'disarm' } : null);
    }
    if (index === currentIndex) {
      return currentStep(check.key, 'next', check.text, { action: check.action || null });
    }
    return pendingStep(check.key);
  });

  return {
    legacy: !readiness,
    benchMode: !!readiness?.benchMode,
    banner: lostWhileArmedBanner(link, px4) || (ready ? armedBanner(true, px4) : notReadyBanner(steps)),
    steps,
    notes: [],
    canArm: !ready && checks[currentIndex].key === 'arm',
  };
}

// ── The verdict: what the rover itself reports ───────────────────────

function flightControllerStep({ px4, state }) {
  if (px4.connected) return doneStep('px4', 'The flight controller is connected.');
  if (state === 'STARTING') return currentStep('px4', 'wait', 'The flight controller is not connected yet.');
  return currentStep('px4', state === 'RECOVERING' ? 'wait' : 'check', 'The flight controller is not connected.');
}

// What the rover is doing about its drive mode. The rover selects the mode
// itself; "Activate" is only offered where that does not happen.
function driveModeStep({ px4, extMode, readiness }) {
  const modeState = readiness.driveModeState || '';
  const mode = readiness.driveMode || DEFAULT_MODE;
  const label = modeLabel(px4);

  if (extMode) {
    // Another external mode than the rover's own shows under PX4's name for it.
    const active = modeState === 'active' ? mode : (px4.navStateLabel || mode);
    return doneStep('mode', `${active} is active.`);
  }
  if (!px4.connected) return currentStep('mode', 'wait', 'Waiting for the flight controller.');

  const activate = { action: { type: 'activate', mode } };
  switch (modeState) {
    case 'selecting':
      return currentStep('mode', 'wait', `The rover is selecting ${mode}.`);
    case 'waiting':
      return currentStep('mode', 'wait', 'Waiting for the flight controller.');
    case 'rc':
      // rcConnected is also false when the flight controller does not report
      // the remote control. The rover then says "Press Activate", so the
      // button has to be here.
      if (!px4.rcConnected) {
        return currentStep('mode', 'check',
          `The rover leaves the drive mode to the remote control, but it receives none. Activate ${mode} here.`,
          activate);
      }
      return currentStep('mode', 'check',
        "The remote control's mode switch chooses the drive mode. Put it in the middle position.");
    case 'operator':
      return currentStep('mode', 'check',
        `${label} was chosen by hand or with the remote control. The rover leaves it alone.`);
    case 'armed':
      return currentStep('mode', 'check', `Armed in ${label}. The rover does not change the mode while armed.`);
    case 'failed':
      // The rover's detail is for whoever looks after the rover ("attempt 11,
      // no effect, ..., PX4 answered: denied"): shown on hover, not in the text.
      return currentStep('mode', 'check',
        `The rover could not select ${mode}. It keeps trying. You can also activate it here.`,
        { ...activate, detail: readiness.driveModeDetail || '' });
    case 'off':
      return currentStep('mode', 'next',
        `This rover does not select its drive mode by itself. Activate ${mode} here.`, activate);
    default:
      // Nothing reported, or "active" while PX4 is in another mode.
      return currentStep('mode', 'next',
        `No drive mode is active: the flight controller is in ${label}. Activate ${mode} here.`, activate);
  }
}

// The rover's own list of what blocks arming.
function checksStep({ px4, readiness, blocking, starting }) {
  if (blocking.length > 0) {
    const kind = blocking.some((item) => !item.healing) ? 'check' : 'wait';
    return currentStep('checks', kind, '', {
      // A blocker the rover is fixing always says so, also when the rover
      // sent no words for what to do.
      items: blocking.map((item) => ({
        ...item,
        action: item.action || (item.healing ? 'The rover is fixing this by itself.' : ''),
      })),
    });
  }
  if (readiness.state === 'STARTING') {
    if (starting.length === 0) return currentStep('checks', 'wait', 'The rover is still starting.');
    // What to do is the same for every part that is still starting, so it is
    // said once, above the list.
    const advice = [...new Set(starting.map((item) => item.action).filter(Boolean))];
    return currentStep('checks', 'wait', advice.join(' ') || 'Still starting:', {
      items: starting.map((item) => ({ ...item, action: '', starting: true })),
    });
  }
  if (readiness.readyToArm === true || px4.armed) return doneStep('checks', 'All checks pass.');
  if (readiness.state === 'RECOVERING') {
    return currentStep('checks', 'wait', 'The rover is fixing a problem by itself.');
  }
  return currentStep('checks', 'check', 'The rover reports that it is not ready to arm.');
}

function verdictBanner({ px4, extMode, readiness, blocking, starting, steps, canArm }) {
  if (px4.armed) return armedBanner(extMode, px4);
  if (canArm) return { tone: 'ok', state: 'Ready to arm', text: ARM_TEXT, disarm: false };

  if (readiness.state === 'STARTING') return startingBanner(starting);

  if (readiness.state === 'CHECK' && blocking.length > 0) {
    const first = blocking[0];
    const others = blocking.filter((item) => !item.healing).length - 1;
    const more = others > 0 ? ` ${others} more below.` : '';
    return {
      tone: 'warn',
      state: first.part ? `Check needed · ${first.part}` : 'Check needed',
      text: `${sentence(first)}${more}`,
      disarm: false,
    };
  }
  if (readiness.state === 'RECOVERING') {
    // Built like "Check needed": what the operator does, then the part.
    const first = blocking.find((item) => item.healing) || blocking[0];
    return {
      tone: 'accent',
      state: first?.part ? `Please wait · ${first.part}` : 'Please wait',
      text: (first && sentence(first)) || 'The rover is fixing a problem by itself.',
      disarm: false,
    };
  }
  return notReadyBanner(steps);
}

function verdictView({ link, px4, extMode, readiness }) {
  const items = itemsOf(readiness);
  const blocking = orderedBlockers(items);
  const starting = items.filter((item) => item.severity === STARTING);
  // A severity this page does not know is shown, and does not block.
  const warnings = items.filter((item) => item.severity !== BLOCKER && item.severity !== STARTING);

  const px4Step = flightControllerStep({ px4, state: readiness.state });
  const modeStep = driveModeStep({ px4, extMode, readiness });
  const checks = checksStep({ px4, readiness, blocking, starting });

  // Same rule as the backend's arm gate. On top of it the page wants to see
  // the flight controller and an active drive mode itself, as it always did:
  // it never offers Arm in Manual.
  const canArm = !px4.armed && armAllowed(readiness)
    && [px4Step, modeStep, checks].every((step) => step.status === 'done');

  let armStep = pendingStep('arm');
  if (px4.armed) armStep = doneStep('arm', ARMED_TEXT, { type: 'disarm' });
  else if (canArm) armStep = currentStep('arm', 'next', ARM_TEXT, { action: { type: 'arm' } });

  const steps = [doneStep('link', linkText(link)), px4Step, modeStep, checks, armStep];

  // Below the steps: what does not block arming. Parts that are still
  // starting are listed there unless the pre-arm step already shows them.
  const startingShownInStep = checks.items.some((item) => item.starting);
  const notes = [
    ...warnings.map((item) => ({
      kind: 'warning', tone: 'warn', code: item.code, part: item.part, text: sentence(item),
    })),
    ...(startingShownInStep ? [] : starting).map((item) => ({
      kind: 'starting', tone: 'idle', code: item.code, part: item.part, text: item.message || 'Still starting.',
    })),
  ];

  return {
    legacy: false,
    benchMode: !!readiness.benchMode,
    banner: verdictBanner({ px4, extMode, readiness, blocking, starting, steps, canArm }),
    steps,
    notes,
    canArm,
  };
}

// What the "Drive readiness" card shows for a health message.
//   health  the latest health message from /ws/health (or null)
//   link    { live, everLive, ageS }: whether telemetry is arriving right now
// Returns { legacy, benchMode, banner, steps, notes, canArm }.
export function buildReadinessView({ health, link }) {
  const px4 = health?.px4 || {};
  const extMode = isExternalMode(px4);
  const readiness = getReadiness(health);
  if (!readiness || !link.live) return sequenceView({ link, px4, extMode, readiness });
  return verdictView({ link, px4, extMode, readiness });
}
