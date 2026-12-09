import React, {
  createContext, useCallback, useContext, useEffect, useRef, useState,
} from 'react';
import {
  DEFAULT_MODE, buildReadinessView, cameraBrightness, getReadiness, isExternalMode, isTooDark,
} from './readiness';
import { buildNetworkView } from './network';
import {
  COST_CLASS_TEXT, COURSE_NOT_PLACED, DEFAULT_RANGE_M, DEFAULT_VIEW, EGO_RANGES_M, PREDICT_HORIZON_S, appendTrail,
  arrowPoints, axesKey, baseToFrame, buildEgoView, costmapClassAt, costmapDrawing, courseDrawing, coursePoseFor,
  decodeCostmapCells, describePoint, fallbackNote, fixedFrameOf, frameOriginLabel, frameOriginMarker, goalAnchor,
  goalCommandParams, goalWithHeading, pendingGoalView, prepareCourse, resolveView, roverMarker, roverMarkerLabel,
  savedFollow, savedView, semanticMapOf, trailInBase, viewAnchor,
  goalLabel, goalMarker, lastHeading, makeTransform, nearestPoint, placeLabels, rangeRings,
  roverShapes, savedRange, svgPoints, tipLabel, zoomIn, zoomOut,
} from './ego';

const WS_PROTO = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
const WS_BASE = `${WS_PROTO}//${window.location.host}`;

// Telemetry counts as live while new health messages keep arriving within this window.
const LINK_TIMEOUT_MS = 3000;

const PX4_MODES = [
  { name: 'RoverManual', label: 'RoverManual', desc: 'Open loop: speed sets throttle, turn rate sets steering. Used by Nav2.' },
  { name: 'Rover Speed Steering', label: 'Speed / Steering', desc: 'PX4 holds the speed; steering is direct.' },
  { name: 'Rover Speed Attitude', label: 'Speed / Attitude', desc: 'PX4 holds the speed and the heading.' },
  { name: 'Rover Speed Rate', label: 'Speed / Rate', desc: 'PX4 holds the speed and the turn rate.' },
];

const ALERT_TEXT = {
  PX4_HEARTBEAT_LOST: 'Flight controller heartbeat lost',
  PX4_BATTERY_CRITICAL: 'Battery critical',
  PX4_BATTERY_LOW: 'Battery low',
  JETSON_CPU_HOT: 'Onboard computer is hot',
  HW_THROTTLE_THERMAL: 'Onboard computer throttled: too hot',
  HW_THROTTLE_POWER: 'Onboard computer throttled: low power',
  JETSON_RAM_HIGH: 'Onboard memory almost full',
  JETSON_DISK_LOW: 'Onboard disk almost full',
  SLAM_LATE: 'Map position is late',
  NET_DROP: 'Telemetry messages dropped',
  NAV2_GOAL_ERROR: 'Navigation goal failed',
  NAV2_REVERSING: 'Navigation is driving backward',
};
const CAMERA_ALERT_TEXT = {
  DISCONNECTED: 'camera disconnected',
  STUTTER: 'camera frames stuttering',
  DEPTH_QUALITY: 'depth image mostly empty',
};

function describeAlert(code) {
  if (ALERT_TEXT[code]) return ALERT_TEXT[code];
  const match = /^(.*)_(DISCONNECTED|STUTTER|DEPTH_QUALITY)$/.exec(code);
  if (match) return `${match[1].toUpperCase()} ${CAMERA_ALERT_TEXT[match[2]]}`;
  return code;
}

function alertTone(code) {
  return /(DISCONNECTED|HEARTBEAT_LOST|CRITICAL|GOAL_ERROR)/.test(code) ? 'crit' : 'warn';
}

const num = (value, digits = 1, fallback = '–') => (
  typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : fallback
);

// ── Hooks ────────────────────────────────────────────────────────────

function useWebSocket(path, initialUrl = null) {
  const [data, setData] = useState(null);
  const wsRef = useRef(null);

  useEffect(() => {
    let cancelled = false;
    let backoff = 1000;

    const fetchInitial = async () => {
      if (!initialUrl) return;
      try {
        const response = await fetch(initialUrl);
        if (!response.ok) return;
        const payload = await response.json();
        if (!cancelled && payload) {
          setData((current) => current ?? (payload.health ?? payload));
        }
      } catch {
        // Best-effort bootstrap only; live updates come from the WebSocket.
      }
    };

    const connect = () => {
      const ws = new WebSocket(`${WS_BASE}${path}`);
      wsRef.current = ws;
      ws.onopen = () => { backoff = 1000; };
      ws.onmessage = (e) => setData(JSON.parse(e.data));
      ws.onclose = () => {
        if (!cancelled) {
          setTimeout(connect, backoff);
          backoff = Math.min(backoff * 2, 30000);
        }
      };
      ws.onerror = (err) => {
        console.error('WebSocket error:', path, err);
        ws.close();
      };
    };

    fetchInitial();
    connect();
    return () => {
      cancelled = true;
      wsRef.current?.close();
    };
  }, [initialUrl, path]);

  return data;
}

// The server replays its cached health on connect, so a message only proves the
// link is alive when its seq differs from the previous one.
function useLinkState(health) {
  const lastSeqRef = useRef(null);
  const [freshAt, setFreshAt] = useState(0);
  const [now, setNow] = useState(() => Date.now());

  useEffect(() => {
    if (!health) return;
    const seq = health.seq ?? 0;
    if (lastSeqRef.current !== null && seq !== lastSeqRef.current) setFreshAt(Date.now());
    lastSeqRef.current = seq;
  }, [health]);

  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), 500);
    return () => clearInterval(timer);
  }, []);

  const ageMs = freshAt ? now - freshAt : null;
  return {
    live: ageMs !== null && ageMs < LINK_TIMEOUT_MS,
    everLive: freshAt > 0,
    ageS: ageMs === null ? null : Math.max(0, Math.round(ageMs / 1000)),
  };
}

// Theme: ?theme=dark|light in the URL wins (kiosk displays), then the saved
// choice, then the operating system setting ("auto").
function useTheme() {
  const [theme, setTheme] = useState(() => {
    const fromUrl = new URLSearchParams(window.location.search).get('theme');
    if (fromUrl === 'dark' || fromUrl === 'light') return fromUrl;
    try { return localStorage.getItem('cc-theme') || 'auto'; } catch { return 'auto'; }
  });
  useEffect(() => {
    const root = document.documentElement;
    if (theme === 'auto') root.removeAttribute('data-theme');
    else root.setAttribute('data-theme', theme);
    try { localStorage.setItem('cc-theme', theme); } catch { /* storage unavailable */ }
  }, [theme]);
  const cycle = () => setTheme((t) => (t === 'auto' ? 'light' : t === 'light' ? 'dark' : 'auto'));
  return [theme, cycle];
}

// ── Commands and toasts ──────────────────────────────────────────────

const CommandContext = createContext({ send: async () => false, notify: () => {} });
const useCommands = () => useContext(CommandContext);

function useToasts() {
  const [toasts, setToasts] = useState([]);
  const dismiss = useCallback((id) => setToasts((list) => list.filter((t) => t.id !== id)), []);
  // sticky: stays until dismissed, for results the operator must act on.
  const notify = useCallback((text, tone = 'crit', sticky = false) => {
    const id = `${Date.now()}-${Math.random().toString(16).slice(2)}`;
    setToasts((list) => [...list.slice(-3), { id, text, tone }]);
    if (!sticky) setTimeout(() => dismiss(id), 7000);
  }, [dismiss]);
  return { toasts, notify, dismiss };
}

function Toasts({ toasts, dismiss }) {
  return (
    <div className="toasts" role="status" aria-live="polite">
      {toasts.map((t) => (
        <div key={t.id} className={`toast tone-${t.tone}`}>
          <span>{t.text}</span>
          <button type="button" aria-label="Dismiss" onClick={() => dismiss(t.id)}>×</button>
        </div>
      ))}
    </div>
  );
}

// ── Small building blocks ────────────────────────────────────────────

// stale: the card shows telemetry, and telemetry is not arriving. Its values are
// then the last ones received, so mark them instead of presenting them as current.
function Card({ title, tag, tagTone, wide, stale, className = '', children }) {
  const shownTag = stale ? 'LAST KNOWN' : tag;
  const shownTone = stale ? 'warn' : tagTone;
  return (
    <section className={`card ${wide ? 'wide' : ''} ${stale ? 'is-stale' : ''} ${className}`}>
      <div className="card-head">
        <h2 className="card-title">{title}</h2>
        {shownTag && <span className={`tag ${shownTone ? `tone-${shownTone}` : ''}`}>{shownTag}</span>}
      </div>
      {children}
    </section>
  );
}

const hwTag = (mode) => (mode === 'hw' ? 'HW' : mode === 'mock' ? 'MOCK' : null);

function Row({ label, value, unit, tone = 'idle' }) {
  return (
    <div className={`kv-row tone-${tone}`}>
      <span>{label}</span>
      <span className="kv-value">{value}{unit && <span className="unit">{unit}</span>}</span>
    </div>
  );
}

function Meter({ value, max = 100, tone = 'accent' }) {
  const pct = Math.max(0, Math.min(100, ((value ?? 0) / max) * 100));
  return <div className={`meter tone-${tone}`}><i style={{ width: `${pct}%` }} /></div>;
}

const yesNo = (flag) => (flag ? 'Yes' : 'No');

// Two clicks within three seconds: a deliberate action without a modal dialog.
function ConfirmButton({ label, confirmLabel, onConfirm, disabled, className = 'btn btn-primary' }) {
  const [pending, setPending] = useState(false);
  const timerRef = useRef(null);
  useEffect(() => () => clearTimeout(timerRef.current), []);
  const click = () => {
    if (pending) {
      clearTimeout(timerRef.current);
      setPending(false);
      onConfirm();
    } else {
      setPending(true);
      timerRef.current = setTimeout(() => setPending(false), 3000);
    }
  };
  return (
    <button type="button" className={pending ? 'btn btn-danger' : className} disabled={disabled} onClick={click}>
      {pending ? confirmLabel : label}
    </button>
  );
}

// ── Status bar ───────────────────────────────────────────────────────

function batteryTone(pct) {
  if (pct < 20) return 'crit';
  if (pct < 40) return 'warn';
  return 'ok';
}

function Vital({ label, value, tone = 'idle' }) {
  return (
    <div className={`vital tone-${tone}`}>
      <span className="label">{label}</span>
      <span className="vital-value">{value}</span>
    </div>
  );
}

function TopBar({ link, health, px4, extMode, theme, cycleTheme }) {
  const { send, notify } = useCommands();
  const healthTone = { OK: 'ok', WARN: 'warn', ERROR: 'crit' }[health?.overallHealth] || 'idle';
  const batteryPct = px4.batteryRemainingPct ?? 0;
  const linkValue = link.live ? 'LIVE' : link.everLive ? `LOST ${link.ageS} s` : 'WAITING';
  return (
    <header className="topbar">
      <div className="topbar-inner">
        <div className="brand">
          <span className="brand-name">Rover Control Center</span>
          <span className="brand-sub">seq {health?.seq ?? '–'}</span>
        </div>
        <div className="vitals">
          <Vital label="Link" value={linkValue} tone={link.live ? 'ok' : 'crit'} />
          <Vital label="Health" value={link.live ? (health?.overallHealth || '–') : '–'} tone={link.live ? healthTone : 'idle'} />
          <Vital label="Mode" value={link.live ? (px4.navStateLabel || '–') : '–'} tone={link.live && extMode ? 'accent' : 'idle'} />
          {/* Armed is the one state worth showing from stale data: the motor may still be live. */}
          <Vital
            label="State"
            value={px4.armed ? (link.live ? 'ARMED' : 'ARMED ?') : (link.live ? 'DISARMED' : '–')}
            tone={px4.armed ? 'warn' : 'idle'}
          />
          <Vital
            label="Battery"
            value={link.live ? `${num(px4.batteryVoltageV ?? 0, 1)} V · ${num(batteryPct, 0)}%` : '–'}
            tone={link.live ? batteryTone(batteryPct) : 'idle'}
          />
        </div>
        <div className="topbar-actions">
          <button type="button" className="btn btn-ghost btn-sm" onClick={cycleTheme} title="Switch between automatic, light and dark">
            Theme: {theme}
          </button>
          {/* Disarm is always reachable: it must not depend on the readiness steps or on telemetry. */}
          <button
            type="button"
            className="btn btn-warn btn-sm"
            onClick={async () => { if (await send('disarm')) notify('Disarm sent: waiting for PX4 to confirm', 'warn'); }}
            title="Disarm the motor: always allowed"
          >
            Disarm
          </button>
          <button
            type="button"
            className="estop"
            onClick={async () => { if (await send('estop')) notify('E-STOP sent: zero speed, waiting for PX4 to confirm the disarm', 'warn'); }}
            title="Emergency stop: always allowed"
          >
            E-STOP
          </button>
        </div>
      </div>
    </header>
  );
}

// ── Drive readiness ──────────────────────────────────────────────────
// What the card shows is worked out in readiness.js (buildReadinessView).

// The reasons a step lists, in the rover's own words: the part, what is
// wrong, and what to do.
function StepItems({ items }) {
  return (
    <ul className="step-items">
      {items.map((item, index) => (
        <li key={`${item.code}-${index}`} className={`step-item tone-${item.healing || item.starting ? 'accent' : 'warn'}`}>
          <span className="step-item-part">{item.part || item.code}</span>
          <span className="step-item-text">
            {item.message}
            {item.action && <span className="step-item-action"> {item.action}</span>}
          </span>
        </li>
      ))}
    </ul>
  );
}

function ReadinessCard({ view }) {
  const { send } = useCommands();
  const { banner, steps, notes } = view;

  const actionFor = (step) => {
    const action = step.action;
    if (!action) return null;
    if (action.type === 'activate') {
      return (
        <button type="button" className="btn btn-primary" onClick={() => send('set_mode', { mode_name: action.mode })}>
          Activate {action.mode}
        </button>
      );
    }
    if (action.type === 'arm') {
      // Offered only while the arm gate would accept it (view.canArm).
      return (
        <ConfirmButton label="Arm" confirmLabel="Click again to arm" disabled={!view.canArm} onConfirm={() => send('arm')} />
      );
    }
    if (action.type === 'disarm') {
      return <button type="button" className="btn btn-warn" onClick={() => send('disarm')}>Disarm</button>;
    }
    return null;
  };

  return (
    <Card title="Drive readiness" className="ready" wide tag={view.benchMode ? 'BENCH MODE' : null} tagTone="warn">
      <div className="ready-banner">
        <span className={`ready-state tone-${banner.tone}`}>
          <span className={`dot tone-${banner.tone}`} />
          {banner.state}
        </span>
        <span className="muted">{banner.text}</span>
        {banner.disarm && (
          <button type="button" className="btn btn-warn btn-sm" onClick={() => send('disarm')}>Disarm</button>
        )}
      </div>
      <ol className="steps">
        {steps.map((step, index) => (
          <li
            key={step.key}
            className={`step tone-${step.tone} ${step.status === 'current' ? 'is-current' : ''} ${step.status === 'pending' ? 'is-pending' : ''}`}
            title={step.detail || undefined}
          >
            <div className="step-head">
              <span className="step-num">{String(index + 1).padStart(2, '0')}</span>
              <span className="step-name">{step.name}</span>
              <span className="step-mark">{step.mark}</span>
            </div>
            {step.text && <p className="step-text">{step.text}</p>}
            {step.items.length > 0 && <StepItems items={step.items} />}
            <div className="step-action">{actionFor(step)}</div>
          </li>
        ))}
      </ol>
      {/* Warnings and parts still starting: shown, but they do not block arming. */}
      {notes.length > 0 && (
        <ul className="ready-notes">
          {notes.map((note, index) => (
            <li key={`${note.code}-${index}`} className={`ready-note tone-${note.tone}`}>
              <span className={`tag tone-${note.tone}`}>{note.kind === 'starting' ? 'STARTING' : 'WARNING'}</span>
              <span className="ready-note-part">{note.part || note.code}</span>
              <span>{note.text}</span>
            </li>
          ))}
        </ul>
      )}
    </Card>
  );
}

// ── Ego view ─────────────────────────────────────────────────────────

// The plot's width follows its column; its height follows the width.
function useElementWidth() {
  const ref = useRef(null);
  const [width, setWidth] = useState(0);
  useEffect(() => {
    const element = ref.current;
    if (!element) return undefined;
    const update = () => setWidth(Math.round(element.getBoundingClientRect().width));
    update();
    if (typeof ResizeObserver === 'undefined') {
      window.addEventListener('resize', update);
      return () => window.removeEventListener('resize', update);
    }
    const observer = new ResizeObserver(update);
    observer.observe(element);
    return () => observer.disconnect();
  }, []);
  return [ref, width];
}

function useSavedRange() {
  const [rangeM, setRangeM] = useState(() => {
    try { return savedRange(localStorage.getItem('cc-ego-range')); } catch { return DEFAULT_RANGE_M; }
  });
  useEffect(() => {
    try { localStorage.setItem('cc-ego-range', String(rangeM)); } catch { /* storage unavailable */ }
  }, [rangeM]);
  return [rangeM, setRangeM];
}

// The view's frame: rover (base_link, forward up), odom or map.
function useSavedView() {
  const [mode, setMode] = useState(() => {
    try { return savedView(localStorage.getItem('cc-ego-view')); } catch { return DEFAULT_VIEW; }
  });
  useEffect(() => {
    try { localStorage.setItem('cc-ego-view', mode); } catch { /* storage unavailable */ }
  }, [mode]);
  return [mode, setMode];
}

// Whether a fixed view follows the rover (default) or is held at its frame's origin.
function useSavedFollow() {
  const [follow, setFollow] = useState(() => {
    try { return savedFollow(localStorage.getItem('cc-ego-follow')); } catch { return true; }
  });
  useEffect(() => {
    try { localStorage.setItem('cc-ego-follow', follow ? 'on' : 'off'); } catch { /* storage unavailable */ }
  }, [follow]);
  return [follow, setFollow];
}

// Where the rover has been, from the motion states as they arrive (ego.js
// appendTrail keeps the last minute, in odom).
function useTrail(ego) {
  const [trail, setTrail] = useState([]);
  useEffect(() => {
    setTrail((current) => appendTrail(current, ego, Date.now()));
  }, [ego]);
  return trail;
}

// Whether the costmap layer is drawn. The rover sends it either way.
function useSavedCostmapToggle() {
  const [shown, setShown] = useState(() => {
    try { return localStorage.getItem('cc-ego-costmap') !== 'off'; } catch { return true; }
  });
  useEffect(() => {
    try { localStorage.setItem('cc-ego-costmap', shown ? 'on' : 'off'); } catch { /* storage unavailable */ }
  }, [shown]);
  return [shown, setShown];
}

// Whether the course map is drawn (offered while the rover holds one).
function useSavedCourseToggle() {
  const [shown, setShown] = useState(() => {
    try { return localStorage.getItem('cc-ego-course') !== 'off'; } catch { return true; }
  });
  useEffect(() => {
    try { localStorage.setItem('cc-ego-course', shown ? 'on' : 'off'); } catch { /* storage unavailable */ }
  }, [shown]);
  return [shown, setShown];
}

// The course map the rover was given, prepared for drawing (ego.js
// prepareCourse); null before one arrived. The rover resends the same map
// every few seconds: its id is a checksum of the content, so the prepared map
// is only made again when the id changes.
function useCourseMap() {
  const message = useWebSocket('/ws/ego_semantic_map', '/api/ego_semantic_map');
  const [prepared, setPrepared] = useState(null);
  useEffect(() => {
    // /api/ego_semantic_map answers {} before the rover sent anything.
    const map = semanticMapOf(message);
    setPrepared((current) => {
      if (!map) return current;
      if (current && current.id === map.id && current.frame === (map.frameId || '')) return current;
      return prepareCourse(map);
    });
  }, [message]);
  return prepared;
}

// The costmap arrives compressed and is inflated asynchronously, so the
// decoded cells follow the message in state: null until one is decoded, then
// the latest message with its cells.
function useDecodedCostmap(message) {
  const [decoded, setDecoded] = useState(null);
  useEffect(() => {
    let cancelled = false;
    // /api/ego_costmap answers {} before the rover sent anything.
    if (!message || typeof message.seq !== 'number') return undefined;
    decodeCostmapCells(message).then((cells) => {
      if (!cancelled) setDecoded(cells ? { ...message, cells } : null);
    });
    return () => { cancelled = true; };
  }, [message]);
  return decoded;
}

// The lines lie on top of each other while the rover follows its plan, so
// they are told apart by width as well as colour: the local trajectory is a
// wide see-through band, the measured line is wide, the command line thin.
// Where all three coincide the command shows as a core inside the measured
// line, inside the band.
function SeriesLine({ points, kind }) {
  if (!points) return null;
  return <polyline className={`ego-line ego-${kind}`} points={points} />;
}

function Swatch({ kind }) {
  if (kind === 'costmap') {
    // The costmap's shades, light to dark: near an obstacle, too close, obstacle.
    return (
      <svg className="ego-swatch" width="26" height="12" aria-hidden="true">
        <rect className="ego-cost ego-cost-near" x="1" y="1" width="8" height="10" />
        <rect className="ego-cost ego-cost-tooClose" x="9" y="1" width="8" height="10" />
        <rect className="ego-cost ego-cost-obstacle" x="17" y="1" width="8" height="10" />
      </svg>
    );
  }
  if (kind === 'course') {
    // A piece of floor with a white edge line and a yellow centre line.
    return (
      <svg className="ego-swatch" width="26" height="12" aria-hidden="true">
        <rect className="ego-course-floor" x="1" y="1" width="24" height="10" strokeWidth="1" />
        <line className="ego-course-casing" x1="3" y1="4" x2="23" y2="4" strokeWidth="3" />
        <line className="ego-course-paint" x1="3" y1="4" x2="23" y2="4" stroke="#ebebe6" strokeWidth="1.5" />
        <line className="ego-course-paint" x1="3" y1="8.5" x2="23" y2="8.5" stroke="#ebbe1e" strokeWidth="1.5" strokeDasharray="4 3" />
      </svg>
    );
  }
  return (
    <svg className="ego-swatch" width="26" height="12" aria-hidden="true">
      {kind === 'goal'
        ? <circle className="ego-goal" cx="13" cy="6" r="3.5" />
        : <line className={`ego-line ego-${kind}`} x1="3" y1="6" x2="23" y2="6" />}
    </svg>
  );
}

// resolved: the view's frame and rotation (ego.js resolveView); trail: the
// driven trail in base_link, or null; showCourse: the course map switch;
// heldAtOrigin: false while a held view is held elsewhere than its frame's
// origin (the middle of the course).
function EgoPlot({
  view, width, height, rangeM, showCostmap, showCourse, ego, resolved, anchor, heldAtOrigin, trail, goalTool,
  pendingGoal, onPendingGoal,
}) {
  const [pointer, setPointer] = useState(null);
  // While the goal tool is active: where the pointer went down and the goal
  // anchored there, fixed in the world; the drag that follows sets the heading.
  const [drag, setDrag] = useState(null);
  const t = makeTransform({ width, height, rangeM, rotation: resolved.rotation, anchor });
  const axes = axesKey(t, resolved);
  // The course view without the rover's position on the course is drawn in
  // the course's own frame: nothing given relative to the rover can be drawn.
  const roverPlaced = resolved.roverPlaced !== false;
  // A goal placed in a fixed view is fixed in that view's frame.
  const goalFrame = resolved.pose ? resolved.frame : null;
  const pendingView = roverPlaced ? pendingGoalView(pendingGoal, ego, t) : null;
  const rings = rangeRings(t, rangeM);
  // The course map lies under everything else, then the costmap in its own
  // cell coordinates.
  const coursePose = view.hasData && showCourse ? coursePoseFor(view.course, resolved) : null;
  const courseDraw = coursePose ? courseDrawing(view.course.prepared, coursePose, t) : null;
  const costmapDraw = view.hasData && showCostmap && roverPlaced ? costmapDrawing(view.costmap, t) : null;

  const series = [];
  const labels = [];
  let shapes = null;
  let goal = null;
  let origin = null;
  let rover = null;
  if (view.hasData) origin = frameOriginMarker(resolved, t);
  if (view.hasData && roverPlaced) {
    const { command, measured, globalPlan, localPlan } = view;
    if (trail) series.push({ key: 'trail', label: 'Driven trail', x: trail.x, y: trail.y });
    if (localPlan.shown) series.push({ key: 'local', label: 'Local trajectory', x: localPlan.x, y: localPlan.y });
    if (globalPlan.shown) series.push({ key: 'global', label: 'Global plan', x: globalPlan.x, y: globalPlan.y });
    if (measured.arc.x.length) series.push({ key: 'meas', label: 'Measured, next 2 s', ...measured.arc });
    if (command.arc.x.length) series.push({ key: 'cmd', label: 'Command, next 2 s', ...command.arc });
    shapes = roverShapes(view.geometry, t, view.wheelSteerRad);
    goal = goalMarker(view.goal, t);
    rover = roverMarker(t);
    labels.push(
      roverMarkerLabel(rover, t, heldAtOrigin ? 'origin' : 'the middle'),
      tipLabel(command.arc, t, 'left', 'cmd'),
      tipLabel(measured.arc, t, 'right', 'meas'),
      goalLabel(goal, t),
      localPlan.shown
        ? tipLabel({ x: localPlan.x, y: localPlan.y, endHeading: lastHeading(localPlan.x, localPlan.y) }, t, 'right', 'local')
        : null,
    );
  }
  labels.push(frameOriginLabel(origin, t));
  // The course's names come last: they give way to the rover's own labels.
  if (courseDraw) labels.push(...courseDraw.labels);
  const placed = placeLabels(labels, width, height);
  const arrows = series.filter((item) => item.key === 'cmd' || item.key === 'meas').map((item) => {
    const n = item.x.length;
    const [sx, sy] = t.toScreen(item.x[n - 1], item.y[n - 1]);
    return { key: item.key, points: arrowPoints(sx, sy, t.angle(item.endHeading)) };
  });
  const near = pointer ? nearestPoint(series, pointer.sx, pointer.sy, t) : null;
  const cellClass = pointer && costmapDraw
    ? costmapClassAt(view.costmap.costmap, view.costmap.cells, view.costmap.pose, pointer.x, pointer.y)
    : null;

  const pointAt = (event) => {
    const box = event.currentTarget.getBoundingClientRect();
    return { sx: event.clientX - box.left, sy: event.clientY - box.top };
  };
  const onPointer = (event) => {
    const { sx, sy } = pointAt(event);
    const [x, y] = t.toBase(sx, sy);
    setPointer({ sx, sy, x, y });
  };
  const onDown = (event) => {
    onPointer(event);
    // No goal while the rover's position in the view's frame is unknown.
    if (!goalTool || !roverPlaced) return;
    const at = pointAt(event);
    const anchor = goalAnchor(at.sx, at.sy, t, ego, goalFrame);
    if (!anchor) return;
    event.currentTarget.setPointerCapture?.(event.pointerId);
    setDrag({ at, anchor });
    onPendingGoal(goalWithHeading(anchor, at, at, t, ego));
  };
  const onMove = (event) => {
    onPointer(event);
    if (drag) onPendingGoal(goalWithHeading(drag.anchor, drag.at, pointAt(event), t, ego));
  };
  const onUp = (event) => {
    if (!drag) return;
    onPendingGoal(goalWithHeading(drag.anchor, drag.at, pointAt(event), t, ego));
    setDrag(null);
  };

  const summary = view.hasData
    ? `Ego view in ${resolved.frame}: command ${view.command.speed}, measured ${view.measured.speed}, `
      + `global plan ${view.globalPlan.text}, local trajectory ${view.localPlan.text}.`
      + `${courseDraw ? ` Course map: ${view.course.text}.` : ''}${roverPlaced ? '' : ` ${COURSE_NOT_PLACED}.`}`
    : 'Ego view: no motion data yet.';
  const pointsFor = (key) => {
    const item = series.find((s) => s.key === key);
    return item ? svgPoints(item.x, item.y, t) : null;
  };
  // Room on the left for an axis that points left (base_link's y in the rover view).
  const [axisX, axisY] = [42, height - 24];
  // One axis of the corner key: a line with an arrowhead and its letter past the tip.
  const axisArrow = (angle, letter) => {
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    const dx = cos * 28;
    return (
      <g key={letter}>
        <line x1={axisX} y1={axisY} x2={axisX + cos * 20} y2={axisY + sin * 20} />
        <polygon points={arrowPoints(axisX + cos * 22, axisY + sin * 22, angle, 6, 3)} />
        <text x={axisX + dx} y={axisY + sin * 28} textAnchor={dx > 3 ? 'start' : dx < -3 ? 'end' : 'middle'} dominantBaseline="middle">
          {letter}
        </text>
      </g>
    );
  };
  const world = pointer && resolved.pose ? baseToFrame(resolved.pose, pointer.x, pointer.y) : null;
  // In the other views, where the pointer is on the course too.
  const onCourse = pointer && coursePose && resolved.mode !== 'course'
    ? baseToFrame(coursePose, pointer.x, pointer.y) : null;

  return (
    <>
      <svg
        className={`ego-svg${goalTool ? ' is-goal-tool' : ''}`}
        width={width}
        height={height}
        viewBox={`0 0 ${width} ${height}`}
        role="img"
        aria-label={summary}
        onPointerMove={onMove}
        onPointerDown={onDown}
        onPointerUp={onUp}
        onPointerCancel={onUp}
        onPointerLeave={() => setPointer(null)}
        onDragStart={(event) => event.preventDefault()}
      >
        {courseDraw && (
          <g
            className="ego-course"
            aria-hidden="true"
            transform={`matrix(${courseDraw.matrix.map((v) => v.toFixed(4)).join(' ')})`}
          >
            {courseDraw.items.map((item) => (
              <g key={item.key}>
                {/* Width and dashes in metres (the matrix scales them): set
                    here, never in styles.css, which would override them. */}
                <path
                  className={`${item.className}${item.fill ? '' : ' ego-course-nofill'}`}
                  d={item.d}
                  stroke={item.stroke || undefined}
                  strokeWidth={item.width}
                  strokeDasharray={item.dash || undefined}
                />
                {item.circle && (
                  <circle className={`${item.className} ego-course-dot`} cx={item.circle.cx} cy={item.circle.cy} r={item.circle.r} />
                )}
              </g>
            ))}
          </g>
        )}
        {costmapDraw && (
          <g className="ego-costmap" transform={`matrix(${costmapDraw.matrix.map((v) => v.toFixed(4)).join(' ')})`}>
            {['unknown', 'near', 'tooClose', 'obstacle'].map((name) => costmapDraw.paths[name] && (
              <path key={name} className={`ego-cost ego-cost-${name}`} d={costmapDraw.paths[name]} />
            ))}
          </g>
        )}
        <g className="ego-grid">
          <line className="ego-axis" x1={t.cx} y1="0" x2={t.cx} y2={height} />
          <line className="ego-axis" x1="0" y1={t.cy} x2={width} y2={t.cy} />
          {rings.map((ring) => (
            <circle key={ring.radiusM} className="ego-ring" cx={t.cx} cy={t.cy} r={ring.radiusPx} />
          ))}
          {rings.filter((ring) => ring.label).map((ring) => (
            <text key={`l${ring.radiusM}`} className="ego-ring-label" x={t.cx + ring.radiusPx + 3} y={t.cy - 4}>
              {ring.label}
            </text>
          ))}
        </g>

        <SeriesLine points={pointsFor('trail')} kind="trail" />
        <SeriesLine points={pointsFor('global')} kind="global" />
        <SeriesLine points={pointsFor('local')} kind="local" />
        <SeriesLine points={pointsFor('meas')} kind="meas" />
        <SeriesLine points={pointsFor('cmd')} kind="cmd" />
        {arrows.map((arrow) => (
          <polygon key={arrow.key} className={`ego-arrow ego-${arrow.key}`} points={arrow.points} />
        ))}

        {origin && origin.inside && (
          <g className="ego-frame-origin" aria-hidden="true">
            {[origin.xAngle, origin.yAngle].map((angle) => (
              <g key={angle}>
                <line
                  x1={origin.sx}
                  y1={origin.sy}
                  x2={origin.sx + Math.cos(angle) * 16}
                  y2={origin.sy + Math.sin(angle) * 16}
                />
                <polygon points={arrowPoints(origin.sx + Math.cos(angle) * 18, origin.sy + Math.sin(angle) * 18, angle, 6, 3)} />
              </g>
            ))}
            <circle cx={origin.sx} cy={origin.sy} r="3" />
          </g>
        )}
        {origin && !origin.inside && (
          <polygon className="ego-frame-origin-arrow" points={arrowPoints(origin.sx, origin.sy, origin.pointerAngle, 13, 6)} />
        )}
        {goal && goal.inside && (
          <g className="ego-goal-mark">
            <line
              className="ego-goal-heading"
              x1={goal.sx}
              y1={goal.sy}
              x2={goal.sx + Math.cos(t.angle(goal.heading)) * 14}
              y2={goal.sy + Math.sin(t.angle(goal.heading)) * 14}
            />
            <circle className="ego-goal" cx={goal.sx} cy={goal.sy} r="6" />
          </g>
        )}
        {goal && !goal.inside && (
          <polygon className="ego-goal-arrow" points={arrowPoints(goal.sx, goal.sy, goal.pointerAngle, 13, 6)} />
        )}
        {rover && (
          <polygon className="ego-rover-arrow" points={arrowPoints(rover.sx, rover.sy, rover.pointerAngle, 16, 7)} />
        )}
        {pendingView?.placed && pendingView.inside && (() => {
          const angle = t.angle(pendingView.yaw);
          return (
            <g className="ego-pending-goal" aria-hidden="true">
              <line
                x1={pendingView.sx}
                y1={pendingView.sy}
                x2={pendingView.sx + Math.cos(angle) * 18}
                y2={pendingView.sy + Math.sin(angle) * 18}
              />
              <polygon points={arrowPoints(pendingView.sx + Math.cos(angle) * 24, pendingView.sy + Math.sin(angle) * 24, angle, 9, 4.5)} />
              <circle cx={pendingView.sx} cy={pendingView.sy} r="7" />
            </g>
          );
        })()}

        {shapes ? (
          <g className="ego-rover">
            {shapes.body && (
              <rect
                className="ego-body"
                x={shapes.body.x}
                y={shapes.body.y}
                width={shapes.body.width}
                height={shapes.body.height}
                rx="2"
                transform={shapes.body.rotateDeg ? `rotate(${shapes.body.rotateDeg.toFixed(1)} ${shapes.body.cx.toFixed(1)} ${shapes.body.cy.toFixed(1)})` : undefined}
              />
            )}
            {shapes.wheels.map((wheel, index) => (
              <rect
                // The URDF's wheel order does not change.
                key={index}
                className="ego-wheel"
                x={wheel.cx - wheel.width / 2}
                y={wheel.cy - wheel.height / 2}
                width={wheel.width}
                height={wheel.height}
                rx="1"
                transform={wheel.rotateDeg ? `rotate(${wheel.rotateDeg.toFixed(1)} ${wheel.cx.toFixed(1)} ${wheel.cy.toFixed(1)})` : undefined}
              />
            ))}
          </g>
        ) : (
          view.hasData && roverPlaced && (
            <polygon
              className="ego-marker"
              points={arrowPoints(t.ox + Math.cos(t.angle(0)) * 9, t.oy + Math.sin(t.angle(0)) * 9, t.angle(0), 18, 7)}
            />
          )
        )}
        {roverPlaced && <circle className="ego-origin" cx={t.ox} cy={t.oy} r="2.5" />}

        {placed.map((label) => (
          <text
            key={label.key || label.text}
            className={label.className || 'ego-label'}
            x={label.x}
            y={label.y}
            dominantBaseline="middle"
          >
            {label.text}
          </text>
        ))}

        <g className="ego-axes-key" aria-hidden="true">
          {axisArrow(axes.xAngle, 'x')}
          {axisArrow(axes.yAngle, 'y')}
          <text x={axisX + 8} y={axisY + 12}>{axes.label}</text>
        </g>

        {!view.hasData && (
          <text className="ego-empty" x={width / 2} y={height / 2 - 30} textAnchor="middle">No motion data yet</text>
        )}
        {view.hasData && !roverPlaced && (
          <text className="ego-empty ego-course-unplaced" x={width / 2} y={height - 14} textAnchor="middle">
            {COURSE_NOT_PLACED}
          </text>
        )}

        {pointer && (
          <g className="ego-crosshair" aria-hidden="true">
            <line x1={pointer.sx} y1="0" x2={pointer.sx} y2={height} />
            <line x1="0" y1={pointer.sy} x2={width} y2={pointer.sy} />
            {near && (() => {
              const [nx, ny] = t.toScreen(near.x, near.y);
              return <circle className={`ego-near ego-${near.key}`} cx={nx} cy={ny} r="4.5" />;
            })()}
          </g>
        )}
      </svg>
      {pointer && (
        <div
          className="ego-readout"
          style={{
            left: pointer.sx < width - 320 ? pointer.sx + 14 : undefined,
            right: pointer.sx < width - 320 ? undefined : width - pointer.sx + 14,
            top: pointer.sy < height - 70 ? pointer.sy + 14 : undefined,
            bottom: pointer.sy < height - 70 ? undefined : height - pointer.sy + 14,
          }}
        >
          {roverPlaced && <div className="mono">{describePoint(pointer.x, pointer.y)}</div>}
          {world && <div className={`${roverPlaced ? 'muted ' : ''}mono`}>{resolved.frame}: x {world.x.toFixed(2)}  y {world.y.toFixed(2)}</div>}
          {onCourse && <div className="muted mono">{coursePose.frame}: x {onCourse.x.toFixed(2)}  y {onCourse.y.toFixed(2)}</div>}
          {cellClass && <div className="muted">Costmap here: {COST_CLASS_TEXT[cellClass]}</div>}
          {near && (
            <div className="ego-readout-near">
              <Swatch kind={near.key} />
              {near.label}
              <span className="muted">
                {near.key === 'cmd' || near.key === 'meas'
                  ? ` · ${near.alongM.toFixed(2)} m along`
                  : ` · ${near.alongM.toFixed(2)} m along the line`}
              </span>
            </div>
          )}
        </div>
      )}
    </>
  );
}

// nav2: the rover's Nav2 status from the health telemetry (goal state, what
// is left of the way, recoveries); slamLatencyMs: the age of the map position.
// The Nav2 rows come from the health telemetry, so they are shown even while
// the rover sends no motion data (rover software without the ego view): the
// card is the page's Nav2 status in either case.
function EgoReadouts({ view, nav2, slamLatencyMs }) {
  const nav = nav2 || {};
  const leftText = nav.distanceRemainingM != null
    ? `${num(nav.distanceRemainingM, 2)} m${nav.etaSeconds != null ? ` · ETA ${num(nav.etaSeconds, 0)} s` : ''}`
    : '–';
  const tfAge = slamLatencyMs == null || slamLatencyMs < 0 ? '–' : `${num(slamLatencyMs, 0)} ms`;
  const ageOf = (plan) => (plan.age ? ` · ${plan.age}` : '');
  const motion = view.hasData ? view : null;
  const rows = motion ? [
    ['Speed', motion.command.speed, motion.measured.speed],
    ['Turn rate', motion.command.rate, motion.measured.rate],
    ['Turn radius', motion.command.radius, motion.measured.radius],
    ['Steering', motion.command.steering, motion.measured.steering],
    ['Sideways', motion.command.sideways, motion.measured.sideways],
    ['Updated', motion.command.age, motion.measured.age],
  ] : [];
  return (
    <div className="ego-readouts">
      {motion && (
        <>
          <table className="ego-table">
            <thead>
              <tr>
                <th scope="col"><span className="sr-only">Quantity</span></th>
                <th scope="col"><Swatch kind="cmd" />Command</th>
                <th scope="col"><Swatch kind="meas" />Measured</th>
              </tr>
            </thead>
            <tbody>
              {rows.map(([label, cmd, meas]) => (
                <tr key={label}>
                  <th scope="row">{label}</th>
                  <td className="mono">{cmd}</td>
                  <td className="mono">{meas}</td>
                </tr>
              ))}
            </tbody>
          </table>
          <p className="note ego-topics">
            Command from <span className="mono">{motion.command.topic || '–'}</span>, measured from <span className="mono">{motion.measured.topic || '–'}</span>.
            Steering is worked out from speed and turn rate with the URDF's wheelbase.
          </p>
          <div className="divider" />
        </>
      )}
      <div className="kv">
        <Row label="Nav2" value={nav.available ? 'READY' : 'UNAVAILABLE'} tone={nav.available ? 'ok' : 'crit'} />
        <Row label="Goal" value={nav.goalStatusLabel || '–'} tone={nav.navigating ? 'accent' : 'idle'} />
        <Row label="Distance left" value={leftText} />
        <Row label="Recoveries" value={nav.numberOfRecoveries ?? 0} />
        {motion && (
          <>
            <Row label="Goal from here" value={motion.goal.text} />
            <Row label="Global plan" value={`${motion.globalPlan.text}${ageOf(motion.globalPlan)}`} />
            <Row label="Local trajectory" value={`${motion.localPlan.text}${ageOf(motion.localPlan)}`} />
            <Row label="Map position" value={motion.map} />
          </>
        )}
        <Row label="Map position age" value={tfAge} />
        {motion && (
          <>
            <Row label={`${motion.odomFrame} position`} value={motion.odomPosition} />
            <Row label="Costmap" value={motion.costmap.text} />
            {motion.course.offered && (
              <>
                <Row label="Course position" value={motion.coursePosition} />
                <Row label="Course map" value={motion.course.text} />
              </>
            )}
          </>
        )}
      </div>
    </div>
  );
}

// canSendGoal: the rover takes Nav2 goals (armed, telemetry live); the reason
// is shown otherwise. nav2 and slamLatencyMs come from the health telemetry:
// the card is also the page's Nav2 status, with Set goal and Cancel goal.
function EgoCard({ view, ego, nav2, slamLatencyMs, canSendGoal, goalBlockedReason }) {
  const { send, notify } = useCommands();
  const [rangeM, setRangeM] = useSavedRange();
  const [showCostmap, setShowCostmap] = useSavedCostmapToggle();
  const [showCourse, setShowCourse] = useSavedCourseToggle();
  const [viewMode, setViewMode] = useSavedView();
  const [follow, setFollow] = useSavedFollow();
  const [plotRef, width] = useElementWidth();
  const height = Math.round(Math.min(460, Math.max(280, width * 0.66)));
  // The frame the plot is drawn in, from what the rover can be placed in now.
  const resolved = resolveView(viewMode, view.hasData ? ego : null);
  // The course view without the rover's position on the course: drawn in the
  // course's own frame, held over the course, no goals.
  const roverPlaced = resolved.roverPlaced !== false;
  // A fixed view follows the rover, or is held at its frame's origin; the
  // course view is held over the middle of the course map.
  const held = (!follow || !roverPlaced) && !!resolved.pose;
  const course = view.hasData ? view.course : null;
  const holdAt = resolved.mode === 'course' && course?.ready ? course.prepared.centre : null;
  const anchor = viewAnchor(resolved, follow, width, height, holdAt);
  const trail = useTrail(view.hasData ? ego : null);
  const trailBase = view.hasData ? trailInBase(trail, ego) : null;
  // The goal tool, like RViz's: click to place, drag for the heading, then
  // send. The goal is fixed in the world: the view's frame, else map, else odom.
  const [goalTool, setGoalTool] = useState(false);
  const [pendingGoal, setPendingGoal] = useState(null);
  const goalFrame = view.hasData && roverPlaced ? fixedFrameOf(ego, resolved.pose ? resolved.frame : null) : null;
  const pendingView = pendingGoal && width > 0
    ? pendingGoalView(pendingGoal, ego, makeTransform({ width, height, rangeM, rotation: resolved.rotation, anchor }))
    : null;
  const viewFallback = fallbackNote(resolved);
  // The course notes only while the course map is switched on.
  const notes = view.notes.filter((note) => showCourse || note.topic !== 'course');
  useEffect(() => {
    if (!goalTool && !pendingGoal) return undefined;
    const onKey = (event) => {
      if (event.key !== 'Escape') return;
      if (pendingGoal) setPendingGoal(null); else setGoalTool(false);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [goalTool, pendingGoal]);
  const sendPending = async () => {
    if (!pendingGoal) return;
    const ok = await send('nav_goal', goalCommandParams(pendingGoal));
    if (ok) {
      notify('Goal sent to Nav2.', 'ok');
      setPendingGoal(null);
      setGoalTool(false);
    }
  };
  const legendState = (shown, text) => (shown ? null : <small> · {text}</small>);
  // A plan the rover has but cannot place in base_link is not the same as no plan.
  const planState = (plan) => (plan.status === 'no_transform' ? 'not shown' : 'none');

  return (
    <Card
      title="Ego view"
      tag={view.hasData ? view.tag : 'NO DATA'}
      tagTone={view.hasData ? view.tagTone : 'idle'}
      wide
      stale={view.hasData && view.stale}
      className="ego"
    >
      <div className="ego-layout">
        <div className="ego-plot-col">
          <div className="ego-legend">
            <span className="ego-key">
              <Swatch kind="cmd" />Command
              {view.hasData && legendState(view.command.arc.x.length > 0, view.command.valid ? 'standing' : 'none')}
            </span>
            <span className="ego-key">
              <Swatch kind="meas" />Measured
              {view.hasData && legendState(view.measured.arc.x.length > 0, view.measured.valid ? 'standing' : 'none')}
            </span>
            <span className="ego-key">
              <Swatch kind="global" />Global plan
              {view.hasData && legendState(view.globalPlan.shown, planState(view.globalPlan))}
            </span>
            <span className="ego-key">
              <Swatch kind="local" />Local trajectory
              {view.hasData && legendState(view.localPlan.shown, planState(view.localPlan))}
            </span>
            <span className="ego-key"><Swatch kind="goal" />Goal</span>
            <span className="ego-key" title="Where the rear axle went in the last minute, from the odometry">
              <Swatch kind="trail" />Trail
              {view.hasData && legendState(!!trailBase, 'none')}
            </span>
            <label
              className="ego-key ego-key-toggle"
              title="Nav2's local costmap under the rover. Light: near an obstacle. Mid: too close for the rover's centre. Dark: obstacle."
            >
              <input type="checkbox" checked={showCostmap} onChange={(event) => setShowCostmap(event.target.checked)} />
              <Swatch kind="costmap" />Costmap
              {view.hasData && legendState(view.costmap.shown, view.costmap.legend)}
            </label>
            {course?.offered && (
              <label
                className="ego-key ego-key-toggle"
                title="The course the rover was given, under everything else: painted lines in their colours, lanes dotted, parking bays, markers and named places."
              >
                <input type="checkbox" checked={showCourse} onChange={(event) => setShowCourse(event.target.checked)} />
                <Swatch kind="course" />Course map
                {legendState(course.status === 'ok', course.legend)}
              </label>
            )}
          </div>
          <div className="ego-plot" ref={plotRef} style={{ height }}>
            {width > 0 && (
              <EgoPlot
                view={view}
                width={width}
                height={height}
                rangeM={rangeM}
                showCostmap={showCostmap}
                showCourse={showCourse}
                ego={ego}
                resolved={resolved}
                anchor={anchor}
                heldAtOrigin={!holdAt}
                trail={trailBase}
                goalTool={goalTool}
                pendingGoal={pendingGoal}
                onPendingGoal={setPendingGoal}
              />
            )}
            <div className="ego-tools">
              <button
                type="button"
                className={`btn btn-sm${goalTool ? ' btn-primary' : ''}`}
                aria-pressed={goalTool}
                disabled={!goalFrame}
                title={goalFrame
                  ? 'Click on the plot to place a Nav2 goal, drag to set its heading'
                  : !roverPlaced
                    ? `${COURSE_NOT_PLACED}: no goal can be placed in the ${resolved.frame} view`
                    : "The rover's position in map or odom is unknown: no goal can be placed"}
                onClick={() => { if (goalTool) setPendingGoal(null); setGoalTool(!goalTool); }}
              >
                Set goal
              </button>
              <button
                type="button"
                className="btn btn-sm"
                disabled={!nav2?.navigating}
                title={nav2?.navigating ? 'Stop the goal Nav2 is driving to' : 'Nav2 is not driving to a goal'}
                onClick={() => send('cancel_goal')}
              >
                Cancel goal
              </button>
              <span className="ego-seg" role="group" aria-label="View frame">
                {resolved.options.map((option) => (
                  <button
                    key={option.mode}
                    type="button"
                    className={`btn btn-sm${resolved.mode === option.mode ? ' btn-primary' : ''}`}
                    aria-pressed={resolved.mode === option.mode}
                    disabled={!option.available}
                    title={option.title}
                    onClick={() => setViewMode(option.mode)}
                  >
                    {option.label}
                  </button>
                ))}
              </span>
              {resolved.pose && (
                <button
                  type="button"
                  className={`btn btn-sm${follow && roverPlaced ? ' btn-primary' : ''}`}
                  aria-pressed={follow && roverPlaced}
                  disabled={!roverPlaced}
                  title={!roverPlaced
                    ? `${COURSE_NOT_PLACED}: the view stays over the course`
                    : follow
                      ? `The view follows the rover; press to hold it ${holdAt ? 'over the middle of the course' : `at the ${resolved.frame} origin`}`
                      : `The view is held ${holdAt ? 'over the middle of the course' : `at the ${resolved.frame} origin`}; press to follow the rover`}
                  onClick={() => setFollow(!follow)}
                >
                  Follow rover
                </button>
              )}
            </div>
            <div className="ego-zoom">
              <button
                type="button"
                className="btn btn-sm"
                aria-label="Zoom out"
                disabled={rangeM === EGO_RANGES_M[EGO_RANGES_M.length - 1]}
                onClick={() => setRangeM(zoomOut(rangeM))}
              >
                −
              </button>
              <span className="mono ego-range" title="How far ahead of the rover the view reaches">{rangeM} m</span>
              <button
                type="button"
                className="btn btn-sm"
                aria-label="Zoom in"
                disabled={rangeM === EGO_RANGES_M[0]}
                onClick={() => setRangeM(zoomIn(rangeM))}
              >
                +
              </button>
            </div>
          </div>
          {viewFallback && <p className="note tone-idle">{viewFallback}</p>}
          {goalTool && !pendingGoal && (
            <p className="note">Click on the plot to place a goal, drag to set its heading. Esc leaves the tool.</p>
          )}
          {pendingGoal && (
            <div className="ego-goal-bar" role="group" aria-label="Pending goal">
              <span className="ego-goal-text">Goal: {pendingView ? pendingView.text : '–'}</span>
              <span className="ego-goal-actions">
                <button
                  type="button"
                  className="btn btn-sm btn-primary"
                  disabled={!canSendGoal || !pendingView?.placed}
                  onClick={sendPending}
                >
                  Send goal
                </button>
                <button type="button" className="btn btn-sm" onClick={() => setPendingGoal(null)}>Clear</button>
              </span>
              {!canSendGoal && <small className="muted">{goalBlockedReason}</small>}
            </div>
          )}
          <p className="note">
            {resolved.mode === 'rover'
              ? 'Seen from above in base_link: rear axle centre, forward is up, left is left. '
              : resolved.mode === 'course'
                ? (!roverPlaced
                  ? `Seen from above on the course map (${resolved.frame}). The rover's position on the course is not known yet, so the rover, its plans and its trail are not drawn. `
                  : held
                    ? `Seen from above on the course map (${resolved.frame}), held over the middle of the course: its x axis points right and its y axis up, and the rover moves through the view. When the rover leaves the range, an arrow on the edge points at it. `
                    : `Seen from above on the course map (${resolved.frame}), following the rover: the course's x axis points right and its y axis up, so the rover turns in the middle. `)
                : held
                  ? `Seen from above in ${resolved.frame}, held at that frame's origin: its x axis points right and its y axis up, and the rover moves through the view. When the rover leaves the range, an arrow on the edge points at it with its distance from the origin. `
                  : `Seen from above in ${resolved.frame}, following the rover: that frame's x axis points right and its y axis up, so the rover turns in the middle. The frame's origin is marked; off screen, a grey arrow on the edge points at it with the distance. `}
            The command and measured lines show where the rear axle goes in the next {PREDICT_HORIZON_S} s at that velocity;
            MPPI's local trajectory covers the same 2 s. Grey cells are Nav2's local costmap: the darker, the
            closer to an obstacle. The dotted trail is where the rear axle went in the last minute.
            {course?.offered && ' Under everything lies the course map the rover was given: painted lines in their colours, the lanes dotted, parking bays, markers and named places.'}
          </p>
        </div>
        <EgoReadouts view={view} nav2={nav2} slamLatencyMs={slamLatencyMs} />
      </div>
      {notes.length > 0 && (
        <ul className="ego-notes">
          {notes.map((note) => (
            <li key={note.text} className={`note tone-${note.tone}`}>{note.text}</li>
          ))}
        </ul>
      )}
    </Card>
  );
}

// ── Telemetry cards ──────────────────────────────────────────────────

function AlertsCard({ alerts, stale }) {
  const list = alerts || [];
  return (
    <Card title="Alerts" tag={list.length ? `${list.length} ACTIVE` : null} tagTone={list.length ? 'crit' : null} stale={stale}>
      {list.length > 0 ? (
        <ul className="alerts">
          {list.map((code) => (
            <li key={code} className={`alert tone-${alertTone(code)}`}>
              <span>{describeAlert(code)}</span>
              <code>{code}</code>
            </li>
          ))}
        </ul>
      ) : (
        <p className="all-clear"><span className="dot tone-ok" />No active alerts</p>
      )}
    </Card>
  );
}

// showRemote: only rover software that sends the readiness verdict reports the
// remote control; from older software "off" would be a guess.
function VehicleCard({ px4, hwMode, stale, showRemote }) {
  const batteryPct = px4.batteryRemainingPct ?? 0;
  return (
    <Card title="Vehicle · PX4" tag={hwTag(hwMode)} stale={stale}>
      <div className="kv">
        <Row label="Connected" value={yesNo(px4.connected)} tone={px4.connected ? 'ok' : 'crit'} />
        <Row label="Mode" value={px4.navStateLabel || '–'} />
        <Row label="Armed" value={yesNo(px4.armed)} tone={px4.armed ? 'warn' : 'idle'} />
        <Row label="Pre-arm checks" value={px4.armable ? 'Pass' : 'Fail'} tone={px4.armable ? 'ok' : 'warn'} />
        {showRemote && <Row label="Remote control" value={px4.rcConnected ? 'On' : 'Off'} />}
        <Row label="Heartbeat age" value={px4.heartbeatAgeMs ?? 0} unit="ms" />
      </div>
      <div className="divider" />
      <div className="kv">
        <Row label="Battery" value={`${num(px4.batteryVoltageV ?? 0, 2)} V`} unit={`${num(batteryPct, 0)}%`} tone={batteryTone(batteryPct)} />
        <Meter value={batteryPct} tone={batteryTone(batteryPct)} />
        <Row label="Current" value={num(px4.batteryCurrentA ?? 0, 2)} unit="A" />
        {px4.cpuLoadPct != null && <Row label="Controller CPU" value={num(px4.cpuLoadPct)} unit="%" />}
        {px4.ramUsagePct != null && <Row label="Controller RAM" value={num(px4.ramUsagePct)} unit="%" />}
      </div>
      {px4.errorMsg && <p className="note tone-warn">{px4.errorMsg}</p>}
    </Card>
  );
}

function OriginCard({ px4, live, stale }) {
  const { send, notify } = useCommands();
  const [lat, setLat] = useState('');
  const [lon, setLon] = useState('');
  const [alt, setAlt] = useState('');
  const [defaults, setDefaults] = useState(null);

  // Default origin from the Control Center config (ekf_origin).
  useEffect(() => {
    fetch('/api/ekf_origin/default')
      .then((r) => (r.ok ? r.json() : null))
      .then((d) => {
        if (!d) return;
        setDefaults(d);
        setLat((v) => (v === '' ? String(d.latitude_deg) : v));
        setLon((v) => (v === '' ? String(d.longitude_deg) : v));
        setAlt((v) => (v === '' ? String(d.altitude_m) : v));
      })
      .catch(() => {});
  }, []);

  const useDefault = () => {
    if (!defaults) return;
    setLat(String(defaults.latitude_deg));
    setLon(String(defaults.longitude_deg));
    setAlt(String(defaults.altitude_m));
  };

  const setOrigin = () => {
    const la = Number(lat);
    const lo = Number(lon);
    const al = Number(alt || 0);
    if (lat === '' || lon === '' || !Number.isFinite(la) || !Number.isFinite(lo) || !Number.isFinite(al)) {
      notify('Enter latitude, longitude and altitude as numbers.', 'warn');
      return;
    }
    if (la < -90 || la > 90 || lo < -180 || lo > 180) {
      notify('Latitude must be -90..90 and longitude -180..180.', 'warn');
      return;
    }
    send('set_ekf_origin', { latitude_deg: la, longitude_deg: lo, altitude_m: al });
  };

  // Telemetry from an older rover_monitor has no origin fields at all.
  const known = px4.ekfOriginLatDeg != null || px4.ekfOriginLonDeg != null;
  const originSet = !!px4.ekfOriginSet;
  const canSet = live && !!px4.connected && !px4.armed;
  return (
    <Card title="EKF origin" tag={known ? (originSet ? 'SET' : 'NOT SET') : null} tagTone={originSet ? 'ok' : 'warn'} stale={stale}>
      <div className="kv">
        <Row label="PX4 has the origin" value={known ? yesNo(originSet) : '–'} tone={known ? (originSet ? 'ok' : 'warn') : 'idle'} />
        <Row label="Rover origin" value={known ? `${num(px4.ekfOriginLatDeg ?? 0, 5)}, ${num(px4.ekfOriginLonDeg ?? 0, 5)}` : '–'} />
        <Row label="Altitude" value={known ? num(px4.ekfOriginAltM ?? 0, 1) : '–'} unit="m" />
      </div>
      <p className="note">
        No GPS on the rover: PX4 needs this point for Hold and RTL. The rover sets its default when PX4 connects; change it here only while disarmed.
      </p>
      <div className="fields">
        <div className="field">
          <label className="label" htmlFor="origin-lat">Latitude (°)</label>
          <input id="origin-lat" type="number" step="any" value={lat} onChange={(e) => setLat(e.target.value)} />
        </div>
        <div className="field">
          <label className="label" htmlFor="origin-lon">Longitude (°)</label>
          <input id="origin-lon" type="number" step="any" value={lon} onChange={(e) => setLon(e.target.value)} />
        </div>
        <div className="field">
          <label className="label" htmlFor="origin-alt">Altitude (m)</label>
          <input id="origin-alt" type="number" step="any" value={alt} onChange={(e) => setAlt(e.target.value)} />
        </div>
      </div>
      <div className="btn-row">
        <button type="button" className="btn btn-primary" disabled={!canSet} onClick={setOrigin}>Set origin</button>
        <button type="button" className="btn" disabled={!defaults} onClick={useDefault}>Use default</button>
      </div>
      {px4.armed && <p className="note">Disarm to change the origin.</p>}
    </Card>
  );
}

function CamerasCard({ health, hwMode, stale }) {
  const list = health?.cameras || [];
  const tooDark = isTooDark(health);
  return (
    <Card title="Cameras" tag={hwTag(hwMode)} stale={stale}>
      {list.length === 0 && <p className="note">No camera data.</p>}
      <div className="cams">
        {list.map((cam, index) => {
          const tracking = cam.cameraId === 't265';
          const brightness = cameraBrightness(health, cam);
          return (
            <div key={cam.cameraId || index}>
              <div className="cam-head">
                <span className={`dot tone-${cam.connected ? 'ok' : 'crit'}`} />
                <span className="cam-name">{cam.cameraId || 'camera'}</span>
                <span className="muted">{tracking ? 'tracking' : 'depth'}</span>
              </div>
              <div className="kv">
                {tracking ? (
                  <>
                    <Row label="Odometry" value={cam.odomActive ? 'Active' : 'Lost'} tone={cam.odomActive ? 'ok' : 'crit'} />
                    <Row label="Fisheye stream" value={cam.streamAvailable ? num(cam.streamFps) : 'Off'} unit={cam.streamAvailable ? 'fps' : null} />
                  </>
                ) : (
                  <>
                    <Row label="Color" value={num(cam.streamFps ?? 0)} unit="fps" />
                    <Row label="Depth" value={num(cam.depthFps ?? 0)} unit="fps" />
                    <Row
                      label="Depth fill"
                      value={num((cam.depthQualitySampled ?? 0) * 100, 0)}
                      unit="%"
                      tone={(cam.depthQualitySampled ?? 0) < 0.5 ? 'warn' : 'idle'}
                    />
                    <Row label="Frame gap" value={num(cam.frameDeltaMs ?? 0, 0)} unit="ms" />
                  </>
                )}
                {/* The rover's light meter: the mean of the picture, 0 (black) to 255. */}
                {brightness !== null && (
                  <Row label="Brightness" value={num(brightness, 1)} unit="of 255" tone={tooDark && !tracking ? 'warn' : 'idle'} />
                )}
                <Row label="IMU" value={cam.imuActive ? 'Active' : 'Off'} />
              </div>
              {cam.errorMsg && <p className="note tone-warn">{cam.errorMsg}</p>}
            </div>
          );
        })}
      </div>
    </Card>
  );
}

function ComputerCard({ jetson, hwMode, stale }) {
  if (!jetson) {
    return <Card title="Onboard computer" tag={hwTag(hwMode)}><p className="note">No data.</p></Card>;
  }
  const cores = jetson.cpuUsagePct || [];
  const cpuAvg = cores.length ? cores.reduce((sum, v) => sum + v, 0) / cores.length : null;
  const ramPct = jetson.ramTotalMb ? ((jetson.ramUsedMb ?? 0) / jetson.ramTotalMb) * 100 : 0;
  const hours = Math.floor((jetson.uptimeS ?? 0) / 3600);
  return (
    <Card title="Onboard computer" tag={hwTag(hwMode)} stale={stale}>
      <div className="kv">
        <Row label="CPU" value={num(cpuAvg)} unit="%" />
        <div className="cores" aria-hidden="true">
          {cores.map((v, i) => <i key={i} style={{ height: `${Math.max(8, Math.min(100, v))}%` }} />)}
        </div>
        <Row label="GPU" value={num(jetson.gpuUsagePct ?? 0)} unit="%" />
        <Row label="RAM" value={`${jetson.ramUsedMb ?? 0} / ${jetson.ramTotalMb ?? 0}`} unit="MB" tone={ramPct > 90 ? 'warn' : 'idle'} />
        <Meter value={ramPct} tone={ramPct > 90 ? 'warn' : 'accent'} />
        <Row label="CPU temperature" value={num(jetson.tempCpuC)} unit="°C" />
        <Row label="Disk free" value={num(jetson.diskFreeGb)} unit="GB" tone={(jetson.diskFreeGb ?? 0) < 5 ? 'warn' : 'idle'} />
        {jetson.wifiSignalDbm != null && <Row label="Wi-Fi" value={num(jetson.wifiSignalDbm, 0)} unit="dBm" />}
        <Row label="Uptime" value={hours} unit="h" />
        <Row
          label="Throttled"
          value={jetson.isThermalThrottled ? 'Thermal' : jetson.isPowerThrottled ? 'Power' : 'No'}
          tone={(jetson.isThermalThrottled || jetson.isPowerThrottled) ? 'warn' : 'idle'}
        />
      </div>
    </Card>
  );
}

// ── Network ──────────────────────────────────────────────────────────
// What the card shows is worked out in network.js (buildNetworkView).

function NetworkCard({ view, stale }) {
  const { send, notify } = useCommands();
  // The mode whose confirm step is open.
  const [pending, setPending] = useState(null);

  // A confirm step left open must not outlast what allowed it (the rover got
  // armed, or telemetry stopped).
  useEffect(() => {
    if (!view.canChoose) setPending(null);
  }, [view.canChoose]);

  const open = view.canChoose ? view.choices.find((choice) => choice.mode === pending && !choice.current) : null;

  const change = async (choice) => {
    setPending(null);
    if (await send('set_network_mode', { mode: choice.mode })) {
      // The page can stop updating any moment now: where to reconnect stays on screen.
      notify(`Wi-Fi change sent: ${choice.label}. ${choice.confirm.text}`,
        choice.confirm.interrupts ? 'warn' : 'ok', choice.confirm.interrupts);
    }
  };

  return (
    <Card title="Network" tag={view.tag} tagTone={view.tagTone} stale={stale}>
      <div className="net-state">
        <span className={`dot tone-${view.state.tone}`} />
        <span>{view.state.text}</span>
      </div>
      <div className="kv">
        <Row label="Mode" value={view.modeLabel} />
      </div>
      {view.detail && <p className="note">{view.detail}</p>}
      {view.countdown && <p className="net-flag tone-warn">{view.countdown}</p>}
      {view.lastResult && <p className={`net-flag tone-${view.lastResult.tone}`}>{view.lastResult.text}</p>}
      <ul className="modes">
        {view.choices.map((choice) => (
          <li key={choice.mode} className={`mode ${choice.current ? 'is-current' : ''}`}>
            <span className="mode-name">{choice.label}</span>
            {choice.current ? (
              <span className="tag tone-accent">CURRENT</span>
            ) : (
              <button
                type="button"
                className="btn btn-sm"
                disabled={!view.canChoose}
                aria-expanded={open?.mode === choice.mode}
                onClick={() => setPending(choice.mode)}
              >
                Choose
              </button>
            )}
            <span className="mode-desc">{choice.text}</span>
            {open?.mode === choice.mode && (
              <div className={`net-confirm tone-${choice.confirm.interrupts ? 'warn' : 'accent'}`}>
                <p>{choice.confirm.text}</p>
                <div className="btn-row">
                  <button
                    type="button"
                    className={choice.confirm.interrupts ? 'btn btn-warn' : 'btn btn-primary'}
                    onClick={() => change(choice)}
                  >
                    Change to {choice.label}
                  </button>
                  <button type="button" className="btn" onClick={() => setPending(null)}>Cancel</button>
                </div>
              </div>
            )}
          </li>
        ))}
      </ul>
      {view.disabledReason && <p className="note">{view.disabledReason}</p>}
    </Card>
  );
}

// ── Operation cards ──────────────────────────────────────────────────

function ModesCard({ px4, extMode }) {
  const { send } = useCommands();
  const [manage, setManage] = useState(false);
  return (
    <Card title="Drive modes" tag={px4.navStateLabel || null} tagTone={extMode ? 'accent' : null}>
      <ul className="modes">
        {PX4_MODES.map((mode) => (
          <li key={mode.name} className="mode">
            <span className="mode-name">{mode.label}</span>
            <button type="button" className="btn btn-sm" onClick={() => send('set_mode', { mode_name: mode.name })}>
              Activate
            </button>
            <span className="mode-desc">{mode.desc}</span>
            {manage && (
              <span className="mode-manage">
                <button type="button" className="btn btn-sm btn-ghost" onClick={() => send('register_mode', { mode_name: mode.name })}>
                  Register
                </button>
                <button type="button" className="btn btn-sm btn-ghost" onClick={() => send('unregister_mode', { mode_name: mode.name })}>
                  Unregister
                </button>
              </span>
            )}
          </li>
        ))}
      </ul>
      <div className="btn-row">
        <button type="button" className="btn btn-sm btn-ghost" aria-expanded={manage} onClick={() => setManage((v) => !v)}>
          {manage ? 'Hide register / unregister' : 'Register or unregister a mode'}
        </button>
      </div>
      <p className="note">
        The rover session starts {DEFAULT_MODE}. Register the other modes before activating them.
      </p>
    </Card>
  );
}

function DriveCard({ canDrive }) {
  const [enabled, setEnabled] = useState(false);
  const [speed, setSpeed] = useState(0);
  const [steering, setSteering] = useState(0);
  const intervalRef = useRef(null);
  const speedRef = useRef(0);
  const steeringRef = useRef(0);
  const wasEnabledRef = useRef(false);
  const canDriveRef = useRef(canDrive);

  useEffect(() => { speedRef.current = speed; }, [speed]);
  useEffect(() => { steeringRef.current = steering; }, [steering]);
  useEffect(() => { canDriveRef.current = canDrive; }, [canDrive]);

  // Drive commands are high-rate and fire-and-forget: no toasts, no log entries.
  const sendDrive = async (s, st) => {
    try {
      await fetch('/api/command', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          cmd_type: 'drive',
          params: { speed_ms: s, steering: st },
          issued_by: 'dashboard',
        }),
      });
    } catch { /* fire-and-forget */ }
  };

  // The safety gate rejects drive commands unless the rover is armed, so stop
  // sending as soon as that is no longer true.
  useEffect(() => {
    if (!canDrive && enabled) setEnabled(false);
  }, [canDrive, enabled]);

  // While enabled: publish at 5 Hz, so a slider change or a stop reaches the rover
  // within 0.2 s (RoverManual stops by itself after 2 s without commands).
  // When disabled: stop publishing.
  useEffect(() => {
    if (enabled) {
      wasEnabledRef.current = true;
      intervalRef.current = setInterval(() => {
        sendDrive(speedRef.current, steeringRef.current);
      }, 200);
    } else {
      if (intervalRef.current) {
        clearInterval(intervalRef.current);
        intervalRef.current = null;
      }
      // Reset the sliders and send one final zero after an active drive session.
      setSpeed(0);
      setSteering(0);
      if (wasEnabledRef.current) {
        if (canDriveRef.current) sendDrive(0, 0);
        wasEnabledRef.current = false;
      }
    }
    return () => {
      if (intervalRef.current) {
        clearInterval(intervalRef.current);
        intervalRef.current = null;
      }
    };
  }, [enabled]);

  return (
    <Card title="Manual drive" tag={enabled ? 'SENDING 5 HZ' : null} tagTone={enabled ? 'warn' : null}>
      <label className={`switch ${canDrive ? '' : 'is-disabled'}`}>
        <input
          id="drive-enable"
          type="checkbox"
          checked={enabled}
          disabled={!canDrive}
          onChange={(e) => setEnabled(e.target.checked)}
        />
        <span>Enable manual drive</span>
      </label>
      {!canDrive && <p className="note">Available once the rover is armed and telemetry is live.</p>}
      <div className={enabled ? '' : 'is-off'}>
        <div className="slider">
          <div className="slider-head">
            <label className="label" htmlFor="drive-speed">Speed</label>
            <span className="mono">{speed.toFixed(1)}<span className="unit">m/s</span></span>
          </div>
          <input
            id="drive-speed"
            type="range"
            min={0}
            max={2}
            step={0.1}
            value={speed}
            onChange={(e) => setSpeed(parseFloat(e.target.value))}
          />
        </div>
        <div className="slider" style={{ marginTop: 10 }}>
          <div className="slider-head">
            <label className="label" htmlFor="drive-steering">Steering</label>
            <span className="mono">{steering.toFixed(2)}</span>
          </div>
          <input
            id="drive-steering"
            type="range"
            min={-1}
            max={1}
            step={0.05}
            value={steering}
            onChange={(e) => setSteering(parseFloat(e.target.value))}
          />
        </div>
        <div className="btn-row" style={{ marginTop: 12 }}>
          <button
            type="button"
            className="btn btn-sm"
            onClick={() => {
              setSpeed(0);
              setSteering(0);
              if (enabled) sendDrive(0, 0);
            }}
          >
            Zero speed and steering
          </button>
        </div>
      </div>
      <p className="note">
        Forward only. Open loop: speed sets a throttle level. Up to 0.5 m/s the
        rover drives at its slowest setting (about 0.3 m/s); above that the
        throttle rises a little and stops rising at 0.8 m/s.
      </p>
    </Card>
  );
}

function RecordingCard({ diskFreeGb }) {
  const { send } = useCommands();
  return (
    <Card title="Recording">
      <div className="btn-row">
        <button type="button" className="btn btn-danger" onClick={() => send('record', { action: 'start' })}>
          ● Start segment
        </button>
        <button type="button" className="btn" onClick={() => send('record', { action: 'stop' })}>
          ■ Stop
        </button>
      </div>
      <div className="kv">
        <Row label="Rover disk free" value={num(diskFreeGb)} unit="GB" tone={(diskFreeGb ?? 0) < 5 ? 'warn' : 'idle'} />
      </div>
      <p className="note">
        Each start opens a new bag segment on the rover; stop finalizes it. The rover's
        recorder starts by itself with the rover. Camera bags grow by about 0.5 GB per
        minute (measured on the rover).
      </p>
    </Card>
  );
}

// ── Command log ──────────────────────────────────────────────────────

function normalizeCommandLogEntry(entry) {
  if (!entry) return null;
  return {
    cmdId: entry.cmdId ?? entry.cmd_id ?? 'unknown',
    cmdType: entry.cmdType ?? entry.cmd_type ?? 'unknown',
    ackStatus: entry.ackStatus ?? entry.ack_status ?? 'UNKNOWN',
    message: entry.message ?? '',
    roundTripMs: entry.roundTripMs ?? entry.round_trip_ms ?? 0,
  };
}

function ackTone(status) {
  if (/REJECTED|FAILED/.test(status)) return 'crit';
  if (/ACCEPTED|COMPLETED/.test(status)) return 'ok';
  return 'idle';
}

function CommandLogCard({ ackData }) {
  const [log, setLog] = useState([]);

  useEffect(() => {
    fetch('/api/command/history')
      .then((r) => r.json())
      .then((entries) => (Array.isArray(entries) ? entries.map(normalizeCommandLogEntry).filter(Boolean) : []))
      .then(setLog)
      .catch(() => {});
  }, []);

  useEffect(() => {
    if (!ackData) return;
    const nextEntry = normalizeCommandLogEntry(ackData);
    if (!nextEntry) return;
    setLog((prev) => {
      const filtered = prev.filter((entry) => entry.cmdId !== nextEntry.cmdId);
      return [nextEntry, ...filtered].slice(0, 50);
    });
  }, [ackData]);

  return (
    <Card title="Command log" tag={log.length ? `${log.length}` : null} wide>
      {log.length === 0 ? (
        <p className="note">No commands sent yet. Each command and the rover's answer appear here.</p>
      ) : (
        <div className="log-wrap">
          <table className="log">
            <thead>
              <tr><th>Status</th><th>Command</th><th>Answer</th><th>Round trip</th><th>ID</th></tr>
            </thead>
            <tbody>
              {log.map((entry) => (
                <tr key={entry.cmdId}>
                  <td><span className={`status tone-${ackTone(entry.ackStatus)}`}>{entry.ackStatus.replace(/^ACK_/, '')}</span></td>
                  <td className="mono">{entry.cmdType}</td>
                  <td>{entry.message}</td>
                  <td className="mono">{entry.roundTripMs} ms</td>
                  <td className="mono muted">{String(entry.cmdId).slice(0, 8)}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      )}
    </Card>
  );
}

// ── App ──────────────────────────────────────────────────────────────

// The rover answers Disarm and E-STOP once PX4 itself reports disarmed (it
// repeats the disarm until then), or with a failure after about 3 s.
const DISARM_COMMANDS = { disarm: 'Disarm', estop: 'E-STOP' };

export default function App() {
  const health = useWebSocket('/ws/health', '/api/health/history');
  const ackData = useWebSocket('/ws/cmd_ack');
  const link = useLinkState(health);
  const [theme, cycleTheme] = useTheme();
  const { toasts, notify, dismiss } = useToasts();
  const [hwMode, setHwMode] = useState({});

  useEffect(() => {
    const entry = normalizeCommandLogEntry(ackData);
    const name = entry && DISARM_COMMANDS[entry.cmdType];
    if (!name) return;
    if (entry.ackStatus === 'ACK_COMPLETED') {
      notify(`${name}: ${entry.message}`, 'ok');
    } else if (/REJECTED|FAILED/.test(entry.ackStatus)) {
      const why = entry.message === 'ACK timeout' ? 'no answer from the rover' : entry.message;
      notify(`${name} NOT confirmed: ${why}. If the motor may still be live, cut its power.`, 'crit', true);
    }
  }, [ackData, notify]);

  useEffect(() => {
    const fetchHwMode = () => {
      fetch('/api/hw_mode')
        .then((r) => r.json())
        .then(setHwMode)
        .catch(() => {});
    };
    fetchHwMode();
    const interval = setInterval(fetchHwMode, 10000);
    return () => clearInterval(interval);
  }, []);

  const send = useCallback(async (cmdType, params = {}) => {
    try {
      const res = await fetch('/api/command', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ cmd_type: cmdType, params, issued_by: 'dashboard' }),
      });
      const data = await res.json();
      if (data.error) {
        notify(`${cmdType} rejected: ${String(data.error).replace(/^Safety gate rejected: /, '')}`);
        return false;
      }
      return true;
    } catch (e) {
      notify(`${cmdType} not sent: ${e.message}`);
      return false;
    }
  }, [notify]);

  const px4 = health?.px4 || {};
  const extMode = isExternalMode(px4);
  const armed = !!px4.armed;
  // Telemetry cards show the last values received when the link is down.
  const stale = !link.live && health != null;
  const readinessView = buildReadinessView({ health, link });
  // null for a rover that does not report its network: no card.
  const networkView = buildNetworkView({ health, link });
  // /api/ego answers {} before the rover sent anything.
  const egoMessage = useWebSocket('/ws/ego', '/api/ego');
  const ego = egoMessage && typeof egoMessage.seq === 'number' ? egoMessage : null;
  const egoLink = useLinkState(ego);
  const costmapMessage = useWebSocket('/ws/ego_costmap', '/api/ego_costmap');
  const costmap = useDecodedCostmap(costmapMessage);
  const course = useCourseMap();
  const egoView = buildEgoView({ ego, link: egoLink, costmap, course });

  return (
    <CommandContext.Provider value={{ send, notify }}>
      <TopBar link={link} health={health} px4={px4} extMode={extMode} theme={theme} cycleTheme={cycleTheme} />
      <main className="page">
        <ReadinessCard view={readinessView} />
        <EgoCard
          view={egoView}
          ego={ego}
          nav2={health?.nav2}
          slamLatencyMs={health?.slamLatencyMs}
          canSendGoal={armed && link.live}
          goalBlockedReason="Goals are accepted once the rover is armed and telemetry is live."
        />
        <div className="grid">
          {/* The alerts card is short and its row is as tall as the cameras card,
              so the network card fits below it without moving any other card. */}
          <div className="stack">
            <AlertsCard alerts={health?.activeAlerts} stale={stale} />
            {networkView && <NetworkCard view={networkView} stale={stale} />}
          </div>
          <VehicleCard px4={px4} hwMode={hwMode.px4} stale={stale} showRemote={!!getReadiness(health)} />
          <CamerasCard health={health} hwMode={hwMode.camera} stale={stale} />
          <ComputerCard jetson={health?.jetson} hwMode={hwMode.jetson} stale={stale} />
          <ModesCard px4={px4} extMode={extMode} />
          <DriveCard canDrive={armed && link.live} />
          <OriginCard px4={px4} live={link.live} stale={stale} />
          <RecordingCard diskFreeGb={health?.jetson?.diskFreeGb} />
          <CommandLogCard ackData={ackData} />
        </div>
      </main>
      <Toasts toasts={toasts} dismiss={dismiss} />
    </CommandContext.Provider>
  );
}
