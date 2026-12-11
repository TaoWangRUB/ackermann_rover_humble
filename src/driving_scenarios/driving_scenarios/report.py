"""Output of a run: the console table, the result JSON and the samples CSV."""

import csv
import json
import math
import os
from typing import Any, Dict, List, Optional, Tuple

from .judges import Sample

CSV_FIELDS = ('t', 'act', 'x', 'y', 'yaw_deg', 'roll_deg', 'pitch_deg', 'speed', 'piece', 'section', 'offset',
              'state', 'est_along', 'est_across', 'goal', 'recoveries', 'clearance')

# The stack parameters in the one-line summary (label, node/name).
STACK_SUMMARY = (
    ('FollowLane max_speed', 'controller_server/FollowLane.max_speed_mps'),
    ('min_speed', 'controller_server/FollowLane.min_speed_mps'),
    ('accel', 'controller_server/FollowLane.max_accel_mps2'),
    ('decel', 'controller_server/FollowLane.max_decel_mps2'),
    ('lateral', 'controller_server/FollowLane.max_lateral_accel_mps2'),
    ('lane_borrow', 'controller_server/FollowLane.lane_borrow'),
    ('| velocity_smoother max_velocity', 'velocity_smoother/max_velocity'),
    ('max_accel', 'velocity_smoother/max_accel'),
    ('max_decel', 'velocity_smoother/max_decel'),
)
# The drive mode's own part of the summary (runner.DRIVE_MODES; the session's DRIVE_MODE).
DRIVE_SUMMARY = {
    'manual': ('| RoverManual max_speed', 'rover_manual_mode/max_speed'),
    'speed_rate': ('| Rover Speed Rate max_yaw_rate', 'rover_speed_rate_mode/max_yaw_rate'),
}


def _short(v) -> str:
    if isinstance(v, bool) or v is None:
        return 'not read' if v is None else str(v).lower()
    if isinstance(v, float):
        return f'{v:g}'
    if isinstance(v, (list, tuple)):
        return '[' + ', '.join(_short(x) for x in v) + ']'
    return str(v)


def stack_text(params: Dict[str, Any], drive_mode: Optional[str] = 'manual') -> str:
    """One line with the stack's speed and acceleration limits ('node/name' -> value) and the drive
    mode's own (manual, the default, as before drive modes were recorded)."""
    summary = STACK_SUMMARY + ((DRIVE_SUMMARY[drive_mode],) if drive_mode in DRIVE_SUMMARY else ())
    text = ', '.join(f'{label} {_short(params.get(key))}' for label, key in summary).replace(', |', ' |')
    if drive_mode and drive_mode not in DRIVE_SUMMARY:
        text += f' | drive mode {drive_mode}'
    return text


def flat_params(nested: Dict[str, Dict[str, Any]]) -> Dict[str, Any]:
    return {f'{node}/{name}': v for node, values in (nested or {}).items() for name, v in values.items()}


def _round(v, n=4):
    if isinstance(v, float):
        if not math.isfinite(v):
            return None
        return round(v, n)
    if isinstance(v, dict):
        return {k: _round(x, n) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_round(x, n) for x in v]
    return v


def write_json(result: Dict[str, Any], path: str) -> None:
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(_round(result), f, indent=1)
        f.write('\n')
    os.replace(tmp, path)


def _num(v, n=4):
    return '' if v is None else f'{v:.{n}f}'


def write_csv(samples: List[Sample], clearances: List[Optional[float]], path: str) -> None:
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(CSV_FIELDS)
        for s, c in zip(samples, clearances):
            w.writerow([f'{s.t:.3f}', s.act, _num(s.x), _num(s.y), _num(math.degrees(s.yaw), 2),
                        _num(math.degrees(s.roll), 2), _num(math.degrees(s.pitch), 2), _num(s.speed, 3),
                        s.piece or '', s.section or '', _num(s.offset), s.state or '', _num(s.est_along),
                        _num(s.est_across), s.goal or '', '' if s.recoveries is None else s.recoveries,
                        _num(c)])


def _verdict_cells(v: Dict[str, Any]) -> Tuple[str, str, str, str]:
    m = v.get('measured')
    if isinstance(m, float):
        m = f'{m:+.3f}' if v['key'].startswith(('stop_error', 'estimate')) else f'{m:.3f}'
    elif m is None:
        m = '-'
    return (v['key'], str(m), v['limit'], v['result'])


def table(result: Dict[str, Any]) -> str:
    """One table: act, action, sim seconds, one line per verdict (notes on a line below)."""
    head = ('act', 'action', 'sim s', 'verdict', 'measured', 'limit', 'result')
    rows: List[Tuple[Tuple[str, ...], str]] = [(head, '')]

    def add(first, cells, note=''):
        rows.append((first + cells, note))

    for a in result.get('acts', []):
        dur = a.get('duration_s')
        first = (a['act'], a['action'], '' if dur is None else f'{dur:.1f}')
        verdicts = a.get('verdicts', [])
        if not verdicts:
            add(first, ('(aborted)' if a.get('ended_by', '').startswith('aborted') else '(none)', '', '', ''))
        for i, v in enumerate(verdicts):
            add(first if i == 0 else ('', '', ''), _verdict_cells(v), v.get('note', ''))
        for ev in a.get('events', []):
            fired = ev.get('fired_t')
            when = '' if fired is None else f'at +{fired - a["start_t"]:.1f} s'
            if fired is not None and ev.get('speed_mps') is not None:
                when += f', {ev["speed_mps"]:.2f} m/s'
            add(('', f'event {ev["event"]}: {ev["action"]}', ''),
                ('fired' if fired is not None else 'did not fire', when, '', ''))
    story = result.get('story') or {}
    for i, v in enumerate(story.get('verdicts', [])):
        dur = story.get('duration_s')
        first = ('story', '', '' if dur is None else f'{dur:.1f}') if i == 0 else ('', '', '')
        add(first, _verdict_cells(v), v.get('note', ''))
    widths = [max(len(r[0][i]) for r in rows) for i in range(len(head))]
    out = []
    for cells, note in rows:
        out.append('  '.join(c.ljust(w) for c, w in zip(cells, widths)).rstrip())
        if note:
            out.append(' ' * (sum(widths[:4]) + 8) + f'({note})')
    if result.get('drive_mode'):
        out.append(f'drive mode: {result.get("drive_mode_name") or result["drive_mode"]} ({result["drive_mode"]})')
    if result.get('stack_parameters'):
        # A result written before drive modes were recorded ran RoverManual.
        out.append(f'stack: {stack_text(flat_params(result["stack_parameters"]), result.get("drive_mode") or "manual")}')
    for m in result.get('moves', []):
        if m.get('halts'):
            first = m['halts'][0]
            out.append(f'{m["entity"]} halted {len(m["halts"])} time{"s" if len(m["halts"]) > 1 else ""} so as not '
                       f'to drive into the rover (first at {first["t"]:.1f} s, its next pose '
                       f'{first["clearance_m"]:.3f} m from the rover)')
    rtf = story.get('real_time_factor')
    if rtf is not None:
        out.append(f'real-time factor of the story: {rtf:.2f} (sim s per wall s)')
    pf = result.get('px4_failure')
    if pf:
        detail = ', '.join(pf.get('flags') or []) or pf.get('reason', '')
        out.append(f'PX4 failure ({pf.get("kind")}): {detail}' if detail else f'PX4 failure ({pf.get("kind")})')
    for key, e in (result.get('px4_evidence') or {}).items():
        if isinstance(e, dict):
            out.append(f'PX4 evidence {key}: {e.get("file", "-")}' + (f' ({e["error"]})' if e.get('error') else ''))
        else:
            out.append(f'PX4 evidence {key}: {e}')
    return '\n'.join(out)
