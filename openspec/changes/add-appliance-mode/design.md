## Context

Rover stack on the Jetson Xavier NX: systemd units (`scripts/systemd/units`)
start one component each inside the dev container. `rover_monitor` (one
component container: camera, PX4 and Jetson probes, aggregator, telemetry
publisher) publishes `/monitor/health` at 2 Hz and sends it as protobuf over
MQTT to the Control Center. `px4_bringup` runs the RoverManual external mode;
PX4 lists it as External Mode 1 (nav_state 23).

Safety facts this design must respect:

- Nothing here may arm the rover. Arming is the operator's act.
- The real ESC stops near mid PWM; RC mode switch "down" is PX4 Manual, where
  the non-centring throttle stick means full reverse once armed. This change
  must not make it easier to end up armed in Manual.
- In a dark room the T265 pose can run away (16.8 m in 15 s, 2026-11-20). The
  D435i colour camera runs at fixed exposure, so its mean brightness is a
  light meter.
- The T265 needs about 20 s between stop and start. Starting it re-enumerates
  the USB hub it shares with the D435i, so the D435i restarts with it
  (`PartOf=`).
- A hard kill of the mode node leaves its External Mode slot taken in PX4
  until PX4 drops it; a clean stop (SIGINT) unregisters.

## Goals / Non-Goals

Goals: no manual step before Arm; every refused Arm from the page has a reason
that names a part and an action; components that run without delivering are
restarted within limits; the rover can be operated with nothing but the rover
and a phone or laptop.

Non-goals: refusing the RC arm switch in PX4, the throttle stick, the
flight controller display, automatic reboot or USB port power cycling, a
login for the page.

## Decisions

### D1. The mode node selects its own mode

Owner: `px4_bringup`. A mode node knows best when it is registered, so
"registered again" needs no heuristics. Off by default
(`auto_activate:=false`), on in the `rover-px4-bringup` unit
(`ROVER_AUTO_DRIVE_MODE=true`). `start_jetson_session.sh` keeps its own
activation pane and is not changed.

Rules, evaluated every 0.5 s, first match wins:

| # | Condition | State | Sends |
|---|---|---|---|
| 1 | disabled | `off` | no |
| 2 | no `vehicle_status` for 2 s | `waiting`; the session starts over | no |
| 3 | `nav_state` is this mode | `active`; startup done | no |
| 4 | armed | `armed` | no |
| 5 | `nav_state` is not Hold (4) | `operator`; startup done | no |
| 6 | Hold, startup done, RC connected or RC state unknown | `rc` | no |
| 7 | Hold, otherwise | `selecting` | `VEHICLE_CMD_SET_NAV_STATE` every `retry_period_s` (2 s) |

After `max_attempts` (10) sends without reaching rule 3 the state is `failed`
and the period becomes `slow_retry_period_s` (10 s). A `VehicleCommandAck` for
the command with a result other than accepted goes into `detail`.

Why these rules: only Hold is ever left, because Hold is what PX4 falls back
to when nobody chose anything. Manual, Offboard and other external modes are
choices. With a remote control on, the rover acts once per PX4 session
(rule 7 while startup is not done) and then leaves Hold to the mode switch.
Without one, it returns to the drive mode whenever PX4 falls back to Hold
while disarmed, which also covers a mode node that was restarted.

RC connected = `failsafe_flags.manual_control_signal_lost == false`; unknown
until the first `failsafe_flags` message arrives.

Status topic (contract with rover_monitor):
`/px4_modes/drive_mode_status`, `std_msgs/msg/String`, RELIABLE +
TRANSIENT_LOCAL, depth 1, on change and every 2 s:

    mode=RoverManual;nav_state=23;state=selecting;detail=attempt 2

`detail` is the last key and runs to the end of the string. States: `off`,
`waiting`, `selecting`, `active`, `rc`, `operator`, `armed`, `failed`.

The rules live in a class without ROS dependencies
(`px4_bringup/drive_mode_selector.hpp`) with gtest cases for every row.

### D2. One readiness verdict, evaluated on the rover

Owner: `rover_monitor` aggregator, in a function without ROS dependencies
(`rover_monitor/readiness.hpp`) with gtest cases. The verdict answers: can the
rover be armed from the Control Center for computer-driven operation?

New inputs:

- `px4_probe`: `/fmu/out/failsafe_flags` gives `rc_connected` and a list of
  PX4-side codes for the current nav_state (`mode_req_*` bit masks decide
  which invalid flags matter).
- `cam_probe`: `brightness`, the mean of a sparse sample of the colour image,
  every Nth frame; -1 when not measured.
- `/px4_modes/drive_mode_status` (D1).
- The supervisor's state file (D4).

Items (`code`, default severity, part):

| Code | Severity | Part | Raised when |
|---|---|---|---|
| `PX4_LINK` | blocker | Flight controller | `px4.connected` false |
| `PX4_PREFLIGHT` | blocker | Flight controller | `armable` false and no specific code below explains it |
| `RC_SIGNAL`, `POSITION`, `ESC`, ... | blocker | per code | PX4-side code from the failsafe flags while `armable` is false |
| `DRIVE_MODE` | blocker | Drive mode | PX4 is not in an external mode (23..30); text depends on the D1 state |
| `BATTERY` | blocker | Battery | below `battery_min_pct` or no battery voltage |
| `TOO_DARK` | blocker | Lighting | D435i connected and `brightness` below `dark_brightness` |
| `RECOVERING_<part>` | blocker, healing | per part | the supervisor is acting on a part |
| `TRACKING_CAMERA` | warning | Tracking camera | T265 has no pose |
| `DEPTH_CAMERA` | warning | Depth camera | D435i not delivering |
| `MAP` | warning | Map | no fresh map to odom transform |
| `NAVIGATION` | warning | Navigation | Nav2 not available |
| `COMPUTER_HOT`, `DISK_LOW` | warning | Computer | existing alert conditions |

Every item carries `message` (what is wrong) and `action` (what to do), both
in plain words without component names such as XRCE, DDS or EKF. A part the
supervisor gave up on gets the action "Switch the rover off, wait 10 seconds
and switch it on again."

Startup grace: for `startup_grace_s` (360 s) after the monitor starts, an item
for a part that has not been good once is reported with severity `starting`.

Bench mode (`readiness.bench_mode`, default false, `ROVER_BENCH_MODE` in
`/etc/default/rover-stack`): `BATTERY` and `TOO_DARK` become warnings. PX4's
own checks are never overridden.

State, first match: armed gives `ARMED`; a blocker that is not healing gives
`CHECK`; a healing blocker gives `RECOVERING`; a `starting` item that would
block gives `STARTING`; otherwise `READY`. `ready_to_arm` is `state == READY`.

### D3. Control Center

- Arm gate: when the health message carries readiness, Arm needs
  `ready_to_arm`; the rejection text is the first blocker's part, message and
  action. Without readiness (older rover software) the gate uses `px4.armable`
  as before. Disarm and E-STOP stay unconditional.
- Drive readiness strip: the drive mode step shows what the rover is doing and
  needs no click; "Activate" stays as a fallback when the rover reports `off`,
  `failed` or nothing. The pre-arm step lists the blockers; warnings are shown
  below without blocking.
- `dashboard.hosts` (list) lets the page listen on several addresses.
- InfluxDB gets the brightness and the readiness state.

### D4. Supervisor on the host

Owner: `scripts/rover_units`. Host side, because it restarts systemd units;
Python 3.8 standard library only. One process:

- `supervisor.py` (unit `rover-supervisor.service`, root) holds the ladder.
- It starts `health_feed.py` in the container (through `unit_exec.sh`), which
  subscribes to `/monitor/health` and prints one JSON line per second. No
  line for 30 s while `rover-monitor` is active is itself a symptom.
- It reads unit states with `systemctl show`.

Ladder (per part: symptom, how long, actions with limits, settle time). The
policy is a table in `supervisor_policy.py` without I/O, so it runs under
`python3 -m unittest` with a fake clock.

| Part | Symptom | For | Action | Limit |
|---|---|---|---|---|
| any unit | systemd state `failed` | 10 s | `reset-failed`, start | 3 per hour |
| monitor | no health line | 30 s | restart `rover-monitor` | 3 per hour |
| px4_link | `px4.connected` false | 30 s | restart `rover-xrce` | 3 per hour |
| drive_mode | no mode announced, PX4 connected | 60 s | restart `rover-px4-bringup` | 2 per hour |
| depth_camera | no frames | 45 s | restart `rover-d435i` | 2 per hour |
| tracking_camera | no IMU data | 45 s | stop `rover-t265`, wait 20 s, start it and `rover-d435i` | 2 per hour |
| slam | no fresh map to odom transform, inputs good | 90 s | restart `rover-slam` | 2 per hour |
| navigation | Nav2 not available, SLAM good | 180 s | restart `rover-nav2` | 2 per hour |

Rules for every row:

- Never while armed. If the last known state was armed and the PX4 link is
  gone, the supervisor does nothing and says so.
- One action at a time. After an action, the part and everything that depends
  on it are left alone for the settle time.
- A unit in `activating` is waiting at its own gate and is left alone.
- A T265 without a pose is not restarted: in the dark a restart does not help.
- When a limit is used up the part is `gave_up` until the next boot or until
  it has been good for 10 minutes.
- `ROVER_SUPERVISOR_MODE=active|dry-run|off` (default `active`); `dry-run`
  logs what it would do. A file `/dev/shm/rover_units/supervisor.pause`
  pauses it.

State file (contract with rover_monitor): `/dev/shm/rover_units/supervisor.state`,
written atomically every 2 s, `key=value` lines:

    updated=1795000000
    mode=active
    state=watching
    acting_on=depth_camera
    action=restarting the depth camera (try 1 of 2)
    gave_up=tracking_camera
    waiting=slam,navigation

`state`: `watching`, `acting`, `gave_up`, `paused`, `dry-run`. Part ids:
`monitor`, `px4_link`, `drive_mode`, `depth_camera`, `tracking_camera`,
`slam`, `navigation`. The aggregator treats a file older than 15 s as "no
supervisor".

### D5. Away from home

- `control_center/Dockerfile.prebuilt` builds the image without the Node stage
  from the tracked `ui/dist`, for the Xavier and the TX1.
- `scripts/install_rover_control_center.sh` runs the stack on the rover: broker
  on localhost, page on the addresses given, InfluxDB with a retention, and
  `ROVER_BROKER_HOST=127.0.0.1`. With `--mirror-host` the broker bridges
  telemetry out to a second Control Center and takes its commands in.
- `scripts/install_rover_hotspot.sh` adds a virtual AP interface next to the
  station interface (the Intel 8265 supports one managed and one AP interface
  on two channels) and a NetworkManager profile on 10.43.0.1/24. `--trial`
  brings it up without persistence and removes it after a timeout unless
  confirmed, because Wi-Fi is the only way to reach the rover.

### D6. Rover network: home Wi-Fi or the rover's own, chosen on the page

Found 2026-11-22: the Intel 8265 driver refuses a second (access point)
interface next to a connected station (EBUSY), so the rover's own network
runs on wlan0 itself and replaces the station connection while it is up.
D5's `install_rover_hotspot.sh` (virtual ap0) is replaced.

Owner: `rover-network.service` on the rover host (root, Python 3.8 standard
library, independent of rover-stack.target), `scripts/rover_units/network_mode.py`
with the rules in `network_mode_policy.py` (no I/O, unit tests with a fake
clock). It drives NetworkManager with `nmcli`.

Modes (the operator's choice, persisted in /etc/rover-network/mode, default
`auto`):
- `auto`: home Wi-Fi when a known network connects, otherwise the rover's own
  network.
- `rover`: always the rover's own network.
- `home`: never the rover's own network.

The rover's own network: NetworkManager profile `rover-ap` on wlan0, mode ap,
WPA2-PSK, band bg, channel 6, `ipv4.method shared`, 10.43.0.1/24,
autoconnect no (only the service starts it). SSID and channel in
/etc/default/rover-network; the password only in the profile (root, 0600),
given to the installer, never in the repository.

Rules, evaluated every second:
1. `rover`: the rover network is up; nothing else.
2. `home`: the rover network is down; NetworkManager connects known networks.
3. `auto`, station connected: stay.
4. `auto`, no station connection for 60 s: start the rover network.
5. `auto`, on the rover network: every 300 s, if no device has been joined for
   120 s and the rover is disarmed (vehicle.state fresh), stop the rover
   network and let NetworkManager try the known networks for 45 s; if none
   connects, start the rover network again.
6. After a request that starts the rover network: if no device joins within
   180 s, go back to the mode before the request (`last_result=reverted`).
7. After a request that leaves the rover network: if no station connection
   comes within 90 s, start the rover network again (`reverted`).
8. A request while vehicle.state says armed (fresh) is refused (`refused`):
   switching drops the page's connection, E-STOP and Disarm included.
   rover_monitor refuses first; this is the second line.
9. While the state says `active=rover` or `switching`, rover-wifi-watchdog
   does nothing.

Request file (contract with rover_monitor), written atomically (temp file +
rename) by telemetry_publisher, consumed (removed) by the service within 1 s:
`/dev/shm/rover_units/network.request`

    id=<cmd_id>
    mode=rover
    requested=<epoch s>

State file, written atomically every 2 s by the service; stale after 15 s:
`/dev/shm/rover_units/network.state`

    updated=<epoch s>
    mode=auto
    active=rover            # home | rover | switching | none
    ssid=rover              # network the rover is on, or offers
    address=10.43.0.1       # the rover's address on it
    clients=1               # devices joined to the rover network
    detail=<plain words for the operator>
    revert_at=<epoch s, 0 = none>
    last_id=<cmd_id of the last request>
    last_result=ok          # "" | ok | reverted | failed | refused
    rover_ssid=rover        # the rover network's name, also while on home Wi-Fi

rover_monitor refuses the command when this file is missing or stale (no
service would pick the request up), and while PX4 reports armed or was armed
when it last answered.

As built (2026-11-22), beyond the rules above:
- Every switch into home is guarded by rule 7, also a rule 6 revert to home;
  without a station within 90 s the mode becomes `auto` and the rover network
  comes back, so a revert to an out-of-range network cannot leave the rover
  with no network.
- Choosing `auto` while on the rover network leaves it at once (rule 7 guard).
- An unconfirmed switch is kept in /etc/rover-network/pending; after a restart
  or reboot its watch starts again with the full time.
- A device confirms rule 6 only once it got an address and talked to the
  rover; joining alone does not.
- A stale or missing vehicle.state blocks leaving the rover network (rule 5
  and requests): without the robot software the rover stays on its own network.
- `nmcli device connect` is never used (it may pick the always-available access
  point profile); the best saved station profile in range is brought up
  explicitly. rover-wifi-watchdog does the same.
- nmcli 1.22 refuses `connection.uuid` on `connection add`: NetworkManager
  picks the profile's UUID and the installer reads it back by name.

Vehicle file, written atomically every heartbeat by telemetry_publisher
(stale after 5 s): `/dev/shm/rover_units/vehicle.state`

    updated=<epoch s>
    armed=0
    px4_connected=1

Telemetry: telemetry_publisher reads network.state at each heartbeat and fills
`RoverHealth.network` (protobuf only; no ROS message change). Stale or missing:
the field is left unset. Command: `CMD_SET_NETWORK_MODE` on
`rover/cmd/network` (QoS 2), `RoverCommand.set_network_mode.mode`; the rover
refuses it while armed and acks ACCEPTED once the request file is written
(the page loses its connection during a switch, so no completion ack).
Control Center: gate refuses while armed or with stale telemetry; a Network
card shows the network and the three modes, with a confirm step that says
where to reconnect. The rover-hosted Control Center's mirror bridge carries
`rover/cmd/network` in.

## Risks / Trade-offs

- The drive mode is now selected without a click. Mitigation: only from Hold,
  only disarmed, at most once per PX4 session when a remote control is on.
- A wrong blocker stops work from the page. Mitigation: bench mode; the RC arm
  switch is unaffected because PX4 does not see the rover-side blockers.
- A supervisor can make things worse by restarting. Mitigation: limits, settle
  times, dry-run mode, the pause file, and never while armed.
- The readiness verdict does not reach the RC arm switch in this change.

## Open Questions

- Throttle stick: remap to a self-centring stick, or refuse arming in Manual
  unless the throttle reads stop?
- Does the TX1 stay at home as history and remote view, or travel with the
  rover?
