## Why

The rover is going to be used by someone who does not know how it is built.
Today that person cannot operate it:

- After power-on the stack comes up by itself, but PX4 stays in Hold. Somebody
  has to press "Activate RoverManual" in the Control Center before arming is
  possible (step 03 of the Drive readiness strip).
- When arming is not possible, the page says "PX4 pre-arm checks are failing"
  and nothing else. `armable` is PX4's `pre_flight_checks_pass` only; no reason
  reaches the page, and conditions PX4 does not know about (no drive battery
  on a USB-powered flight controller, a dark room in which the T265 pose runs
  away) do not refuse arming at all.
- systemd restarts a component only when its process exits. A component that
  runs but delivers nothing (a frozen monitor, a camera driver without frames)
  stays that way until someone restarts it by hand.
- Operating the rover needs three things that stay at home: the home router,
  internet for Tailscale, and the Control Center machine.

## What Changes

- **Automatic drive mode.** The drive mode node selects its own mode while PX4
  is disarmed and in Hold. It never arms, never acts while armed, and leaves a
  mode chosen by the operator or by the remote control's mode switch alone.
- **Readiness with reasons.** rover_monitor evaluates one verdict on the rover:
  starting, ready, armed, check needed, or recovering. Each reason names the
  part, what is wrong and what the operator can do. New inputs: PX4's failsafe
  flags, whether a remote control is connected, and the brightness of the
  D435i colour image.
- **Control Center.** The Drive readiness strip shows the verdict and the
  reasons, the drive mode step needs no click, and Arm is refused with the
  rover's own reason. A bench setting on the rover turns the rover-side
  blockers (battery, darkness) into warnings.
- **Self-healing.** A supervisor on the rover watches the health stream and the
  units, and restarts a component that is failed or runs without delivering,
  along a fixed ladder with limits. It never acts while the rover is armed and
  reports what it is doing and what it gave up on.
- **Units wait for their inputs** (work of 2026-11-20, included here): SLAM and
  Nav2 launch once valid odometry flows instead of launching and timing out;
  the T265 unit counts as started when its driver delivers data; non-finite
  odometry is dropped before it reaches TF.
- **Away from home.** The Control Center can run on the rover itself and mirror
  its telemetry to a second Control Center when that one is reachable. The
  rover can offer its own Wi-Fi network next to the one it has joined.

Arming stays the one deliberate act of the operator. Nothing in this change
arms the rover.

## Capabilities

### New Capabilities
- `drive-readiness`: automatic drive mode selection and the rover-side
  readiness verdict with reasons.
- `self-healing`: the supervisor, its recovery ladder and its limits.
- `rover-hosted-control-center`: Control Center, broker mirror and Wi-Fi
  network on the rover.

### Modified Capabilities
- `px4-integration`: the mode node can select its own mode.
- `px4-monitoring`: failsafe flags and remote control state.
- `camera-monitoring`: colour image brightness.
- `health-aggregation`: readiness in the health message.
- `telemetry-publishing`: readiness in the telemetry.
- `control-center`: readiness strip, arm gate, several listen addresses.
- `host-deployment`: supervisor unit, input gates, prebuilt-UI image.

## Impact

- Code: `src/px4_bringup`, `src/rover_monitor`, `src/realsense_camera_bringup`
  (odometry validity), `control_center`, `scripts/rover_units`,
  `scripts/systemd`, `scripts/install_rover_*.sh`.
- Wire format: `RoverHealth` gains `readiness`, `CamStatus.brightness` and
  `Px4Status.rc_connected`. Old and new sides interoperate: an old Control
  Center ignores the new fields, a new one falls back to `px4.armable` when
  the rover sends no readiness.
- Behaviour on the rover: PX4 leaves Hold for RoverManual by itself after
  power-on; the Control Center refuses Arm without a drive battery or in a
  dark room unless bench mode is on; a supervisor restarts components.
- Not part of this change (needs the operator at the rover): refusing the RC
  arm switch through a PX4 arming check, the non-centring throttle stick, a
  readiness line on the flight controller's display, port power cycling.
