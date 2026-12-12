# Appliance mode: task tracker

Branch: `task/motion-control-tuning`. See `design.md` for the contracts.

## 1. Contracts

- [x] 1.1 Extend `rover_health.proto` on both sides: `ReadinessItem`, `Readiness`, `RoverHealth.readiness`, `CamStatus.brightness`, `Px4Status.rc_connected`.
- [x] 1.2 Fix the drive-mode status topic, the supervisor state file and the part ids in `design.md`.

## 2. Automatic drive mode (`px4_bringup`)

- [x] 2.1 `DriveModeSelector`: the rules of design D1 without ROS dependencies, with gtest cases for every rule.
- [x] 2.2 ROS glue: PX4 status, failsafe flags and command ACK in; `VEHICLE_CMD_SET_NAV_STATE` and `/px4_modes/drive_mode_status` out.
- [x] 2.3 Wire it into the four rover mode mains behind `auto_activate` (default off); launch argument.
- [x] 2.4 `rover-px4-bringup` unit passes `auto_activate:=${ROVER_AUTO_DRIVE_MODE}` (default true).

## 3. Readiness (`rover_monitor`)

- [x] 3.1 `px4_probe`: failsafe flags, remote control state, PX4-side reason codes.
- [x] 3.2 `cam_probe`: colour image brightness from a sparse sample.
- [x] 3.3 Readiness evaluator without ROS dependencies, with gtest cases for every item and state rule.
- [x] 3.4 Aggregator: drive-mode status, supervisor state file, startup grace, bench mode; readiness in `RoverHealth`.
- [x] 3.5 Telemetry: readiness, brightness and remote control state in the protobuf.

## 4. Control Center

- [x] 4.1 Arm gate uses `ready_to_arm` and answers with the rover's reason; falls back to `px4.armable` for a rover without readiness.
- [x] 4.2 Drive readiness strip: automatic drive mode step, blockers with part, message and action, warnings, banner per state.
- [x] 4.3 `dashboard.hosts`: the page listens on several addresses.
- [x] 4.4 InfluxDB: brightness and readiness state.
- [x] 4.5 Tests (pytest, `node --test`) and a rebuilt `ui/dist`.

## 5. Self-healing

- [x] 5.1 Input gates of 2026-11-20: SLAM and Nav2 wait for valid odometry; the T265 unit starts on IMU data; non-finite odometry is dropped.
- [x] 5.2 `supervisor_policy.py`: ladder and rules without I/O, unit tests with a fake clock.
- [x] 5.3 `supervisor.py`, `health_feed.py`, `rover-supervisor.service`; state file; dry-run and pause.
- [x] 5.4 Installer and `status.sh` know the supervisor and the new settings.

## 6. Away from home

- [x] 6.1 `Dockerfile.prebuilt` and the rover compose override.
- [x] 6.2 `install_rover_control_center.sh` with the mirror bridge and a dry-run.
- [ ] 6.3 `install_rover_hotspot.sh` with a trial that undoes itself. Tried on the rover 2026-11-22: the trial failed safely (removed itself, station untouched); the kernel refused to bring ap0 up (EBUSY), see below.

## 6b. Rover network chosen on the page (design D6, user's go 2026-11-22)

- [x] 6b.1 Contract: NetworkStatus, SetNetworkMode, CMD_SET_NETWORK_MODE in both protos; request/state/vehicle files in design D6.
- [x] 6b.2 rover-network.service: policy (rules 1-8) + executor + installer `install_rover_network.sh` (profile `rover-ap` on wlan0); replaces `install_rover_hotspot.sh`.
- [x] 6b.3 rover-wifi-watchdog stands down while the rover network is up (rule 9).
- [x] 6b.4 rover_monitor: command `rover/cmd/network` (refused while armed), request file, vehicle file, `RoverHealth.network`.
- [x] 6b.5 Control Center: gate, gateway topic, Network card with confirm step and countdown; mirror bridge carries `rover/cmd/network`.
- [ ] 6b.6 Rover, disarmed: install in `auto` (stays on home Wi-Fi), switch to the rover network from the page, a phone joins `rover` and opens 10.43.0.1:8080, switch back; revert after 180 s without a device. Done 2026-11-22: installed in `auto`, the rover stayed on PangMi (rule 3), both pages show the network status, a `set_network_mode auto` from the page went page -> rover_monitor (ack 72 ms) -> service (`last_result=ok`). Pending: the phone test (the user does it later), i.e. whether NetworkManager 1.22 runs the access point on the 8265's wlan0.

## 7. Verification

- [x] 7.1 Build and unit tests in the dev container (`px4_bringup`, `rover_monitor`, `realsense_camera_bringup`), Control Center and supervisor tests on the host.
- [x] 7.2 Rover, disarmed: deploy, reboot the Xavier, the drive mode is selected with no click, the page shows the verdict and its reasons.
- [x] 7.3 Rover, disarmed: supervisor in dry-run on a healthy stack (no action), then active with an injected software fault (frozen monitor) and its recovery.
- [x] 7.4 Control Center on the TX1 updated; page checked with screenshots.
- [x] 7.5 Rover-hosted Control Center tried on the rover (install, switch, both pages live, commands answered). The rover's own Wi-Fi network is not tried yet (needs a name and password).

- [x] 7.6 Whole-system power cycle (2026-11-22 22:20, rover switched off and on, TX1 rebooted): every unit came up by itself; RoverManual registered in External Mode 1 again and was selected on the first try about 2 min after power-on; Nav2 active about 6 min 15 s after power-on (later than 15 Nov because SLAM and Nav2 wait for odometry and a map); D435i 11.8/13.2 Hz to a subscriber, T265 188/27 Hz, /scan 13 Hz, SLAM 0 errors; verdict CHECK with only Battery and Lighting; supervisor no action; network service stayed on PangMi; rover-hosted Control Center and mirror back; TX1 back on its cable about 1 min after its reboot.

## 8. Wrap-up

- [ ] 8.1 Spec deltas under `specs/`, `openspec validate`.
- [ ] 8.2 Operator manual and developer reference updated.
- [x] 8.3 Commits per part, pushed (parts 2-5; part 6 stays local until tried on the rover).

## Follow-up (needs the operator at the rover, not in this change)

- Refuse the RC arm switch through a PX4 arming check fed by the readiness verdict.
- Throttle stick: remap, or refuse arming in Manual unless the throttle reads stop.
- Readiness line on the flight controller's display.
- Arming test on the stand with the new gate.

## Found during verification (2026-11-22)

- After the Xavier-only reboot RoverManual registered as External Mode 2
  (nav_state 24) although the previous run unregistered cleanly; the RC mode
  switch's middle position selects External Mode 1. The automatic selection
  uses the mode's own id, so the rover still reached RoverManual.
- The readiness refusal during STARTING lists every part still starting,
  including map and navigation, which do not block.
- TOO_DARK has no hysteresis; a room near the threshold would flip.
- The T265 IMU check in cam_probe means "a publisher exists", not "data
  flows", so the supervisor's tracking camera row rarely triggers.
- A dead dev container is not restarted by the supervisor
  (rover-container is a oneshot unit).
- Mode node stopped while the PX4 link is down (rover-px4-bringup Requires
  rover-xrce, so a supervisor restart of the link stops it): it cannot
  unregister, PX4 keeps the slot, and the next registration moves to a new
  slot. A PX4 reboot clears this. Follow-up: keep the mode node across link
  restarts, and re-register when PX4 rebooted.
- A shell command that never finishes (listener -n 50 on a silent topic) was
  followed by PX4 going silent on XRCE and USB MAVLink (likely cause, not
  proven). Only use commands that finish on the Cube.
- Rover Wi-Fi network: the Intel 8265 (iwlwifi, firmware 36.77d01142.0,
  kernel 5.10.120-tegra) advertises one station plus one access point on two
  channels, but refused to bring the access point interface up next to the
  connected station ("Could not set interface ap0 flags (UP): Device or
  resource busy", no kernel message). Options: the rover's own network only
  when no known network is in range (access point on wlan0, no concurrency
  needed), or a USB Wi-Fi adapter for the rover's network.
- The rover also knows the open network "aohostels FREE Wifi" (autoconnect
  yes): in `auto` it counts as home when it connects, even if it blocks access
  to the rover. Suggested to the user: turn its autoconnect off.
- Mode `home` never starts the rover network by itself: if the home network
  disappears in that mode, only the USB cable or a keyboard gets in.
