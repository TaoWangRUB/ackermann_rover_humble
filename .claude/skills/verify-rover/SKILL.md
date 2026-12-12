---
name: verify-rover
description: Prove that a change in this rover repository works before calling it done, fixed or verified. Use it to pick the proof that fits the change, to start, check and stop a simulator session, to run driving scenarios, and to collect the evidence files a report needs. Use it also before any simulator session or scenario run started for another reason.
---

# Verify a rover change

A change is done when a check that fits it has passed and the evidence is in a
file. `CLAUDE.md` (Proof) says what counts, `AGENTS.md` holds the full workflow
and the limits. This skill is the procedure. Commands run on the host, from the
main checkout, unless a step says otherwise.

## 1. Pick the proof

| What changed | Run | Evidence to keep |
|---|---|---|
| Code in a package | build and that package's tests (step 3) | the `colcon test-result` summary |
| Launch files, parameters, node wiring | session up and doctor (steps 4, 5) | the doctor's output, `stages.txt` |
| Driving behaviour: PX4 parameters, controllers, Nav2, lane following | session, doctor, scenarios (steps 4 to 6) | `result.json` of every run |
| Course map, course position | `./scripts/check_course_sim.sh` (about 10 minutes, its own session) | its `results.json` |
| Control Center | the page from the running build (step 9) | a screenshot |
| A script under `scripts/` | its tests (`scripts/tests/`, `scripts/rover_units/tests/`), `shellcheck`, one real run | the test output |
| The whole repository, before a hand-over | `./scripts/verify_agent_work.sh` | its summary table |
| Anything for the real rover | the simulator proof | reported as "not tested on the rover" |

Write the finish condition down before the first run: which checks, which limits.

## 2. Before anything runs

    ./scripts/sim_doctor.sh --preflight

- `simulator_free` must be PASS. Only one simulator session runs on this laptop.
  A FAIL names the session that runs and who started it. If it is not yours:
  wait. Do not stop it, do not restart it, do not build in the main checkout
  while it runs.
- A simulator session runs the main checkout: the container has it at
  `/workspace` and the session uses its `install/`. A change that exists only in
  a git worktree is not in the run. Build and unit-test it in the worktree
  (step 3), then bring it into the main checkout and build it there, with no
  session running.
- `build_idle` FAIL: a `colcon build` runs in the main checkout and rewrites the
  install a session would run from. Wait for it. A WARN there (a test run, a
  build in a worktree folder) only costs speed.
- `build_fresh` WARN: a package was built before its sources changed. Build it
  before trusting a run.
- Run compose (`dcomp up`, `build`) from the main checkout only.
  `scripts/lib/dc.sh` refuses `up`, `create` and `run` from a worktree. Never run
  `dcomp down` while a session runs: it removes the container every session
  runs in.
- The lead tells the user, in its next message, before the first run that moves
  the simulated rover: which scenario, which drive mode. A notice, not a question.
- Note the start with the local time in the task's notes, and each decision in
  the log: `./scripts/log_decision.sh TASK PHASE DECISION WHY EVIDENCE RESULT`
  (appends to `artifacts/ai/TASK/decisions.tsv`).

## 3. Build and tests

`AGENTS.md` sections 1 and 2, in the container. Test every package you changed.
A build that passes is not proof of anything but the build.

A change in a git worktree is built and tested in the worktree's own folders,
on top of the main checkout's install. This leaves the main checkout's `build/`
and `install/` alone (measured 2026-12-12):

    source scripts/lib/dc.sh
    dcomp exec -T ackermann_slam bash -c '
      cd /workspace/.worktrees/<name>
      source /opt/ros/$ROS_DISTRO/setup.bash && source /workspace/install/setup.bash
      nice -n 19 colcon build --symlink-install --packages-select <packages>
      source install/setup.bash
      ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= \
        nice -n 19 colcon test --event-handlers console_direct+ --return-code-on-test-failure --packages-select <packages>
      colcon test-result --verbose'

Packages you do not select come from the main checkout's `install/`, so select
every package the change touches. Remove the worktree's `build/`, `install/` and
`log/` when you are done.

## 4. Session up

    ./scripts/start_sim_session.sh              # domain 78, PX4 speed and rate mode, 2 m/s profile
    ./scripts/start_sim_session.sh --rover-speed   # the rover's 0.30 m/s, for the regression set

It never arms. It is ready when it ends without `FAILED`. Its logs, `stages.txt`
and `checks.log` are in `${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/`. After a
failed start read the log of the stage that failed, then run
`./scripts/stop_sim_session.sh` before the next try. `run_scenario.sh --fresh`
starts a session that fits the scenario by itself, so step 4 is only needed for
work without a scenario.

## 5. Doctor

    ./scripts/sim_doctor.sh [--domain N]

Run it when a session is up, and again after the runs you want to rely on. With
`run_scenario.sh --fresh` the session starts and the first scenario runs in one
go, so the doctor comes right after that run. One line per check, exit code 0
only without a FAIL. A verdict of step 6 counts only if the doctor run after it
shows no FAIL and no SKIP.

- `owner` WARN: someone else started the session. Use it only if they agreed;
  never stop it, restart it or build under it.
- `drive_mode` WARN (`manual`): results do not validate driving behaviour. That
  needs `speed_rate`.
- `real_time_factor` FAIL (below 0.40): the stack is paced on wall time, so
  verdicts are not usable. The `laptop` line tells why (clamped CPU, weak
  charger, swap, load from other work).
- `logs` FAIL or WARN: read the lines it prints before going on.
- `source_after_start` WARN: the session started before the source changed.
  Restart it to run the change.

Run it also whenever a result looks odd: suspect the measurement before the
system.

## 6. Drive

    ./scripts/run_scenario.sh NAME [--fresh] [--stop-after]
    ./scripts/run_scenario.sh --all --fresh

Exit code: 0 PASS, 1 FAIL, 2 ABORTED, 3 NOT RUN. The scenarios are in
`src/driving_scenarios/scenarios/`; each `expect` block holds its limits.

- Validation runs in PX4's speed and rate mode. Scenarios with
  `speed_profile: sim` drive at up to 2 m/s and are the main set; the six with
  `speed_profile: rover` (0.30 m/s) are the regression set.
- One run is one sample. Say how many runs a number comes from, and repeat a run
  before claiming a small difference.
- Never relax an `expect` limit or a scenario to get a PASS. If a limit is
  wrong, say so and let the user decide.
- A drive outside the runner (your own `/cmd_vel` test or goal) only in the
  session's environment (`ROS_DOMAIN_ID` of the session,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`): a plain container shell is on the
  real rover's ROS domain. Check roll and pitch before and after, start with a
  short, slow command, and stop at anything unexpected.

## 7. Evidence

- Scenario results: `${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/scenarios/<scenario>_<time>/`
  with `result.json` and `samples.csv`. That folder is in memory and is gone
  after a reboot: copy what the report cites to `artifacts/ai/<task>/`.
- Quote from `result.json`: `verdict` and `reason`, `drive_mode`,
  `session.SPEED_PROFILE`, `git_commit` and `git_dirty`,
  `story.real_time_factor`, and each measured value with its limit
  (`story.verdicts`). `git_commit` and `git_dirty` describe the main
  checkout, whose build ran, even when the run was started from a worktree.
- A NOT RUN result has an empty `story`: it is no sample. Quote its `reason`
  and say what kept it from running.
- Distance errors (lane deviation, stop error) are taken at `base_link`, the
  centre of the rear axle.
- Mark every claim: measured (command or file), read from the code, or
  hypothesis. A process that exists, a log line that says "started" and the
  `error_code: 0` of `ros2 action send_goal` prove nothing.

## 8. Clean up

    ./scripts/stop_sim_session.sh [--domain N]
    ./scripts/sim_doctor.sh --preflight        # simulator_free must be PASS

Stop every session, tmux window and node you started, and confirm it. Leave a
session up only when the user asked for it, and say so in the report.

## 9. Other proofs

- **Control Center.** The page of the running build is `http://localhost:8080`.
  The doctor's `control_center_image` line says whether that build is older than
  the source; rebuild the image before a screenshot counts, from the main
  checkout and only while no session runs that is not yours (the page serves
  every session):

      docker compose -f control_center/docker-compose.yaml build control_center
      docker compose -f control_center/docker-compose.yaml up -d control_center

  Screenshot with Chrome in headless mode and a throwaway profile (measured
  2026-12-12; `--virtual-time-budget` lets the page finish loading):

      google-chrome --headless=new --user-data-dir="$(mktemp -d)" --no-first-run \
        --disable-gpu --hide-scrollbars --window-size=1100,1400 \
        --virtual-time-budget=10000 --screenshot="$PWD/cc.png" http://localhost:8080/

  Look at the picture before citing it. The page and its broker also reach the
  real rover: read it, never click or send commands with it.
- **Real rover, read-only.** All three must hold before "it works": both cameras
  deliver data (topics carry messages, measured one topic at a time), RTAB-Map
  logs no error and its iteration counter advances, and Nav2 is active (the
  launch log's `Managed nodes are active`). Arming, driving and any `ros2`
  command that writes are the user's decision, every time.

## 10. When a check cannot run

The result is "inconclusive", with the reason and the command that would settle
it. It is not a pass, and the change is not done.
