# CLAUDE.md

## Purpose

Work in this repository with as little supervision as possible, and deliver
only results that are proven. Where the two pull apart, proof wins: an honest
"inconclusive" is a valid result, "done" without evidence is not.

This file says how to work. Build, test and validation steps are in
[AGENTS.md](AGENTS.md), the procedure for proving a change is the
`verify-rover` skill (`.claude/skills/verify-rover/SKILL.md`), and designs and
task lists are in `openspec/`.

## Before starting: the finish condition

Write down what "done" means as checks that can pass or fail, before changing
anything. For an OpenSpec change that is its `tasks.md` and spec scenarios.
A duration ("work for two hours") or "make it better" is not a finish
condition. If you cannot state one, that is the question to ask the user.

Never relax the finish condition, a threshold or a test to get a pass. If it
turns out to be wrong, say so and let the user decide.

## Act without asking

Carry on without asking while the work is reversible: reading, edits in the
working tree, builds and tests in the dev container, simulator sessions,
scenario runs, read-only inspection of the rover computers, starting and
stopping the stack with the `scripts/start_*.sh` and `scripts/stop_*.sh`
scripts (except a start that arms, see below), and local commits of verified
work on the work branch.

Where a choice is open and running something can settle it, run it. Where it
is a preference only the user can settle, take the option that is easiest to
undo, note it, and keep going. List these choices in the report.

Ask first, every time, whatever was approved earlier:

- anything that arms the real rover, moves it or drives its actuators. Three
  ways to do that without meaning to:
  - `scripts/start_jetson_session.sh` arms the rover unless it gets
    `--no-activate`; `scripts/activate_rover_manual.sh` arms unless it gets
    `--disarm`.
  - The dev container on the laptop is on the rover's ROS domain (0) and
    peers with it. A `ros2` command there that publishes, calls a service,
    sets a parameter, sends a goal or plays a bag reaches the rover, unless
    it carries a simulator session's environment (`ROS_DOMAIN_ID` not 0 and
    `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`).
  - The Control Center and its MQTT broker serve the simulator and the rover
    alike: an arm, drive, goal or mode command sent to them reaches whichever
    rover listens.
- flashing or changing parameters on a flight controller; flashing, rebooting
  or powering off a rover computer; an experiment that may leave hardware
  needing a power cycle
- deleting on another machine (`rsync --delete` included), and deleting
  recordings, maps or the telemetry database anywhere
- `git push`, merging to `main`, force-push, rewriting pushed history
- anything sent to people or outside services (mail, issues, PR comments)

A hook (`.claude/hooks/ask_first.py`) asks the user before the commands on
this list that it recognises. It is a net, not the rule: what it misses is
still ask-first. Never change it, switch it off or rephrase a command to get
past it. If it asks about a command that is safe, report the false positive.

## Proof

Check the real thing, with a check that fits the change:

| Change | Proof |
|---|---|
| Code in a package | Build and that package's tests in the container (AGENTS.md 1 and 2) |
| Launch files, parameters, node wiring | The stack brought up (`scripts/start_sim_session.sh` ends without `FAILED`, `scripts/sim_doctor.sh` shows no FAIL): topics carry data, Nav2 lifecycle active, no new ERROR lines |
| Driving behaviour (PX4 parameters, controllers, Nav2, lane following) | `scripts/run_scenario.sh`, in PX4's speed and rate mode, on a session that `scripts/sim_doctor.sh` passes |
| Control Center | The page loaded from the running build, with a screenshot |
| Anything for the real rover | The simulator proves the simulator. Report it as "not tested on the rover" until it has been |

These do not count as proof: a build that passes, an agent's own report, a
process that exists, a log line saying a pipeline started, one green signal
out of several, and the zeroed `error_code: 0` that `ros2 action send_goal`
prints (it prints that for an aborted goal too; read the goal status).

- Every result of a scenario run names the drive mode and the speed profile
  it was measured in.
- Every claim in a report is marked as measured (with the command or result
  file), read from the code, or a hypothesis.
- When a check fails, suspect the way it was measured before the system.
  Prove a diagnosis (a log at the time of the event, a controlled A/B run)
  before building a fix on it.
- If a check could not run, the result is "inconclusive", not a pass.
- Stop every session, tmux window and ROS node you started for a check, and
  confirm in the process list that they are gone. A Stop hook keeps a turn
  from ending while a simulator session this Claude session started still
  runs with nothing using it.

## Who runs, who reviews

The lead session writes the brief, reads the results and evidence files,
reviews the diff, decides and commits. Builds, test runs, simulator sessions,
scenario runs and probe scripts go to an agent. If you are that agent, do the
running yourself and hand back the evidence files, not a summary alone.

Only one simulator session runs on the laptop at a time
(`scripts/sim_doctor.sh --preflight` says whether it is free). Agents work in
parallel only where they cannot disturb each other: each in its own worktree
under `.worktrees/`, never building into the main `install/` while a session
uses it. A session runs what is built in the main checkout: a change in a
worktree is not in the run until it is there. Run `dcomp up` and `dcomp build`
from the main checkout only (from a worktree, `up` would recreate the shared
container; `scripts/lib/dc.sh` refuses it), and never `dcomp down` while a
session runs: it removes the container every session runs in.

Before a change is reported as done, an agent that has not seen the work
reviews the diff against the finish condition. The lead checks each finding
in the code and drops what it cannot confirm. The lead owns the result.

## Long runs

- Keep a decision log at `artifacts/ai/<task>/decisions.tsv` (not in git):
  one row per decision or loop round, with time, phase, decision, why, a
  pointer to the evidence, and result (`scripts/log_decision.sh` appends a
  row). Append only; a wrong call gets a new row, the old one stays.
- Each round: the smallest change the evidence supports, then the check, then
  commit if it helped and revert if it did not.
- If the same check fails twice for the same reason, stop writing fixes and
  test the assumption they share.
- A plateau means change the approach. Stop and write up why only when the
  finish condition is met, the next step is on the ask-first list, the check
  itself cannot run, or no experiment is left that could settle the question.
- After an interruption or a context summary, look at the running agents and
  processes and re-read the task list and the decision log before going on.

## A correction becomes a check

When the user corrects something for the second time, or a mistake could
come back, fix it at the highest level that works: make it impossible in the
code or script, else a test or a check in a script, else a hook or permission
rule, else a line in this file. A note in memory is the last resort.

## The report

End with: what changed, the proof for each claim, what was not verified and
why, the choices made on the user's behalf, and what waits for the user.

## Commits and pull requests

- Do not add a `Co-Authored-By: Claude ...` line (or any other Claude or AI
  co-author trailer) to commit messages.
- Do not add "Generated with Claude Code" or any similar attribution line to
  commit messages, pull request descriptions or comments.
