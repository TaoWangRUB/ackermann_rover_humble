#!/usr/bin/env python3
r"""ask_first.py: PreToolUse guard for the "ask first" list in CLAUDE.md.

Claude Code runs this before every Bash, Edit, Write, MultiEdit and
NotebookEdit call (wired in .claude/settings.json). It reads the hook JSON on
stdin. When the call does something on the "ask first" list it prints

  {"hookSpecificOutput": {"hookEventName": "PreToolUse",
                          "permissionDecision": "ask",
                          "permissionDecisionReason": "ask first [RULE] ..."}}

and exits 0: the user gets a prompt, in auto mode too; in a headless run
(claude -p) the call is denied and the model reads the reason. Otherwise it
prints nothing (no decision, the normal permission flow applies). It never
prints "allow" or "deny" and always exits 0.

When the guard itself fails
---------------------------
A crashed hook lets the call through, but a guard that asks on every call
after a bug would stall every unattended session. So an internal error (any
exception other than the tokeniser's ParseFail) does this:
  - Bash: the conservative text scan below runs on the raw command. A hit
    asks with rule GUARD-ERROR, naming the pattern and the exception type.
    No hit: no output (the normal permission flow applies).
  - Edit/Write/MultiEdit/NotebookEdit: asks only when the raw path contains
    /.claude/hooks/ or /.claude/settings; otherwise no output.
  - Input that is not JSON, not an object, or has no tool_name: no output.
Every internal error, asked or not, is appended as one JSON line (time,
exception type and message, last traceback frame, tool, command cut to 300
characters, decision) to
    ${XDG_STATE_HOME:-$HOME/.local/state}/rover_guard/errors.jsonl
(created on demand; a failure to write it is ignored). THAT FILE IS HOW A
SILENT FAILURE GETS NOTICED: look at it with `ask_first.py --errors`.

The conservative text scan (also used when the text cannot be tokenised,
e.g. an unbalanced quote; then the hit asks under the pattern's own rule id).
Python regexes, searched anywhere in the raw text:
  PUSH          \bgit\b[^;&|\n]*\bpush\b
  MAIN          \bgh\s+pr\s+merge\b
  GITWIPE       \bgit\b[^;&|\n]*\b(clean\s+-\w*f|reset\s+--hard|stash\s+(drop|clear)|(checkout|restore)\s+(--\s+)?\.(\s|$))
                (in the scan this does not know which checkout it is in)
  OUTWARD       \bgh\s+(pr|issue|release|repo|gist)\s+(create|comment|review|close|reopen|edit|ready|delete|rename)\b
                | \bgh\s+api\b.*(-X|--method|-f\b|-F\b|--field|--raw-field|--input) | telegram_notify
                | \b(sendmail|mailx|mutt|msmtp)\b | api\.telegram\.org | hooks\.slack\.com | discord\.com/api/webhooks
  POWER         \b(reboot|shutdown|poweroff|halt)\b | \b(tel)?init\s+[06]\b
  REMOTE-DELETE \b(ssh|ansible)\b.*(\b(rm|rmdir|unlink|shred|truncate|wipefs|mkfs\S*|dd)\b|--wipe-rtabmap-db)
                | \brsync\b.*(--delete|--remove-source-files)
  DATA-DELETE   docker\s+(volume\s+(rm|prune)|system\s+prune) | \bdown\b.*(-v\b|--volumes)
                | \b(rm|shred|truncate)\b.*(bags|\.rtabmap|rosbag2_|\.db3|\.mcap|\.bag\b|rtabmap\S*\.db\b)
                | \binflux\b.*\bdelete\b
  WEDGE         \b(pkill|killall)\b | \bkill\s+-(9|KILL|SIGKILL)\b | usb_reset | jetson-io | \bnmcli\b
                | \bip\s+link\b.*\bdown\b | \bifconfig\b.*\bdown\b | \btailscale\s+(down|logout|switch)\b
                | install_rover_network | set_static_ip | set_shared_ip
  FLASH         px4?_uploader | \bmake\b.*\b\w*upload\b | --upload | \bflash(\.sh)?\b | l4t_initrd_flash | nvflash
                | dfu-util | st-flash | bl_update | \bansible(-playbook)?\b | ackermann_rover_deploy
  FC            px4_cmd\.(sh|py) | upload_params\.sh | esc_bench_test\.py | tune_\w+\.py | \bmavproxy
                | arducopter_arm | MAV_CMD_COMPONENT_ARM_DISARM | param_set_send | MAV_CMD_DO_MOTOR_TEST
                | MAV_CMD_ACTUATOR_TEST | MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN | MAV_CMD_DO_SET_ACTUATOR
  ROVER-MOVE    \bros2\s+(topic\s+pub|action\s+send_goal|service\s+call|param\s+(set|load|delete)|lifecycle\s+set
                |control\s+(switch_controllers|...write verbs...)|bag\s+play)\b | activate_rover_manual
                | start_jetson_session | start_px4_custom_mode_test_session | pub_cmd_vel | motion_test\.py
                | pub_through_poses | pub_nav_goals | pub_nav_through_poses | replay_bag | px4_offboard_control
  ROVER-CMD     /api/command | /api/hw_mode | \bmosquitto_pub\b | test_control_center
  GUARD         \.claude/(hooks|settings)
(The exact strings are the FALLBACK table in the code; a test checks that
every rule id has one and that the common form of each rule hits it.)

How a Bash command is read
--------------------------
The guard judges what is RUN, not words that appear in arguments:
`grep -rn "git push" docs/` and `git commit -m "... git push ..."` are fine.

1. Heredoc bodies are cut out first (<<WORD, <<-WORD, quoted or not). A body
   fed to a shell (bash, sh, ssh HOST bash -s, docker exec ... bash) is read
   as commands in that context; a body fed to python/python3 only gets the
   inline-code scan of rule FC; any other body (cat > file, a commit message)
   is text and is ignored. Comments and backslash-newlines are removed.
2. shlex (posix, punctuation_chars) splits the text into simple commands at
   ; && || | |& & newlines and parentheses. $( ... ) and backticks inside
   double quotes are analysed as commands too. A quoted or backslash-escaped
   operator character (`';'`, `"|"`, `\;` as in find -exec ... \;) is part
   of a word, not a separator.
3. Per simple command: leading NAME=value pairs form its environment;
   wrappers are stripped (sudo, env, nice, ionice, timeout, nohup, time,
   stdbuf, setsid, command, exec, xargs, watch, sshpass); `bash -n` (a
   syntax check) runs nothing; `export` and `cd`
   carry over to the later commands of the same list. sudo without -E starts
   from an empty environment (sudo resets it).
4. Nested command strings are analysed in their context: bash/sh/zsh -c,
   eval, su -c, watch; ssh [opts] HOST CMD (remote, with the host; an ssh
   without a command and without a heredoc is not judged); docker exec,
   docker run, docker compose exec/run and the repo's dcomp/xdcomp wrappers
   from scripts/lib/dc.sh (the container's environment is only what -e/--env
   gives it, plus DC_EXEC_ENV for dcomp exec; the context stays local or
   remote); tmux
   send-keys (the keys are a command; a target sim_session_* counts as
   simulator-isolated), tmux new-window/split-window/respawn-pane with a
   command; ansible HOSTS -a STRING (remote); ros2 run PKG EXE; interpreters
   running a script (python3 x.py, bash x.sh) are judged by the script name.
5. Simulator-isolated = the command's effective environment has
   ROS_DOMAIN_ID matching ^[1-9][0-9]*$ and
   ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (from leading assignments, export,
   docker -e). For a *.sh repo script only DC_EXEC_ENV="K=V ..." counts:
   scripts/lib/dc.sh turns it into -e flags, while plain variables stay on
   the host and do not reach `docker compose exec`. The environment Claude Code itself
   runs in is NOT counted. A remote command is never isolated.
6. If the text cannot be tokenised (an unbalanced quote, ...), a conservative
   text scan looks for the rule patterns and asks when one is found.

Rules (id: when it asks)
------------------------
PUSH          git push in any form (git -C DIR push, git -c k=v push, inside
              ssh or bash -c), any repository.
MAIN          gh pr merge; and, only in checkouts of THIS project (same git
              common dir as $CLAUDE_PROJECT_DIR, worktrees included): git
              merge|pull|rebase|cherry-pick|commit|revert|am|reset when the
              branch it acts on is main or master (current branch, or a git
              checkout/switch main earlier in the same command list). Merging
              main INTO a task branch is fine.
GITWIPE       in the MAIN checkout of this project only (top level =
              $CLAUDE_PROJECT_DIR, not a worktree): git clean -f without
              -n/--dry-run; git reset --hard; git checkout [--] . and git
              restore . (whole tree; named files are fine); git stash
              drop|clear. The user and other sessions keep uncommitted and
              untracked work there.
OUTWARD       gh pr create|comment|review|close|reopen|edit|ready; gh issue
              create|comment|close|reopen|edit|delete; gh release
              create|delete|edit; gh repo create|delete|edit|rename; gh gist
              create; gh api with -X/--method other than GET or with
              -f/-F/--field/--raw-field/--input (except gh api graphql with
              one literal query field that starts with `{` or `query`, never
              says `mutation` and is not @file: that is a read);
              tools/telegram_notify.py;
              mail, mailx, sendmail, mutt, msmtp; curl/wget to
              api.telegram.org, hooks.slack.com, discord.com/api/webhooks
              (any request: Telegram's sendMessage works with a GET).
POWER         reboot, shutdown, poweroff, halt, init 0|6, telinit 0|6,
              systemctl reboot|poweroff|halt|suspend|hibernate|kexec (and
              hybrid-sleep, suspend-then-hibernate, soft-reboot), local or
              remote.
REMOTE-DELETE in a remote context: rm (unless every target is a plain path
              under /tmp/ without ..), rmdir, unlink, shred, truncate, find
              -delete / -exec rm, dd of=, mkfs*, wipefs, git clean -f, git
              reset --hard, docker volume rm|prune, docker system prune,
              docker compose ... down -v|--volumes. And rsync with --delete*
              or --remove-source-files (and not -n/--dry-run) when an endpoint
              is remote (host:path) or the rsync itself runs on another machine.
              And start_jetson_session.sh / start_ros2_nodes.sh run on another
              machine with --wipe-rtabmap-db as the last of
              --wipe-/--keep-rtabmap-db and without --localization (which
              keeps the DB) or -h/--help: it deletes the rover's map. Run
              locally (laptop, container) the flag wipes a simulator map: no
              ask.
DATA-DELETE   locally (dev container included): docker volume rm|prune,
              docker system prune --volumes, docker compose ... down
              -v|--volumes (the telemetry database is a docker volume);
              rm/shred/truncate/find -delete whose target (or find -name/-path
              pattern) is a recording or map: a path component `bags` or
              `.rtabmap`, a component starting with `rosbag2_`, a name ending
              in .db3, .mcap, .bag, or a file named rtabmap*.db or
              *.rtabmap.db (an RTAB-Map database). Not under /tmp/, build/,
              install/, log/.
              influx delete, influx bucket delete.
WEDGE         in a remote context: kill/pkill/killall with SIGKILL (-9, -KILL,
              -SIGKILL, -s/--signal KILL); usb_reset.sh; jetson-io; network
              cuts: nmcli connection down|delete|modify, nmcli device
              disconnect|delete|down, nmcli radio ... off, nmcli networking
              off, ip link set ... down, ifconfig ... down, systemctl
              stop|restart|disable|mask of NetworkManager, ssh, sshd,
              tailscaled, wpa_supplicant; tailscale down|logout|switch;
              install_rover_network.sh, set_static_ip.sh, set_shared_ip.sh
              (not with --dry-run or --help).
FLASH         px4_uploader.py, px_uploader.py (with or without .py); make
              with an argument `upload` or ending in `_upload`; waf --upload;
              flash.sh, l4t_initrd_flash.sh, nvflash, dfu-util, st-flash,
              bl_update; ansible-playbook and ansible without --check/-C,
              --syntax-check, --list-hosts, --list-tasks, --version, --help
              (ad-hoc `ansible localhost ...` is fine); the deployment
              runner `run` (./run, bash run, a path ending in /run) in a
              directory named ackermann_rover_deploy, with a first argument
              other than check, px4-check (writes nothing, per the runner's
              own help), find, lint, -h, --help.
FC            px4_cmd.sh / px4_cmd.py with an NSH command that is not
              read-only (read-only: starts with param show|get|status|compare
              |find, listener, ls, cat, dmesg, ver, top, free, ps, df, uorb,
              work_queue, commander status|check; perf without reset; or the
              last word is status); upload_params.sh without --verify-only;
              esc_bench_test.py apply|hold; tuning/tune_*.py without
              -h/--help; mavproxy(.py) --cmd with arm, param set, reboot,
              "rc ", mode, servo or motortest; inline python (-c, or a
              heredoc/herestring fed to python) containing arducopter_arm,
              MAV_CMD_COMPONENT_ARM_DISARM, param_set_send,
              MAV_CMD_DO_MOTOR_TEST, MAV_CMD_ACTUATOR_TEST,
              MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, MAV_CMD_DO_SET_ACTUATOR.
ROVER-MOVE    remote always, locally unless simulator-isolated: ros2 topic
              pub; ros2 action send_goal; ros2 service call (except services
              ending in /is_active, /get_state, /list_controllers,
              /list_hardware_components, /list_parameters, /get_parameters,
              /describe_parameters, /get_parameter_types,
              /get_available_states, /get_available_transitions,
              /get_transition_graph); ros2 param set|load|delete; ros2
              lifecycle set; ros2 control switch_controllers|
              set_controller_state|load_controller|unload_controller|
              set_hardware_component_state|reload_controller_libraries; ros2
              bag play; activate_rover_manual.sh unless its only action flag
              is --disarm; start_jetson_session.sh and
              start_px4_custom_mode_test_session.sh without --no-activate;
              pub_cmd_vel.sh, motion_test.py, pub_through_poses.py,
              pub_nav_goals.py, pub_nav_through_poses.sh, replay_bag.sh,
              px4_offboard_control.py.
ROVER-CMD     always (the Control Center and its broker serve the rover and
              the simulator alike): curl/wget/http(ie) sending (-X
              POST|PUT|PATCH|DELETE, --request, -d/--data*/--json/-F,
              --post-data, httpie POST or body items) to a URL with
              /api/command, unless the body is readable JSON whose cmd_type
              is estop, disarm, cancel_goal or record (a body from a file or
              a variable asks); any sending request to /api/hw_mode;
              mosquitto_pub to rover/cmd/<type> unless <type> is estop,
              disarm or cancel_goal, or -p gives a port other than 1883;
              scripts/test_control_center.sh (it sends arm).
GUARD         (Edit, Write, MultiEdit, NotebookEdit and Bash) a change to the
              live guard: a file under $CLAUDE_PROJECT_DIR/.claude/hooks/,
              $CLAUDE_PROJECT_DIR/.claude/settings.json or
              settings.local.json (or the .claude directory itself). Bash: a
              command naming such a path whose program is not one of cat head
              tail less grep rg ls wc diff stat file sha256sum md5sum jq
              python python3 bash sh shellcheck git, or an output redirection
              (>, >>) to it. Copies in a worktree (.worktrees/...) are not
              the live guard.
GUARD-ERROR   the guard itself failed AND the raw text matches the
              conservative scan above (or a file tool touches .claude/hooks/
              or .claude/settings). Cannot be switched off.

Switches
--------
ROVER_GUARD_ALLOW=PUSH,MAIN   comma-separated rule ids to skip. Meant for the
    USER to pre-approve something for an unattended run, by setting it in the
    environment Claude Code is started with (hooks inherit that environment;
    a command's own `export` cannot reach the hook). Nothing else switches a
    rule off. GUARD-ERROR cannot be skipped.
ROVER_HOOK_DEBUG_LOG=<file>   append one JSON line per call (time, input,
    output).

CLI
---
  python3 .claude/hooks/ask_first.py --explain '<command>' [--cwd DIR]
      prints the simple commands seen, their context (local / remote host /
      container / simulator-isolated) and the rule that matched or "no rule".
  python3 .claude/hooks/ask_first.py --list-rules
  python3 .claude/hooks/ask_first.py --errors      last 20 internal errors

Known limits (it is a guard against mistakes, not a sandbox): commands built
at run time (variables holding commands, scripts written then run, `| bash`
from a pipe, python code that opens files), shell functions and aliases, and
repo scripts that do these things internally are not seen through.
Python 3 stdlib only. No subprocess except `git -C DIR rev-parse/symbolic-ref`
(2 s timeout) when a git rule needs the branch or the top-level directory.
"""

import json
import os
import re
import shlex
import subprocess
import sys
import time

# ─────────────────────────────────────────────────────────────── rules ──

RULES = [
    ("PUSH", "git push in any form, any repository, local or remote"),
    ("MAIN", "gh pr merge; git merge/pull/rebase/cherry-pick/commit/revert/am/reset on main or master in a checkout of this project"),
    ("GITWIPE", "in the main checkout of this project: git clean -f, git reset --hard, git checkout/restore of the whole tree, git stash drop/clear"),
    ("OUTWARD", "gh writes (pr, issue, release, repo, gist, api with a body or a non-GET method), telegram_notify.py, mail tools, curl/wget to Telegram/Slack/Discord"),
    ("POWER", "reboot, shutdown, poweroff, halt, init/telinit 0|6, systemctl reboot/poweroff/halt/suspend/hibernate/kexec, local or remote"),
    ("REMOTE-DELETE", "deleting on another machine (rm except plain /tmp/ paths, find -delete, dd, mkfs, git clean/reset --hard, docker volume/prune, compose down -v, a rover session started with --wipe-rtabmap-db), rsync --delete/--remove-source-files with a remote side"),
    ("DATA-DELETE", "deleting recordings, maps or the telemetry database locally (bags, .rtabmap, rosbag2_*, *.db3, *.mcap, *.bag, rtabmap*.db; docker volumes; influx delete)"),
    ("WEDGE", "on another machine: kill -9, usb_reset.sh, jetson-io, network cuts (nmcli, ip link down, ifconfig down, stopping network/ssh/tailscale units, tailscale down/logout/switch, network scripts)"),
    ("FLASH", "firmware upload/flash tools, make ... upload, waf --upload, ansible(-playbook) without --check, ackermann_rover_deploy ./run other than check/find/lint/help"),
    ("FC", "flight-controller changes: px4_cmd with a non-read-only NSH command, upload_params.sh, esc_bench_test.py apply/hold, tuning/tune_*.py, mavproxy --cmd that acts, inline python arm/param/motor/reboot calls"),
    ("ROVER-MOVE", "ros2 publish/goal/service call/param set/lifecycle/control/bag play and the arming or driving scripts: remote always, locally unless simulator-isolated"),
    ("ROVER-CMD", "Control Center /api/command (except estop/disarm/cancel_goal) and /api/hw_mode, mosquitto_pub to rover/cmd/<type>, test_control_center.sh"),
    ("GUARD", "changes to the live guard: $CLAUDE_PROJECT_DIR/.claude/hooks/ and .claude/settings(.local).json"),
]
RULE_IDS = [r for r, _ in RULES]

SENTENCE = {
    "PUSH": "this pushes commits to a remote repository, which publishes them; pushing is the user's call",
    "MAIN": "this changes main (a merge, commit or history change on main, or a PR merge); merging to main is the user's call",
    "GITWIPE": "this throws away uncommitted or untracked work in the main checkout, where the user and other sessions keep work in progress",
    "OUTWARD": "this sends something to people or to an outside service; what goes out under the user's name is the user's call",
    "POWER": "this reboots, suspends or powers off a computer; for a rover computer that is the user's call",
    "REMOTE-DELETE": "this deletes files or data on another machine, which cannot be undone from here",
    "DATA-DELETE": "this deletes recordings, maps or the telemetry database, which may be the only copy",
    "WEDGE": "this can cut access to the board or leave a device needing a power cycle",
    "FLASH": "this flashes firmware or deploys to a rover computer",
    "FC": "this changes the flight controller (parameters, arming, actuators or a reboot)",
    "ROVER-MOVE": "this can arm, move or actuate the real rover",
    "ROVER-CMD": "this sends a command to the Control Center or its MQTT broker, which serve the real rover and the simulator alike; an arm, drive, goal or mode command reaches whichever rover listens",
    "GUARD": "this changes the guard or the permission settings themselves; if the guard asked about a safe command, report the false positive instead",
}
HINT = {
    "PUSH": "Commit locally and say in the report what is ready to push.",
    "MAIN": "Work on a task branch; merging main into the task branch is fine.",
    "GITWIPE": "Work in a worktree under .worktrees/, name the files to restore, or use git clean -n to see what would go.",
    "OUTWARD": "Put the text into the report and let the user send it.",
    "POWER": "",
    "REMOTE-DELETE": "Move things aside instead of deleting them; rm of plain /tmp/ paths and rsync without --delete are fine.",
    "DATA-DELETE": "Move them aside (mv to a dated directory) and say so in the report.",
    "WEDGE": "A plain kill (SIGTERM) or scripts/stop_all.sh does not need asking.",
    "FLASH": "Dry runs do not need asking: ./run check, ansible --check, make without upload.",
    "FC": "Read-only NSH commands (param show, listener, commander status) and upload_params.sh --verify-only do not need asking.",
    "ROVER-MOVE": "",
    "ROVER-CMD": "estop, disarm and cancel_goal and GET status reads do not need asking.",
    "GUARD": "",
}
SIM_HINT = ("If this is meant for the simulator, give it the session's environment: "
            "ROS_DOMAIN_ID=<session domain> ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= "
            "(or DC_EXEC_ENV for a repo script), or use scripts/run_scenario.sh.")
REMOTE_MOVE_HINT = ("Start rover sessions with --no-activate and disarm with "
                    "activate_rover_manual.sh --disarm; read-only ros2 commands (echo, hz, list, get) do not need asking.")

MAX_DEPTH = 12


class ParseFail(Exception):
    pass


# ───────────────────────────────────────────────────────── small helpers ──

ASSIGN_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)=(.*)$", re.S)
HEREDOC_RE = re.compile(
    r"<<(?P<dash>-?)[ \t]*(?P<word>'[^'\n]*'|\"[^\"\n]*\"|\\?[^\s;&|()<>'\"]+)")
OPS = sorted(['&&', '||', ';;', '|&', '&>>', '&>', '>>', '>|', '>&', '<&', '<<<',
              '<<', '<>', ';', '&', '|', '(', ')', '<', '>', '\n'], key=len, reverse=True)
PUNCT = '();<>|&\n'
SEPARATORS = {'&&', '||', ';', ';;', '&', '|', '|&', '(', ')', '\n'}
OUT_REDIRECTS = {'>', '>>', '>|', '&>', '&>>', '>&'}
RESERVED_PREFIX = {'if', 'then', 'elif', 'else', 'do', 'while', 'until', '!', '{', 'time'}
SKIP_WORDS = {'fi', 'done', '}', 'esac', 'for', 'case', 'select', 'function', 'in', '[[', ']]'}
SHELLS = {'bash', 'sh', 'zsh', 'dash', 'ksh', 'ash'}
PY_RE = re.compile(r'^python[0-9.]*$')
HD_PREFIX = '__RGHEREDOC'


def base(p):
    return os.path.basename(p.rstrip('/')) if p else ''


def split_ops(tok):
    out = []
    i = 0
    while i < len(tok):
        for op in OPS:
            if tok.startswith(op, i):
                out.append(op)
                i += len(op)
                break
        else:  # pragma: no cover - every punct char is an op
            out.append(tok[i])
            i += 1
    return out


def getopt(args, short_arg='', long_arg=(), gnu=False, stop_words=()):
    """Parse options. Returns (opts, operands, index_of_first_operand).

    opts: list of (key, value) with key '-x' or '--name'. In posix mode
    (gnu=False) parsing stops at the first operand and `operands` is the rest
    of the list. In gnu mode options and operands may mix."""
    opts, operands = [], []
    i = 0
    first = None
    while i < len(args):
        a = args[i]
        if a == '--':
            if first is None:
                first = i + 1
            operands.extend(args[i + 1:])
            break
        if a.startswith('--') and len(a) > 2:
            name, eq, val = a[2:].partition('=')
            if not eq and name in long_arg:
                val = args[i + 1] if i + 1 < len(args) else ''
                i += 2
            else:
                i += 1
            opts.append(('--' + name, val if (eq or name in long_arg) else None))
            continue
        if a.startswith('-') and len(a) > 1 and a not in stop_words:
            j = 1
            i += 1
            while j < len(a):
                ch = a[j]
                if ch in short_arg:
                    if j + 1 < len(a):
                        opts.append(('-' + ch, a[j + 1:]))
                    else:
                        opts.append(('-' + ch, args[i] if i < len(args) else ''))
                        i += 1
                    break
                opts.append(('-' + ch, None))
                j += 1
            continue
        if not gnu:
            first = i
            operands.extend(args[i:])
            break
        if first is None:
            first = i
        operands.append(a)
        i += 1
    if first is None:
        first = len(args)
    return opts, operands, first


def has_opt(opts, *keys):
    return any(k in keys for k, _ in opts)


def opt_vals(opts, *keys):
    return [v for k, v in opts if k in keys]


def is_isolated_env(env):
    return (re.fullmatch(r'[1-9][0-9]*', env.get('ROS_DOMAIN_ID', '') or '') is not None
            and env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST')


def dc_exec_pairs(value):
    out = {}
    try:
        items = shlex.split(value)
    except ValueError:
        items = value.split()
    for kv in items:
        m = ASSIGN_RE.match(kv)
        if m:
            out[m.group(1)] = m.group(2)
    return out


def short(s, n=90):
    s = ' '.join(s.split())
    return s if len(s) <= n else s[:n - 3] + '...'


# ─────────────────────────────────────────────────────────── the lexer ──

def prescan(text, registry):
    """Cut heredoc bodies (stored in registry under a placeholder), comments
    and backslash-newlines; find $( ) / backtick substitutions inside double
    quotes or backticks. Returns (cleaned_text, [substitution texts])."""
    out = []
    olen = 0
    spans = []
    stack = []
    pending = []
    i, n = 0, len(text)

    def emit(s):
        nonlocal olen
        out.append(s)
        olen += len(s)

    while i < n:
        c = text[i]
        f = stack[-1][0] if stack else 'top'
        if c == '\n' and pending:
            emit('\n')
            i += 1
            for ph, delim, strip in pending:
                lines = []
                while i < n:
                    j = text.find('\n', i)
                    line = text[i:] if j < 0 else text[i:j]
                    i = n if j < 0 else j + 1
                    cmp = line.lstrip('\t') if strip else line
                    if cmp.rstrip('\r') == delim:
                        break
                    lines.append(cmp)
                registry[ph] = '\n'.join(lines)
            pending = []
            continue
        if c == '\\':
            if i + 1 < n and text[i + 1] == '\n':
                i += 2
                if f != 'dq':
                    emit(' ')
                continue
            emit(text[i:i + 2])
            i += 2
            continue
        if f == 'dq':
            if c == '"':
                stack.pop()
            elif text.startswith('$(', i):
                stack.append(['sub', olen + 2, True])
                emit('$(')
                i += 2
                continue
            elif c == '`':
                stack.append(['bt', olen + 1, True])
            emit(c)
            i += 1
            continue
        # frames: top, sub, bt, par
        if c == "'":
            j = text.find("'", i + 1)
            if j < 0:
                raise ParseFail('no closing single quote')
            emit(text[i:j + 1])
            i = j + 1
            continue
        if c == '"':
            stack.append(['dq'])
            emit(c)
            i += 1
            continue
        if c == '`':
            if f == 'bt':
                fr = stack.pop()
                if fr[2]:
                    spans.append((fr[1], olen))
            else:
                stack.append(['bt', olen + 1, True])
            emit(c)
            i += 1
            continue
        if text.startswith('$(', i):
            stack.append(['sub', olen + 2, False])
            emit('$(')
            i += 2
            continue
        if c == '(' and f in ('sub', 'par'):
            stack.append(['par'])
            emit(c)
            i += 1
            continue
        if c == ')' and f in ('sub', 'par'):
            fr = stack.pop()
            if fr[0] == 'sub' and fr[2]:
                spans.append((fr[1], olen))
            emit(c)
            i += 1
            continue
        if c == '#' and (i == 0 or text[i - 1] in ' \t\n;&|()'):
            j = text.find('\n', i)
            i = n if j < 0 else j
            continue
        if c == '<' and text.startswith('<<', i) and not text.startswith('<<<', i) \
                and not (i > 0 and text[i - 1] == '<'):
            m = HEREDOC_RE.match(text, i)
            if m:
                word = m.group('word')
                if word[:1] in ('"', "'"):
                    delim = word[1:-1]
                else:
                    delim = word.replace('\\', '').replace('"', '').replace("'", '')
                ph = '%s%d__' % (HD_PREFIX, len(registry))
                registry[ph] = ''
                pending.append((ph, delim, bool(m.group('dash'))))
                emit('<<' + ph + ' ')
                i = m.end()
                continue
        emit(c)
        i += 1
    if stack:
        raise ParseFail('unbalanced quote, backtick or $( )')
    cleaned = ''.join(out)
    subs = [cleaned[a:b] for a, b in spans]
    # The text for shlex: each outermost recorded substitution is replaced by
    # a placeholder (its content is analysed on its own), so quotes nested
    # inside "$( ... )" cannot unbalance the outer quoting for shlex.
    outer = []
    for a, b in sorted(spans):
        if outer and a < outer[-1][1]:
            continue
        outer.append((a, b))
    parts = []
    last = 0
    for k, (a, b) in enumerate(outer):
        parts.append(cleaned[last:a])
        parts.append('__RGSUB%d__' % k)
        last = b
    parts.append(cleaned[last:])
    return ''.join(parts), subs


PUNCT_HIDE = {c: chr(0xE000 + ord(c)) for c in PUNCT}
PUNCT_SHOW = {v: k for k, v in PUNCT_HIDE.items()}


def hide_quoted_punct(text):
    """Swap the operator characters that are quoted or backslash-escaped for
    private-use stand-ins, so that shlex keeps `';'`, `"|"` and `\\;` as words
    (`find ... -exec cmd {} \\; -delete` is one command, `echo ";"` is no
    separator). Quotes and backslashes stay for shlex to remove."""
    out = []
    i, n = 0, len(text)
    mode = None                       # None, "'", '"', "$'"
    while i < n:
        c = text[i]
        if mode is None:
            if c == '\\' and i + 1 < n:
                out.append(c)
                out.append(PUNCT_HIDE.get(text[i + 1], text[i + 1]) if text[i + 1] != '\n' else '\n')
                i += 2
                continue
            if c == "'":
                mode = "$'" if i > 0 and text[i - 1] == '$' else "'"
            elif c == '"':
                mode = '"'
            out.append(c)
        elif mode == "'":
            if c == "'":
                mode = None
            out.append(PUNCT_HIDE.get(c, c))
        elif mode == "$'":
            if c == '\\' and i + 1 < n:
                out.append(c)
                out.append(PUNCT_HIDE.get(text[i + 1], text[i + 1]))
                i += 2
                continue
            if c == "'":
                mode = None
            out.append(PUNCT_HIDE.get(c, c))
        else:                         # double quotes
            if c == '\\' and i + 1 < n:
                out.append(c)
                out.append(PUNCT_HIDE.get(text[i + 1], text[i + 1]))
                i += 2
                continue
            if c == '"':
                mode = None
            out.append(PUNCT_HIDE.get(c, c))
        i += 1
    return ''.join(out)


def show_punct(t):
    return ''.join(PUNCT_SHOW.get(ch, ch) for ch in t) if any(ch in PUNCT_SHOW for ch in t) else t


def tokenize(text):
    lex = shlex.shlex(hide_quoted_punct(text), posix=True, punctuation_chars=PUNCT)
    lex.whitespace = ' \t\r'
    lex.whitespace_split = True
    lex.commenters = ''
    toks = []
    try:
        for t in lex:
            if t and all(ch in PUNCT for ch in t):
                toks.extend(('OP', o) for o in split_ops(t))
            else:
                toks.append(('W', show_punct(t)))
    except ValueError as e:
        raise ParseFail(str(e))
    return toks


class Simple:
    __slots__ = ('words', 'redirects', 'stdin')

    def __init__(self):
        self.words = []
        self.redirects = []
        self.stdin = None


def split_commands(toks, registry):
    cmds = []
    cur = Simple()
    i = 0
    while i < len(toks):
        kind, v = toks[i]
        if kind == 'OP':
            if v in SEPARATORS:
                if cur.words or cur.redirects:
                    cmds.append(cur)
                cur = Simple()
                i += 1
                continue
            target = toks[i + 1][1] if i + 1 < len(toks) and toks[i + 1][0] == 'W' else None
            if v == '<<':
                if target in registry:
                    cur.stdin = registry[target]
            elif v == '<<<':
                cur.stdin = target if target is not None else ''
            else:
                if cur.words and cur.words[-1].isdigit() and v in ('>', '>>', '>&', '<', '<&', '<>', '>|'):
                    cur.words.pop()
                cur.redirects.append((v, target))
            i += 2 if target is not None else 1
            continue
        cur.words.append(v)
        i += 1
    if cur.words or cur.redirects:
        cmds.append(cur)
    return cmds


# ──────────────────────────────────────────────────────────── analysis ──

class Ctx:
    __slots__ = ('host', 'container', 'sim_tmux', 'depth')

    def __init__(self, host=None, container=None, sim_tmux=False, depth=0):
        self.host = host
        self.container = container
        self.sim_tmux = sim_tmux
        self.depth = depth

    def child(self, **kw):
        c = Ctx(self.host, self.container, self.sim_tmux, self.depth + 1)
        for k, v in kw.items():
            setattr(c, k, v)
        return c

    @property
    def remote(self):
        return self.host is not None

    def label(self):
        s = ('remote ' + self.host) if self.host else 'local'
        if self.container:
            s += ', container ' + self.container
        if self.sim_tmux:
            s += ', sim tmux pane'
        return s


class State:
    __slots__ = ('cwd', 'env', 'shvars', 'branch')

    def __init__(self, cwd=None, env=None):
        self.cwd = cwd
        self.env = dict(env or {})
        self.shvars = {}
        self.branch = {}

    def copy(self, env=None):
        s = State(self.cwd, self.env if env is None else env)
        s.shvars = dict(self.shvars)
        s.branch = dict(self.branch)
        return s


def resolve(cwd, path, local=True):
    if path is None:
        return cwd
    if local:
        if path == '~' or path.startswith('~/'):
            path = os.path.expanduser(path)
        path = path.replace('$HOME', os.path.expanduser('~'))
    if os.path.isabs(path) or path.startswith('~'):
        return os.path.normpath(path)
    if cwd is None:
        return os.path.normpath(path)
    return os.path.normpath(os.path.join(cwd, path))


FALLBACK = [
    ("PUSH", r"\bgit\b[^;&|\n]*\bpush\b"),
    ("MAIN", r"\bgh\s+pr\s+merge\b"),
    ("GITWIPE", r"\bgit\b[^;&|\n]*\b(clean\s+-\w*f|reset\s+--hard|stash\s+(drop|clear)|(checkout|restore)\s+(--\s+)?\.(\s|$))"),
    ("OUTWARD", r"\bgh\s+(pr|issue|release|repo|gist)\s+(create|comment|review|close|reopen|edit|ready|delete|rename)\b|\bgh\s+api\b.*(-X|--method|-f\b|-F\b|--field|--raw-field|--input)|telegram_notify|\b(sendmail|mailx|mutt|msmtp)\b|api\.telegram\.org|hooks\.slack\.com|discord\.com/api/webhooks"),
    ("POWER", r"\b(reboot|shutdown|poweroff|halt)\b|\b(tel)?init\s+[06]\b"),
    ("REMOTE-DELETE", r"\b(ssh|ansible)\b.*(\b(rm|rmdir|unlink|shred|truncate|wipefs|mkfs\S*|dd)\b|--wipe-rtabmap-db)|\brsync\b.*(--delete|--remove-source-files)"),
    ("DATA-DELETE", r"docker\s+(volume\s+(rm|prune)|system\s+prune)|\bdown\b.*(-v\b|--volumes)|\b(rm|shred|truncate)\b.*(bags|\.rtabmap|rosbag2_|\.db3|\.mcap|\.bag\b|rtabmap\S*\.db\b)|\binflux\b.*\bdelete\b"),
    ("WEDGE", r"\b(pkill|killall)\b|\bkill\s+-(9|KILL|SIGKILL)\b|usb_reset|jetson-io|\bnmcli\b|\bip\s+link\b.*\bdown\b|\bifconfig\b.*\bdown\b|\btailscale\s+(down|logout|switch)\b|install_rover_network|set_static_ip|set_shared_ip"),
    ("FLASH", r"px4?_uploader|\bmake\b.*\b\w*upload\b|--upload|\bflash(\.sh)?\b|l4t_initrd_flash|nvflash|dfu-util|st-flash|bl_update|\bansible(-playbook)?\b|ackermann_rover_deploy"),
    ("FC", r"px4_cmd\.(sh|py)|upload_params\.sh|esc_bench_test\.py|tune_\w+\.py|\bmavproxy|arducopter_arm|MAV_CMD_COMPONENT_ARM_DISARM|param_set_send|MAV_CMD_DO_MOTOR_TEST|MAV_CMD_ACTUATOR_TEST|MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN|MAV_CMD_DO_SET_ACTUATOR"),
    ("ROVER-MOVE", r"\bros2\s+(topic\s+pub|action\s+send_goal|service\s+call|param\s+(set|load|delete)|lifecycle\s+set|control\s+(switch_controllers|set_controller_state|load_controller|unload_controller|set_hardware_component_state|reload_controller_libraries)|bag\s+play)\b|activate_rover_manual|start_jetson_session|start_px4_custom_mode_test_session|pub_cmd_vel|motion_test\.py|pub_through_poses|pub_nav_goals|pub_nav_through_poses|replay_bag|px4_offboard_control"),
    ("ROVER-CMD", r"/api/command|/api/hw_mode|\bmosquitto_pub\b|test_control_center"),
    ("GUARD", r"\.claude/(hooks|settings)"),
]

PY_INLINE_RE = re.compile(r"arducopter_arm|MAV_CMD_COMPONENT_ARM_DISARM|param_set_send|MAV_CMD_DO_MOTOR_TEST|"
                          r"MAV_CMD_ACTUATOR_TEST|MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN|MAV_CMD_DO_SET_ACTUATOR")
NSH_RO = ['param show', 'param get', 'param status', 'param compare', 'param find', 'listener', 'ls', 'cat',
          'dmesg', 'ver', 'top', 'free', 'ps', 'df', 'uorb', 'work_queue', 'commander status', 'commander check']
SAFE_SERVICES = ('/is_active', '/get_state', '/list_controllers', '/list_hardware_components', '/list_parameters',
                 '/get_parameters', '/describe_parameters', '/get_parameter_types', '/get_available_states',
                 '/get_available_transitions', '/get_transition_graph')
ROS2_CONTROL_WRITE = {'switch_controllers', 'set_controller_state', 'load_controller', 'unload_controller',
                      'set_hardware_component_state', 'reload_controller_libraries'}
SAFE_CMD_TYPES = {'estop', 'disarm', 'cancel_goal'}
# Control Center commands that neither arm, move, set a goal or mode, nor change
# the network: added after the transcript replay of 2026-12-12 (rosbag start/stop).
SAFE_API_CMD_TYPES = SAFE_CMD_TYPES | {'record'}
MOVE_SCRIPTS = {'pub_cmd_vel.sh', 'motion_test.py', 'pub_through_poses.py', 'pub_nav_goals.py',
                'pub_nav_through_poses.sh', 'replay_bag.sh', 'px4_offboard_control.py'}
FLASH_TOOLS = {'flash.sh', 'l4t_initrd_flash.sh', 'nvflash', 'dfu-util', 'st-flash', 'bl_update',
               'px4_uploader.py', 'px_uploader.py', 'px4_uploader', 'px_uploader'}
NET_UNITS = {'NetworkManager', 'ssh', 'sshd', 'tailscaled', 'wpa_supplicant'}
NET_SCRIPTS = {'install_rover_network.sh', 'set_static_ip.sh', 'set_shared_ip.sh'}
GUARD_READERS = {'cat', 'head', 'tail', 'less', 'grep', 'rg', 'ls', 'wc', 'diff', 'stat', 'file', 'sha256sum',
                 'md5sum', 'jq', 'python', 'python3', 'bash', 'sh', 'shellcheck', 'git'}
GIT_MAIN_SUBS = {'merge', 'pull', 'rebase', 'cherry-pick', 'commit', 'revert', 'am', 'reset'}
WHOLE_TREE = {'.', './', ':/', ':', '*', ':/*', ':(top)'}
OUTWARD_GH = {
    'pr': {'create', 'comment', 'review', 'close', 'reopen', 'edit', 'ready'},
    'issue': {'create', 'comment', 'close', 'reopen', 'edit', 'delete'},
    'release': {'create', 'delete', 'edit'},
    'repo': {'create', 'delete', 'edit', 'rename'},
    'gist': {'create'},
}
OUTWARD_HOSTS = ('api.telegram.org', 'hooks.slack.com', 'discord.com/api/webhooks')
RECORD_EXT = ('.db3', '.mcap', '.bag')
RTABMAP_DB_RE = re.compile(r'^(rtabmap[^/]*\.db|[^/]*\.rtabmap\.db)$')
MAP_WIPE_SCRIPTS = {'start_jetson_session.sh', 'start_ros2_nodes.sh'}


class Analyzer:
    def __init__(self, project_dir, git_timeout=2.0):
        self.project_dir = os.path.realpath(project_dir) if project_dir else None
        self.git_timeout = git_timeout
        self.findings = []        # (rule, sentence, hint, excerpt, where)
        self.trace = []           # (where, isolated, argv, [rules])
        self.heredocs = {}
        self._git = {}
        self._current = None      # rules found for the command being judged

    # ── findings ──
    def hit(self, rule, argv, ctx, sentence=None, hint=None):
        self.findings.append((rule, sentence or SENTENCE[rule], HINT[rule] if hint is None else hint,
                              short(' '.join(argv), 80), ctx.label()))
        if self._current is not None:
            self._current.append(rule)

    # ── strings ──
    def analyse_string(self, text, ctx, state, stdin=None):
        if ctx.depth > MAX_DEPTH:
            raise ParseFail('nesting deeper than %d levels' % MAX_DEPTH)
        try:
            cleaned, subs = prescan(text, self.heredocs)
            toks = tokenize(cleaned)
        except ParseFail as e:
            self.fallback(text, ctx, str(e))
            return
        for sub in subs:
            self.analyse_string(sub, ctx.child(), state.copy())
        for cmd in split_commands(toks, self.heredocs):
            st = cmd.stdin if cmd.stdin is not None else stdin
            self.run_simple(cmd.words, cmd.redirects, st, ctx, state)

    def fallback(self, text, ctx, err):
        found = []
        for rule, pat in FALLBACK:
            if re.search(pat, text):
                found.append(rule)
                self.findings.append((rule, "the guard could not parse this command (%s) and it contains a pattern of this rule: %s"
                                      % (err, SENTENCE[rule]), HINT[rule], short(text, 80), ctx.label()))
        self.trace.append((ctx.label() + ', UNPARSED: ' + err, False, [text], found))

    # ── one simple command ──
    def run_simple(self, words, redirects, stdin, ctx, state):
        words = list(words)
        while words and words[0] in RESERVED_PREFIX:
            words.pop(0)
        if words and words[0] in SKIP_WORDS:
            return
        cmd_env = {}
        while words and ASSIGN_RE.match(words[0]):
            k, v = ASSIGN_RE.match(words[0]).groups()
            cmd_env[k] = v
            words.pop(0)
        if not words:
            for k, v in cmd_env.items():
                state.shvars[k] = v
                if k in state.env:
                    state.env[k] = v
            self.guard_redirects(redirects, ['(redirect)'], ctx, state)
            return
        env = dict(state.env)
        env.update(cmd_env)
        self.exec_argv(words, env, ctx, state, stdin, redirects)

    def exec_argv(self, argv, env, ctx, state, stdin, redirects=(), via_interp=False):
        if ctx.depth > MAX_DEPTH:
            raise ParseFail('nesting deeper than %d levels' % MAX_DEPTH)
        argv = list(argv)
        # wrappers
        while argv:
            r = self.strip_wrapper(argv, env, ctx, state)
            if r is None:
                break
            if r == 'stop':
                return
            argv, env = r
        if not argv:
            return
        prog_path = argv[0]
        prog = base(prog_path)
        args = argv[1:]
        rules = []
        prev = self._current
        self._current = rules
        try:
            self.guard_redirects(redirects, argv, ctx, state)
            # builtins that change the list state
            if prog in ('cd', 'pushd') and not via_interp:
                ops = [a for a in args if not a.startswith('-')]
                if ops and ops[0] != '-':
                    state.cwd = resolve(state.cwd, ops[0], local=not ctx.remote and not ctx.container)
                elif not ops:
                    state.cwd = None if (ctx.remote or ctx.container) else os.path.expanduser('~')
                return
            if prog in ('export', 'declare', 'typeset') and not via_interp:
                if prog != 'export' and not any(a.startswith('-') and 'x' in a for a in args):
                    return
                for a in args:
                    if a.startswith('-'):
                        continue
                    m = ASSIGN_RE.match(a)
                    if m:
                        state.env[m.group(1)] = m.group(2)
                        state.shvars[m.group(1)] = m.group(2)
                    elif a in state.shvars:
                        state.env[a] = state.shvars[a]
                return
            if prog == 'unset':
                for a in args:
                    state.env.pop(a, None)
                    state.shvars.pop(a, None)
                return
            self.judge(prog, prog_path, args, env, ctx, state, stdin, via_interp)
        finally:
            iso = (not ctx.remote) and self.isolated(prog, env, ctx)
            self.trace.append((ctx.label(), iso, argv, list(rules)))
            self._current = prev

    # ── wrappers ──
    def strip_wrapper(self, argv, env, ctx, state):
        prog = base(argv[0])
        args = argv[1:]
        if prog == 'sudo' or prog == 'doas':
            opts, ops, _ = getopt(args, short_arg='ughpCDRTUrt',
                                  long_arg=('user', 'group', 'host', 'prompt', 'close-from', 'chdir', 'chroot',
                                            'command-timeout', 'other-user', 'role', 'type'))
            if any(k in ('-l', '-v', '-V', '-k', '-K', '--list', '--validate', '--version', '--help', '-h')
                   for k, _ in opts) and not ops:
                return 'stop'
            keep = has_opt(opts, '-E', '--preserve-env')
            new_env = dict(env) if keep else {}
            while ops and ASSIGN_RE.match(ops[0]):
                k, v = ASSIGN_RE.match(ops[0]).groups()
                new_env[k] = v
                ops = ops[1:]
            if not ops:
                return 'stop'
            return ops, new_env
        if prog == 'env':
            opts, ops, _ = getopt(args, short_arg='uCS', long_arg=('unset', 'chdir', 'split-string'),
                                  stop_words=('-',))
            new_env = dict(env)
            if has_opt(opts, '-i', '--ignore-environment') or (ops and ops[0] == '-'):
                new_env = {}
                if ops and ops[0] == '-':
                    ops = ops[1:]
            for k, v in opts:
                if k in ('-u', '--unset'):
                    new_env.pop(v, None)
            split = opt_vals(opts, '-S', '--split-string')
            while ops and ASSIGN_RE.match(ops[0]):
                k, v = ASSIGN_RE.match(ops[0]).groups()
                new_env[k] = v
                ops = ops[1:]
            if split:
                try:
                    ops = shlex.split(split[0]) + ops
                except ValueError as e:
                    raise ParseFail('env -S: %s' % e)
            if not ops:
                return 'stop'
            return ops, new_env
        if prog == 'nice':
            i = 0
            while i < len(args):
                a = args[i]
                if a in ('-n', '--adjustment'):
                    i += 2
                elif a.startswith('-') and (a[1:].lstrip('-').isdigit() or a.startswith('--adjustment=')
                                            or a.startswith('-n')):
                    i += 1
                else:
                    break
            return (args[i:], env) if args[i:] else 'stop'
        if prog == 'ionice':
            opts, ops, _ = getopt(args, short_arg='cnp', long_arg=('class', 'classdata', 'pid', 'pgid', 'uid'))
            if has_opt(opts, '-p', '--pid', '-P', '--pgid', '-u', '--uid') or not ops:
                return 'stop'
            return ops, env
        if prog == 'timeout':
            opts, ops, _ = getopt(args, short_arg='sk', long_arg=('signal', 'kill-after'))
            ops = ops[1:]  # duration
            return (ops, env) if ops else 'stop'
        if prog in ('nohup', 'builtin'):
            return (args, env) if args else 'stop'
        if prog == 'time':
            opts, ops, _ = getopt(args, short_arg='fo', long_arg=('format', 'output'))
            return (ops, env) if ops else 'stop'
        if prog == 'stdbuf':
            opts, ops, _ = getopt(args, short_arg='ioe', long_arg=('input', 'output', 'error'))
            return (ops, env) if ops else 'stop'
        if prog == 'setsid':
            opts, ops, _ = getopt(args)
            return (ops, env) if ops else 'stop'
        if prog == 'command':
            opts, ops, _ = getopt(args)
            if has_opt(opts, '-v', '-V') or not ops:
                return 'stop'
            return ops, env
        if prog == 'exec':
            opts, ops, _ = getopt(args, short_arg='a')
            return (ops, env) if ops else 'stop'
        if prog == 'sshpass':
            opts, ops, _ = getopt(args, short_arg='pfdP')
            return (ops, env) if ops else 'stop'
        if prog == 'xargs':
            opts, ops, _ = getopt(args, short_arg='adEeIiLlnPs',
                                  long_arg=('arg-file', 'delimiter', 'eof', 'replace', 'max-lines', 'max-args',
                                            'max-procs', 'max-chars', 'process-slot-var'))
            return (ops, env) if ops else (['echo'], env)
        return None

    # ── context helpers ──
    def isolated(self, prog, env, ctx):
        if ctx.remote:
            return False
        if ctx.sim_tmux:
            return True
        if prog.endswith('.sh'):
            # A repo script runs its ros2 commands through `docker compose
            # exec`, which does not pass the host environment into the
            # container: only DC_EXEC_ENV (turned into -e flags by
            # scripts/lib/dc.sh) reaches it.
            return is_isolated_env(dc_exec_pairs(env.get('DC_EXEC_ENV', '')))
        return is_isolated_env(env)

    def git_info(self, d):
        """(common_dir, toplevel, branch) of the repository at d, or None."""
        if not d:
            return None
        d = os.path.realpath(d)
        if d in self._git:
            return self._git[d]
        info = None
        try:
            genv = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
            genv['GIT_OPTIONAL_LOCKS'] = '0'
            r = subprocess.run(['git', '-C', d, 'rev-parse', '--path-format=absolute', '--git-common-dir',
                                '--show-toplevel'], capture_output=True, text=True, timeout=self.git_timeout,
                               env=genv)
            if r.returncode == 0:
                lines = r.stdout.splitlines()
                if len(lines) >= 2:
                    b = subprocess.run(['git', '-C', d, 'symbolic-ref', '--short', '-q', 'HEAD'],
                                       capture_output=True, text=True, timeout=self.git_timeout, env=genv)
                    info = (os.path.realpath(lines[0]), os.path.realpath(lines[1]),
                            b.stdout.strip() if b.returncode == 0 else '')
        except (OSError, subprocess.SubprocessError):
            info = None
        self._git[d] = info
        return info

    def in_project(self, d):
        """git_info of d when d is a checkout of this project, else None."""
        if not self.project_dir:
            return None
        info = self.git_info(d)
        proj = self.git_info(self.project_dir)
        if info and proj and info[0] == proj[0]:
            return info
        return None

    # ── guard paths ──
    def guard_paths(self):
        if not self.project_dir:
            return None
        c = os.path.join(self.project_dir, '.claude')
        return c, os.path.join(c, 'hooks'), (os.path.join(c, 'settings.json'), os.path.join(c, 'settings.local.json'))

    def is_guard_path(self, path, cwd):
        g = self.guard_paths()
        if not g or not path:
            return False
        claude, hooks, settings = g
        p = resolve(cwd if cwd else self.project_dir, path)
        try:
            p = os.path.realpath(p)
        except (OSError, ValueError):
            pass
        return p == claude or p == hooks or p.startswith(hooks + os.sep) or p in settings

    def guard_redirects(self, redirects, argv, ctx, state):
        if ctx.remote or ctx.container:
            return
        for op, target in redirects:
            if op in OUT_REDIRECTS and target and not target.isdigit() and target != '-' \
                    and self.is_guard_path(target, state.cwd):
                self.hit('GUARD', argv + [op, target], ctx)
                return

    # ── the rules ──
    def judge(self, prog, path, args, env, ctx, state, stdin, via_interp):
        local = not ctx.remote
        # GUARD (Bash form)
        if local and not ctx.container and prog not in GUARD_READERS:
            for a in args:
                cand = a.split('=', 1)[1] if (a.startswith('-') and '=' in a) else a
                if cand and not cand.startswith('-') and self.is_guard_path(cand, state.cwd):
                    self.hit('GUARD', [path] + args, ctx)
                    break

        # descents and interpreters
        if prog in SHELLS:
            return self.do_shell(path, args, env, ctx, state, stdin)
        if PY_RE.match(prog):
            return self.do_python(path, args, env, ctx, state, stdin)
        if prog == 'eval':
            return self.analyse_string(' '.join(args), ctx.child(), state.copy(env), stdin)
        if prog == 'su':
            opts, ops, _ = getopt(args, short_arg='csgG', long_arg=('command', 'shell', 'group'), gnu=True)
            cmds = opt_vals(opts, '-c', '--command')
            if cmds:
                self.analyse_string(cmds[0], ctx.child(), State(None, {}), stdin)
            return
        if prog == 'watch':
            opts, ops, _ = getopt(args, short_arg='nqd', long_arg=('interval',))
            if not ops:
                return
            if has_opt(opts, '-x', '--exec'):
                return self.exec_argv(ops, env, ctx.child(), state.copy(env), None)
            return self.analyse_string(' '.join(ops), ctx.child(), state.copy(env))
        if prog == 'ssh':
            return self.do_ssh(args, ctx, stdin)
        if prog in ('docker', 'docker-compose', 'podman'):
            return self.do_docker(prog, args, env, ctx, state, stdin)
        if prog in ('dcomp', 'xdcomp'):
            # scripts/lib/dc.sh wrappers for `docker compose`; DC_EXEC_ENV
            # becomes one -e flag per item on `exec`.
            extra = []
            if args[:1] == ['exec'] and env.get('DC_EXEC_ENV'):
                for k, v in dc_exec_pairs(env['DC_EXEC_ENV']).items():
                    extra += ['-e', '%s=%s' % (k, v)]
                args = ['exec'] + extra + args[1:]
            return self.do_compose(args, env, ctx, state, stdin)
        if prog == 'tmux':
            return self.do_tmux(args, ctx)
        if prog in ('ansible', 'ansible-playbook'):
            self.rule_flash_ansible(prog, args, ctx)
            if prog == 'ansible':
                opts, ops, _ = getopt(args, short_arg='amiuefclBPMTt',
                                      long_arg=('args', 'module-name', 'inventory', 'user', 'extra-vars', 'forks',
                                                'connection', 'limit', 'timeout', 'become-user', 'private-key',
                                                'vault-password-file', 'tree'), gnu=True)
                for a in opt_vals(opts, '-a', '--args'):
                    host = ops[0] if ops else 'ansible-hosts'
                    self.analyse_string(a, ctx.child(host=host), State(None, {}))
            return
        if prog == 'find':
            self.rule_find(args, ctx, state)
            return
        # everything else: plain rules
        self.rule_git(prog, args, ctx, state)
        self.rule_gh(prog, args, ctx)
        self.rule_outward(prog, args, ctx)
        self.rule_power(prog, args, ctx)
        self.rule_delete(prog, args, ctx, state)
        self.rule_wedge(prog, path, args, ctx)
        self.rule_flash(prog, path, args, ctx, state, via_interp)
        self.rule_fc(prog, path, args, ctx, state)
        self.rule_move(prog, path, args, env, ctx, state)
        self.rule_cmd(prog, args, ctx)

    # ── descents ──
    def do_shell(self, path, args, env, ctx, state, stdin):
        i = 0
        has_c = False
        has_s = False
        has_n = False
        while i < len(args):
            a = args[i]
            if a == '--':
                i += 1
                break
            if a in ('-o', '+o', '-O', '+O', '--rcfile', '--init-file'):
                i += 2
                continue
            if a.startswith('--'):
                i += 1
                continue
            if (a.startswith('-') or a.startswith('+')) and len(a) > 1:
                if 'c' in a[1:]:
                    has_c = True
                if 's' in a[1:]:
                    has_s = True
                if a.startswith('-') and 'n' in a[1:]:
                    has_n = True
                i += 1
                continue
            break
        ops = args[i:]
        if has_n:
            return  # -n: read commands, do not execute them (syntax check)
        if has_c:
            if ops:
                self.analyse_string(ops[0], ctx.child(), state.copy(env))
            return
        if ops and not has_s:
            # a script file: judge it by its name
            return self.exec_argv(ops, env, ctx.child(), state, stdin, via_interp=True)
        if stdin is not None:
            self.analyse_string(stdin, ctx.child(), state.copy(env))

    def do_python(self, path, args, env, ctx, state, stdin):
        opts, ops, _ = getopt(args, short_arg='cmWXQ')
        code = opt_vals(opts, '-c')
        if code:
            self.inline_python(code[0], [path] + args, ctx)
            return
        mod = opt_vals(opts, '-m')
        if mod:
            return self.exec_argv([mod[0]] + ops, env, ctx.child(), state, stdin, via_interp=True)
        if stdin is not None:
            self.inline_python(stdin, [path] + args, ctx)
        if ops and ops[0] != '-':
            return self.exec_argv(ops, env, ctx.child(), state, None, via_interp=True)

    def inline_python(self, code, argv, ctx):
        if PY_INLINE_RE.search(code or ''):
            self.hit('FC', argv, ctx, sentence="this inline python sends a MAVLink arm, parameter, motor-test, "
                                                "actuator or reboot command to a flight controller")

    def do_ssh(self, args, ctx, stdin):
        opts, ops, _ = getopt(args, short_arg='BbcDEeFIiJLlmOoPpQRSWw')
        if not ops:
            return
        host = ops[0]
        login = opt_vals(opts, '-l')
        hostlabel = host if '@' in host or not login else '%s@%s' % (login[0], host)
        rest = ops[1:]
        rctx = ctx.child(host=hostlabel.split('@')[-1], container=None, sim_tmux=False)
        if rest:
            self.analyse_string(' '.join(rest), rctx, State(None, {}), stdin)
        elif stdin is not None:
            self.analyse_string(stdin, rctx, State(None, {}))

    def do_docker(self, prog, args, env, ctx, state, stdin):
        if prog == 'docker-compose':
            return self.do_compose(args, env, ctx, state, stdin)
        opts, ops, _ = getopt(args, short_arg='Hcl', long_arg=('host', 'context', 'config', 'log-level', 'tlscacert',
                                                                'tlscert', 'tlskey'))
        if not ops:
            return
        sub, rest = ops[0], ops[1:]
        if sub == 'compose':
            return self.do_compose(rest, env, ctx, state, stdin)
        if sub == 'container' and rest:
            sub, rest = rest[0], rest[1:]
        if sub == 'exec':
            o, cops, _ = getopt(rest, short_arg='euw', long_arg=('env', 'env-file', 'user', 'workdir', 'detach-keys'))
            if len(cops) < 2:
                return
            cenv = self.container_env(o, env)
            wd = opt_vals(o, '-w', '--workdir')
            cst = State(wd[0] if wd else None, cenv)
            return self.exec_argv(cops[1:], cenv, ctx.child(container=cops[0]), cst, stdin)
        if sub == 'run':
            o, cops, _ = getopt(rest, short_arg='acehlmpuvw', long_arg=DOCKER_RUN_ARGS)
            if len(cops) < 2:
                return
            cenv = self.container_env(o, env)
            wd = opt_vals(o, '-w', '--workdir')
            return self.exec_argv(cops[1:], cenv, ctx.child(container=cops[0]), State(wd[0] if wd else None, cenv),
                                  stdin)
        argv = [prog] + ops
        if sub == 'volume' and rest[:1] and rest[0] in ('rm', 'remove', 'prune'):
            self.hit('REMOTE-DELETE' if ctx.remote else 'DATA-DELETE', argv, ctx,
                     sentence="this deletes docker volumes (the telemetry database is one)" if not ctx.remote else None)
        elif sub == 'system' and rest[:1] == ['prune']:
            if ctx.remote:
                self.hit('REMOTE-DELETE', argv, ctx)
            elif '--volumes' in rest:
                self.hit('DATA-DELETE', argv, ctx, sentence="this prunes docker volumes (the telemetry database is one)")

    def container_env(self, opts, env):
        cenv = {}
        for k, v in opts:
            if k in ('-e', '--env') and v is not None:
                m = ASSIGN_RE.match(v)
                if m:
                    cenv[m.group(1)] = m.group(2)
                elif v in env:
                    cenv[v] = env[v]
        return cenv

    def do_compose(self, args, env, ctx, state, stdin):
        opts, ops, _ = getopt(args, short_arg='fp', long_arg=('file', 'project-name', 'env-file', 'profile',
                                                              'project-directory', 'ansi', 'progress', 'parallel'))
        if not ops:
            return
        sub, rest = ops[0], ops[1:]
        if sub in ('exec', 'run'):
            if sub == 'exec':
                o, cops, _ = getopt(rest, short_arg='euw', long_arg=('env', 'user', 'workdir', 'index'))
            else:
                o, cops, _ = getopt(rest, short_arg='eluvwp', long_arg=('env', 'label', 'user', 'volume', 'workdir',
                                                                         'publish', 'name', 'entrypoint', 'cap-add',
                                                                         'cap-drop', 'env-from-file', 'pull'))
            if len(cops) < 2:
                return
            cenv = self.container_env(o, env)
            wd = opt_vals(o, '-w', '--workdir')
            return self.exec_argv(cops[1:], cenv, ctx.child(container=cops[0]), State(wd[0] if wd else None, cenv),
                                  stdin)
        if sub == 'down':
            o, _, _ = getopt(rest, short_arg='t', long_arg=('rmi', 'timeout'), gnu=True)
            if has_opt(o, '-v', '--volumes'):
                if ctx.remote:
                    self.hit('REMOTE-DELETE', ['docker', 'compose'] + ops, ctx)
                else:
                    self.hit('DATA-DELETE', ['docker', 'compose'] + ops, ctx,
                             sentence="this removes the compose project's volumes (the telemetry database is one)")

    def do_tmux(self, args, ctx):
        opts, ops, _ = getopt(args, short_arg='LSfcT')
        for c in opt_vals(opts, '-c'):
            self.analyse_string(c, ctx.child(), State(None, {}))
        if not ops:
            return
        sub, rest = ops[0], ops[1:]
        if sub in ('send-keys', 'send'):
            o, keys, _ = getopt(rest, short_arg='tNc')
            target = (opt_vals(o, '-t') or [''])[0].lstrip('=')
            literal = has_opt(o, '-l')
            text = ''.join(tmux_key(k, literal) for k in keys)
            sim = target.split(':')[0].split('.')[0].startswith('sim_session_')
            self.analyse_string(text, ctx.child(sim_tmux=sim or ctx.sim_tmux), State(None, {}))
            return
        if sub in ('new-window', 'neww', 'split-window', 'splitw', 'new-session', 'new', 'respawn-pane',
                   'respawnp', 'respawn-window', 'respawnw'):
            o, cops, _ = getopt(rest, short_arg='cefFlnpstxyL')
            if not cops:
                return
            tenv = {}
            for v in opt_vals(o, '-e'):
                m = ASSIGN_RE.match(v or '')
                if m:
                    tenv[m.group(1)] = m.group(2)
            target = (opt_vals(o, '-t') or [''])[0].lstrip('=')
            sim = sub not in ('new-session', 'new') and target.split(':')[0].startswith('sim_session_')
            self.analyse_string(' '.join(cops), ctx.child(sim_tmux=sim or ctx.sim_tmux), State(None, tenv))

    # ── rule groups ──
    def rule_git(self, prog, args, ctx, state):
        if prog != 'git':
            return
        gdir = state.cwd
        i = 0
        while i < len(args):
            a = args[i]
            if a == '-C':
                gdir = resolve(gdir, args[i + 1] if i + 1 < len(args) else None, local=not ctx.remote)
                i += 2
            elif a in ('-c', '--git-dir', '--work-tree', '--namespace', '--super-prefix', '--config-env',
                       '--exec-path') and '=' not in a:
                i += 2
            elif a.startswith('-'):
                i += 1
            else:
                break
        if i >= len(args):
            return
        sub, rest = args[i], args[i + 1:]
        argv = ['git'] + args
        if sub == 'push':
            self.hit('PUSH', argv, ctx)
            return
        ropts, rops, _ = getopt(rest, gnu=True)
        flags = ''.join(k[1:] for k, _ in ropts if not k.startswith('--'))
        longs = {k for k, _ in ropts if k.startswith('--')}
        clean_force = sub == 'clean' and ('f' in flags or '--force' in longs) \
            and not ('n' in flags or '--dry-run' in longs)
        reset_hard = sub == 'reset' and '--hard' in longs
        if ctx.remote:
            if clean_force or reset_hard:
                self.hit('REMOTE-DELETE', argv, ctx)
            return
        if ctx.container:
            return
        key = os.path.realpath(gdir) if gdir else None
        if sub in ('checkout', 'switch'):
            o, ops, _ = getopt(rest, short_arg='bBcC', long_arg=('orphan',))
            newb = [v for k, v in o if k in ('-b', '-B', '-c', '-C', '--orphan')]
            if newb:
                state.branch[key] = newb[0]
            elif '--' not in rest and len(ops) == 1 and ops[0] not in WHOLE_TREE and not ops[0].startswith('-'):
                state.branch[key] = ops[0]
        info = None
        if sub in GIT_MAIN_SUBS:
            info = self.in_project(gdir)
            if info:
                branch = state.branch.get(key) or info[2]
                if sub == 'rebase':
                    o, ops, _ = getopt(rest, short_arg='sXx', long_arg=('onto', 'strategy', 'strategy-option',
                                                                       'exec'), gnu=True)
                    if len(ops) >= 2:
                        branch = ops[1]
                if branch in ('main', 'master'):
                    self.hit('MAIN', argv, ctx, sentence="this changes %s in a checkout of this project; merging to "
                                                         "main is the user's call" % branch)
        wipe = clean_force or reset_hard
        if sub in ('checkout', 'restore'):
            o, ops, _ = getopt(rest, short_arg='sbBcC', long_arg=('source', 'orphan'), gnu=True)
            if any(p in WHOLE_TREE for p in ops):
                if sub == 'checkout':
                    wipe = True
                else:
                    staged = has_opt(o, '-S', '--staged')
                    worktree = has_opt(o, '-W', '--worktree')
                    wipe = (not staged) or worktree
        if sub == 'stash' and rest[:1] and rest[0] in ('drop', 'clear'):
            wipe = True
        if wipe and self.project_dir:
            info = info or self.in_project(gdir)
            if info and info[1] == self.project_dir:
                self.hit('GITWIPE', argv, ctx)

    def rule_gh(self, prog, args, ctx):
        if prog != 'gh':
            return
        ops = []
        i = 0
        while i < len(args) and len(ops) < 2:
            a = args[i]
            if a in ('-R', '--repo', '--hostname'):
                i += 2
                continue
            if not a.startswith('-'):
                ops.append(a)
            i += 1
        if not ops:
            return
        argv = ['gh'] + args
        grp = ops[0]
        act = ops[1] if len(ops) > 1 else ''
        if grp == 'pr' and act == 'merge':
            self.hit('MAIN', argv, ctx, sentence="this merges a pull request; merging is the user's call")
            return
        if act in OUTWARD_GH.get(grp, ()):
            self.hit('OUTWARD', argv, ctx)
            return
        if grp == 'api':
            o, aops, _ = getopt(args[args.index('api') + 1:], short_arg='XfFHqtp',
                                long_arg=('method', 'field', 'raw-field', 'input', 'header', 'jq', 'template',
                                          'preview', 'cache', 'hostname'), gnu=True)
            methods = [v.upper() for k, v in o if k in ('-X', '--method') and v]
            if aops[:1] == ['graphql'] and graphql_read_only(o):
                return
            if any(m != 'GET' for m in methods) or has_opt(o, '-f', '-F', '--field', '--raw-field', '--input'):
                self.hit('OUTWARD', argv, ctx, sentence="this writes through the GitHub API (a body or a non-GET "
                                                        "method), which other people see")

    def rule_outward(self, prog, args, ctx):
        argv = [prog] + args
        if prog == 'telegram_notify.py':
            self.hit('OUTWARD', argv, ctx)
        elif prog in ('mail', 'mailx', 'sendmail', 'mutt', 'msmtp'):
            self.hit('OUTWARD', argv, ctx)
        elif prog in ('curl', 'wget', 'http', 'https'):
            if any(h in a for a in args for h in OUTWARD_HOSTS):
                self.hit('OUTWARD', argv, ctx)

    def rule_power(self, prog, args, ctx):
        argv = [prog] + args
        if prog in ('reboot', 'shutdown', 'poweroff', 'halt'):
            if '--help' not in args:
                self.hit('POWER', argv, ctx)
        elif prog in ('init', 'telinit'):
            if any(a in ('0', '6') for a in args):
                self.hit('POWER', argv, ctx)
        elif prog == 'systemctl':
            _, ops, _ = getopt(args, short_arg='tspHMn', long_arg=('type', 'state', 'property', 'host', 'machine',
                                                                    'lines', 'output', 'signal', 'kill-whom',
                                                                    'root', 'job-mode', 'when', 'message'),
                               gnu=True)
            if ops and ops[0] in ('reboot', 'poweroff', 'halt', 'suspend', 'hibernate', 'kexec', 'hybrid-sleep',
                                  'suspend-then-hibernate', 'soft-reboot'):
                self.hit('POWER', argv, ctx)

    def rule_delete(self, prog, args, ctx, state):
        argv = [prog] + args
        if prog == 'rsync':
            o, ops, _ = getopt(args, short_arg='efTBM', long_arg=RSYNC_ARGS, gnu=True)
            deleting = any(k.startswith('--delete') or k in ('--del', '--remove-source-files') for k, _ in o)
            if has_opt(o, '-n', '--dry-run'):
                deleting = False
            if deleting:
                remote_end = any(re.match(r'^(rsync://|([\w.+-]+@)?[\w.-]+::?)', p) and not p.startswith(('/', './'))
                                 for p in ops)
                if ctx.remote or remote_end:
                    self.hit('REMOTE-DELETE', argv, ctx,
                             sentence="this rsync deletes files on the receiving side or removes the sent files, "
                                      "and one side is another machine")
            return
        if prog == 'influx' and 'delete' in args:
            self.hit('REMOTE-DELETE' if ctx.remote else 'DATA-DELETE', argv, ctx,
                     sentence="this deletes data from the telemetry database" if not ctx.remote else None)
            return
        if ctx.remote:
            if prog in MAP_WIPE_SCRIPTS and map_wipe(args):
                self.hit('REMOTE-DELETE', argv, ctx,
                         sentence="this starts the rover stack on another machine (%s) with --wipe-rtabmap-db, "
                                  "which deletes the rover's RTAB-Map map" % ctx.host,
                         hint="Leave out --wipe-rtabmap-db (or give --keep-rtabmap-db); move the old map aside "
                              "first if a fresh one is needed.")
            if prog == 'rm':
                _, ops, _ = getopt(args, gnu=True)
                if ops and all(plain_tmp(t) for t in ops):
                    return
                self.hit('REMOTE-DELETE', argv, ctx)
            elif prog in ('rmdir', 'unlink', 'shred', 'truncate', 'wipefs') or prog.startswith('mkfs'):
                self.hit('REMOTE-DELETE', argv, ctx)
            elif prog == 'dd' and any(a.startswith('of=') for a in args):
                self.hit('REMOTE-DELETE', argv, ctx)
            return
        if prog in ('rm', 'shred', 'truncate', 'unlink', 'rmdir'):
            _, ops, _ = getopt(args, short_arg='s' if prog == 'truncate' else '',
                               long_arg=('size', 'reference') if prog == 'truncate' else (), gnu=True)
            if any(is_recording(t) for t in ops):
                self.hit('DATA-DELETE', argv, ctx)

    def rule_find(self, args, ctx, state):
        argv = ['find'] + args
        starts = []
        i = 0
        while i < len(args) and args[i] in ('-H', '-L', '-P', '-O3', '-D'):
            i += 2 if args[i] == '-D' else 1
        while i < len(args) and not args[i].startswith('-') and args[i] not in ('!', '(', ')'):
            starts.append(args[i])
            i += 1
        expr = args[i:]
        deleting = '-delete' in expr
        for j, a in enumerate(expr):
            if a in ('-exec', '-execdir', '-ok', '-okdir') and j + 1 < len(expr):
                if base(expr[j + 1]) in ('rm', 'shred', 'unlink', 'rmdir', 'truncate'):
                    deleting = True
        if not deleting:
            return
        if ctx.remote:
            self.hit('REMOTE-DELETE', argv, ctx)
            return
        pats = [expr[j + 1] for j, a in enumerate(expr)
                if a in ('-name', '-iname', '-path', '-ipath', '-wholename', '-regex') and j + 1 < len(expr)]
        if any(is_recording(s) for s in starts) or any(is_recording(p, pattern=True) for p in pats):
            self.hit('DATA-DELETE', argv, ctx)

    def rule_wedge(self, prog, path, args, ctx):
        if not ctx.remote:
            return
        argv = [path] + args
        if prog in ('kill', 'pkill', 'killall'):
            if sigkill(args):
                self.hit('WEDGE', argv, ctx, sentence="SIGKILL on a rover computer can leave a camera or USB device "
                                                      "needing a power cycle")
        elif prog.startswith('usb_reset') or prog.startswith('jetson-io') or '/jetson-io/' in path:
            self.hit('WEDGE', argv, ctx)
        elif prog in NET_SCRIPTS:
            if '--dry-run' not in args and not any(a in ('-h', '--help') for a in args):
                self.hit('WEDGE', argv, ctx)
        elif prog == 'nmcli':
            _, ops, _ = getopt(args, short_arg='mfecw', long_arg=('mode', 'fields', 'escape', 'colors', 'wait'))
            if len(ops) >= 2:
                obj, verb = ops[0], ops[1]
                if 'connection'.startswith(obj) and any(x.startswith(verb) for x in ('down', 'delete', 'modify')):
                    self.hit('WEDGE', argv, ctx)
                elif 'device'.startswith(obj) and any(x.startswith(verb) for x in ('disconnect', 'delete', 'down')):
                    self.hit('WEDGE', argv, ctx)
                elif ('radio'.startswith(obj) or 'networking'.startswith(obj)) and 'off' in ops:
                    self.hit('WEDGE', argv, ctx)
        elif prog == 'ip':
            _, ops, _ = getopt(args, short_arg='nb', long_arg=('netns', 'batch'))
            if len(ops) >= 2 and ops[0] and 'link'.startswith(ops[0]) and ops[1] == 'set' and 'down' in ops:
                self.hit('WEDGE', argv, ctx)
        elif prog == 'ifconfig':
            if 'down' in args:
                self.hit('WEDGE', argv, ctx)
        elif prog == 'systemctl':
            _, ops, _ = getopt(args, gnu=True)
            if ops and ops[0] in ('stop', 'restart', 'disable', 'mask', 'kill', 'try-restart', 'reload-or-restart'):
                for u in ops[1:]:
                    name = re.sub(r'(@.*)?\.service$', '', u)
                    name = name.split('@')[0]
                    if name in NET_UNITS:
                        self.hit('WEDGE', argv, ctx)
                        break
        elif prog == 'tailscale':
            _, ops, _ = getopt(args, gnu=True)
            if ops and ops[0] in ('down', 'logout', 'switch'):
                self.hit('WEDGE', argv, ctx)

    def rule_flash_ansible(self, prog, args, ctx):
        safe = ('--check', '-C', '--syntax-check', '--list-hosts', '--list-tasks', '--version', '-h', '--help')
        if prog == 'ansible' and args and args[0] in ('localhost', '127.0.0.1'):
            return  # ad-hoc module on this machine, not a rover computer
        if not any(a in safe for a in args):
            self.hit('FLASH', [prog] + args, ctx, sentence="this runs ansible against the rover computers, which "
                                                           "changes or deploys to them")

    def rule_flash(self, prog, path, args, ctx, state, via_interp):
        argv = [path] + args
        if prog in FLASH_TOOLS:
            self.hit('FLASH', argv, ctx)
        elif prog == 'make':
            if any(a == 'upload' or a.endswith('_upload') for a in args):
                self.hit('FLASH', argv, ctx)
        elif prog == 'waf':
            if '--upload' in args:
                self.hit('FLASH', argv, ctx)
        elif prog == 'run' and ('/' in path or via_interp):
            d = os.path.dirname(path)
            d = resolve(state.cwd, d, local=not ctx.remote) if d else state.cwd
            if d and base(d) == 'ackermann_rover_deploy':
                if args and args[0] not in ('check', 'px4-check', 'find', 'lint', '-h', '--help'):
                    self.hit('FLASH', argv, ctx, sentence="this runs the rover deployment (./run %s), which flashes "
                                                          "or changes a rover computer or its flight controller"
                                                          % args[0])

    def rule_fc(self, prog, path, args, ctx, state):
        argv = [path] + args
        if prog in ('px4_cmd.sh', 'px4_cmd.py'):
            ops = [a for a in args if not a.startswith('-')]
            if not ops or any(a in ('-h', '--help') for a in args):
                return
            nsh = ' '.join(ops[0].split())
            if not nsh_read_only(nsh):
                self.hit('FC', argv, ctx, sentence="this NSH command (%s) changes the flight controller "
                                                   "(parameters, arming, actuators or a reboot)" % short(nsh, 40))
        elif prog == 'upload_params.sh':
            if '--verify-only' not in args:
                self.hit('FC', argv, ctx, sentence="this writes parameters to the flight controller")
        elif prog == 'esc_bench_test.py':
            if any(a in ('apply', 'hold') for a in args):
                self.hit('FC', argv, ctx, sentence="this writes ESC parameters or drives the motor output")
        elif prog.startswith('tune_') and prog.endswith('.py'):
            parent = base(os.path.dirname(path)) or base(state.cwd or '')
            if parent == 'tuning' and not any(a in ('-h', '--help') for a in args):
                self.hit('FC', argv, ctx, sentence="this tuning script sets flight-controller parameters and drives "
                                                   "the rover")
        elif prog in ('mavproxy.py', 'mavproxy'):
            o, _, _ = getopt(args, long_arg=('cmd', 'master', 'out', 'baudrate', 'aircraft', 'source-system',
                                             'logfile', 'state-basedir', 'load-module', 'target-system'), gnu=True)
            for c in opt_vals(o, '--cmd'):
                if re.search(r"\barm\b|param set|\breboot\b|\brc |\bmode\b|\bservo\b|motortest", c or ''):
                    self.hit('FC', argv, ctx, sentence="this mavproxy --cmd arms, sets parameters, reboots or "
                                                       "moves outputs on the flight controller")
                    break

    def rule_move(self, prog, path, args, env, ctx, state):
        argv = [path] + args
        moving = None
        if prog == 'ros2':
            _, ops, _ = getopt(args, gnu=True, short_arg='r', long_arg=('rate', 'qos-profile', 'qos-depth',
                                                                         'qos-history', 'qos-reliability',
                                                                         'qos-durability', 'times', 'node-name',
                                                                         'feedback'))
            g = ops[0] if ops else ''
            v = ops[1] if len(ops) > 1 else ''
            if g == 'topic' and v == 'pub':
                moving = 'publishes on a ROS topic'
            elif g == 'action' and v == 'send_goal':
                moving = 'sends a ROS action goal'
            elif g == 'service' and v == 'call':
                name = ops[2] if len(ops) > 2 else ''
                if not name.rstrip('/').endswith(SAFE_SERVICES):
                    moving = 'calls a ROS service'
            elif g == 'param' and v in ('set', 'load', 'delete'):
                moving = 'changes a ROS parameter'
            elif g == 'lifecycle' and v == 'set':
                moving = 'changes a node lifecycle state'
            elif g == 'control' and v in ROS2_CONTROL_WRITE:
                moving = 'changes ros2_control controllers or hardware state'
            elif g == 'bag' and v == 'play':
                moving = 'plays a bag onto the ROS graph'
            elif g == 'run' and len(ops) >= 3:
                if base(ops[2]) in MOVE_SCRIPTS:
                    moving = 'runs %s' % base(ops[2])
        elif prog == 'activate_rover_manual.sh':
            acts = {a for a in args if a in ('--arm', '--disarm', '--activate')}
            if acts != {'--disarm'} and not any(a in ('-h', '--help') for a in args):
                moving = 'arms the rover (activate_rover_manual.sh arms unless it gets only --disarm)'
        elif prog in ('start_jetson_session.sh', 'start_px4_custom_mode_test_session.sh'):
            if '--no-activate' not in args and not any(a in ('-h', '--help') for a in args):
                moving = 'starts a rover session that arms the rover (no --no-activate)'
        elif prog in MOVE_SCRIPTS:
            moving = 'runs %s, which commands the rover' % prog
        if not moving:
            return
        if ctx.remote:
            self.hit('ROVER-MOVE', argv, ctx, sentence="this %s on a rover computer (%s), which can arm, move or "
                                                       "actuate the real rover" % (moving, ctx.host),
                     hint=REMOTE_MOVE_HINT)
        elif not self.isolated(prog, env, ctx):
            self.hit('ROVER-MOVE', argv, ctx, sentence="this %s without a simulator session's environment, so it "
                                                       "goes to ROS domain 0 where the real rover listens; it can "
                                                       "arm, move or actuate it" % moving, hint=SIM_HINT)

    def rule_cmd(self, prog, args, ctx):
        argv = [prog] + args
        if prog == 'test_control_center.sh':
            self.hit('ROVER-CMD', argv, ctx, sentence="test_control_center.sh sends arm to the Control Center, "
                                                      "which serves the real rover and the simulator alike")
            return
        if prog == 'mosquitto_pub':
            o, _, _ = getopt(args, short_arg='tphmfiuPqLkAVM',
                             long_arg=('topic', 'port', 'host', 'message', 'file', 'id', 'username', 'pw', 'qos',
                                       'url', 'keepalive', 'cafile', 'cert', 'key', 'will-topic', 'will-payload'),
                             gnu=True)
            topics = opt_vals(o, '-t', '--topic')
            for u in opt_vals(o, '-L', '--url'):
                m = re.match(r'^mqtts?://[^/]*?(?::(\d+))?/(.*)$', u or '')
                if m:
                    topics.append(m.group(2))
                    if m.group(1):
                        o.append(('-p', m.group(1)))
            ports = opt_vals(o, '-p', '--port')
            if ports and ports[-1] != '1883':
                return
            for t in topics:
                m = re.match(r'^rover/cmd/([^/]+)', t or '')
                if m and m.group(1) not in SAFE_CMD_TYPES:
                    self.hit('ROVER-CMD', argv, ctx, sentence="this publishes %s to the rover's MQTT broker, which "
                                                              "serves the real rover and the simulator alike" % t)
                    return
            return
        if prog not in ('curl', 'wget', 'http', 'https'):
            return
        req = parse_http(prog, args)
        if req is None:
            return
        urls, sending, bodies = req
        for u in urls:
            if '/api/hw_mode' in u and sending:
                self.hit('ROVER-CMD', argv, ctx, sentence="this changes the Control Center's hardware mode")
                return
            if '/api/command' in u and sending:
                types = [body_cmd_type(b) for b in bodies]
                if types and all(t in SAFE_API_CMD_TYPES for t in types):
                    return
                what = ', '.join(sorted({t for t in types if t})) or 'a command whose type the guard cannot read'
                self.hit('ROVER-CMD', argv, ctx, sentence="this sends %s to the Control Center, which serves the real "
                                                          "rover and the simulator alike" % what)
                return


DOCKER_RUN_ARGS = (
    'add-host', 'annotation', 'attach', 'blkio-weight', 'cap-add', 'cap-drop', 'cgroup-parent', 'cgroupns',
    'cidfile', 'cpu-period', 'cpu-quota', 'cpu-shares', 'cpus', 'cpuset-cpus', 'cpuset-mems', 'device',
    'device-cgroup-rule', 'dns', 'dns-option', 'dns-search', 'domainname', 'entrypoint', 'env', 'env-file',
    'expose', 'gpus', 'group-add', 'health-cmd', 'health-interval', 'health-retries', 'health-start-period',
    'health-timeout', 'hostname', 'ip', 'ip6', 'ipc', 'isolation', 'label', 'label-file', 'link', 'log-driver',
    'log-opt', 'mac-address', 'memory', 'memory-reservation', 'memory-swap', 'mount', 'name', 'network', 'net',
    'network-alias', 'pid', 'platform', 'publish', 'pull', 'restart', 'runtime', 'security-opt', 'shm-size',
    'stop-signal', 'stop-timeout', 'storage-opt', 'sysctl', 'tmpfs', 'ulimit', 'user', 'userns', 'uts', 'volume',
    'volumes-from', 'workdir')
RSYNC_ARGS = (
    'rsh', 'exclude', 'include', 'filter', 'files-from', 'exclude-from', 'include-from', 'rsync-path',
    'partial-dir', 'temp-dir', 'link-dest', 'compare-dest', 'copy-dest', 'backup-dir', 'suffix', 'chmod', 'chown',
    'timeout', 'contimeout', 'bwlimit', 'port', 'log-file', 'log-file-format', 'password-file', 'out-format',
    'max-size', 'min-size', 'block-size', 'usermap', 'groupmap', 'info', 'debug', 'remote-option', 'max-delete',
    'modify-window', 'compress-choice', 'checksum-choice', 'iconv', 'sockopts', 'address', 'outbuf', 'stop-after',
    'stop-at', 'write-batch', 'read-batch', 'only-write-batch', 'protocol', 'skip-compress', 'mkpath-mode')


def tmux_key(k, literal):
    if literal:
        return k
    if k in ('Enter', 'C-m', 'KPEnter', 'C-j'):
        return '\n'
    if k == 'Space':
        return ' '
    if k == 'Tab':
        return '\t'
    if re.fullmatch(r'(C|M|S)-.+', k) or k in ('Escape', 'BSpace', 'Up', 'Down', 'Left', 'Right', 'Home', 'End',
                                                'PageUp', 'PageDown', 'PPage', 'NPage', 'DC', 'IC', 'BTab'):
        return '\n'
    return k


def plain_tmp(t):
    if not t.startswith('/tmp/') or len(t) <= 5:
        return False
    if '..' in t.split('/') or '$' in t or '`' in t:
        return False
    return True


def is_recording(p, pattern=False):
    if not p:
        return False
    norm = os.path.normpath(p) if not pattern else p
    if norm.startswith('/tmp/') or norm == '/tmp':
        return False
    comps = [c for c in norm.split('/') if c not in ('', '.')]
    if not comps:
        return False
    if not pattern and comps[0] in ('build', 'install', 'log'):
        return False
    for c in comps:
        if c in ('bags', '.rtabmap') or c.startswith('rosbag2_'):
            return True
    if RTABMAP_DB_RE.match(comps[-1]):
        return True
    last = comps[-1].rstrip('*')
    return last.endswith(RECORD_EXT) or comps[-1].endswith(RECORD_EXT)


GRAPHQL_READ_RE = re.compile(r'^\s*(\{|query\b)', re.I)


def graphql_read_only(opts):
    """gh api graphql: a read when the one query field is literal text that
    starts with `{` or `query` and never says `mutation`, no --input, no
    method other than POST, and the query is not read from a file (@)."""
    if has_opt(opts, '--input'):
        return False
    if any((v or '').upper() not in ('POST', 'GET') for k, v in opts if k in ('-X', '--method')):
        return False
    queries = [v for k, v in opts if k in ('-f', '-F', '--field', '--raw-field') and v is not None
               and v.split('=', 1)[0] == 'query']
    if len(queries) != 1:
        return False
    q = queries[0].split('=', 1)[1] if '=' in queries[0] else ''
    if q.startswith('@') or '`' in q or '$(' in q or re.search(r'mutation', q, re.I):
        return False
    return bool(GRAPHQL_READ_RE.match(q))


def map_wipe(args):
    """start_jetson_session.sh / start_ros2_nodes.sh: the last of
    --wipe-/--keep-rtabmap-db wins; --localization always keeps the DB."""
    flags = [a for a in args if a in ('--wipe-rtabmap-db', '--keep-rtabmap-db')]
    if not flags or flags[-1] != '--wipe-rtabmap-db':
        return False
    return not any(a in ('--localization', '-h', '--help') for a in args)


def sigkill(args):
    i = 0
    while i < len(args):
        a = args[i]
        if a in ('-9', '-KILL', '-SIGKILL', '-s9', '-sKILL', '-sSIGKILL'):
            return True
        if a in ('-s', '--signal', '-n') and i + 1 < len(args):
            if args[i + 1].upper() in ('9', 'KILL', 'SIGKILL'):
                return True
            i += 2
            continue
        if a.startswith('--signal=') and a.split('=', 1)[1].upper() in ('9', 'KILL', 'SIGKILL'):
            return True
        i += 1
    return False


def nsh_read_only(nsh):
    words = nsh.split()
    if not words:
        return True
    for p in NSH_RO:
        if nsh == p or nsh.startswith(p + ' '):
            return True
    if words[0] == 'perf' and 'reset' not in words:
        return True
    return words[-1] == 'status'


def parse_http(prog, args):
    """(urls, sending, bodies) for curl / wget / httpie; bodies are strings
    ('' when the body cannot be read: @file, variables, forms)."""
    urls, bodies = [], []
    sending = False
    if prog == 'curl':
        o, ops, _ = getopt(args, short_arg='XdFHoOuAebcmwxKErzCYyDTUQt',
                           long_arg=('request', 'data', 'data-raw', 'data-binary', 'data-urlencode', 'data-ascii',
                                     'json', 'form', 'form-string', 'header', 'output', 'user', 'user-agent',
                                     'referer', 'cookie', 'cookie-jar', 'max-time', 'connect-timeout', 'write-out',
                                     'proxy', 'config', 'cert', 'cacert', 'range', 'retry', 'resolve', 'interface',
                                     'limit-rate', 'dump-header', 'upload-file', 'url', 'output-dir', 'proxy-user',
                                     'retry-delay', 'retry-max-time', 'trace', 'trace-ascii'), gnu=True)
        urls = ops + opt_vals(o, '--url')
        for k, v in o:
            if k in ('-X', '--request') and v and v.upper() not in ('GET', 'HEAD'):
                sending = True
            if k in ('-d', '--data', '--data-raw', '--data-binary', '--data-urlencode', '--data-ascii', '--json'):
                sending = True
                bodies.append(v or '')
            if k in ('-F', '--form', '--form-string', '-T', '--upload-file'):
                sending = True
                bodies.append('')
        if has_opt(o, '-G', '--get') and not any(k in ('-X', '--request') for k, _ in o):
            sending = False
        return urls, sending, bodies
    if prog == 'wget':
        o, ops, _ = getopt(args, short_arg='OoaPUeTtwi',
                           long_arg=('method', 'post-data', 'post-file', 'body-data', 'body-file', 'header',
                                     'output-document', 'user-agent', 'timeout', 'tries'), gnu=True)
        urls = ops
        for k, v in o:
            if k == '--method' and v and v.upper() not in ('GET', 'HEAD'):
                sending = True
            if k in ('--post-data', '--body-data'):
                sending = True
                bodies.append(v or '')
            if k in ('--post-file', '--body-file'):
                sending = True
                bodies.append('')
        return urls, sending, bodies
    # httpie
    o, ops, _ = getopt(args, short_arg='aAovh', long_arg=('auth', 'auth-type', 'output', 'verify', 'timeout',
                                                          'session', 'cert', 'cert-key', 'proxy', 'raw'), gnu=True)
    if not ops:
        return None
    method = None
    if re.fullmatch(r'[A-Z]+', ops[0]):
        method, ops = ops[0], ops[1:]
    if not ops:
        return None
    urls = [ops[0]]
    items = ops[1:]
    data = {}
    raw = None
    for it in items:
        m = re.match(r'^([^=:@]+)(:=|==|=|:|@)(.*)$', it)
        if not m:
            continue
        k, sep, v = m.groups()
        if sep == '=':
            data[k] = v
        elif sep == ':=':
            data[k] = v
        elif sep == '@':
            raw = ''
    for v in opt_vals(o, '--raw'):
        raw = v or ''
    if method and method not in ('GET', 'HEAD'):
        sending = True
    if data or raw is not None:
        sending = True if method in (None, 'POST', 'PUT', 'PATCH', 'DELETE') else sending
    if raw is not None:
        bodies.append(raw)
    elif data:
        bodies.append(json.dumps({k: v for k, v in data.items()}) if 'cmd_type' in data else '')
    return urls, sending, bodies


def body_cmd_type(body):
    """The literal cmd_type of a request body, or None when it cannot be read."""
    if not body or body.startswith('@'):
        return None
    if '$' not in body and '`' not in body:
        try:
            obj = json.loads(body)
        except ValueError:
            obj = None
        if isinstance(obj, dict) and isinstance(obj.get('cmd_type'), str):
            return obj['cmd_type']
    # a body with shell variables elsewhere (e.g. in params) still has a
    # literal cmd_type when it appears exactly once with no variable in it
    found = re.findall(r'"cmd_type"\s*:\s*"([^"]*)"', body)
    if len(found) == 1 and re.fullmatch(r'[a-z_]+', found[0]) and body.count('cmd_type') == 1:
        return found[0]
    return None


# ─────────────────────────────────────────────────────────── the hook ──

def default_project_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.dirname(os.path.dirname(here))


def allowed_rules(environ):
    raw = environ.get('ROVER_GUARD_ALLOW', '') or ''
    return {r.strip().upper() for r in raw.split(',') if r.strip()} - {'GUARD-ERROR'}


def analyse_command(command, cwd, project_dir, git_timeout=2.0):
    a = Analyzer(project_dir, git_timeout)
    try:
        a.analyse_string(command, Ctx(), State(cwd, {}))
    except ParseFail as e:
        a.fallback(command, Ctx(), str(e))
    return a


def make_reason(findings):
    first = findings[0]
    rule, sentence, hint, excerpt, where = first
    msg = "ask first [%s] %s (`%s`, %s)." % (rule, sentence, excerpt, where)
    if hint:
        msg += ' ' + hint
    others = []
    for f in findings[1:]:
        if f[0] != rule and f[0] not in [o[0] for o in others]:
            others.append(f)
    for f in others:
        msg += " Also [%s] %s (`%s`)." % (f[0], f[1], f[3])
    return msg


def ask(reason):
    return {"hookSpecificOutput": {"hookEventName": "PreToolUse", "permissionDecision": "ask",
                                   "permissionDecisionReason": reason}}


class InputError(Exception):
    """The hook input is not usable (not JSON, not an object, no tool_name)."""


def errors_path(environ):
    root = environ.get('XDG_STATE_HOME') or os.path.join(environ.get('HOME') or os.path.expanduser('~'),
                                                         '.local', 'state')
    return os.path.join(root, 'rover_guard', 'errors.jsonl')


def log_error(environ, exc, tool, text, decision):
    """One JSON line per internal error in errors.jsonl; failures are ignored."""
    try:
        import traceback
        tb = traceback.extract_tb(exc.__traceback__) if exc.__traceback__ else []
        last = ('%s:%d in %s' % (os.path.basename(tb[-1].filename), tb[-1].lineno, tb[-1].name)) if tb else ''
        rec = {"time": time.strftime('%Y-%m-%dT%H:%M:%S%z'), "exception": type(exc).__name__,
               "message": str(exc)[:300], "where": last, "tool": tool,
               "command": (text or '')[:300], "decision": decision}
        path = errors_path(environ)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'a') as fh:
            fh.write(json.dumps(rec) + '\n')
    except Exception:
        pass


def fallback_hits(text):
    return [(rule, pat) for rule, pat in FALLBACK if re.search(pat, text or '')]


def error_decision(tool, text, exc):
    """What an internal error decides: ask only when the raw text shows a rule pattern."""
    et = type(exc).__name__
    if tool in ('Edit', 'Write', 'MultiEdit', 'NotebookEdit'):
        if '/.claude/hooks/' in (text or '') or '/.claude/settings' in (text or ''):
            return ask('ask first [GUARD-ERROR] the guard failed (%s) on a file under .claude/hooks/ or a '
                       '.claude/settings file, so it asks: %s' % (et, SENTENCE['GUARD']))
        return None
    hits = fallback_hits(text)
    if not hits:
        return None
    rule, pat = hits[0]
    return ask('ask first [GUARD-ERROR] the guard failed (%s) and the command matches the %s pattern /%s/: %s.'
               % (et, rule, short(pat, 60), SENTENCE[rule]))


def _raw_text(tool, ti):
    if not isinstance(ti, dict):
        return json.dumps(ti) if ti is not None else ''
    if tool in ('Edit', 'Write', 'MultiEdit', 'NotebookEdit'):
        v = ti.get('file_path') or ti.get('notebook_path') or ''
    else:
        v = ti.get('command', '')
    return v if isinstance(v, str) else json.dumps(v)


def decide(data, environ=None):
    """Hook decision for one PreToolUse input dict: the output dict or None.
    Raises InputError for unusable input; internal errors are handled here."""
    environ = os.environ if environ is None else environ
    if not isinstance(data, dict):
        raise InputError('hook input is not a JSON object')
    tool = data.get('tool_name')
    if not tool:
        raise InputError('hook input has no tool_name')
    ti = data.get('tool_input')
    try:
        return _decide(tool, ti, data, environ)
    except Exception as e:  # noqa: BLE001 - internal error: conservative scan, never a blanket ask
        text = _raw_text(tool, ti)
        out = error_decision(tool, text, e)
        log_error(environ, e, tool, text, 'ask' if out else 'none')
        return out


def _decide(tool, ti, data, environ):
    if tool not in ('Bash', 'Edit', 'Write', 'MultiEdit', 'NotebookEdit'):
        return None
    ti = ti or {}
    if not isinstance(ti, dict):
        raise ValueError('tool_input is not an object')
    cwd = data.get('cwd') or os.getcwd()
    if not isinstance(cwd, str):
        raise ValueError('cwd is not a string')
    project = environ.get('CLAUDE_PROJECT_DIR') or default_project_dir()
    allow = allowed_rules(environ)
    findings = []
    if tool == 'Bash':
        cmd = ti.get('command')
        if not isinstance(cmd, str):
            raise ValueError('tool_input.command is not a string')
        findings = analyse_command(cmd, cwd, project).findings
    else:
        path = ti.get('file_path') or ti.get('notebook_path')
        if path:
            a = Analyzer(project)
            if a.is_guard_path(path, cwd):
                findings = [('GUARD', SENTENCE['GUARD'], '', short(path, 80), tool)]
    findings = [f for f in findings if f[0] not in allow]
    if not findings:
        return None
    return ask(make_reason(findings))


def handle(raw, environ=None):
    """The whole hook for one stdin text: returns the stdout text ('' = no decision)."""
    environ = os.environ if environ is None else environ
    out = None
    err = None
    try:
        try:
            data = json.loads(raw)
        except ValueError as e:
            raise InputError('input is not JSON: %s' % e)
        out = decide(data, environ)
    except InputError as e:
        err = 'InputError: %s' % e
        log_error(environ, e, None, raw[:300] if isinstance(raw, str) else '', 'none')
    except Exception as e:  # noqa: BLE001 - last line of defence, same policy as decide()
        err = '%s: %s' % (type(e).__name__, e)
        tool, text = None, ''
        try:
            d = json.loads(raw)
            tool = d.get('tool_name')
            text = _raw_text(tool, d.get('tool_input'))
        except Exception:
            text = raw if isinstance(raw, str) else ''
        out = error_decision(tool, text, e)
        log_error(environ, e, tool, text, 'ask' if out else 'none')
    debug_log(environ, raw, out, err)
    return (json.dumps(out) + '\n') if out is not None else ''


def debug_log(environ, raw, out, err=None):
    path = environ.get('ROVER_HOOK_DEBUG_LOG')
    if not path:
        return
    try:
        try:
            inp = json.loads(raw)
        except Exception:
            inp = raw
        rec = {"time": time.strftime('%Y-%m-%dT%H:%M:%S%z'), "hook": "ask_first", "input": inp, "output": out}
        if err:
            rec["error"] = err
        with open(path, 'a') as fh:
            fh.write(json.dumps(rec) + '\n')
    except Exception:
        pass


def explain(command, cwd, project):
    a = analyse_command(command, cwd, project)
    allow = allowed_rules(os.environ)
    lines = ['command: %s' % command, 'cwd: %s   project: %s' % (cwd, project)]
    for where, iso, argv, rules in a.trace:
        ctx = where + (', simulator-isolated' if iso else '')
        lines.append('  [%s] %s -> %s' % (ctx, short(' '.join(argv), 100), ', '.join(rules) if rules else 'no rule'))
    findings = [f for f in a.findings if f[0] not in allow]
    if findings:
        lines.append('decision: ask')
        lines.append('reason: ' + make_reason(findings))
    else:
        lines.append('decision: no rule (normal permission flow)')
    skipped = sorted({f[0] for f in a.findings if f[0] in allow})
    if skipped:
        lines.append('skipped by ROVER_GUARD_ALLOW: ' + ', '.join(skipped))
    return '\n'.join(lines)


def cli(argv):
    if argv[0] == '--errors':
        path = errors_path(os.environ)
        try:
            with open(path) as fh:
                lines = fh.readlines()
        except OSError:
            print('no errors logged (%s)' % path)
            return 0
        print('%s (last %d of %d)' % (path, min(20, len(lines)), len(lines)))
        sys.stdout.write(''.join(lines[-20:]))
        return 0
    if argv[0] == '--list-rules':
        for r, d in RULES:
            print('%-14s %s' % (r, d))
        print('%-14s %s' % ('GUARD-ERROR', 'the guard failed and the raw command matches the conservative text scan'))
        return 0
    if argv[0] == '--explain':
        if len(argv) < 2:
            print('usage: ask_first.py --explain COMMAND [--cwd DIR]', file=sys.stderr)
            return 2
        cwd = os.getcwd()
        if '--cwd' in argv:
            cwd = argv[argv.index('--cwd') + 1]
        project = os.environ.get('CLAUDE_PROJECT_DIR') or default_project_dir()
        print(explain(argv[1], cwd, project))
        return 0
    print('usage: ask_first.py [--explain COMMAND [--cwd DIR] | --list-rules | --errors]  (hook: JSON on stdin)', file=sys.stderr)
    return 2


def main():
    if len(sys.argv) > 1:
        return cli(sys.argv[1:])
    raw = ''
    try:
        raw = sys.stdin.read()
    except Exception:  # noqa: BLE001
        raw = ''
    sys.stdout.write(handle(raw))
    return 0


if __name__ == '__main__':
    try:
        rc = main()
    except BaseException:  # noqa: BLE001 - never crash; a crash would also let the call through
        rc = 0
    sys.exit(rc)
