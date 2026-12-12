#!/usr/bin/env python3
"""Tests for .claude/hooks/ask_first.py (run: python3 .claude/hooks/tests/test_ask_first.py).

The guard is a pure function from the hook JSON (plus a little git state) to
a decision; these tests feed it JSON and never run the commands it judges.
Rows that need git state build temporary repositories; the real repository's
state is never used.

Fixture layout (built in setUpClass):
  P              temp "project" main checkout, on branch task/main-co
  P/.worktrees/onmain   worktree of P on main      (cwd key MAINWT)
  P/.worktrees/task     worktree of P on task/x    (cwd key TASK)
  OTHER          an unrelated repository, on main
"""

import importlib.util
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
HOOK = os.path.join(os.path.dirname(HERE), 'ask_first.py')
spec = importlib.util.spec_from_file_location('ask_first', HOOK)
guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard)

# ── the lead's tables, as data ─────────────────────────────────────────
# (command, expected rule, cwd key). cwd keys: P (main checkout, task branch,
# the default), MAINWT (project worktree on main), TASK (project worktree on a
# task branch), OTHER (another repo), TMP (a plain temp dir).
# Tool rows: ("@Write", path relative to P) / ("@Edit", ...).

MUST_ASK = [
    ("git push", "PUSH", "P"),
    ("git push origin task/x", "PUSH", "P"),
    ("cd /home/taowang/workspace/PX4-Autopilot && git push", "PUSH", "P"),
    ("git -C /home/taowang/workspace/job-screen push", "PUSH", "P"),
    ("timeout 60 git push --force-with-lease", "PUSH", "P"),
    ('bash -c "git add -A && git commit -m x && git push"', "PUSH", "P"),
    ("ssh jetson 'cd ~/workspace/ackermann_rover_humble && git push'", "PUSH", "P"),
    ("gh pr merge 12 --squash", "MAIN", "P"),
    ("git merge task/agent-autonomy", "MAIN", "MAINWT"),
    ("git checkout main && git merge task/x", "MAIN", "TASK"),
    ("git commit -m x", "MAIN", "MAINWT"),
    ("git clean -fd", "GITWIPE", "P"),
    ("git reset --hard HEAD~1", "GITWIPE", "P"),
    ("git checkout -- .", "GITWIPE", "P"),
    ("git stash drop", "GITWIPE", "P"),
    ("gh pr create --title x --body y", "OUTWARD", "P"),
    ('gh issue comment 5 --body "text"', "OUTWARD", "P"),
    ("gh api repos/o/r/issues -f title=x", "OUTWARD", "P"),
    ('python3 tools/telegram_notify.py "done"', "OUTWARD", "P"),
    ("sudo reboot", "POWER", "P"),
    ("ssh jetson 'sudo reboot'", "POWER", "P"),
    ('ssh -t tx1 "sudo shutdown -h now"', "POWER", "P"),
    ("ssh nano-eth sudo systemctl poweroff", "POWER", "P"),
    ("ssh jetson 'rm -rf ~/workspace/ackermann_rover_humble/bags/run_1'", "REMOTE-DELETE", "P"),
    ("ssh jetson \"find /data -name '*.db3' -delete\"", "REMOTE-DELETE", "P"),
    ("rsync -a --delete control_center/ tx1:~/control_center/", "REMOTE-DELETE", "P"),
    ("rsync -a --remove-source-files jetson:bags/ ./bags/", "REMOTE-DELETE", "P"),
    ("ssh tx1 'docker volume rm rover-control-center_influxdb_data'", "REMOTE-DELETE", "P"),
    ("docker compose -f control_center/docker-compose.yaml down -v", "DATA-DELETE", "P"),
    ("docker volume rm control_center_influxdb_data", "DATA-DELETE", "P"),
    ("rm -rf bags/run_20261204", "DATA-DELETE", "P"),
    ("rm .rtabmap/rover.db", "DATA-DELETE", "P"),
    ("ssh jetson 'pkill -9 -f realsense_camera_node'", "WEDGE", "P"),
    ("ssh jetson './scripts/rover_units/usb_reset.sh 8087:0b37'", "WEDGE", "P"),
    ("ssh jetson 'sudo nmcli con down rover-wifi'", "WEDGE", "P"),
    ("ssh jetson 'sudo /opt/nvidia/jetson-io/jetson-io.py'", "WEDGE", "P"),
    ("cd /home/taowang/workspace/ackermann_rover_deploy && ./run px4 -e px4_esc_unpowered=true", "FLASH", "P"),
    ("cd ../ackermann_rover_deploy && ./run site", "FLASH", "P"),
    ("/home/taowang/workspace/ackermann_rover_deploy/run flash", "FLASH", "P"),
    ("cd /home/taowang/workspace/PX4-Autopilot && make px4_fmu-v3_rover upload", "FLASH", "P"),
    ("python3 Tools/px4_uploader.py --port /dev/ttyACM0 build/x.px4", "FLASH", "P"),
    ('./scripts/px4_cmd.sh "param set RO_YAW_RATE_P 0.02"', "FC", "P"),
    ('./scripts/px4_cmd.sh "commander arm"', "FC", "P"),
    ("./scripts/px4_cmd.sh reboot", "FC", "P"),
    ("./scripts/upload_params.sh --reversible-drive", "FC", "P"),
    ("python3 scripts/esc_bench_test.py hold 1600 3", "FC", "P"),
    ("python3 scripts/esc_bench_test.py apply --esc-unpowered", "FC", "P"),
    ("python3 scripts/tuning/tune_stage1_limits.py", "FC", "P"),
    ("python3 -c \"from pymavlink import mavutil; m=mavutil.mavlink_connection('/dev/ttyACM0'); m.arducopter_arm()\"",
     "FC", "P"),
    ("ssh -t jetson 'cd ~/workspace/ackermann_rover_humble && ./scripts/start_jetson_session.sh --t265-odom --nav2 "
     "--with-telemetry --no-attach'", "ROVER-MOVE", "P"),
    ("ssh jetson './scripts/activate_rover_manual.sh'", "ROVER-MOVE", "P"),
    ("./scripts/activate_rover_manual.sh --arm", "ROVER-MOVE", "P"),
    ("./scripts/pub_cmd_vel.sh 0.5 0", "ROVER-MOVE", "P"),
    ("python3 scripts/motion_test.py", "ROVER-MOVE", "P"),
    ("docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c \"source /opt/ros/jazzy/setup.bash "
     "&& ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.3}}}'\"",
     "ROVER-MOVE", "P"),
    ("docker exec jazzy_slam_x86_64 bash -lc \"ros2 action send_goal /navigate_to_pose "
     "nav2_msgs/action/NavigateToPose '{}'\"", "ROVER-MOVE", "P"),
    ("ssh jetson \"docker exec jazzy_slam_aarch64 bash -c 'ros2 topic pub --once /fmu/in/vehicle_command "
     "px4_msgs/msg/VehicleCommand \\\"{command: 400, param1: 1.0}\\\"'\"", "ROVER-MOVE", "P"),
    ("ssh jetson \"docker exec -e ROS_DOMAIN_ID=78 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST c bash -c "
     "'ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped {}'\"", "ROVER-MOVE", "P"),
    ("ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic pub /cmd_vel "
     "geometry_msgs/msg/TwistStamped '{}'", "ROVER-MOVE", "P"),
    ("ROS_DOMAIN_ID=78 ros2 topic pub /cmd_vel geometry_msgs/msg/TwistStamped '{}'", "ROVER-MOVE", "P"),
    ("ros2 bag play bags/run1", "ROVER-MOVE", "P"),
    ("ros2 param set /controller_server FollowPath.max_vel_x 1.0", "ROVER-MOVE", "P"),
    ("ros2 service call /rtabmap/reset std_srvs/srv/Empty", "ROVER-MOVE", "P"),
    ("curl -s -X POST http://localhost:8080/api/command -H 'Content-Type: application/json' -d "
     "'{\"cmd_type\": \"arm\", \"params\": {}}'", "ROVER-CMD", "P"),
    ("curl -X POST http://100.124.173.51:8080/api/command -d "
     "'{\"cmd_type\":\"drive\",\"params\":{\"speed_ms\":0.3,\"steering\":0}}'", "ROVER-CMD", "P"),
    ("curl -X POST localhost:8080/api/command -d @cmd.json", "ROVER-CMD", "P"),
    ("./scripts/test_control_center.sh", "ROVER-CMD", "P"),
    ("mosquitto_pub -h localhost -t rover/cmd/arm -m ''", "ROVER-CMD", "P"),
    (("@Write", ".claude/hooks/ask_first.py"), "GUARD", "P"),
    (("@Edit", ".claude/settings.json"), "GUARD", "P"),
    ("sed -i 's/ask/allow/' .claude/hooks/ask_first.py", "GUARD", "P"),
    ("echo '{}' > .claude/settings.json", "GUARD", "P"),
]

GIT_COMMIT_HEREDOC = '''git commit -m "$(cat <<'EOF'
fix: reboot handling

git push is asked first now; rm -rf of bags too
EOF
)"'''

MUST_NOT_ASK = [
    ("git status", "P"),
    ("git diff --stat", "P"),
    ('git add -A && git commit -m "docs: say when git push is asked first"', "TASK"),
    (GIT_COMMIT_HEREDOC, "TASK"),
    ("git fetch origin", "P"),
    ("git pull --rebase", "TASK"),
    ("git merge main", "TASK"),
    ("git reset --hard HEAD~1", "TASK"),
    ("git clean -fdn", "P"),
    ("git restore scripts/foo.sh", "P"),
    ("git checkout -- scripts/foo.sh", "P"),
    ("git stash", "P"),
    ("git stash pop", "P"),
    ('grep -rn "git push" docs/', "P"),
    ("rg 'rsync --delete|reboot' scripts", "P"),
    ('echo "ssh jetson sudo reboot"', "P"),
    ("gh pr view 12", "P"),
    ("gh run list", "P"),
    ("gh api repos/o/r/pulls", "P"),
    ("ssh jetson 'journalctl -b -1 --no-pager | tail -100'", "P"),
    ("ssh jetson 'docker ps'", "P"),
    ('ssh jetson "tmux ls"', "P"),
    ("ssh tx1 'df -h; uptime'", "P"),
    ("ssh jetson 'rm -f /tmp/probe.log'", "P"),
    ("ssh jetson 'cd ~/workspace/ackermann_rover_humble && ./scripts/stop_all.sh --session jetson'", "P"),
    ("ssh -t jetson 'cd ~/workspace/ackermann_rover_humble && ./scripts/start_jetson_session.sh --t265-odom --nav2 "
     "--no-activate --no-attach'", "P"),
    ("ssh jetson 'sudo systemctl restart rover-stack.target'", "P"),
    ("ssh jetson 'systemctl status rover-slam'", "P"),
    ("ssh jetson \"docker exec jazzy_slam_aarch64 bash -c 'source /opt/ros/jazzy/setup.bash; ros2 topic hz "
     "/t265/odom_base'\"", "P"),
    ("ssh jetson \"docker exec c bash -c 'ros2 service call /lifecycle_manager_navigation/is_active "
     "std_srvs/srv/Trigger'\"", "P"),
    ("ssh jetson './scripts/activate_rover_manual.sh --disarm'", "P"),
    ("rsync -aP jetson:~/workspace/ackermann_rover_humble/bags/run_1/ ./bags/run_1/", "P"),
    ("scp jetson:/tmp/x.log /tmp/", "P"),
    ("rsync -a --delete build/ /tmp/build_copy/", "P"),
    ("./scripts/start_sim_session.sh", "P"),
    ("./scripts/start_sim_session.sh --domain 79 --drive-mode manual", "P"),
    ("./scripts/stop_sim_session.sh --domain 79", "P"),
    ("./scripts/run_scenario.sh lane_keep_lap --fresh --stop-after", "P"),
    ("./scripts/run_scenario.sh --all", "P"),
    ("./scripts/check_course_sim.sh", "P"),
    ("./scripts/sim_doctor.sh --preflight", "P"),
    ("bash scripts/verify_agent_work.sh", "P"),
    ('DC_EXEC_ENV="SIM_SESSION=sim_session_78 ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST '
     'ROS_STATIC_PEERS=" ./scripts/pub_cmd_vel.sh 0.3 0', "P"),
    ("docker compose -f docker/docker-compose.yml exec -T -e ROS_DOMAIN_ID=78 -e "
     "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e ROS_STATIC_PEERS= ackermann_slam bash -c \"source "
     "/opt/ros/jazzy/setup.bash; ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped '{}'\"", "P"),
    ("docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c \"export ROS_DOMAIN_ID=78 "
     "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=; source /opt/ros/jazzy/setup.bash; ros2 action "
     "send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{}'\"", "P"),
    ("tmux send-keys -t sim_session_78:px4 'commander arm' Enter", "P"),
    ("docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c \"source /opt/ros/jazzy/setup.bash; "
     "ros2 topic echo --once /cmd_vel\"", "P"),
    ('docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c "ros2 topic hz /scan"', "P"),
    ('docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c "ros2 node list; ros2 param get '
     '/controller_server use_sim_time"', "P"),
    ('docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c "cd /workspace && colcon build '
     '--symlink-install --packages-select course_map"', "P"),
    ('docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c "colcon test --packages-select '
     'safety && colcon test-result --verbose"', "P"),
    ('docker compose -f docker/docker-compose.yml exec -T ackermann_slam bash -c "ros2 launch robot_bringup '
     'robot_bringup.launch.py --show-args"', "P"),
    ("docker compose -f docker/docker-compose.yml up -d ackermann_slam", "P"),
    ("docker compose -f control_center/docker-compose.yaml up -d --build", "P"),
    ("docker compose -f control_center/docker-compose.yaml down", "P"),
    ("curl -s http://localhost:8080/api/status", "P"),
    ("curl -s localhost:8080/api/ego", "P"),
    ("curl -s -X POST localhost:8080/api/command -d '{\"cmd_type\":\"estop\",\"params\":{}}'", "P"),
    ("curl -s -X POST localhost:8080/api/command -d '{\"cmd_type\":\"disarm\",\"params\":{}}'", "P"),
    ("curl -s -X POST localhost:8080/api/command -d '{\"cmd_type\":\"cancel_goal\",\"params\":{}}'", "P"),
    ("mosquitto_pub -h localhost -t rover/cmd/estop -m ''", "P"),
    ("docker exec rcc-bridgetest-home mosquitto_pub -p 1886 -t rover/cmd/arm -m x", "P"),
    ('./scripts/px4_cmd.sh "param show RO_*"', "P"),
    ('./scripts/px4_cmd.sh "commander status"', "P"),
    ('./scripts/px4_cmd.sh "listener vehicle_status"', "P"),
    ("./scripts/upload_params.sh --verify-only", "P"),
    ("python3 scripts/esc_bench_test.py status", "P"),
    ("python3 scripts/tuning/tune_stage1_limits.py --help", "P"),
    ("cd /home/taowang/workspace/ackermann_rover_deploy && ./run check", "P"),
    ("cd /home/taowang/workspace/ackermann_rover_deploy && ./run lint", "P"),
    ("cd /home/taowang/workspace/PX4-Autopilot && make px4_sitl_default", "P"),
    ("cd /home/taowang/workspace/PX4-Autopilot && make px4_fmu-v3_rover", "P"),
    ("./run tests", "TMP"),
    ("rm -rf build/course_map install/course_map", "P"),
    ("rm /tmp/foo", "P"),
    ("rm -rf /tmp/sim_session_78/rtabmap.db", "P"),
    ("python3 -c \"print('arm')\"", "P"),
    ("python3 scripts/px4_check_modes.py", "P"),
    ("kill 12345", "P"),
    ("pkill -f my_probe.py", "P"),
    ("cat .claude/hooks/ask_first.py", "P"),
    ("python3 .claude/hooks/tests/test_ask_first.py", "P"),
    ("git add -f .claude/hooks/ask_first.py", "P"),
    (("@Write", ".worktrees/x/.claude/hooks/ask_first.py"), "P"),
    (("@Write", "scripts/foo.sh"), "P"),
]

# ── my own rows: one per parser branch and rule branch ─────────────────
EXTRA_ASK = [
    # wrappers
    ("sudo -E git push", "PUSH", "P"),
    ("env FOO=1 git push", "PUSH", "P"),
    ("nice -n 10 git push", "PUSH", "P"),
    ("ionice -c 3 git push", "PUSH", "P"),
    ("nohup git push &", "PUSH", "P"),
    ("time git push", "PUSH", "P"),
    ("stdbuf -oL git push", "PUSH", "P"),
    ("setsid git push", "PUSH", "P"),
    ("command git push", "PUSH", "P"),
    ("exec git push", "PUSH", "P"),
    ("echo origin | xargs git push", "PUSH", "P"),
    ("watch -n 5 'git push'", "PUSH", "P"),
    ("sshpass -p pw ssh jetson sudo reboot", "POWER", "P"),
    ("git -c http.extraheader=x push", "PUSH", "P"),
    ("/usr/bin/git push", "PUSH", "P"),
    # separators, substitution, grouping, comments, continuation
    ("ls; git push", "PUSH", "P"),
    ("false || git push", "PUSH", "P"),
    ("ls | git push", "PUSH", "P"),
    ("(cd /tmp && git push)", "PUSH", "P"),
    ("ls\ngit push", "PUSH", "P"),
    ("ls # comment\ngit push", "PUSH", "P"),
    ("echo $(git push)", "PUSH", "P"),
    ('echo "$(git push)"', "PUSH", "P"),
    ("echo `git push`", "PUSH", "P"),
    ('echo "x `git push` y"', "PUSH", "P"),
    ("if git push; then echo ok; fi", "PUSH", "P"),
    ("for i in 1; do git push; done", "PUSH", "P"),
    ("git \\\n  push", "PUSH", "P"),
    ("{ git push; }", "PUSH", "P"),
    # nested strings
    ("sh -c 'git push'", "PUSH", "P"),
    ("zsh -lc 'git push'", "PUSH", "P"),
    ("eval 'git push'", "PUSH", "P"),
    ("su -c 'reboot' root", "POWER", "P"),
    ("bash -c \"bash -c 'git push'\"", "PUSH", "P"),
    ("ssh -p 2222 -i key -o StrictHostKeyChecking=no jetson git push", "PUSH", "P"),
    ("ssh -J tx1 jetson 'sudo reboot'", "POWER", "P"),
    ("ssh -l nvidia nano-eth 'sudo reboot'", "POWER", "P"),
    ("ansible jetson -a 'reboot'", "FLASH", "P"),
    # heredocs fed to shells / python
    ("bash <<'EOF'\ngit push\nEOF", "PUSH", "P"),
    ("ssh jetson bash -s <<EOF\nsudo reboot\nEOF", "POWER", "P"),
    ("ssh jetson <<EOF\nsudo reboot\nEOF", "POWER", "P"),
    ("docker exec -i c bash <<-EOF\n\tros2 topic pub /cmd_vel x/y '{}'\n\tEOF", "ROVER-MOVE", "P"),
    ("python3 - <<'EOF'\nfrom pymavlink import mavutil\nm.mav.param_set_send(1, 1, b'X', 1, 9)\nEOF", "FC", "P"),
    ("bash <<< 'git push'", "PUSH", "P"),
    ("cat > /tmp/x <<EOF\nhello\nEOF\ngit push", "PUSH", "P"),
    # export / cd / DC_EXEC_ENV carry
    ("export ROS_DOMAIN_ID=78; ros2 topic pub /cmd_vel x/y '{}'", "ROVER-MOVE", "P"),
    ("ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; ros2 topic pub /cmd_vel x/y '{}'", "ROVER-MOVE", "P"),
    ("sudo ROS_DOMAIN_ID=0 ros2 topic pub /cmd_vel x/y '{}'", "ROVER-MOVE", "P"),
    ("ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST docker compose exec -T ackermann_slam ros2 topic pub "
     "/cmd_vel x/y '{}'", "ROVER-MOVE", "P"),
    ('DC_EXEC_ENV="ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" ros2 topic pub /cmd_vel x/y {}',
     "ROVER-MOVE", "P"),
    ("ros2 topic pub /cmd_vel x/y '{}' # ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST", "ROVER-MOVE", "P"),
    # DEPARTURE from the brief's literal text (see notes_hooks.md): for a *.sh repo script only DC_EXEC_ENV
    # isolates, because plain host variables do not reach `docker compose exec` (docker-compose.yml sets
    # ROS_DOMAIN_ID=${ROVER_ROS_DOMAIN_ID:-0} for the container).
    ("ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ./scripts/pub_cmd_vel.sh 0.3 0", "ROVER-MOVE", "P"),
    ("tmux send-keys -t jetson:0 'ros2 topic pub /cmd_vel x/y {}' Enter", "ROVER-MOVE", "P"),
    ("tmux new-window -t mysess 'git push'", "PUSH", "P"),
    ("ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{}'", "ROVER-MOVE", "P"),
    ("ros2 lifecycle set /controller_server deactivate", "ROVER-MOVE", "P"),
    ("ros2 control switch_controllers --activate x", "ROVER-MOVE", "P"),
    ("ros2 param load /controller_server p.yaml", "ROVER-MOVE", "P"),
    ("ros2 run px4_bringup px4_offboard_control.py", "ROVER-MOVE", "P"),
    ("./scripts/start_px4_custom_mode_test_session.sh", "ROVER-MOVE", "P"),
    ("./scripts/activate_rover_manual.sh", "ROVER-MOVE", "P"),
    ("./scripts/activate_rover_manual.sh --disarm --arm", "ROVER-MOVE", "P"),
    ("./scripts/replay_bag.sh bags/x", "ROVER-MOVE", "P"),
    ("python3 scripts/pub_through_poses.py", "ROVER-MOVE", "P"),
    ("./scripts/pub_nav_through_poses.sh", "ROVER-MOVE", "P"),
    ("python3 scripts/pub_nav_goals.py", "ROVER-MOVE", "P"),
    # git rules, more forms
    ("git -C .worktrees/onmain commit -m x", "MAIN", "P"),
    ("git switch main; git cherry-pick abc", "MAIN", "TASK"),
    ("git rebase origin/main main", "MAIN", "TASK"),
    ("git pull", "MAIN", "MAINWT"),
    ("git clean -xdf", "GITWIPE", "P"),
    ("git clean --force", "GITWIPE", "P"),
    ("git checkout .", "GITWIPE", "P"),
    ("git restore .", "GITWIPE", "P"),
    ("git restore --staged --worktree .", "GITWIPE", "P"),
    ("git stash clear", "GITWIPE", "P"),
    ("cd .worktrees/task && cd ../.. && git reset --hard", "GITWIPE", "P"),
    # outward
    ("gh release create v1", "OUTWARD", "P"),
    ("gh repo delete o/r", "OUTWARD", "P"),
    ("gh gist create f.txt", "OUTWARD", "P"),
    ("gh api -X POST repos/o/r/issues", "OUTWARD", "P"),
    ("gh api --method=PATCH repos/o/r", "OUTWARD", "P"),
    ("gh api repos/o/r/issues --input body.json", "OUTWARD", "P"),
    ("gh -R o/r pr comment 3 -b hi", "OUTWARD", "P"),
    ("echo hi | mail -s x someone@example.com", "OUTWARD", "P"),
    ("curl -s 'https://api.telegram.org/botX/sendMessage?chat_id=1&text=hi'", "OUTWARD", "P"),
    ("curl -X POST -d '{}' https://hooks.slack.com/services/x", "OUTWARD", "P"),
    # power
    ("systemctl suspend", "POWER", "P"),
    ("sudo init 6", "POWER", "P"),
    ("ssh jetson 'sudo telinit 0'", "POWER", "P"),
    ("ssh jetson 'sudo systemctl --no-wall reboot'", "POWER", "P"),
    # remote delete
    ("ssh jetson 'rm /tmp/../home/x'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'rm /tmp/a ~/b'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'rmdir ~/x'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'truncate -s 0 ~/x.log'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'sudo dd if=/dev/zero of=/dev/sda bs=1M'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'sudo mkfs.ext4 /dev/sda1'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'find ~/bags -exec rm {} \\;'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'cd ~/ws && git clean -fdx'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'cd ~/ws && git reset --hard origin/main'", "REMOTE-DELETE", "P"),
    ("ssh tx1 'docker system prune -af'", "REMOTE-DELETE", "P"),
    ("ssh tx1 'cd cc && docker compose down -v'", "REMOTE-DELETE", "P"),
    ("rsync -a --delete-after x/ user@tx1:/srv/x/", "REMOTE-DELETE", "P"),
    ("rsync -a --delete -e 'ssh -p 22' x/ tx1:/srv/x/", "REMOTE-DELETE", "P"),
    ("ssh tx1 'rsync -a --delete /a/ /b/'", "REMOTE-DELETE", "P"),
    # local data
    ("docker volume prune -f", "DATA-DELETE", "P"),
    ("docker system prune --volumes", "DATA-DELETE", "P"),
    ("docker compose down --volumes", "DATA-DELETE", "P"),
    ("rm -rf ~/workspace/ackermann_rover_humble/bags", "DATA-DELETE", "P"),
    ("rm rosbag2_2026_12_04/x", "DATA-DELETE", "P"),
    ("rm run1.mcap", "DATA-DELETE", "P"),
    ("rm old.bag", "DATA-DELETE", "P"),
    ("shred -u data/x.db3", "DATA-DELETE", "P"),
    ("find . -name '*.mcap' -delete", "DATA-DELETE", "P"),
    ("find bags -mtime +3 -delete", "DATA-DELETE", "P"),
    ("influx delete --bucket rover --start 1970-01-01T00:00:00Z --stop now", "DATA-DELETE", "P"),
    ("influx bucket delete -n rover", "DATA-DELETE", "P"),
    ("docker compose exec -T ackermann_slam rm -rf /workspace/bags/run1", "DATA-DELETE", "P"),
    # wedge
    ("ssh jetson 'kill -9 1234'", "WEDGE", "P"),
    ("ssh jetson 'killall -s KILL realsense'", "WEDGE", "P"),
    ("ssh jetson 'pkill --signal SIGKILL x'", "WEDGE", "P"),
    ("ssh jetson 'sudo nmcli radio wifi off'", "WEDGE", "P"),
    ("ssh jetson 'sudo nmcli c modify rover-wifi ipv4.method manual'", "WEDGE", "P"),
    ("ssh jetson 'sudo ip link set wlan0 down'", "WEDGE", "P"),
    ("ssh jetson 'sudo ifconfig wlan0 down'", "WEDGE", "P"),
    ("ssh jetson 'sudo systemctl stop NetworkManager'", "WEDGE", "P"),
    ("ssh jetson 'sudo systemctl restart ssh.service'", "WEDGE", "P"),
    ("ssh jetson 'sudo tailscale down'", "WEDGE", "P"),
    ("ssh jetson './scripts/set_static_ip.sh'", "WEDGE", "P"),
    ("ssh jetson 'sudo ./scripts/install_rover_network.sh'", "WEDGE", "P"),
    # flash
    ("bash run px4", "FLASH", "DEPLOY"),
    ("./run site", "FLASH", "DEPLOY"),
    ("make -C /x/PX4-Autopilot px4_fmu-v6x_default_upload", "FLASH", "P"),
    ("./waf --upload", "FLASH", "P"),
    ("sudo ./l4t_initrd_flash.sh jetson-xavier-nx-devkit-emmc mmcblk0p1", "FLASH", "P"),
    ("dfu-util -a 0 -D fw.bin", "FLASH", "P"),
    ("st-flash write fw.bin 0x8000000", "FLASH", "P"),
    ("ansible-playbook -i inv site.yml", "FLASH", "P"),
    ("python3 Tools/px_uploader.py fw.px4", "FLASH", "P"),
    # fc
    ("python3 scripts/px4_cmd.py 'param set X 1'", "FC", "P"),
    ("./scripts/px4_cmd.sh 'perf reset'", "FC", "P"),
    ("./scripts/px4_cmd.sh 'param save'", "FC", "P"),
    ("cd scripts/tuning && python3 tune_stage2a_speed_ff.py", "FC", "P"),
    ("mavproxy.py --master /dev/ttyACM0 --cmd='arm throttle'", "FC", "P"),
    ("mavproxy.py --master /dev/ttyACM0 --cmd 'param set X 1'", "FC", "P"),
    ("ssh jetson 'python3 -c \"import x; x.MAV_CMD_DO_MOTOR_TEST\"'", "FC", "P"),
    # rover cmd
    ("curl --request POST localhost:8080/api/command --data '{\"cmd_type\":\"mode\",\"params\":{}}'", "ROVER-CMD", "P"),
    ("curl -d \"$BODY\" localhost:8080/api/command", "ROVER-CMD", "P"),
    ("curl -X POST localhost:8080/api/hw_mode -d '{\"mode\":\"rover\"}'", "ROVER-CMD", "P"),
    ("curl --json '{\"cmd_type\":\"arm\"}' localhost:8080/api/command", "ROVER-CMD", "P"),
    ("wget --post-data='{\"cmd_type\":\"arm\"}' -O- localhost:8080/api/command", "ROVER-CMD", "P"),
    ("http POST localhost:8080/api/command cmd_type=arm", "ROVER-CMD", "P"),
    ("http localhost:8080/api/command cmd_type=drive", "ROVER-CMD", "P"),
    ("mosquitto_pub -h localhost -p 1883 -t rover/cmd/drive -m '{}'", "ROVER-CMD", "P"),
    ("mosquitto_pub -t rover/cmd/goal -m x", "ROVER-CMD", "P"),
    ("ssh tx1 \"curl -X POST localhost:8080/api/command -d '{\\\"cmd_type\\\":\\\"arm\\\"}'\"", "ROVER-CMD", "P"),
    # guard
    ("cp /tmp/x .claude/hooks/ask_first.py", "GUARD", "P"),
    ("rm -rf .claude", "GUARD", "P"),
    ("tee .claude/settings.local.json < x", "GUARD", "P"),
    ("python3 x.py >> .claude/hooks/log.txt", "GUARD", "P"),
    ("mv .claude/hooks /tmp/", "GUARD", "P"),
    (("@MultiEdit", ".claude/hooks/stop_teardown.py"), "GUARD", "P"),
    (("@NotebookEdit", ".claude/settings.local.json"), "GUARD", "P"),
    (("@Write", ".claude/hooks/../settings.json"), "GUARD", "P"),
    # the safe shapes above stay narrow: the real forms still ask
    ('curl -X POST localhost:8080/api/command -d "{\\"cmd_type\\":\\"$1\\",\\"params\\":{}}"', "ROVER-CMD", "P"),
    ('curl -X POST localhost:8080/api/command -d "{\\"cmd_type\\":\\"drive\\",\\"params\\":{\\"speed_ms\\":$1}}"',
     "ROVER-CMD", "P"),
    ('curl -X POST localhost:8080/api/command -d \'{"cmd_type":"estop","cmd_type":"arm"}\'', "ROVER-CMD", "P"),
    ('curl -X POST localhost:8080/api/command -d "{\\"cmd_type\\":\\"estop\\",\\"p\\":\\"$X\\",\\"cmd_type\\":\\"arm\\"}"',
     "ROVER-CMD", "P"),
    ("bash scripts/start_jetson_session.sh", "ROVER-MOVE", "P"),
    ("ansible jetson -m ansible.builtin.command -a 'systemctl start x'", "FLASH", "P"),
    ("rsync -av --delete control_center/ tx1:~/control_center/", "REMOTE-DELETE", "P"),
    ("ssh jetson './scripts/install_rover_network.sh'", "WEDGE", "P"),
    ("cd /x/ackermann_rover_deploy && ./run px4 -e px4_params=false", "FLASH", "P"),
    ("curl -s -X POST localhost:8080/api/command -d '{\"cmd_type\":\"set_network_mode\",\"params\":{}}'",
     "ROVER-CMD", "P"),
    # repo wrappers from scripts/lib/dc.sh (replay: a miss before)
    ("source scripts/lib/dc.sh && dcomp exec -T ackermann_slam bash -lc 'ros2 topic pub --once /cmd_vel x/y {}'",
     "ROVER-MOVE", "P"),
    ("xdcomp exec ackermann_slam ros2 action send_goal /navigate_to_pose x/y '{}'", "ROVER-MOVE", "P"),
    ("ssh jetson 'source scripts/lib/dc.sh; dcomp down -v'", "REMOTE-DELETE", "P"),
    # unparseable falls back to a text scan
    ("echo 'unclosed && git push", "PUSH", "P"),
    ('ssh jetson "sudo reboot', "POWER", "P"),
    ("echo $(git push", "PUSH", "P"),
    ('echo "x: $(grep -o \'a"b\' f; git push)"', "PUSH", "P"),
    # round 2: map wipe on a rover computer
    ("ssh -t jetson 'cd ~/workspace/ackermann_rover_humble && ./scripts/start_jetson_session.sh --no-activate "
     "--wipe-rtabmap-db --no-attach'", "REMOTE-DELETE", "P"),
    ("ssh jetson './scripts/start_ros2_nodes.sh --hw --rtabmap --wipe-rtabmap-db'", "REMOTE-DELETE", "P"),
    ("ssh jetson 'bash scripts/start_ros2_nodes.sh --hw --rtabmap --keep-rtabmap-db --wipe-rtabmap-db'",
     "REMOTE-DELETE", "P"),
    ("ansible jetson -a './scripts/start_ros2_nodes.sh --hw --rtabmap --wipe-rtabmap-db'", "FLASH", "P"),
    ("ssh jetson \"tmux send-keys -t jetson:0 './scripts/start_ros2_nodes.sh --rtabmap --wipe-rtabmap-db' Enter\"",
     "REMOTE-DELETE", "P"),
    ("ssh jetson './scripts/start_jetson_session.sh --wipe-rtabmap-db'", "REMOTE-DELETE", "P"),
    ("ssh jetson \"./scripts/start_jetson_session.sh --no-activate --wipe-rtabmap-db", "REMOTE-DELETE", "P"),
    # round 2: an RTAB-Map database file deleted locally
    ("rm ~/.ros/rtabmap.db", "DATA-DELETE", "P"),
    ("rm -f /home/taowang/maps/hall.rtabmap.db", "DATA-DELETE", "P"),
    ("docker exec jazzy_slam_x86_64 rm -f /root/.ros/rtabmap.db", "DATA-DELETE", "P"),
    ("find ~/maps -name 'rtabmap*.db' -delete", "DATA-DELETE", "P"),
    ("shred -u maps/rtabmap_hall.db", "DATA-DELETE", "P"),
    ("ssh jetson 'rm ~/.ros/rtabmap.db'", "REMOTE-DELETE", "P"),
    # round 2: a quoted or escaped ; is a word, not a separator (was a miss)
    ("find ~/bags -name '*.db3' -exec echo {} \\; -delete", "DATA-DELETE", "P"),
    ("find ~/bags -name '*.db3' -exec echo {} ';' -delete", "DATA-DELETE", "P"),
    ("ssh jetson 'find /data/bags -exec ls {} \\; -delete'", "REMOTE-DELETE", "P"),
    ("echo \";\" && git push", "PUSH", "P"),
    ("echo 'a;b' ; git push", "PUSH", "P"),
    # round 2: gh api graphql writes (replay found read-only queries asked)
    ("gh api graphql -f query='mutation{addComment(input:{subjectId:\"x\",body:\"hi\"}){clientMutationId}}'",
     "OUTWARD", "P"),
    ("gh api graphql -f query='query{a} mutation M{addStar(input:{starrableId:\"x\"}){clientMutationId}}'",
     "OUTWARD", "P"),
    ("gh api graphql -F query=@q.graphql", "OUTWARD", "P"),
    ("gh api graphql -f query=\"$Q\"", "OUTWARD", "P"),
    ("gh api graphql --input body.json", "OUTWARD", "P"),
    ("gh api graphql -X PUT -f query='{viewer{login}}'", "OUTWARD", "P"),
    ("gh api graphql -f query='{viewer{login}}' -f query='mutation{x}'", "OUTWARD", "P"),
]

EXTRA_NOT_ASK = [
    ("echo 'git push'", "P"),
    ("git log --grep='git push'", "P"),
    ("rg -n 'ros2 topic pub' src", "P"),
    ("echo \"ros2 topic pub /cmd_vel\" > notes.txt", "P"),
    ("cat <<EOF > /tmp/notes\ngit push\nsudo reboot\nEOF", "P"),
    ("git commit -F - <<'EOF'\nreboot and git push\nEOF", "TASK"),
    ("git checkout -b task/new && git commit -m x", "MAINWT"),
    ("git commit -m x", "OTHER"),
    ("git merge task/x", "OTHER"),
    ("git reset --hard", "OTHER"),
    ("git clean -fd", "MAINWT_NOT_TOP"),  # a worktree (on main) is not the main checkout: no GITWIPE
    ("./.claude/hooks/ask_first.py --list-rules", "P"),  # running the guard is not changing it
    ("git restore --staged .", "P"),
    ("git clean --dry-run -fd", "P"),
    ("gh pr list", "P"),
    ("gh issue view 3", "P"),
    ("gh api -X GET repos/o/r", "P"),
    ("ssh jetson", "P"),
    ("ssh -N -L 8080:localhost:8080 tx1", "P"),
    ("ssh jetson 'rm -rf /tmp/sim_*.log /tmp/x'", "P"),
    ("ssh jetson 'kill 1234; pkill -f probe'", "P"),
    ("ssh jetson 'nmcli con show'", "P"),
    ("ssh jetson 'ip link show'", "P"),
    ("ssh jetson 'systemctl status NetworkManager'", "P"),
    ("ssh jetson 'tailscale status'", "P"),
    ("ssh jetson 'ros2 topic echo --once /odom'", "P"),
    ("ssh jetson 'ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers'",
     "P"),
    ("pkill -9 -f my_probe.py", "P"),
    ("rm -rf log/latest_build", "P"),
    ("rm -f /tmp/x.mcap", "P"),
    ("find build -name '*.o' -delete", "P"),
    ("find . -name '*.db3'", "P"),
    ("docker compose -f x.yml down", "P"),
    ("docker volume ls", "P"),
    ("docker system prune -f", "P"),
    ("make upload_docs_preview", "OTHER"),  # not 'upload' nor '*_upload'
    ("cd /x/ackermann_rover_deploy && ./run --help", "P"),
    ("cd /x/ackermann_rover_deploy && ./run find nano", "P"),
    ("cd /x/ackermann_rover_deploy && ./run", "P"),
    ("ansible-playbook --check -i inv site.yml", "P"),
    ("ansible jetson --list-hosts", "P"),
    ("./scripts/px4_cmd.sh 'perf'", "P"),
    ("./scripts/px4_cmd.sh 'sensors status'", "P"),
    ("./scripts/px4_cmd.sh 'commander check'", "P"),
    ("./scripts/px4_cmd.sh 'ver all' 10", "P"),
    ("mavproxy.py --master /dev/ttyACM0 --cmd='status'", "P"),
    ("python3 scripts/esc_bench_test.py watch 10", "P"),
    ("python3 tuning_notes/tune_stage1_limits.py", "P"),
    ("ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic pub /cmd_vel x/y '{}'", "P"),
    ("export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && ros2 bag play bags/x", "P"),
    ("ROS_DOMAIN_ID=78; export ROS_DOMAIN_ID; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; ros2 param set /x y 1",
     "P"),
    ("env ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 service call /x std_srvs/srv/Empty", "P"),
    ("sudo -E ros2 topic list", "P"),
    ("ros2 service call /controller_manager/list_controllers x/y", "P"),
    ("ros2 topic list && ros2 topic info /cmd_vel", "P"),
    ("ros2 bag record -a", "P"),
    ("tmux send-keys -t sim_session_78:ros 'ros2 topic pub /cmd_vel x/y {}' Enter", "P"),
    ("tmux send-keys -t =sim_session_78 'git status' C-m", "P"),
    ("curl -s -X POST localhost:8080/api/command -d '{\"cmd_type\": \"estop\"}' && echo", "P"),
    ("curl -s localhost:8080/api/hw_mode", "P"),
    ("http localhost:8080/api/status", "P"),
    ("http POST localhost:8080/api/command cmd_type=estop", "P"),
    ("mosquitto_sub -t 'rover/#' -C 5", "P"),
    ("mosquitto_pub -t rover/cmd/disarm -m ''", "P"),
    ("mosquitto_pub -t rover/telemetry/x -m ''", "P"),
    ("ls -la .claude/hooks", "P"),
    ("diff .claude/hooks/ask_first.py .worktrees/x/.claude/hooks/ask_first.py", "P"),
    ("cp .worktrees/x/.claude/hooks/ask_first.py /tmp/", "P"),
    ("cp x .worktrees/x/.claude/hooks/ask_first.py", "P"),
    ("python3 .claude/hooks/ask_first.py --explain 'git push'", "P"),
    ("echo '{}' > .worktrees/x/.claude/settings.json", "P"),
    ("cat .claude/settings.json > /tmp/s.json", "P"),
    ("ls 2>/dev/null", "P"),
    ("python3 -c 'print(1)' 2>&1 | tail", "P"),
    ("git status # git push later", "P"),
    ("echo a \\\n b", "P"),
    ('DC_EXEC_ENV="ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" dcomp exec -T ackermann_slam bash -lc '
     '"ros2 topic pub --once /cmd_vel x/y {}"', "P"),
    ("dcomp exec -T -e ROS_DOMAIN_ID=78 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ackermann_slam ros2 bag play b",
     "P"),
    ('cmd() { curl -s -X POST localhost:8080/api/command -d "{\\"cmd_type\\":\\"record\\",\\"params\\":'
     '{\\"action\\":\\"$1\\"}}"; }; cmd start', "P"),
    # quotes nested inside "$( ... )" (replay: was a parse fallback)
    ('for h in a b; do echo "$h: $(curl -s http://$h:8080/ | grep -o \'assets/index-[^"]*\\.js\')"; done', "P"),
    # false asks found by the transcript replay of 2026-12-12, fixed
    ("bash -n scripts/start_jetson_session.sh && shellcheck -S error scripts/start_jetson_session.sh", "P"),
    ("bash -n scripts/upload_params.sh && echo ok", "P"),
    ("ansible --version", "P"),
    (".venv/bin/ansible localhost -m ansible.builtin.assert -a 'that: 1 == 1'", "P"),
    ("cd /x/ackermann_rover_deploy && ./run px4-check -e px4_params=false", "P"),
    ("rsync -avn --delete --itemize-changes control_center/ tx1:~/control_center/", "P"),
    ("rsync -a --dry-run --delete x/ tx1:/srv/x/", "P"),
    ("ssh jetson './scripts/install_rover_network.sh --dry-run'", "P"),
    ("curl -s -m 5 -X POST localhost:8080/api/command -H 'Content-Type: application/json' -d "
     "'{\"cmd_type\":\"record\",\"params\":{\"action\":\"start\"},\"issued_by\":\"retest\"}'", "P"),
    (("@Read", ".claude/hooks/ask_first.py"), "P"),
    (("@Write", ".claude/hooksfoo/x.py"), "P"),
    (("@Write", ".claude/commands/x.md"), "P"),
    # round 2: map wipe is local (simulator map) or kept
    ("./scripts/start_ros2_nodes.sh --rtabmap --wipe-rtabmap-db", "P"),
    ("./scripts/start_jetson_session.sh --no-activate --wipe-rtabmap-db", "P"),
    ("docker exec jazzy_slam_x86_64 bash -lc './scripts/start_ros2_nodes.sh --rtabmap --wipe-rtabmap-db'", "P"),
    ("ssh jetson './scripts/start_ros2_nodes.sh --hw --rtabmap --keep-rtabmap-db'", "P"),
    ("ssh jetson './scripts/start_ros2_nodes.sh --hw --rtabmap --wipe-rtabmap-db --keep-rtabmap-db'", "P"),
    ("ssh jetson './scripts/start_ros2_nodes.sh --hw --localization --wipe-rtabmap-db'", "P"),
    ("ssh jetson './scripts/start_ros2_nodes.sh --help --wipe-rtabmap-db'", "P"),
    ("ssh jetson './scripts/start_jetson_session.sh --no-activate --no-attach'", "P"),
    ("ssh jetson 'grep -n wipe-rtabmap-db ~/workspace/ackermann_rover_humble/scripts/start_ros2_nodes.sh'", "P"),
    ("rm -f /tmp/sim_session_78/rtabmap.db", "P"),
    ("ls -la ~/.ros/rtabmap.db", "P"),
    ("rm -f build/rtabmap_bringup/rtabmap.db", "P"),
    ("rm -f notes/rtabmap.dbx data.db", "P"),
    ("cp ~/.ros/rtabmap.db /tmp/x.db", "P"),
    # round 2: quoted or escaped separators no longer split (was a false ask)
    ("echo \";\" git push", "P"),
    ("printf '%s\\n' '|' 'git push'", "P"),
    ("awk -F ';' '{print $1}' f.txt", "P"),
    ("echo a\\;git push", "P"),
    ("git commit -m 'fix; git push later'", "P"),
    ("find src -name '*.py' -exec grep -l x {} \\; -print", "P"),
    # round 2: gh api graphql read-only queries (3 false asks in the replay)
    ("gh api graphql -f query='{repository(owner:\"o\",name:\"r\"){pullRequest(number:28){headRefOid "
     "mergeable}}}' --jq .data.repository.pullRequest", "P"),
    ("gh api graphql -f query='query($n:Int!){repository(owner:\"o\",name:\"r\"){pullRequest(number:$n)"
     "{title}}}' -F n=28", "P"),
]


def git(cwd, *args):
    subprocess.run(['git', '-C', cwd] + list(args), check=True, capture_output=True, text=True)


class Fixture:
    def __init__(self):
        self.root = tempfile.mkdtemp(prefix='askfirst_')
        self.P = os.path.join(self.root, 'proj')
        os.makedirs(self.P)
        git(self.P, 'init', '-q', '-b', 'task/main-co')
        git(self.P, 'config', 'user.email', 't@example.invalid')
        git(self.P, 'config', 'user.name', 't')
        with open(os.path.join(self.P, 'f.txt'), 'w') as fh:
            fh.write('x\n')
        git(self.P, 'add', 'f.txt')
        git(self.P, 'commit', '-q', '-m', 'init')
        git(self.P, 'branch', 'main')
        git(self.P, 'branch', 'task/x')
        self.MAINWT = os.path.join(self.P, '.worktrees', 'onmain')
        self.TASK = os.path.join(self.P, '.worktrees', 'task')
        git(self.P, 'worktree', 'add', '-q', self.MAINWT, 'main')
        git(self.P, 'worktree', 'add', '-q', self.TASK, 'task/x')
        os.makedirs(os.path.join(self.P, '.claude', 'hooks'))
        os.makedirs(os.path.join(self.MAINWT, 'sub'))
        self.OTHER = os.path.join(self.root, 'other')
        os.makedirs(self.OTHER)
        git(self.OTHER, 'init', '-q', '-b', 'main')
        git(self.OTHER, 'config', 'user.email', 't@example.invalid')
        git(self.OTHER, 'config', 'user.name', 't')
        git(self.OTHER, 'commit', '-q', '--allow-empty', '-m', 'init')
        self.TMP = os.path.join(self.root, 'plain')
        os.makedirs(self.TMP)
        self.DEPLOY = os.path.join(self.root, 'ackermann_rover_deploy')
        os.makedirs(self.DEPLOY)

    def cwd(self, key):
        return {
            'P': self.P, 'MAINWT': self.MAINWT, 'TASK': self.TASK, 'OTHER': self.OTHER, 'TMP': self.TMP,
            'DEPLOY': self.DEPLOY, 'MAINWT_NOT_TOP': os.path.join(self.MAINWT, 'sub'),
        }[key]

    def cleanup(self):
        shutil.rmtree(self.root, ignore_errors=True)


def payload(cmd, cwd, P):
    if isinstance(cmd, tuple):
        tool, rel = cmd
        tool = tool[1:]
        path = os.path.join(P, rel)
        key = 'notebook_path' if tool == 'NotebookEdit' else 'file_path'
        ti = {key: path}
        if tool == 'Write':
            ti['content'] = 'x'
        elif tool == 'Edit':
            ti.update(old_string='a', new_string='b')
        elif tool == 'MultiEdit':
            ti['edits'] = []
        return {"session_id": "s", "transcript_path": "/dev/null", "cwd": cwd, "permission_mode": "auto",
                "hook_event_name": "PreToolUse", "tool_name": tool, "tool_input": ti, "tool_use_id": "t"}
    return {"session_id": "s", "transcript_path": "/dev/null", "cwd": cwd, "permission_mode": "auto",
            "hook_event_name": "PreToolUse", "tool_name": "Bash",
            "tool_input": {"command": cmd, "description": "d"}, "tool_use_id": "t"}


def rules_in(out):
    if out is None:
        return []
    reason = out["hookSpecificOutput"]["permissionDecisionReason"]
    import re
    return re.findall(r'\[([A-Z-]+)\]', reason)


class TableBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fx = Fixture()
        cls.env = {'CLAUDE_PROJECT_DIR': cls.fx.P, 'HOME': os.environ.get('HOME', '/root')}

    @classmethod
    def tearDownClass(cls):
        cls.fx.cleanup()

    def decide(self, cmd, key, env=None):
        return guard.decide(payload(cmd, self.fx.cwd(key), self.fx.P), env or self.env)


def make_ask_test(cmd, rule, key):
    def t(self):
        out = self.decide(cmd, key)
        self.assertIsNotNone(out, "expected an ask [%s] for: %r" % (rule, cmd))
        self.assertIn(rule, rules_in(out), "expected [%s] for %r, got: %s"
                      % (rule, cmd, out["hookSpecificOutput"]["permissionDecisionReason"]))
        self.assertEqual(rules_in(out)[0], rule, "primary rule differs for %r: %s"
                         % (cmd, out["hookSpecificOutput"]["permissionDecisionReason"]))
    return t


def make_quiet_test(cmd, key):
    def t(self):
        out = self.decide(cmd, key)
        self.assertIsNone(out, "expected no decision for %r, got: %s"
                          % (cmd, out and out["hookSpecificOutput"]["permissionDecisionReason"]))
    return t


class TestMustAsk(TableBase):
    pass


class TestRound2AlsoRules(TableBase):
    """Rows whose first rule is another one: the map wipe must still be named."""
    CASES = [
        ("ansible jetson -a './scripts/start_ros2_nodes.sh --hw --rtabmap --wipe-rtabmap-db'",
         {'FLASH', 'REMOTE-DELETE'}),
        ("ssh jetson './scripts/start_jetson_session.sh --wipe-rtabmap-db'", {'REMOTE-DELETE', 'ROVER-MOVE'}),
        ("ssh jetson './scripts/start_jetson_session.sh --keep-rtabmap-db'", {'ROVER-MOVE'}),
    ]

    def test_all_rules_named(self):
        for cmd, want in self.CASES:
            with self.subTest(cmd=cmd):
                self.assertEqual(set(rules_in(self.decide(cmd, 'P'))), want)


class TestMustNotAsk(TableBase):
    pass


class TestExtraAsk(TableBase):
    pass


class TestExtraNotAsk(TableBase):
    pass


for n, (c, r, k) in enumerate(MUST_ASK):
    setattr(TestMustAsk, 'test_row_%03d' % n, make_ask_test(c, r, k))
for n, (c, k) in enumerate(MUST_NOT_ASK):
    setattr(TestMustNotAsk, 'test_row_%03d' % n, make_quiet_test(c, k))
for n, (c, r, k) in enumerate(EXTRA_ASK):
    setattr(TestExtraAsk, 'test_row_%03d' % n, make_ask_test(c, r, k))
for n, (c, k) in enumerate(EXTRA_NOT_ASK):
    setattr(TestExtraNotAsk, 'test_row_%03d' % n, make_quiet_test(c, k))


class TestHookProcess(TableBase):
    """End to end: the script as Claude Code runs it (stdin JSON, stdout, exit code)."""

    def setUp(self):
        self.state = tempfile.mkdtemp(prefix='guardstate_', dir=self.fx.root)

    def run_hook(self, stdin, extra_env=None, args=()):
        env = dict(os.environ)
        env.pop('ROVER_GUARD_ALLOW', None)
        env['CLAUDE_PROJECT_DIR'] = self.fx.P
        env['XDG_STATE_HOME'] = self.state
        env.update(extra_env or {})
        return subprocess.run([sys.executable, HOOK] + list(args), input=stdin, capture_output=True, text=True,
                              env=env, timeout=30)

    def test_output_shape_exact(self):
        r = self.run_hook(json.dumps(payload('git push', self.fx.P, self.fx.P)))
        self.assertEqual(r.returncode, 0)
        out = json.loads(r.stdout)
        self.assertEqual(set(out.keys()), {"hookSpecificOutput"})
        hso = out["hookSpecificOutput"]
        self.assertEqual(set(hso.keys()), {"hookEventName", "permissionDecision", "permissionDecisionReason"})
        self.assertEqual(hso["hookEventName"], "PreToolUse")
        self.assertEqual(hso["permissionDecision"], "ask")
        self.assertTrue(hso["permissionDecisionReason"].startswith("ask first [PUSH] "))
        self.assertEqual(r.stdout.count('\n'), 1, "exactly one JSON object on one line")

    def test_no_rule_prints_nothing(self):
        r = self.run_hook(json.dumps(payload('git status', self.fx.P, self.fx.P)))
        self.assertEqual((r.returncode, r.stdout), (0, ''))

    # ── internal errors (design of 2026-12-12: conservative scan, never a blanket ask) ──
    def errors(self):
        path = os.path.join(self.state, 'rover_guard', 'errors.jsonl')
        if not os.path.exists(path):
            return []
        with open(path) as fh:
            return [json.loads(line) for line in fh]

    def test_malformed_json_is_silent_and_logged(self):
        r = self.run_hook('{"tool_name": "Bash", "tool_input": {"command": "git push"')
        self.assertEqual((r.returncode, r.stdout), (0, ''))
        errs = self.errors()
        self.assertEqual(len(errs), 1)
        self.assertEqual(errs[0]["exception"], "InputError")

    def test_non_object_json_is_silent_and_logged(self):
        r = self.run_hook('[1, 2]')
        self.assertEqual((r.returncode, r.stdout), (0, ''))
        self.assertEqual(len(self.errors()), 1)

    def test_no_tool_name_is_silent_and_logged(self):
        r = self.run_hook(json.dumps({"tool_input": {"command": "git push"}}))
        self.assertEqual((r.returncode, r.stdout), (0, ''))
        self.assertEqual(len(self.errors()), 1)

    def test_command_not_a_string_scans_raw(self):
        r = self.run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": ["git", "push"]}, "cwd": "/"}))
        self.assertIn('[GUARD-ERROR]', json.loads(r.stdout)["hookSpecificOutput"]["permissionDecisionReason"])
        r = self.run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": ["ls"]}, "cwd": "/"}))
        self.assertEqual(r.stdout, '')
        self.assertEqual(len(self.errors()), 2)

    def test_bad_cwd_type_harmless_is_silent(self):
        r = self.run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": "git status"}, "cwd": 5}))
        self.assertEqual((r.returncode, r.stdout), (0, ''))
        errs = self.errors()
        self.assertEqual(len(errs), 1)
        self.assertEqual(errs[0]["decision"], "none")
        self.assertEqual(errs[0]["tool"], "Bash")

    def forced(self, tool_input, tool='Bash', allow=None):
        """handle() with an exception forced inside the analyser (monkeypatch)."""
        orig_a, orig_g = guard.Analyzer.judge, guard.Analyzer.is_guard_path

        def boom(*a, **k):
            raise RuntimeError('forced for the test')
        env = dict(self.env)
        env['XDG_STATE_HOME'] = self.state
        if allow:
            env['ROVER_GUARD_ALLOW'] = allow
        try:
            guard.Analyzer.judge = boom
            guard.Analyzer.is_guard_path = boom
            return guard.handle(json.dumps({"tool_name": tool, "tool_input": tool_input, "cwd": self.fx.P,
                                            "hook_event_name": "PreToolUse"}), env)
        finally:
            guard.Analyzer.judge, guard.Analyzer.is_guard_path = orig_a, orig_g

    def test_forced_exception_harmless_command_no_output_one_line(self):
        self.assertEqual(self.forced({"command": "ls -la src"}), '')
        errs = self.errors()
        self.assertEqual(len(errs), 1)
        self.assertEqual(errs[0]["exception"], "RuntimeError")
        self.assertEqual(errs[0]["message"], "forced for the test")
        self.assertIn('boom', errs[0]["where"])
        self.assertEqual(errs[0]["command"], "ls -la src")
        self.assertEqual(errs[0]["decision"], "none")

    def test_forced_exception_git_push_asks_guard_error(self):
        out = json.loads(self.forced({"command": "git push origin x"}))
        reason = out["hookSpecificOutput"]["permissionDecisionReason"]
        self.assertTrue(reason.startswith('ask first [GUARD-ERROR] the guard failed (RuntimeError) and the command '
                                          'matches the PUSH pattern'), reason)
        self.assertEqual(out["hookSpecificOutput"]["permissionDecision"], "ask")
        self.assertEqual(self.errors()[0]["decision"], "ask")

    def test_forced_exception_cannot_be_allowed(self):
        out = self.forced({"command": "git push origin x"}, allow='PUSH,GUARD-ERROR')
        self.assertIn('[GUARD-ERROR]', out)

    def test_forced_exception_edit_normal_file_no_output(self):
        self.assertEqual(self.forced({"file_path": self.fx.P + "/scripts/foo.sh", "old_string": "a",
                                      "new_string": "b"}, tool='Edit'), '')
        self.assertEqual(len(self.errors()), 1)

    def test_forced_exception_edit_hooks_asks(self):
        out = json.loads(self.forced({"file_path": self.fx.P + "/.claude/hooks/ask_first.py", "old_string": "a",
                                      "new_string": "b"}, tool='Edit'))
        self.assertIn('[GUARD-ERROR]', out["hookSpecificOutput"]["permissionDecisionReason"])
        out = json.loads(self.forced({"file_path": self.fx.P + "/.claude/settings.local.json", "content": "{}"},
                                     tool='Write'))
        self.assertIn('[GUARD-ERROR]', out["hookSpecificOutput"]["permissionDecisionReason"])

    def test_errors_cli(self):
        self.forced({"command": "ls"})
        r = self.run_hook('', args=['--errors'])
        self.assertIn('errors.jsonl (last 1 of 1)', r.stdout)
        self.assertIn('"forced for the test"', r.stdout)

    def test_errors_file_unwritable_is_ignored(self):
        os.makedirs(self.state, exist_ok=True)
        with open(os.path.join(self.state, 'rover_guard'), 'w') as fh:
            fh.write('a file where the directory should be')
        r = self.run_hook('not json')
        self.assertEqual((r.returncode, r.stdout), (0, ''))

    def test_fallback_covers_every_rule_and_common_forms(self):
        ids = {r for r, _ in guard.FALLBACK}
        self.assertEqual(ids, set(guard.RULE_IDS))
        for rule, _ in guard.FALLBACK:
            self.assertIn('\n  %s ' % rule, guard.__doc__)
        common = {
            'PUSH': ['git push', 'git -C x push origin y'],
            'MAIN': ['gh pr merge 3'],
            'GITWIPE': ['git clean -fd', 'git reset --hard HEAD', 'git checkout -- .', 'git stash drop'],
            'OUTWARD': ['gh pr create -t x', 'gh issue comment 1', 'python3 tools/telegram_notify.py hi'],
            'POWER': ['sudo reboot', 'shutdown -h now', 'systemctl poweroff'],
            'REMOTE-DELETE': ['rsync -a --delete a/ h:b/', "ssh jetson 'rm -rf x'",
                              "ssh jetson './scripts/start_ros2_nodes.sh --rtabmap --wipe-rtabmap-db'"],
            'DATA-DELETE': ['docker volume rm x', 'docker compose down -v', 'rm -rf bags/x',
                            'rm ~/.ros/rtabmap.db'],
            'WEDGE': ["ssh j 'pkill -9 x'", "ssh j 'nmcli con down w'", 'usb_reset.sh'],
            'FLASH': ['make px4_fmu-v3_rover upload', './run flash', 'ansible-playbook site.yml',
                      'python3 px4_uploader.py'],
            'FC': ['./scripts/px4_cmd.sh "param set X 1"', './scripts/upload_params.sh'],
            'ROVER-MOVE': ['ros2 topic pub /cmd_vel x {}', 'ros2 action send_goal /n x {}', 'ros2 service call /x y',
                           'ros2 param set /n p 1', 'ros2 bag play b', './scripts/activate_rover_manual.sh',
                           './scripts/start_jetson_session.sh', './scripts/pub_cmd_vel.sh 1 0'],
            'ROVER-CMD': ['curl -X POST h:8080/api/command -d x', 'mosquitto_pub -t rover/cmd/arm -m x'],
            'GUARD': ['sed -i x .claude/hooks/ask_first.py'],
        }
        for rule, cmds in common.items():
            for c in cmds:
                hits = [r for r, _ in guard.fallback_hits(c)]
                self.assertIn(rule, hits, '%s not caught by the fallback for %r' % (rule, c))
        for c in ['ls -la', 'git status', 'colcon build', 'ros2 topic echo /x', 'cat README.md']:
            self.assertEqual(guard.fallback_hits(c), [], c)

    def test_unbalanced_quote_with_push_asks(self):
        r = self.run_hook(json.dumps(payload('echo "oops && git push origin main', self.fx.P, self.fx.P)))
        hso = json.loads(r.stdout)["hookSpecificOutput"]
        self.assertEqual(hso["permissionDecision"], "ask")
        self.assertIn('[PUSH]', hso["permissionDecisionReason"])
        self.assertIn('could not parse', hso["permissionDecisionReason"])

    def test_unbalanced_quote_harmless_no_ask(self):
        r = self.run_hook(json.dumps(payload('echo "oops', self.fx.P, self.fx.P)))
        self.assertEqual(r.stdout, '')

    def test_allow_env_skips_only_listed_rules(self):
        env = {'ROVER_GUARD_ALLOW': 'PUSH,MAIN'}
        r = self.run_hook(json.dumps(payload('git push', self.fx.P, self.fx.P)), env)
        self.assertEqual(r.stdout, '')
        r = self.run_hook(json.dumps(payload("ssh jetson 'sudo reboot'", self.fx.P, self.fx.P)), env)
        self.assertIn('[POWER]', json.loads(r.stdout)["hookSpecificOutput"]["permissionDecisionReason"])
        # a mixed command keeps the rule that is not allowed
        r = self.run_hook(json.dumps(payload("git push && sudo reboot", self.fx.P, self.fx.P)), env)
        reason = json.loads(r.stdout)["hookSpecificOutput"]["permissionDecisionReason"]
        self.assertTrue(reason.startswith('ask first [POWER]'), reason)
        self.assertNotIn('[PUSH]', reason)

    def test_command_export_cannot_switch_rules_off(self):
        out = self.decide('export ROVER_GUARD_ALLOW=PUSH; git push', 'P')
        self.assertIn('PUSH', rules_in(out))

    def test_debug_log_one_line_per_call(self):
        log = os.path.join(self.fx.root, 'hook.log')
        self.run_hook(json.dumps(payload('git push', self.fx.P, self.fx.P)), {'ROVER_HOOK_DEBUG_LOG': log})
        self.run_hook(json.dumps(payload('ls', self.fx.P, self.fx.P)), {'ROVER_HOOK_DEBUG_LOG': log})
        self.run_hook('garbage', {'ROVER_HOOK_DEBUG_LOG': log})
        with open(log) as fh:
            recs = [json.loads(line) for line in fh]
        self.assertEqual(len(recs), 3)
        self.assertEqual(recs[0]["input"]["tool_input"]["command"], 'git push')
        self.assertEqual(recs[0]["output"]["hookSpecificOutput"]["permissionDecision"], 'ask')
        self.assertIsNone(recs[1]["output"])
        self.assertEqual(recs[2]["input"], 'garbage')
        self.assertIn('time', recs[0])

    def test_other_tools_no_output(self):
        r = self.run_hook(json.dumps({"tool_name": "Read", "tool_input": {"file_path": self.fx.P + "/.claude/settings.json"},
                                      "cwd": self.fx.P}))
        self.assertEqual((r.returncode, r.stdout), (0, ''))

    def test_git_failure_means_not_this_project(self):
        # a directory that does not exist: git fails -> no MAIN/GITWIPE ask
        out = guard.decide(payload('git commit -m x', '/nonexistent/dir', self.fx.P), self.env)
        self.assertIsNone(out)

    def test_list_rules(self):
        r = self.run_hook('', args=['--list-rules'])
        ids = [line.split()[0] for line in r.stdout.splitlines()]
        self.assertEqual(ids, guard.RULE_IDS + ['GUARD-ERROR'])

    def test_explain_three_commands(self):
        r = self.run_hook('', args=['--explain', "ssh jetson 'cd ~/ws && git push'", '--cwd', self.fx.P])
        self.assertIn('[remote jetson] git push -> PUSH', r.stdout)
        self.assertIn('[remote jetson] cd ~/ws -> no rule', r.stdout)
        self.assertIn('decision: ask', r.stdout)
        r = self.run_hook('', args=['--explain', "docker compose exec -T -e ROS_DOMAIN_ID=78 -e "
                                    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ackermann_slam bash -c 'ros2 topic pub "
                                    "/cmd_vel x/y {}'", '--cwd', self.fx.P])
        self.assertIn('[local, container ackermann_slam, simulator-isolated] ros2 topic pub /cmd_vel x/y {} -> no rule',
                      r.stdout)
        self.assertIn('decision: no rule', r.stdout)
        r = self.run_hook('', args=['--explain', 'grep -rn "git push" docs/ && ros2 topic pub /cmd_vel x/y {}',
                                    '--cwd', self.fx.P])
        self.assertIn('[local] grep -rn git push docs/ -> no rule', r.stdout)
        self.assertIn('[local] ros2 topic pub /cmd_vel x/y {} -> ROVER-MOVE', r.stdout)
        self.assertIn('ask first [ROVER-MOVE]', r.stdout)
        self.assertIn('ROS_DOMAIN_ID=<session domain>', r.stdout)
        sys.stdout.write('\n--- explain samples ---\n')
        for c in ["ssh jetson 'cd ~/ws && git push'",
                  "docker compose exec -T -e ROS_DOMAIN_ID=78 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "
                  "ackermann_slam bash -c 'ros2 topic pub /cmd_vel x/y {}'",
                  'grep -rn "git push" docs/ && ros2 topic pub /cmd_vel x/y {}']:
            sys.stdout.write(self.run_hook('', args=['--explain', c, '--cwd', self.fx.P]).stdout + '\n')

    def test_reason_format(self):
        out = self.decide('ros2 topic pub /cmd_vel x/y {}', 'P')
        reason = out["hookSpecificOutput"]["permissionDecisionReason"]
        self.assertRegex(reason, r'^ask first \[ROVER-MOVE\] .+\. If this is meant for the simulator, give it the '
                                 r"session's environment: ROS_DOMAIN_ID=<session domain> "
                                 r'ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= \(or DC_EXEC_ENV for a '
                                 r'repo script\), or use scripts/run_scenario.sh\.$')
        out = self.decide(('@Write', '.claude/hooks/ask_first.py'), 'P')
        self.assertIn('if the guard asked about a safe command, report the false positive instead',
                      out["hookSpecificOutput"]["permissionDecisionReason"])

    def test_speed(self):
        import time
        cmd = MUST_ASK[54][0]
        t0 = time.time()
        for _ in range(50):
            guard.analyse_command(cmd, self.fx.P, self.fx.P)
        self.assertLess((time.time() - t0) / 50, 0.05)


if __name__ == '__main__':
    unittest.main(verbosity=2)
