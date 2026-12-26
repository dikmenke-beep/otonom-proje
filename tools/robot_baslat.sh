#!/usr/bin/env bash
# Gerçek robotu tek komutla otonom moda alır (Pi'de çalışır, tmux kullanır).
#   ~/robot_baslat.sh          bringup + slam + nav + relay
#   ~/robot_baslat.sh kayit    ayrıca ros2 bag kaydı
# Oturumlara bakmak için: tmux attach -t nav   (çıkış: Ctrl+B, sonra D)
S='source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash'
eval "$S"

tmux kill-server 2>/dev/null; sleep 1

tmux new-session -d -s bringup "bash -lc '$S && ros2 launch robot_bringup bringup.launch.py; exec bash'"
echo "bringup başladı, 12 s bekleniyor..."; sleep 12
tmux new-session -d -s slam "bash -lc '$S && ros2 launch robot_bringup slam.launch.py; exec bash'"
echo "slam başladı, 8 s bekleniyor..."; sleep 8
tmux new-session -d -s nav "bash -lc '$S && ros2 launch robot_bringup nav.launch.py; exec bash'"

echo "Nav2 ve collision_monitor bekleniyor..."
until ros2 lifecycle get /collision_monitor 2>/dev/null | grep -q '^active'; do sleep 2; done
ros2 lifecycle set /collision_monitor deactivate
tmux new-session -d -s relay "bash -lc '$S && python3 ~/relay.py; exec bash'"

ros2 param set /controller_server goal_checker.xy_goal_tolerance 0.25

if [ "$1" = "kayit" ]; then
  mkdir -p ~/bags
  B=~/bags/kayit_$(date +%m%d_%H%M)
  tmux new-session -d -s kayit "bash -lc '$S && ros2 bag record -o $B /odom /scan_filtered /plan /cmd_vel /cmd_vel_nav /tf /tf_static /map /robot_velocity /goal_pose; exec bash'"
  echo "kayıt: $B"
fi

tmux ls
ros2 run robot_bringup nav_goal --where
echo HAZIR
