#!/usr/bin/env bash
# Simülasyon kurulumu: Ubuntu 24.04 + ROS 2 Jazzy (ROS 2 zaten kurulu olmalı).
#   cd simulation && bash kurulum.sh
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "== 1/3 Gerekli paketler (sudo şifresi istenir)"
sudo apt update
sudo apt install -y \
  ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-msgs \
  ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-rviz2 \
  python3-numpy python3-scipy python3-protobuf
# Yalnızca phase* analiz betikleri için; demo bunlarsız da çalışır.
sudo apt install -y python3-gz-transport13 python3-gz-msgs10 \
  || echo "(gz Python bağları bulunamadı; dynamic_v2 demosu için gerekmiyor)"

echo "== 2/3 Demo betiklerinin beklediği dosyaları ev klasörüne kopyala"
# dynamic_v2/run.sh  -> \$HOME/slam_config.yaml
# dynamic_mission.py -> \$HOME/navigation_diagnostics/phase15j/mission.py
cp -n  "$HERE/slam_config.yaml" "$HOME/slam_config.yaml" || true
mkdir -p "$HOME/navigation_diagnostics"
cp -rn "$HERE/navigation_diagnostics/." "$HOME/navigation_diagnostics/"

echo "== 3/3 Çalıştırma izinleri"
chmod +x "$HERE/dynamic_v2/run.sh" "$HERE/start_final_demo.sh"

echo
echo "Hazır. Dinamik engel demosu:"
echo "  source /opt/ros/jazzy/setup.bash && $HERE/dynamic_v2/run.sh"
