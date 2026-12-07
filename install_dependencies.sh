#!/usr/bin/env bash
# Installs everything needed to build and run this workspace on Ubuntu 22.04 + ROS 2 Humble
# (the Docker image built from ./Dockerfile does the same).
#   ./install_dependencies.sh     run from the repository root, which becomes ros2_ws/src
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f /opt/ros/humble/setup.bash ] || { echo "Install ROS 2 Humble first: https://docs.ros.org/en/humble/Installation.html" >&2; exit 1; }
source /opt/ros/humble/setup.bash

echo "==> apt packages"
sudo apt-get update
grep -vE '^\s*(#|$)' "$HERE/apt-packages.txt" | xargs sudo apt-get install -y --no-install-recommends python3-vcstool python3-rosdep

echo "==> Pinocchio (robotpkg)"
sudo apt-get install -y lsb-release gnupg2
curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc | sudo gpg --dearmor --yes -o /usr/share/keyrings/robotpkg.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/robotpkg.gpg] http://robotpkg.openrobots.org/packages/debian/pub $(lsb_release -cs) robotpkg" \
  | sudo tee /etc/apt/sources.list.d/robotpkg.list > /dev/null
sudo apt-get update && sudo apt-get install -y robotpkg-py310-pinocchio
echo 'Add to ~/.bashrc:  export PYTHONPATH=/opt/openrobots/lib/python3.10/site-packages:$PYTHONPATH LD_LIBRARY_PATH=/opt/openrobots/lib:$LD_LIBRARY_PATH'

echo "==> Python packages"
python3 -m pip install --user -r "$HERE/requirements.txt"

echo "==> upstream franka_ros2, franka_description, libfranka (pinned in deps.repos)"
mkdir -p "$HERE/external"
vcs import "$HERE/external" < "$HERE/deps.repos" --recursive --skip-existing

echo "==> rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths "$HERE" --ignore-src -y --skip-keys "ament_python libfranka"

echo "Done. From the workspace root (the parent of this folder):"
echo "  colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash"
