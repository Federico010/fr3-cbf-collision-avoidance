#!/bin/bash

# Fetch the pinned upstream dependencies (franka_ros2, franka_description, libfranka)
mkdir -p /ros2_ws/src/external
vcs import /ros2_ws/src/external < /ros2_ws/src/deps.repos --recursive --skip-existing

exec "$@"