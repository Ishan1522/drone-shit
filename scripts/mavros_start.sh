#!/usr/bin/env bash
set -e

echo "==> Installing mavros packages..."
apt-get update -qq
apt-get install -y -qq ros-humble-mavros ros-humble-mavros-extras wget ros-humble-rmw-cyclonedds-cpp

echo "==> Installing GeographicLib datasets..."
wget -q \
  https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh
bash install_geographiclib_datasets.sh

source /opt/ros/humble/setup.bash

# CycloneDDS handles intra-host discovery without multicast.
# ALL processes must export this before any ros2 command.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "==> Starting mavros for drone_0..."
ros2 run mavros mavros_node --ros-args \
  -r __ns:=/drone_0 \
  -p fcu_url:="udp://:14540@px4_drone_0:14580" &

echo "==> Starting mavros for drone_1..."
ros2 run mavros mavros_node --ros-args \
  -r __ns:=/drone_1 \
  -p fcu_url:="udp://:14541@px4_drone_1:14581" &

echo "==> Waiting 20s for mavros to connect..."
sleep 20

echo "==> Launching swarm_square.py..."
python3 /scripts/run_all.py > /tmp/swarm.log 2>&1 &

echo "==> All processes running."
wait