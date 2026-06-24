#!/usr/bin/env bash
# launch_swarm.sh — Manual multi-drone launch helper
#
# Use this instead of docker-compose if you prefer running containers by hand
# (e.g., for easier log inspection or if PX4_INSTANCE doesn't work with your image).
#
# Run each block in a separate PowerShell / terminal window.
# ─────────────────────────────────────────────────────────────────────────────

set -e

echo "=== Zeke Swarm SITL Launch Helper ==="
echo ""
echo "This script prints the commands to run — copy each block into its own terminal."
echo ""

# ── Block 1: PX4 Drone 0 ─────────────────────────────────────────────────────
cat <<'BLOCK'
# ── Terminal 1: PX4 SITL — Drone 0 ───────────────────────────────────────────
docker run --rm -it \
  --name px4_drone_0 \
  -p 14550:14550/udp \
  -p 14540:14540/udp \
  -e PX4_INSTANCE=0 \
  px4io/px4-sitl:latest

# Wait for: INFO [commander] Ready for takeoff!
BLOCK

echo ""

# ── Block 2: PX4 Drone 1 ─────────────────────────────────────────────────────
cat <<'BLOCK'
# ── Terminal 2: PX4 SITL — Drone 1 ───────────────────────────────────────────
docker run --rm -it \
  --name px4_drone_1 \
  -p 14551:14551/udp \
  -p 14541:14541/udp \
  -e PX4_INSTANCE=1 \
  px4io/px4-sitl:latest

# Wait for: INFO [commander] Ready for takeoff!
BLOCK

echo ""

# ── Block 3: ROS 2 container + both mavros nodes ─────────────────────────────
cat <<'BLOCK'
# ── Terminal 3: ROS 2 container (shared by both mavros nodes) ─────────────────
docker run -it --rm \
  --name ros_swarm \
  --network host \
  -v $(pwd):/scripts \
  ros:humble bash

# Inside the container — one-time setup:
apt-get update && apt-get install -y ros-humble-mavros ros-humble-mavros-extras wget
wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh
bash install_geographiclib_datasets.sh
BLOCK

echo ""

# ── Block 4: mavros for drone_0 (inside Terminal 3 or exec'd) ────────────────
cat <<'BLOCK'
# ── Terminal 4 (exec into ros_swarm): mavros for drone_0 ─────────────────────
docker exec -it ros_swarm bash
source /opt/ros/humble/setup.bash

ros2 run mavros mavros_node --ros-args \
  -r __ns:=/drone_0 \
  -p fcu_url:=udp://:14540@127.0.0.1:14557

# You should see: [mavros]: MAVROS UAS via /uas1 started.
# Topics appear as /drone_0/mavros/state, /drone_0/mavros/local_position/pose, etc.
BLOCK

echo ""

# ── Block 5: mavros for drone_1 ──────────────────────────────────────────────
cat <<'BLOCK'
# ── Terminal 5 (exec into ros_swarm): mavros for drone_1 ─────────────────────
docker exec -it ros_swarm bash
source /opt/ros/humble/setup.bash

ros2 run mavros mavros_node --ros-args \
  -r __ns:=/drone_1 \
  -p fcu_url:=udp://:14541@127.0.0.1:14558
BLOCK

echo ""

# ── Block 6: Run swarm script ─────────────────────────────────────────────────
cat <<'BLOCK'
# ── Terminal 6 (exec into ros_swarm): run the swarm ──────────────────────────
docker exec -it ros_swarm bash
source /opt/ros/humble/setup.bash

python3 /scripts/swarm_square.py
BLOCK

echo ""

# ── Block 7: Ground agent (optional, needs linorobot2 or odom publisher) ──────
cat <<'BLOCK'
# ── Terminal 7 (optional): ground agent ───────────────────────────────────────
# Only useful if you have linorobot2 or a robot publishing /odom.
# To test with a fake odom:
#   ros2 topic pub /odom nav_msgs/msg/Odometry \
#     "{pose: {pose: {position: {x: 2.0, y: 2.0}, orientation: {w: 1.0}}}}"

docker exec -it ros_swarm bash
source /opt/ros/humble/setup.bash
python3 /scripts/ground_agent.py
BLOCK

echo ""

# ── Verification commands ────────────────────────────────────────────────────
cat <<'BLOCK'
# ── Verification (run anytime from inside ros_swarm) ─────────────────────────

# Check namespaced topics are live:
ros2 topic list | grep mavros

# Should show both namespaces:
#   /drone_0/mavros/state
#   /drone_0/mavros/local_position/pose
#   /drone_1/mavros/state
#   /drone_1/mavros/local_position/pose
#   ...

# Watch drone_0's state live:
ros2 topic echo /drone_0/mavros/state

# Watch drone_1's position:
ros2 topic echo /drone_1/mavros/local_position/pose

# Watch ground agent output:
ros2 topic echo /cmd_vel
BLOCK

echo ""
echo "=== All commands printed. Start from Terminal 1 and work down. ==="