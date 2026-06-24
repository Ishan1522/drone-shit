"""
ground_agent.py — Ground coordination layer. The direct prototype of the Zeke transfer.

This node bridges aerial coordination to a ground robot (linorobot2 in sim, Zeke on hardware).
It subscribes to the swarm lead's position and drives a differential-drive robot toward it.

Analogy — this is a lighthouse-and-boat controller:
  The aerial drone (drone_0) is a lighthouse beacon.
  The ground robot is a boat.
  The boat always turns to face the lighthouse and throttles proportionally to its distance.
  When close enough, it stops.

Interface:
  Subscribes:  /drone_0/mavros/local_position/pose   (aerial lead, 3D ENU)
  Subscribes:  /odom                                 (ground robot pose, from linorobot2)
  Publishes:   /cmd_vel                              (Twist — linear.x and angular.z)

On hardware Zeke transfer:
  - Subscribe topic stays the same (aerial stack is unchanged)
  - /odom comes from Zeke's leg odometry or a SLAM stack
  - /cmd_vel drives Zeke's gait controller instead of a diff-drive wheel motor

Controller design — proportional P controller:
  1. Project aerial XY → ground plane (ignore Z)
  2. Compute bearing error: angle to target minus robot's current heading
  3. angular.z = Ka * bearing_error          (turn toward target)
  4. linear.x  = Kv * distance * alignment   (drive forward, scaled by alignment)
                                              (alignment = 1 when facing target,
                                               0 when 90° off, slows when turning sharp)

Why not PID?
  In sim and early hardware tests, a simple P controller with velocity limits and
  the alignment factor is stable enough. Add I/D terms if you see steady-state
  offset or oscillation when navigating in wind or on uneven terrain.

Simulation note:
  If you don't have a linorobot2 container running, the ground agent will wait
  silently on /odom with no errors — it just won't publish cmd_vel until both
  topics are live. You can test the bearing math by publishing a fake odom:

    ros2 topic pub /odom nav_msgs/msg/Odometry \
      "{pose: {pose: {position: {x: 2.0, y: 2.0}, orientation: {w: 1.0}}}}"
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry


# ── Controller tuning ──────────────────────────────────────────────────────────

Kv = 0.5    # linear velocity gain  (m/s per meter of distance)
Ka = 1.2    # angular velocity gain (rad/s per radian of bearing error)

MAX_LINEAR  = 0.8   # m/s  — robot's top forward speed
MAX_ANGULAR = 1.0   # rad/s — robot's top turning speed

FOLLOW_DIST = 0.5   # meters — stop when this close to aerial XY projection

# How far above the ground the aerial drone can be before we treat its
# XY projection as a valid ground target. Prevents chasing a drone that's
# climbing straight up (which would put the target at 0,0 indefinitely).
MIN_AERIAL_Z = 1.0  # meters


# ── Node ───────────────────────────────────────────────────────────────────────

class GroundAgent(Node):
    """
    Proportional ground follower for an aerial swarm lead.

    State is minimal — just the latest aerial pose and ground odometry.
    The control law runs at 10Hz in _loop().
    """

    def __init__(self):
        super().__init__('ground_agent')

        self.aerial_pos  = None   # (x, y, z) from /drone_0/mavros/local_position/pose
        self.ground_pose = None   # (x, y, yaw) from /odom

        # Subscribe to aerial lead (drone_0's actual position, not its setpoint)
        self.aerial_sub = self.create_subscription(
            PoseStamped,
            '/drone_0/mavros/local_position/pose',
            self._aerial_cb, 10)

        # Subscribe to ground robot odometry (linorobot2 / Zeke)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self._odom_cb, 10)

        # Publish velocity commands to the ground robot
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.1, self._loop)   # 10Hz

        self.get_logger().info(
            f'GroundAgent started\n'
            f'  Following:   /drone_0/mavros/local_position/pose\n'
            f'  Commands to: /cmd_vel\n'
            f'  Kv={Kv}  Ka={Ka}  stop_dist={FOLLOW_DIST}m')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def _aerial_cb(self, msg: PoseStamped):
        p = msg.pose.position
        self.aerial_pos = (p.x, p.y, p.z)

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # Yaw from quaternion (rotation about Z axis)
        # Derivation: yaw = atan2(2*(w*z + x*y), 1 - 2*(y² + z²))
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        self.ground_pose = (p.x, p.y, yaw)

    # ── Control loop ───────────────────────────────────────────────────────────

    def _loop(self):
        cmd = Twist()   # default: zero velocity (safe stop)

        # Guard: need both feeds live before doing anything
        if self.aerial_pos is None:
            self.get_logger().info(
                'Waiting for /drone_0/mavros/local_position/pose...',
                throttle_duration_sec=5.0)
            self.cmd_pub.publish(cmd)
            return

        if self.ground_pose is None:
            self.get_logger().info(
                'Waiting for /odom...', throttle_duration_sec=5.0)
            self.cmd_pub.publish(cmd)
            return

        ax, ay, az = self.aerial_pos
        gx, gy, gyaw = self.ground_pose

        # Don't chase a drone that's on the ground or at origin (not yet flying)
        if az < MIN_AERIAL_Z:
            self.get_logger().info(
                f'Aerial lead at z={az:.1f}m — waiting for it to climb',
                throttle_duration_sec=2.0)
            self.cmd_pub.publish(cmd)
            return

        # ── Geometry ────────────────────────────────────────────────────────────

        dx = ax - gx
        dy = ay - gy
        distance = math.sqrt(dx * dx + dy * dy)

        if distance < FOLLOW_DIST:
            self.get_logger().info(
                f'At target (dist={distance:.2f}m < {FOLLOW_DIST}m) — stopped',
                throttle_duration_sec=2.0)
            self.cmd_pub.publish(cmd)
            return

        # Bearing from ground robot to aerial XY projection
        target_heading = math.atan2(dy, dx)

        # Bearing error in [-π, π]
        # The double atan2 trick normalizes any angle to [-π, π]:
        #   atan2(sin(e), cos(e)) wraps correctly where simple subtraction doesn't
        bearing_error = math.atan2(
            math.sin(target_heading - gyaw),
            math.cos(target_heading - gyaw)
        )

        # ── Proportional controller ────────────────────────────────────────────

        raw_linear  = Kv * distance
        raw_angular = Ka * bearing_error

        # Alignment factor: cosine of bearing error
        # → 1.0 when perfectly aligned (drive full speed)
        # → 0.0 when 90° off (don't drive forward while spinning)
        # → negative when facing away (also stops forward motion)
        alignment = max(0.0, math.cos(bearing_error))

        linear  = min(raw_linear * alignment, MAX_LINEAR)
        angular = max(-MAX_ANGULAR, min(raw_angular, MAX_ANGULAR))

        cmd.linear.x  = linear
        cmd.angular.z = angular
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f'aerial=({ax:.1f},{ay:.1f}) ground=({gx:.1f},{gy:.1f}) '
            f'dist={distance:.2f}m bear_err={math.degrees(bearing_error):.1f}° '
            f'→ v={linear:.2f}m/s ω={angular:.2f}rad/s',
            throttle_duration_sec=0.5)


def main():
    rclpy.init()
    rclpy.spin(GroundAgent())


if __name__ == '__main__':
    main()