"""
square_flight.py — Single drone flies a 5x5m square at 5m altitude, then auto-lands.

What's new vs takeoff.py:
  - Subscribes to /mavros/local_position/pose for actual position feedback
  - Holds at each corner for HOLD_TIME seconds before advancing
  - Issues AUTO.LAND when the square is complete (not just a setpoint at z=0)

State machine analogy — think of it like a vending machine:
  INIT → OFFBOARD_REQ → ARM_REQ → FLYING → LANDING
  Each state only transitions when the *previous* condition is confirmed,
  never on a time guess. That's why we check current_state.mode, not just
  "I sent the request, so it must have worked."

Waypoints are in the ENU (East-North-Up) local frame, meters from home.
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


# ── Mission config ─────────────────────────────────────────────────────────────

WAYPOINTS = [
    ( 5.0,  0.0,  5.0),   # WP0 — East
    ( 5.0,  5.0,  5.0),   # WP1 — Northeast
    ( 0.0,  5.0,  5.0),   # WP2 — North
    ( 0.0,  0.0,  5.0),   # WP3 — Back home (origin, 5m up)
]

HOLD_TIME           = 3.0   # seconds to hover at each corner before advancing
POSITION_THRESHOLD  = 0.4   # meters — distance that counts as "arrived"
CONTROL_HZ          = 20    # setpoint stream rate; PX4 needs ≥2Hz to stay in OFFBOARD

# ── Node ───────────────────────────────────────────────────────────────────────

class SquareFlight(Node):
    """
    Single-drone square mission node.

    The critical PX4 constraint this code respects:
      PX4 will only enter OFFBOARD mode if setpoints are already streaming.
      It will *exit* OFFBOARD if they stop for >500ms.
    So self.send_setpoint() runs on every tick regardless of mission step.
    """

    def __init__(self):
        super().__init__('square_flight')

        # State
        self.current_state = State()
        self.current_pose  = None      # set by /mavros/local_position/pose
        self.step          = 0         # mission step (0-4)
        self.step_time     = time.time()
        self.wp_index      = 0
        self.target        = WAYPOINTS[0]

        # Subscriptions
        self.state_sub = self.create_subscription(
            State, '/mavros/state', self._state_cb, 10)
        self.pose_sub  = self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self._pose_cb, 10)

        # Publishers
        self.pos_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)

        # Service clients
        self.arm_client  = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode,     '/mavros/set_mode')

        # Control loop
        self.timer = self.create_timer(1.0 / CONTROL_HZ, self._loop)
        self.get_logger().info(
            f'SquareFlight started — {len(WAYPOINTS)} waypoints, '
            f'hold {HOLD_TIME}s each, threshold {POSITION_THRESHOLD}m')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def _state_cb(self, msg: State):
        if not self.current_state.connected and msg.connected:
            self.get_logger().info('FCU connected')
        self.current_state = msg

    def _pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    # ── Helpers ────────────────────────────────────────────────────────────────

    def send_setpoint(self, x: float, y: float, z: float):
        msg = PoseStamped()
        msg.header.stamp   = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        self.pos_pub.publish(msg)

    def dist_to_target(self) -> float:
        """Euclidean distance from current position to self.target."""
        if self.current_pose is None:
            return float('inf')
        p = self.current_pose.pose.position
        return math.sqrt(
            (p.x - self.target[0]) ** 2 +
            (p.y - self.target[1]) ** 2 +
            (p.z - self.target[2]) ** 2
        )

    def request_mode(self, mode: str):
        req = SetMode.Request()
        req.custom_mode = mode
        self.mode_client.call_async(req)

    def request_arm(self, value: bool = True):
        req = CommandBool.Request()
        req.value = value
        self.arm_client.call_async(req)

    def _advance(self, next_step: int):
        self.step      = next_step
        self.step_time = time.time()

    # ── Control loop ───────────────────────────────────────────────────────────

    def _loop(self):
        elapsed = time.time() - self.step_time

        # Always stream — if this stops, PX4 exits OFFBOARD within 500ms
        self.send_setpoint(*self.target)

        match self.step:

            case 0:
                # Wait for FCU, then pre-stream setpoints for 3s.
                # Analogy: you have to ring the doorbell AND wait for someone
                # to look through the peephole before the door will open.
                # The "peephole check" is PX4 seeing a valid setpoint stream.
                if self.current_state.connected and elapsed > 3.0:
                    self.get_logger().info('Pre-stream done → requesting OFFBOARD')
                    self.request_mode('OFFBOARD')
                    self._advance(1)

            case 1:
                # Wait for OFFBOARD confirmation; retry every 3s if rejected
                if self.current_state.mode == 'OFFBOARD':
                    self.get_logger().info('OFFBOARD confirmed → arming')
                    self.request_arm(True)
                    self._advance(2)
                elif elapsed > 3.0:
                    self.get_logger().warn('OFFBOARD not confirmed, retrying...')
                    self.request_mode('OFFBOARD')
                    self.step_time = time.time()

            case 2:
                # Wait for arm confirmation
                if self.current_state.armed:
                    self.get_logger().info(f'Armed → WP0: {WAYPOINTS[0]}')
                    self.target = WAYPOINTS[0]
                    self._advance(3)

            case 3:
                # Fly the square: arrive → hold → advance → repeat → land
                dist = self.dist_to_target()
                if dist < POSITION_THRESHOLD:
                    remaining = HOLD_TIME - elapsed
                    if remaining > 0:
                        self.get_logger().info(
                            f'Hold WP{self.wp_index} | {remaining:.1f}s left',
                            throttle_duration_sec=0.5)
                    else:
                        self.wp_index += 1
                        if self.wp_index >= len(WAYPOINTS):
                            self.get_logger().info('Square complete → AUTO.LAND')
                            self.request_mode('AUTO.LAND')
                            self._advance(4)
                        else:
                            self.target = WAYPOINTS[self.wp_index]
                            self.get_logger().info(
                                f'Advancing → WP{self.wp_index}: {self.target}')
                            self.step_time = time.time()
                else:
                    self.get_logger().info(
                        f'→ WP{self.wp_index} | dist={dist:.2f}m',
                        throttle_duration_sec=1.0)

            case 4:
                # Wait for disarm (confirms touchdown)
                if not self.current_state.armed:
                    self.get_logger().info('Landed and disarmed — mission complete')
                    rclpy.shutdown()


def main():
    rclpy.init()
    rclpy.spin(SquareFlight())


if __name__ == '__main__':
    main()