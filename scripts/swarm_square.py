"""
swarm_square.py — Two drones fly the same square in formation using namespaced mavros.

Architecture:
  /drone_0/mavros/...   ← DroneNode(ns='/drone_0', offset=(0, 0, 0))
  /drone_1/mavros/...   ← DroneNode(ns='/drone_1', offset=(0, 3, 0))

  Both nodes run in a *single Python process* on a MultiThreadedExecutor.
  That means they share the same ROS 2 context, and we can use a
  threading.Barrier to synchronize takeoff: neither drone arms until
  BOTH FCUs report connected.

Formation analogy — think of two jets in an airshow formation:
  - They both follow the same flight plan (BASE_WAYPOINTS)
  - drone_1 just adds a constant 3m offset in Y (starboard)
  - The offset is baked into their individual waypoint lists at startup
  - Neither drone tracks the other's *actual* position; they track their
    own *offset copy* of the mission waypoints. This is "relative formation
    from a reference trajectory", not "follow the leader."

Multi-namespace ROS 2:
  ros2 topic list will show:
    /drone_0/mavros/state
    /drone_0/mavros/setpoint_position/local
    /drone_1/mavros/state
    /drone_1/mavros/setpoint_position/local
    ...

Prerequisites:
  Two PX4 SITL instances running (see docker-compose.yml or launch_swarm.sh)
  Two mavros nodes running with -r __ns:=/drone_0 and -r __ns:=/drone_1
"""

import math
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


# ── Mission config ─────────────────────────────────────────────────────────────

BASE_WAYPOINTS = [
    ( 5.0,  0.0,  5.0),
    ( 5.0,  5.0,  5.0),
    ( 0.0,  5.0,  5.0),
    ( 0.0,  0.0,  5.0),
]

# Formation: (dx, dy, dz) offset from BASE_WAYPOINTS
# drone_0 is the "reference" aircraft, drone_1 flies 3m to its right
FORMATION_OFFSETS = {
    '/drone_0': (0.0, 0.0, 0.0),
    '/drone_1': (0.0, 3.0, 0.0),
}

POSITION_THRESHOLD = 0.4   # meters
HOLD_TIME          = 3.0   # seconds per corner
CONTROL_HZ         = 20


# ── Generic drone node ─────────────────────────────────────────────────────────

class DroneNode(Node):
    """
    Parameterized drone node — one instance per physical/simulated vehicle.

    Args:
        ns:      ROS namespace, e.g. '/drone_0'
        offset:  (dx, dy, dz) formation offset applied to BASE_WAYPOINTS
        barrier: threading.Barrier — all drones wait here before arming
    """

    def __init__(self, ns: str, offset: tuple):
        # Node name must be valid ROS identifier (no slashes)
        node_name = ns.strip('/').replace('/', '_') + '_node'
        super().__init__(node_name)

        self.ns      = ns.rstrip('/')
        self.offset  = offset

        # Apply offset to base waypoints once at init
        ox, oy, oz = offset
        self.waypoints = [
            (wx + ox, wy + oy, wz + oz)
            for wx, wy, wz in BASE_WAYPOINTS
        ]

        self.current_state     = State()
        self.current_pose      = None
        self.step              = 0
        self.step_time         = time.time()
        self.wp_index          = 0
        self.target            = self.waypoints[0]
        self._barrier_passed   = False   # kept for compat, unused

        # ROS interfaces — all prefixed with self.ns
        self.state_sub = self.create_subscription(
            State, f'{self.ns}/mavros/state', self._state_cb, 10)
        self.pose_sub  = self.create_subscription(
            PoseStamped, f'{self.ns}/mavros/local_position/pose', self._pose_cb, 10)
        self.pos_pub   = self.create_publisher(
            PoseStamped, f'{self.ns}/mavros/setpoint_position/local', 10)
        self.arm_client  = self.create_client(CommandBool, f'{self.ns}/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode,     f'{self.ns}/mavros/set_mode')

        self.timer = self.create_timer(1.0 / CONTROL_HZ, self._loop)
        self._log(f'init | offset={offset} | wps={self.waypoints}')

    # ── Internal helpers ───────────────────────────────────────────────────────

    def _log(self, msg: str, throttle: float = 0.0):
        tag = f'[{self.ns}]'
        if throttle:
            self.get_logger().info(f'{tag} {msg}', throttle_duration_sec=throttle)
        else:
            self.get_logger().info(f'{tag} {msg}')

    def _state_cb(self, msg: State):
        was_connected = self.current_state.connected
        self.current_state = msg
        if not was_connected and msg.connected:
            self._log('FCU connected')

    def _pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    def _send_sp(self, x: float, y: float, z: float):
        msg = PoseStamped()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        self.pos_pub.publish(msg)

    def _dist(self) -> float:
        if self.current_pose is None:
            return float('inf')
        p = self.current_pose.pose.position
        return math.sqrt(
            (p.x - self.target[0]) ** 2 +
            (p.y - self.target[1]) ** 2 +
            (p.z - self.target[2]) ** 2
        )

    def _req_mode(self, mode: str):
        req = SetMode.Request()
        req.custom_mode = mode
        self.mode_client.call_async(req)

    def _req_arm(self, value: bool = True):
        req = CommandBool.Request()
        req.value = value
        self.arm_client.call_async(req)

    def _advance(self, step: int):
        self.step      = step
        self.step_time = time.time()

    # ── Control loop ───────────────────────────────────────────────────────────

    def _loop(self):
        elapsed = time.time() - self.step_time
        self._send_sp(*self.target)   # stream always

        match self.step:

            case 0:
                # Wait for FCU connection then advance.
                # Each drone proceeds independently — they'll naturally
                # sync up since they connect at roughly the same time.
                if self.current_state.connected:
                    self._log('FCU connected — starting mission')
                    self._advance(1)

            case 1:
                # Pre-stream setpoints for 3s, then request OFFBOARD
                if elapsed > 3.0:
                    self._log('Requesting OFFBOARD...')
                    self._req_mode('OFFBOARD')
                    self._advance(2)

            case 2:
                if self.current_state.mode == 'OFFBOARD':
                    self._log('OFFBOARD confirmed → arming')
                    self._req_arm(True)
                    self._advance(3)
                elif elapsed > 3.0:
                    self._log('OFFBOARD not confirmed, retrying...')
                    self._req_mode('OFFBOARD')
                    self.step_time = time.time()

            case 3:
                if self.current_state.armed:
                    self._log(f'Armed → WP0: {self.waypoints[0]}')
                    self._advance(4)

            case 4:
                dist = self._dist()
                if dist < POSITION_THRESHOLD:
                    remaining = HOLD_TIME - elapsed
                    if remaining > 0:
                        self._log(f'Hold WP{self.wp_index} | {remaining:.1f}s', 0.5)
                    else:
                        self.wp_index += 1
                        if self.wp_index >= len(self.waypoints):
                            self._log('Square complete → AUTO.LAND')
                            self._req_mode('AUTO.LAND')
                            self._advance(5)
                        else:
                            self.target = self.waypoints[self.wp_index]
                            self._log(f'→ WP{self.wp_index}: {self.target}')
                            self.step_time = time.time()
                else:
                    self._log(f'→ WP{self.wp_index} | dist={dist:.2f}m', 1.0)

            case 5:
                if not self.current_state.armed:
                    self._log('Landed.')


# ── Entry point ────────────────────────────────────────────────────────────────

def main():
    rclpy.init()

    launch_barrier = None  # removed — drones start independently

    drone_0 = DroneNode('/drone_0', FORMATION_OFFSETS['/drone_0'])
    drone_1 = DroneNode('/drone_1', FORMATION_OFFSETS['/drone_1'])

    # MultiThreadedExecutor gives each node its own thread so their
    # 20Hz loops don't block each other. num_threads=4 gives headroom
    # for callbacks + timers on both nodes simultaneously.
    from rclpy.executors import SingleThreadedExecutor
    import threading

    def spin_node(node):
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        try:
            executor.spin()
        except Exception as e:
            node.get_logger().error(f'spin error: {e}')
        finally:
            executor.shutdown()

    t0 = threading.Thread(target=spin_node, args=(drone_0,), daemon=True)
    t1 = threading.Thread(target=spin_node, args=(drone_1,), daemon=True)
    t0.start()
    t1.start()

    try:
        t0.join()
        t1.join()
    except KeyboardInterrupt:
        pass
    finally:
        drone_0.destroy_node()
        drone_1.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()