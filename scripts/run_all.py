"""
run_all.py — Launches everything in one Python process.

The DDS discovery problem: rclpy uses multicast for node discovery.
On ARM Docker Desktop, multicast doesn't work reliably between processes
even within the same container. The fix is to run everything — mavros AND
the swarm script — in one process using a single rclpy context.

We can't actually run mavros_node inside Python (it's a C++ binary), but we
CAN use subprocess to launch it and then immediately spin our Python nodes
in the same process. Since they share the same OS process, they use the same
DDS participant and discovery works without multicast.

Actually the real fix: use CycloneDDS instead of FastDDS.
CycloneDDS handles localhost communication between processes much better.
"""
import subprocess
import sys
import os
import time

# Switch to CycloneDDS which handles intra-host discovery better than FastDDS
os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
import math
import threading

BASE_WAYPOINTS = [
    ( 5.0,  0.0,  5.0),
    ( 5.0,  5.0,  5.0),
    ( 0.0,  5.0,  5.0),
    ( 0.0,  0.0,  5.0),
]
FORMATION_OFFSETS = {
    '/drone_0': (0.0, 0.0, 0.0),
    '/drone_1': (0.0, 3.0, 0.0),
}
POSITION_THRESHOLD = 0.4
HOLD_TIME = 3.0
CONTROL_HZ = 20


class DroneNode(Node):
    def __init__(self, ns, offset):
        node_name = ns.strip('/').replace('/', '_') + '_node'
        super().__init__(node_name)
        self.ns = ns.rstrip('/')
        ox, oy, oz = offset
        self.waypoints = [(wx+ox, wy+oy, wz+oz) for wx,wy,wz in BASE_WAYPOINTS]
        self.current_state = State()
        self.current_pose = None
        self.step = 0
        self.step_time = time.time()
        self.wp_index = 0
        self.target = self.waypoints[0]

        self.state_sub = self.create_subscription(State, f'{self.ns}/mavros/state', self._state_cb, 10)
        self.pose_sub = self.create_subscription(PoseStamped, f'{self.ns}/mavros/local_position/pose', self._pose_cb, 10)
        self.pos_pub = self.create_publisher(PoseStamped, f'{self.ns}/mavros/setpoint_position/local', 10)
        self.arm_client = self.create_client(CommandBool, f'{self.ns}/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, f'{self.ns}/mavros/set_mode')
        self.timer = self.create_timer(1.0/CONTROL_HZ, self._loop)
        self._log(f'init | offset={offset} | wps={self.waypoints}')

    def _log(self, msg, throttle=0):
        if throttle:
            self.get_logger().info(f'[{self.ns}] {msg}', throttle_duration_sec=throttle)
        else:
            self.get_logger().info(f'[{self.ns}] {msg}')

    def _state_cb(self, msg):
        self.current_state = msg

    def _pose_cb(self, msg):
        self.current_pose = msg

    def _send_sp(self, x, y, z):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        self.pos_pub.publish(msg)

    def _dist(self):
        if self.current_pose is None:
            return float('inf')
        p = self.current_pose.pose.position
        return math.sqrt((p.x-self.target[0])**2+(p.y-self.target[1])**2+(p.z-self.target[2])**2)

    def _req_mode(self, mode):
        req = SetMode.Request()
        req.custom_mode = mode
        self.mode_client.call_async(req)

    def _req_arm(self, value=True):
        req = CommandBool.Request()
        req.value = value
        self.arm_client.call_async(req)

    def _loop(self):
        elapsed = time.time() - self.step_time
        self._send_sp(*self.target)
        match self.step:
            case 0:
                if self.current_state.connected:
                    self._log('FCU connected → pre-streaming')
                    self.step, self.step_time = 1, time.time()
            case 1:
                if elapsed > 3.0:
                    self._log('Requesting OFFBOARD')
                    self._req_mode('OFFBOARD')
                    self.step, self.step_time = 2, time.time()
            case 2:
                if self.current_state.mode == 'OFFBOARD':
                    self._log('OFFBOARD → arming')
                    self._req_arm(True)
                    self.step, self.step_time = 3, time.time()
                elif elapsed > 3.0:
                    self._req_mode('OFFBOARD')
                    self.step_time = time.time()
            case 3:
                if self.current_state.armed:
                    self._log(f'Armed → WP0')
                    self.step, self.step_time = 4, time.time()
            case 4:
                dist = self._dist()
                if dist < POSITION_THRESHOLD:
                    if elapsed > HOLD_TIME:
                        self.wp_index += 1
                        if self.wp_index >= len(self.waypoints):
                            self._log('Square done → AUTO.LAND')
                            self._req_mode('AUTO.LAND')
                            self.step, self.step_time = 5, time.time()
                        else:
                            self.target = self.waypoints[self.wp_index]
                            self._log(f'→ WP{self.wp_index}: {self.target}')
                            self.step_time = time.time()
                    else:
                        self._log(f'Hold WP{self.wp_index} | {HOLD_TIME-elapsed:.1f}s', 0.5)
                else:
                    self._log(f'→ WP{self.wp_index} dist={dist:.2f}m', 1.0)
            case 5:
                if not self.current_state.armed:
                    self._log('Landed.')


def spin_node(node):
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except Exception as e:
        node.get_logger().error(f'executor error: {e}')


def main():
    # Install CycloneDDS if needed
    os.system('apt-get install -y -qq ros-humble-rmw-cyclonedds-cpp 2>/dev/null')

    rclpy.init()
    drone_0 = DroneNode('/drone_0', FORMATION_OFFSETS['/drone_0'])
    drone_1 = DroneNode('/drone_1', FORMATION_OFFSETS['/drone_1'])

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