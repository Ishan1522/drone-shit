"""
swarm_pymavlink.py — Two-drone swarm square using pymavlink directly.

Bypasses ROS 2 / mavros / DDS entirely. Talks MAVLink over UDP straight
to PX4 SITL. No middleware, no discovery issues, no ARM Docker weirdness.

Architecture:
  This process ←→ UDP ←→ px4_drone_0 (port 14580, telemetry on 14540)
  This process ←→ UDP ←→ px4_drone_1 (port 14581, telemetry on 14541)

Each drone runs in its own thread with its own MAVLink connection.
Formation: drone_0 flies base waypoints, drone_1 offset 3m in Y.

Run from inside the container or directly if pymavlink is installed:
  pip install pymavlink
  python3 swarm_pymavlink.py
"""

import math
import threading
import time

from pymavlink import mavutil

# ── Mission config ─────────────────────────────────────────────────────────────

BASE_WAYPOINTS = [
    ( 5.0,  0.0,  5.0),
    ( 5.0,  5.0,  5.0),
    ( 0.0,  5.0,  5.0),
    ( 0.0,  0.0,  5.0),
]

FORMATION = {
    'drone_0': (0.0, 0.0, 0.0),
    'drone_1': (0.0, 3.0, 0.0),
}

POSITION_THRESHOLD = 0.4   # meters
HOLD_TIME          = 3.0   # seconds per corner
SETPOINT_HZ        = 20    # must be >2Hz or PX4 exits OFFBOARD


# ── Drone class ────────────────────────────────────────────────────────────────

class Drone:
    """
    Single drone controller using pymavlink.

    pymavlink analogy vs mavros:
      mavros.state            → master.recv_match(type='HEARTBEAT')
      mavros.local_position   → master.recv_match(type='LOCAL_POSITION_NED')
      mavros.setpoint_position→ master.mav.set_position_target_local_ned_send()
      mavros.cmd/arming       → master.arducopter_arm() / master.mav.command_long_send()
      mavros.set_mode         → master.set_mode()
    """

    def __init__(self, name: str, fcu_host: str, fcu_port: int, recv_port: int, offset: tuple):
        self.name      = name
        self.offset    = offset
        self.step      = 0
        self.step_time = time.time()
        self.wp_index  = 0

        ox, oy, oz = offset
        self.waypoints = [(wx+ox, wy+oy, wz+oz) for wx,wy,wz in BASE_WAYPOINTS]
        self.target    = self.waypoints[0]

        # Current state
        self.connected = False
        self.armed     = False
        self.mode      = ''
        self.pos       = None   # (x, y, z) in NED meters

        # udpin: listens on recv_port for PX4 telemetry
        # After first packet from PX4, pymavlink learns PX4's address
        # and can send back to it automatically.
        conn_str = f'udp:0.0.0.0:{recv_port}'
        self.log(f'Connecting to {conn_str}')
        self.master = mavutil.mavlink_connection(
            conn_str,
            source_system=255,
            source_component=0,
        )
        self.log(f'MAVLink connection created')

    def log(self, msg, throttle_key=None):
        print(f'[{self.name}] {msg}', flush=True)

    # ── MAVLink sends ──────────────────────────────────────────────────────────

    def send_setpoint(self, x, y, z):
        """
        Send position setpoint in LOCAL_NED frame.
        PX4 uses NED (North-East-Down), but SITL local frame is ENU-ish.
        We send in the local frame PX4 expects: x=North, y=East, z=-Up.
        """
        self.master.mav.set_position_target_local_ned_send(
            int(time.time() * 1000) & 0xFFFFFFFF,  # time_boot_ms
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,  # type_mask: position only
            x, y, -z,           # x, y, z (z negated: NED down = negative up)
            0, 0, 0,             # vx, vy, vz
            0, 0, 0,             # afx, afy, afz
            0, 0                 # yaw, yaw_rate
        )

    def request_mode(self, mode_str):
        # PX4 custom_mode IDs (commander/px4_custom_mode.h)
        PX4_MODES = {
            'OFFBOARD':    6 << 16,
            'AUTO.LAND':   (6 << 24) | (4 << 16),
            'AUTO.LOITER': (3 << 24) | (4 << 16),
            'MANUAL':      1 << 16,
        }
        mode_id = PX4_MODES.get(mode_str)
        if mode_id is None:
            self.log(f'Unknown mode: {mode_str}')
            return
        self.master.mav.set_mode_send(
            self.master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id
        )

    def request_arm(self, arm=True):
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1.0 if arm else 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        )

    def dist_to_target(self):
        if self.pos is None:
            return float('inf')
        x, y, z = self.pos
        return math.sqrt(
            (x - self.target[0])**2 +
            (y - self.target[1])**2 +
            (z - self.target[2])**2
        )

    # ── Receive loop ───────────────────────────────────────────────────────────

    def recv_loop(self):
        """Background thread: parse incoming MAVLink messages."""
        while True:
            msg = self.master.recv_match(blocking=True, timeout=1.0)
            if msg is None:
                continue
            t = msg.get_type()

            if t == 'HEARTBEAT':
                was = self.connected
                self.connected = True
                self.armed     = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.master.target_system    = msg.get_srcSystem()
                self.master.target_component = msg.get_srcComponent()
                # PX4 encodes mode as (sub_mode<<24)|(main_mode<<16)
                main_mode = (msg.custom_mode >> 16) & 0xFF
                sub_mode  = (msg.custom_mode >> 24) & 0xFF
                if main_mode == 6:
                    self.mode = 'OFFBOARD'
                elif main_mode == 4:
                    sub_map = {2:'AUTO.TAKEOFF',3:'AUTO.LOITER',4:'AUTO.MISSION',6:'AUTO.LAND'}
                    self.mode = sub_map.get(sub_mode, 'AUTO')
                else:
                    self.mode = str(main_mode)
                if not was:
                    self.log('FCU connected')

            elif t == 'LOCAL_POSITION_NED':
                # PX4 sends NED; convert back to ENU-like for our waypoints
                self.pos = (msg.x, msg.y, -msg.z)

            elif t == 'EXTENDED_SYS_STATE':
                pass  # landed state, useful later

            elif t == 'COMMAND_ACK':
                self.log(f'CMD ACK: cmd={msg.command} result={msg.result}')

    # ── Control loop ───────────────────────────────────────────────────────────

    def control_loop(self):
        """Main control loop running at SETPOINT_HZ."""
        interval = 1.0 / SETPOINT_HZ

        while True:
            t0 = time.time()
            elapsed = t0 - self.step_time

            # Always stream setpoint
            self.send_setpoint(*self.target)

            match self.step:

                case 0:  # wait for connection + pre-stream 3s
                    if self.connected and elapsed > 3.0:
                        self.log('Pre-stream done → requesting OFFBOARD')
                        self.request_mode('OFFBOARD')
                        self.step, self.step_time = 1, time.time()

                case 1:  # wait for OFFBOARD
                    if 'OFFBOARD' in self.mode:
                        self.log('OFFBOARD confirmed → arming')
                        self.request_arm(True)
                        self.step, self.step_time = 2, time.time()
                    elif elapsed > 3.0:
                        self.log('OFFBOARD retry...')
                        self.request_mode('OFFBOARD')
                        self.step_time = time.time()

                case 2:  # wait for arm
                    if self.armed:
                        self.log(f'Armed → WP0: {self.waypoints[0]}')
                        self.step, self.step_time = 3, time.time()

                case 3:  # fly square
                    dist = self.dist_to_target()
                    if dist < POSITION_THRESHOLD:
                        remaining = HOLD_TIME - elapsed
                        if remaining > 0:
                            if elapsed % 1.0 < interval:
                                self.log(f'Hold WP{self.wp_index} | {remaining:.1f}s left')
                        else:
                            self.wp_index += 1
                            if self.wp_index >= len(self.waypoints):
                                self.log('Square done → LAND')
                                self.request_mode('AUTO.LAND')
                                self.step, self.step_time = 4, time.time()
                            else:
                                self.target = self.waypoints[self.wp_index]
                                self.log(f'→ WP{self.wp_index}: {self.target}')
                                self.step_time = time.time()
                    else:
                        if elapsed % 1.0 < interval:
                            self.log(f'→ WP{self.wp_index} dist={dist:.2f}m')

                case 4:  # landing
                    if not self.armed:
                        self.log('Landed. Mission complete.')

            # Also update mode from HEARTBEAT custom mode
            # (done in recv_loop, but we check STATUSTEXT for mode changes)

            sleep_time = interval - (time.time() - t0)
            if sleep_time > 0:
                time.sleep(sleep_time)

    def run(self):
        """Start recv + control threads."""
        t_recv = threading.Thread(target=self.recv_loop, daemon=True)
        t_recv.start()
        self.control_loop()


# ── Mode tracking via HEARTBEAT ────────────────────────────────────────────────

def patch_heartbeat_mode(drone: Drone):
    """
    PX4 encodes flight mode in custom_mode field of HEARTBEAT.
    We need to decode it. Patch the recv_loop to also update self.mode.
    This is a simplified approach — check for OFFBOARD mode ID.
    """
    # PX4 OFFBOARD mode custom_mode value
    # From PX4 source: OFFBOARD = 6
    pass


# ── Entry point ────────────────────────────────────────────────────────────────

def main():
    # Both drones connect to PX4 containers by name on the Docker bridge network
    # PX4 listens on 14580/14581, sends telemetry to us on 14540/14541
    drone_0 = Drone(
        name='drone_0',
        fcu_host='px4_drone_0',
        fcu_port=14580,
        recv_port=14540,
        offset=FORMATION['drone_0'],
    )
    drone_1 = Drone(
        name='drone_1',
        fcu_host='px4_drone_1',
        fcu_port=14581,
        recv_port=14541,
        offset=FORMATION['drone_1'],
    )

    t0 = threading.Thread(target=drone_0.run, daemon=True)
    t1 = threading.Thread(target=drone_1.run, daemon=False)

    t0.start()
    t1.start()
    t0.join()


if __name__ == '__main__':
    main()