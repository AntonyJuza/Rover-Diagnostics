#!/usr/bin/env python3
"""
Rover Diagnostics Node
======================
Subscribes to wheel encoder odometry (/odom), IMU (/imu/bno055),
and EKF filtered output (/odometry/filtered).

Computes:
  - Encoder: total path length, displacement, per-wheel (L/R) distance & velocity
  - IMU: heading, angular rate, linear accel, double-integrated distance (drift demo)
  - EKF: fused path for reference

Serves a real-time web dashboard on http://0.0.0.0:<dashboard_port>
"""

import math
import json
import time
import threading
import os
from http.server import HTTPServer, SimpleHTTPRequestHandler
from functools import partial

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray
from rclpy.qos import qos_profile_sensor_data


# ──────────────────────────────────────────────────────────────────────────────
# Helpers
# ──────────────────────────────────────────────────────────────────────────────

def quaternion_to_yaw(q):
    """Extract yaw (heading) from a geometry_msgs/Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


# ──────────────────────────────────────────────────────────────────────────────
# ROS2 Node
# ──────────────────────────────────────────────────────────────────────────────

class DiagnosticsNode(Node):

    def __init__(self):
        super().__init__('rover_diagnostics')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('wheel_base', 0.23)
        self.declare_parameter('wheel_radius', 0.045)
        self.declare_parameter('dashboard_port', 8080)
        self.declare_parameter('update_rate', 10.0)

        self.wheel_base = self.get_parameter('wheel_base').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.dashboard_port = int(self.get_parameter('dashboard_port').value)
        self.update_rate = float(self.get_parameter('update_rate').value)

        # ── Encoder state ────────────────────────────────────────────────────
        self.enc_x = 0.0
        self.enc_y = 0.0
        self.enc_yaw = 0.0
        self.enc_vx = 0.0
        self.enc_vyaw = 0.0
        self.enc_displacement = 0.0
        self.enc_path_length = 0.0
        self.enc_prev_x = None
        self.enc_prev_y = None
        self.enc_msg_count = 0
        self.enc_msg_rate = 0.0
        self.enc_rate_count = 0

        # Per-wheel
        self.left_vel = 0.0
        self.right_vel = 0.0
        self.left_distance = 0.0
        self.right_distance = 0.0
        self.enc_prev_time = None

        # Raw wheel velocities from /wheel_velocities topic
        self.raw_left_vel = 0.0
        self.raw_right_vel = 0.0
        self.raw_wheel_msg_count = 0

        # ── IMU state ────────────────────────────────────────────────────────
        self.imu_yaw = 0.0
        self.imu_roll = 0.0
        self.imu_pitch = 0.0
        self.imu_angular_rate_x = 0.0
        self.imu_angular_rate_y = 0.0
        self.imu_angular_rate_z = 0.0
        self.imu_accel_x = 0.0
        self.imu_accel_y = 0.0
        self.imu_accel_z = 0.0
        self.imu_accel_mag = 0.0
        self.imu_velocity = 0.0
        self.imu_distance = 0.0
        self.imu_prev_time = None
        self.imu_msg_count = 0
        self.imu_msg_rate = 0.0
        self.imu_rate_count = 0

        # IMU orientation quaternion (raw)
        self.imu_qw = 1.0
        self.imu_qx = 0.0
        self.imu_qy = 0.0
        self.imu_qz = 0.0

        # Accelerometer bias calibration
        self.imu_accel_bias_x = 0.0
        self.imu_accel_bias_y = 0.0
        self.imu_bias_samples = 0
        self.imu_bias_calibrated = False
        self.IMU_BIAS_WINDOW = 50

        # ── EKF state ────────────────────────────────────────────────────────
        self.ekf_x = 0.0
        self.ekf_y = 0.0
        self.ekf_yaw = 0.0
        self.ekf_vx = 0.0
        self.ekf_vyaw = 0.0
        self.ekf_displacement = 0.0
        self.ekf_path_length = 0.0
        self.ekf_prev_x = None
        self.ekf_prev_y = None
        self.ekf_msg_count = 0
        self.ekf_msg_rate = 0.0
        self.ekf_rate_count = 0

        # ── History for charts ───────────────────────────────────────────────
        self.HISTORY_MAX = 300
        self.enc_path_history = []
        self.imu_dist_history = []
        self.ekf_path_history = []
        self.enc_yaw_history = []
        self.imu_yaw_history = []
        self.ekf_yaw_history = []
        self.left_dist_history = []
        self.right_dist_history = []
        self.time_history = []
        self.start_time = time.time()

        # ── Thread safety ────────────────────────────────────────────────────
        self.data_lock = threading.Lock()

        # ── Subscriptions ────────────────────────────────────────────────────
        self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(
            Imu, '/imu/bno055', self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odometry/filtered', self.ekf_callback, 10)
        self.create_subscription(
            Float64MultiArray, '/wheel_velocities',
            self.wheel_vel_callback, 10)

        # ── Timers ───────────────────────────────────────────────────────────
        self.create_timer(1.0, self.compute_rates)
        self.create_timer(1.0 / min(self.update_rate, 20.0), self.update_history)

        # ── Dashboard HTTP server ────────────────────────────────────────────
        self._start_dashboard_server()

        self.get_logger().info(
            f'Rover Diagnostics started — '
            f'Dashboard at http://0.0.0.0:{self.dashboard_port}')
        self.get_logger().info(
            f'Wheel config: radius={self.wheel_radius}m, '
            f'base={self.wheel_base}m')

    # ──────────────────────────────────────────────────────────────────────────
    # Callbacks
    # ──────────────────────────────────────────────────────────────────────────

    def odom_callback(self, msg: Odometry):
        with self.data_lock:
            now = time.time()
            self.enc_x = msg.pose.pose.position.x
            self.enc_y = msg.pose.pose.position.y
            self.enc_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
            self.enc_vx = msg.twist.twist.linear.x
            self.enc_vyaw = msg.twist.twist.angular.z

            # Displacement from origin
            self.enc_displacement = math.sqrt(
                self.enc_x ** 2 + self.enc_y ** 2)

            # Accumulated path length
            if self.enc_prev_x is not None:
                dx = self.enc_x - self.enc_prev_x
                dy = self.enc_y - self.enc_prev_y
                self.enc_path_length += math.sqrt(dx ** 2 + dy ** 2)
            self.enc_prev_x = self.enc_x
            self.enc_prev_y = self.enc_y

            # Per-wheel velocities via diff-drive kinematics
            half_base = self.wheel_base / 2.0
            self.left_vel = self.enc_vx - (self.enc_vyaw * half_base)
            self.right_vel = self.enc_vx + (self.enc_vyaw * half_base)

            # Integrate per-wheel distance
            if self.enc_prev_time is not None:
                dt = now - self.enc_prev_time
                if 0 < dt < 1.0:
                    self.left_distance += abs(self.left_vel) * dt
                    self.right_distance += abs(self.right_vel) * dt
            self.enc_prev_time = now

            self.enc_msg_count += 1
            self.enc_rate_count += 1

    def imu_callback(self, msg: Imu):
        with self.data_lock:
            now = time.time()

            # Orientation
            self.imu_qw = msg.orientation.w
            self.imu_qx = msg.orientation.x
            self.imu_qy = msg.orientation.y
            self.imu_qz = msg.orientation.z
            self.imu_yaw = quaternion_to_yaw(msg.orientation)

            # Roll and pitch from quaternion
            sinr_cosp = 2.0 * (msg.orientation.w * msg.orientation.x +
                               msg.orientation.y * msg.orientation.z)
            cosr_cosp = 1.0 - 2.0 * (msg.orientation.x ** 2 +
                                       msg.orientation.y ** 2)
            self.imu_roll = math.atan2(sinr_cosp, cosr_cosp)

            sinp = 2.0 * (msg.orientation.w * msg.orientation.y -
                          msg.orientation.z * msg.orientation.x)
            self.imu_pitch = math.asin(max(-1.0, min(1.0, sinp)))

            # Angular velocity
            self.imu_angular_rate_x = msg.angular_velocity.x
            self.imu_angular_rate_y = msg.angular_velocity.y
            self.imu_angular_rate_z = msg.angular_velocity.z

            # Linear acceleration
            self.imu_accel_x = msg.linear_acceleration.x
            self.imu_accel_y = msg.linear_acceleration.y
            self.imu_accel_z = msg.linear_acceleration.z
            self.imu_accel_mag = math.sqrt(
                self.imu_accel_x ** 2 +
                self.imu_accel_y ** 2 +
                self.imu_accel_z ** 2)

            # ── Bias calibration (first N samples, rover must be stationary) ─
            if self.imu_bias_samples < self.IMU_BIAS_WINDOW:
                self.imu_accel_bias_x += self.imu_accel_x
                self.imu_accel_bias_y += self.imu_accel_y
                self.imu_bias_samples += 1
                if self.imu_bias_samples == self.IMU_BIAS_WINDOW:
                    self.imu_accel_bias_x /= self.IMU_BIAS_WINDOW
                    self.imu_accel_bias_y /= self.IMU_BIAS_WINDOW
                    self.imu_bias_calibrated = True
                    self.get_logger().info(
                        f'IMU accel bias calibrated: '
                        f'x={self.imu_accel_bias_x:.4f}, '
                        f'y={self.imu_accel_bias_y:.4f}')

            # ── Double integration for distance (post-calibration) ───────────
            if self.imu_prev_time is not None and self.imu_bias_calibrated:
                dt = now - self.imu_prev_time
                if 0 < dt < 1.0:
                    ax = self.imu_accel_x - self.imu_accel_bias_x
                    ay = self.imu_accel_y - self.imu_accel_bias_y

                    # Dead-zone to suppress noise
                    if abs(ax) < 0.05:
                        ax = 0.0
                    if abs(ay) < 0.05:
                        ay = 0.0

                    # Forward acceleration (IMU x-axis = forward)
                    self.imu_velocity += ax * dt

                    # Exponential decay to fight unbounded drift
                    self.imu_velocity *= 0.98

                    self.imu_distance += abs(self.imu_velocity) * dt

            self.imu_prev_time = now
            self.imu_msg_count += 1
            self.imu_rate_count += 1

    def ekf_callback(self, msg: Odometry):
        with self.data_lock:
            self.ekf_x = msg.pose.pose.position.x
            self.ekf_y = msg.pose.pose.position.y
            self.ekf_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
            self.ekf_vx = msg.twist.twist.linear.x
            self.ekf_vyaw = msg.twist.twist.angular.z
            self.ekf_displacement = math.sqrt(
                self.ekf_x ** 2 + self.ekf_y ** 2)

            if self.ekf_prev_x is not None:
                dx = self.ekf_x - self.ekf_prev_x
                dy = self.ekf_y - self.ekf_prev_y
                self.ekf_path_length += math.sqrt(dx ** 2 + dy ** 2)
            self.ekf_prev_x = self.ekf_x
            self.ekf_prev_y = self.ekf_y

            self.ekf_msg_count += 1
            self.ekf_rate_count += 1

    def wheel_vel_callback(self, msg: Float64MultiArray):
        """Handle raw wheel velocity data from /wheel_velocities topic."""
        with self.data_lock:
            if len(msg.data) >= 2:
                self.raw_left_vel = msg.data[0]
                self.raw_right_vel = msg.data[1]
                self.raw_wheel_msg_count += 1

    # ──────────────────────────────────────────────────────────────────────────
    # Rate computation (called every 1s)
    # ──────────────────────────────────────────────────────────────────────────

    def compute_rates(self):
        with self.data_lock:
            self.enc_msg_rate = self.enc_rate_count
            self.enc_rate_count = 0
            self.imu_msg_rate = self.imu_rate_count
            self.imu_rate_count = 0
            self.ekf_msg_rate = self.ekf_rate_count
            self.ekf_rate_count = 0

    # ──────────────────────────────────────────────────────────────────────────
    # History logging (called at update_rate Hz)
    # ──────────────────────────────────────────────────────────────────────────

    def update_history(self):
        with self.data_lock:
            elapsed = time.time() - self.start_time
            self.time_history.append(round(elapsed, 1))
            self.enc_path_history.append(round(self.enc_path_length, 4))
            self.imu_dist_history.append(round(self.imu_distance, 4))
            self.ekf_path_history.append(round(self.ekf_path_length, 4))
            self.enc_yaw_history.append(round(math.degrees(self.enc_yaw), 1))
            self.imu_yaw_history.append(round(math.degrees(self.imu_yaw), 1))
            self.ekf_yaw_history.append(round(math.degrees(self.ekf_yaw), 1))
            self.left_dist_history.append(round(self.left_distance, 4))
            self.right_dist_history.append(round(self.right_distance, 4))

            # Trim histories
            if len(self.time_history) > self.HISTORY_MAX:
                trim = len(self.time_history) - self.HISTORY_MAX
                self.time_history = self.time_history[trim:]
                self.enc_path_history = self.enc_path_history[trim:]
                self.imu_dist_history = self.imu_dist_history[trim:]
                self.ekf_path_history = self.ekf_path_history[trim:]
                self.enc_yaw_history = self.enc_yaw_history[trim:]
                self.imu_yaw_history = self.imu_yaw_history[trim:]
                self.ekf_yaw_history = self.ekf_yaw_history[trim:]
                self.left_dist_history = self.left_dist_history[trim:]
                self.right_dist_history = self.right_dist_history[trim:]

    # ──────────────────────────────────────────────────────────────────────────
    # JSON data endpoint
    # ──────────────────────────────────────────────────────────────────────────

    def get_data_json(self):
        with self.data_lock:
            data = {
                'timestamp': time.time(),
                'uptime': round(time.time() - self.start_time, 1),
                'config': {
                    'wheel_base': self.wheel_base,
                    'wheel_radius': self.wheel_radius,
                },
                'encoder': {
                    'x': round(self.enc_x, 4),
                    'y': round(self.enc_y, 4),
                    'yaw_deg': round(math.degrees(self.enc_yaw), 2),
                    'vx': round(self.enc_vx, 4),
                    'vyaw': round(self.enc_vyaw, 4),
                    'displacement': round(self.enc_displacement, 4),
                    'path_length': round(self.enc_path_length, 4),
                    'msg_rate': self.enc_msg_rate,
                    'msg_count': self.enc_msg_count,
                },
                'wheels': {
                    'left_vel': round(self.left_vel, 4),
                    'right_vel': round(self.right_vel, 4),
                    'left_distance': round(self.left_distance, 4),
                    'right_distance': round(self.right_distance, 4),
                    'vel_diff': round(self.left_vel - self.right_vel, 4),
                    'dist_diff': round(
                        self.left_distance - self.right_distance, 4),
                    'raw_left_vel': round(self.raw_left_vel, 4),
                    'raw_right_vel': round(self.raw_right_vel, 4),
                    'raw_msg_count': self.raw_wheel_msg_count,
                },
                'imu': {
                    'yaw_deg': round(math.degrees(self.imu_yaw), 2),
                    'roll_deg': round(math.degrees(self.imu_roll), 2),
                    'pitch_deg': round(math.degrees(self.imu_pitch), 2),
                    'angular_rate_x': round(self.imu_angular_rate_x, 4),
                    'angular_rate_y': round(self.imu_angular_rate_y, 4),
                    'angular_rate_z': round(self.imu_angular_rate_z, 4),
                    'accel_x': round(self.imu_accel_x, 4),
                    'accel_y': round(self.imu_accel_y, 4),
                    'accel_z': round(self.imu_accel_z, 4),
                    'accel_mag': round(self.imu_accel_mag, 4),
                    'velocity': round(self.imu_velocity, 4),
                    'distance': round(self.imu_distance, 4),
                    'bias_calibrated': self.imu_bias_calibrated,
                    'bias_x': round(self.imu_accel_bias_x, 4),
                    'bias_y': round(self.imu_accel_bias_y, 4),
                    'quaternion': {
                        'w': round(self.imu_qw, 4),
                        'x': round(self.imu_qx, 4),
                        'y': round(self.imu_qy, 4),
                        'z': round(self.imu_qz, 4),
                    },
                    'msg_rate': self.imu_msg_rate,
                    'msg_count': self.imu_msg_count,
                },
                'ekf': {
                    'x': round(self.ekf_x, 4),
                    'y': round(self.ekf_y, 4),
                    'yaw_deg': round(math.degrees(self.ekf_yaw), 2),
                    'vx': round(self.ekf_vx, 4),
                    'vyaw': round(self.ekf_vyaw, 4),
                    'displacement': round(self.ekf_displacement, 4),
                    'path_length': round(self.ekf_path_length, 4),
                    'msg_rate': self.ekf_msg_rate,
                    'msg_count': self.ekf_msg_count,
                },
                'comparison': {
                    'enc_vs_imu_dist': round(
                        self.enc_path_length - self.imu_distance, 4),
                    'enc_vs_ekf_dist': round(
                        self.enc_path_length - self.ekf_path_length, 4),
                    'heading_diff_enc_imu': round(
                        math.degrees(self.enc_yaw) -
                        math.degrees(self.imu_yaw), 2),
                    'heading_diff_enc_ekf': round(
                        math.degrees(self.enc_yaw) -
                        math.degrees(self.ekf_yaw), 2),
                    'left_right_diff': round(
                        self.left_distance - self.right_distance, 4),
                },
                'history': {
                    'time': list(self.time_history),
                    'enc_path': list(self.enc_path_history),
                    'imu_dist': list(self.imu_dist_history),
                    'ekf_path': list(self.ekf_path_history),
                    'enc_yaw': list(self.enc_yaw_history),
                    'imu_yaw': list(self.imu_yaw_history),
                    'ekf_yaw': list(self.ekf_yaw_history),
                    'left_dist': list(self.left_dist_history),
                    'right_dist': list(self.right_dist_history),
                },
            }
            return json.dumps(data)

    # ──────────────────────────────────────────────────────────────────────────
    # Reset
    # ──────────────────────────────────────────────────────────────────────────

    def reset_accumulators(self):
        with self.data_lock:
            self.enc_path_length = 0.0
            self.enc_displacement = 0.0
            self.enc_prev_x = None
            self.enc_prev_y = None
            self.left_distance = 0.0
            self.right_distance = 0.0
            self.imu_velocity = 0.0
            self.imu_distance = 0.0
            self.imu_bias_samples = 0
            self.imu_bias_calibrated = False
            self.imu_accel_bias_x = 0.0
            self.imu_accel_bias_y = 0.0
            self.ekf_path_length = 0.0
            self.ekf_displacement = 0.0
            self.ekf_prev_x = None
            self.ekf_prev_y = None
            self.enc_msg_count = 0
            self.imu_msg_count = 0
            self.ekf_msg_count = 0
            self.raw_wheel_msg_count = 0
            self.time_history.clear()
            self.enc_path_history.clear()
            self.imu_dist_history.clear()
            self.ekf_path_history.clear()
            self.enc_yaw_history.clear()
            self.imu_yaw_history.clear()
            self.ekf_yaw_history.clear()
            self.left_dist_history.clear()
            self.right_dist_history.clear()
            self.start_time = time.time()
            self.get_logger().info('All accumulators reset')

    # ──────────────────────────────────────────────────────────────────────────
    # HTTP Dashboard Server
    # ──────────────────────────────────────────────────────────────────────────

    def _start_dashboard_server(self):
        node_ref = self

        # Resolve web directory — works both in dev and installed layout
        try:
            from ament_index_python.packages import \
                get_package_share_directory
            web_dir = os.path.join(
                get_package_share_directory('rover_diagnostics'), 'web')
        except Exception:
            # Fallback: relative to this source file (dev layout)
            web_dir = os.path.join(
                os.path.dirname(os.path.dirname(
                    os.path.abspath(__file__))), 'web')

        self.get_logger().info(f'Serving dashboard from: {web_dir}')

        class Handler(SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=web_dir, **kwargs)

            def do_GET(self):
                if self.path == '/data':
                    payload = node_ref.get_data_json().encode()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.send_header('Cache-Control', 'no-cache')
                    self.end_headers()
                    self.wfile.write(payload)
                elif self.path == '/reset':
                    node_ref.reset_accumulators()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.end_headers()
                    self.wfile.write(b'{"status":"ok"}')
                elif self.path in ('/', '/index.html'):
                    self.path = '/dashboard.html'
                    super().do_GET()
                else:
                    super().do_GET()

            def log_message(self, format, *args):
                pass  # suppress HTTP request logs

        server = HTTPServer(('0.0.0.0', self.dashboard_port), Handler)
        t = threading.Thread(target=server.serve_forever, daemon=True)
        t.start()


# ──────────────────────────────────────────────────────────────────────────────
# Entry point
# ──────────────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = DiagnosticsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
