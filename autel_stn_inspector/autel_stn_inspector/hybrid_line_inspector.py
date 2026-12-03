#!/usr/bin/env python3
import math
import os
from collections import deque
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Image, Imu, MagneticField, NavSatFix
from std_msgs.msg import Float64, String


MAPS_CONFIG = {
    'lineal': [
        (0.0, 0.0, 50.0),
        (450.0, 0.0, 50.0),
        (900.0, 0.0, 50.0),
        (1350.0, 0.0, 50.0),
        (1800.0, 0.0, 50.0),
    ],
    'curvas': [
        (0.0, 0.0, 50.0),
        (430.0, 130.0, 50.0),
        (860.0, 60.0, 50.0),
        (1280.0, -140.0, 50.0),
        (1720.0, -40.0, 50.0),
    ],
    'obstaculos': [
        (0.0, 0.0, 50.0),
        (450.0, 0.0, 50.0),
        (900.0, 0.0, 50.0),
        (1350.0, 0.0, 50.0),
        (1800.0, 0.0, 50.0),
    ],
    'alturas': [
        (0.0, 0.0, 50.0),
        (450.0, 0.0, 68.0),
        (900.0, 0.0, 42.0),
        (1350.0, 0.0, 74.0),
        (1800.0, 0.0, 55.0),
    ],
}


class HybridLineInspector(Node):
    def __init__(self):
        super().__init__('hybrid_line_inspector')

        self.declare_parameter('mapa', 'lineal')
        self.declare_parameter('target_towers', 4)

        self.mapa = str(self.get_parameter('mapa').value).lower()
        if self.mapa not in MAPS_CONFIG:
            self.get_logger().warn(f"Mapa '{self.mapa}' no reconocido; usando 'lineal'.")
            self.mapa = 'lineal'

        self.towers = MAPS_CONFIG[self.mapa]
        self.target_towers = int(np.clip(int(self.get_parameter('target_towers').value), 2, len(self.towers)))

        # Calcular rumbo local de la línea en cada torre
        self.tower_yaws = []
        n = len(self.towers)
        for i in range(n):
            if i == 0:
                dx = self.towers[1][0] - self.towers[0][0]
                dy = self.towers[1][1] - self.towers[0][1]
            elif i == n - 1:
                dx = self.towers[-1][0] - self.towers[-2][0]
                dy = self.towers[-1][1] - self.towers[-2][1]
            else:
                dx = self.towers[i + 1][0] - self.towers[i - 1][0]
                dy = self.towers[i + 1][1] - self.towers[i - 1][1]
            self.tower_yaws.append(math.atan2(dy, dx))

        # Publicadores de control, actitud del chasis y gimbal independiente
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_pitch = self.create_publisher(Float64, '/drone/pitch_cmd', 10)
        self.pub_roll = self.create_publisher(Float64, '/drone/roll_cmd', 10)
        self.pub_gimbal = self.create_publisher(Float64, '/drone/gimbal_pitch_cmd', 10)

        # Suscriptores de sensores
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.create_subscription(LaserScan, '/scan_top', self.lidar_top_callback, 10)
        self.create_subscription(Image, '/camera_4t/image_raw', self.camera_callback, 10)
        self.create_subscription(Imu, '/imu/data_raw', self.imu_callback, 10)
        self.create_subscription(MagneticField, '/magnetometer', self.mag_callback, 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.gps_callback, 10)
        self.create_subscription(String, '/mission_cmd', self.mission_cmd_callback, 10)

        # Estado real y EKF [x, y, z, yaw]
        self.true_pos = np.array([0.0, 22.0, 0.5], dtype=float)
        self.true_yaw = 0.0
        self.odom_received = False

        self.ekf_x = np.array([0.0, 22.0, 0.5, 0.0], dtype=float)
        self.ekf_P = np.diag([0.5, 0.5, 0.5, 0.05])
        self.ekf_Q = np.diag([0.08, 0.08, 0.05, 0.01])

        # EMI, viento y telemetría
        self.emi_level = 0.0
        self.raw_gps_trail = deque(maxlen=400)
        self.ekf_trail = deque(maxlen=600)
        self.raw_mag_heading_deg = 0.0

        self.wind_y = 0.0
        self.sim_time = 0.0
        self.current_chassis_pitch = 0.0

        self.imu_rpy_deg = (0.0, 0.0, 0.0)
        self.imu_acc = (0.0, 0.0, 0.0)
        self.mag_uT = (0.0, 0.0, 0.0)
        self.gps_lla = (5.0689, -75.5174, 2150.0)

        # LiDAR 3D, frontal (evasión) y superior (techo)
        self.lidar_3d_points = deque(maxlen=1800)
        self.lidar_min_dist = float('inf')
        self.lidar_front_dist = float('inf')
        self.lidar_top_min = float('inf')
        self.ceiling_guard_active = False
        self.obstacle_avoid_timer = 0.0
        self.top_safe_clearance = 7.0
        self.cam_red_ratio = 0.0

        # Progreso de navegación por torres
        self.current_target_idx = 1  # Índice de la siguiente torre en ida (1 = T2)
        self.return_target_idx = self.target_towers - 2
        self.towers_counted = 1

        # Parámetros geométricos
        self.home_pad_y = 22.0
        self.ground_z = 0.5
        self.clearance_z = 6.0  # Margen vertical sobre las torres/cables
        self.cruise_speed = 20.0
        self.arc_radius = 24.0
        self.arc_progress = 0.0
        self.arc_rate = 0.08

        self.state = 'TAKEOFF_ASCEND'
        self.prev_state_before_pause = 'FLYING_OUT'

        self.video_path = os.path.expanduser(f'~/inspeccion_3D_EKF_{self.mapa}_T1_a_T{self.target_towers}.avi')
        self.video_writer = None
        self.frame_count = 0

        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(
            f'Inspector iniciado | Mapa: {self.mapa.upper()} | Objetivo: T1 -> T{self.target_towers} | Video: {self.video_path}'
        )

    @staticmethod
    def quat_to_rpy(q):
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        return roll, pitch, yaw

    def closest_point_on_corridor(self, px, py):
        """Encuentra la distancia perpendicular mínima al corredor de torres y la altura de fase local."""
        best_dist = float('inf')
        best_z_phase = 42.0
        for i in range(len(self.towers) - 1):
            x1, y1, h1 = self.towers[i]
            x2, y2, h2 = self.towers[i + 1]
            vx, vy = x2 - x1, y2 - y1
            seg_len2 = vx * vx + vy * vy
            u = np.clip(((px - x1) * vx + (py - y1) * vy) / seg_len2, 0.0, 1.0)
            cx, cy = x1 + u * vx, y1 + u * vy
            d = math.hypot(px - cx, py - cy)
            if d < best_dist:
                best_dist = d
                h_lin = h1 + u * (h2 - h1)
                best_z_phase = (h_lin - 8.0) - 4.0 * 7.5 * u * (1.0 - u)
        return best_dist, best_z_phase

    def compute_emi_intensity(self, pos_xyz):
        lat_dist, z_phase = self.closest_point_on_corridor(pos_xyz[0], pos_xyz[1])
        dists = [math.hypot(lat_dist - off, pos_xyz[2] - z_phase) for off in (-8.0, 0.0, 8.0)]
        min_r = max(2.0, min(dists))
        return float(np.clip((14.0 / min_r) ** 1.6 - 0.15, 0.0, 1.0))

    def ekf_predict(self, vx_w, vy_w, vz_w, wz):
        self.ekf_x[0] += vx_w * self.dt
        self.ekf_x[1] += vy_w * self.dt
        self.ekf_x[2] += vz_w * self.dt
        self.ekf_x[3] = math.atan2(
            math.sin(self.ekf_x[3] + wz * self.dt),
            math.cos(self.ekf_x[3] + wz * self.dt)
        )
        self.ekf_P = self.ekf_P + self.ekf_Q

    def ekf_update_gps_compass(self, z_gps_x, z_gps_y, z_gps_z, z_yaw):
        r_pos = 0.6 + 80.0 * (self.emi_level ** 2)
        r_yaw = 0.04 + 6.0 * (self.emi_level ** 2)
        R = np.diag([r_pos, r_pos, 0.4 + 10.0 * self.emi_level, r_yaw])

        z = np.array([z_gps_x, z_gps_y, z_gps_z, z_yaw])
        nu = z - self.ekf_x
        nu[3] = math.atan2(math.sin(nu[3]), math.cos(nu[3]))

        S = self.ekf_P + R
        K = self.ekf_P @ np.linalg.inv(S)
        self.ekf_x = self.ekf_x + K @ nu
        self.ekf_x[3] = math.atan2(math.sin(self.ekf_x[3]), math.cos(self.ekf_x[3]))
        self.ekf_P = (np.eye(4) - K) @ self.ekf_P

    def odom_callback(self, msg: Odometry):
        self.true_pos[0] = msg.pose.pose.position.x
        self.true_pos[1] = msg.pose.pose.position.y
        self.true_pos[2] = msg.pose.pose.position.z
        _, _, self.true_yaw = self.quat_to_rpy(msg.pose.pose.orientation)

        if not self.odom_received:
            self.ekf_x = np.array([self.true_pos[0], self.true_pos[1], self.true_pos[2], self.true_yaw])
            self.odom_received = True

        self.emi_level = self.compute_emi_intensity(self.true_pos)
        noise_xy = 0.15 + 5.5 * (self.emi_level ** 2)
        noise_yaw = 0.02 + 0.65 * (self.emi_level ** 2)

        gps_x_noisy = self.true_pos[0] + np.random.normal(0.0, noise_xy)
        gps_y_noisy = self.true_pos[1] + np.random.normal(0.0, noise_xy)
        gps_z_noisy = self.true_pos[2] + np.random.normal(0.0, 0.2 + 1.2 * self.emi_level)
        yaw_noisy = self.true_yaw + np.random.normal(0.0, noise_yaw)

        self.raw_mag_heading_deg = math.degrees(math.atan2(math.sin(yaw_noisy), math.cos(yaw_noisy)))
        self.ekf_update_gps_compass(gps_x_noisy, gps_y_noisy, gps_z_noisy, yaw_noisy)

        if not self.ekf_trail or math.hypot(
            self.ekf_x[0] - self.ekf_trail[-1][0], self.ekf_x[1] - self.ekf_trail[-1][1]
        ) > 2.5:
            self.ekf_trail.append((float(self.ekf_x[0]), float(self.ekf_x[1])))
            self.raw_gps_trail.append((float(gps_x_noisy), float(gps_y_noisy)))

    def imu_callback(self, msg: Imu):
        r, p, y = self.quat_to_rpy(msg.orientation)
        self.imu_rpy_deg = (math.degrees(r), math.degrees(p), math.degrees(y))
        self.imu_acc = (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)

    def mag_callback(self, msg: MagneticField):
        emi_b = 45.0 * (self.emi_level ** 2)
        self.mag_uT = (
            msg.magnetic_field.x * 1e6 + np.random.normal(0.0, emi_b),
            msg.magnetic_field.y * 1e6 + np.random.normal(0.0, emi_b),
            msg.magnetic_field.z * 1e6 + np.random.normal(0.0, emi_b),
        )

    def gps_callback(self, msg: NavSatFix):
        self.gps_lla = (msg.latitude, msg.longitude, msg.altitude)

    def lidar_callback(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        self.lidar_min_dist = min(valid) if valid else float('inf')

        # Sector frontal central para evasión de obstáculos altos (grúa, antena, árbol)
        n = len(msg.ranges)
        front_slice = msg.ranges[int(n * 0.35): int(n * 0.65)]
        valid_front = [r for r in front_slice if msg.range_min < r < msg.range_max]
        self.lidar_front_dist = min(valid_front) if valid_front else float('inf')

        pitch_l = 0.55
        cp, sp = math.cos(pitch_l), math.sin(pitch_l)
        cy, sy = math.cos(self.ekf_x[3]), math.sin(self.ekf_x[3])

        for i in range(0, len(msg.ranges), 2):
            r = msg.ranges[i]
            if msg.range_min < r < msg.range_max and math.isfinite(r):
                ang = msg.angle_min + i * msg.angle_increment
                lx = r * math.cos(ang)
                ly = r * math.sin(ang)
                bx = lx * cp
                by = ly
                bz = -lx * sp - 0.4

                wx = self.ekf_x[0] + bx * cy - by * sy
                wy = self.ekf_x[1] + bx * sy + by * cy
                wz = self.ekf_x[2] + bz
                if wz > 0.2:
                    self.lidar_3d_points.append((wx, wy, wz))

    def lidar_top_callback(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        self.lidar_top_min = min(valid) if valid else float('inf')

    def mission_cmd_callback(self, msg: String):
        cmd = msg.data.upper()
        if cmd == 'PAUSE' and self.state != 'PAUSED':
            self.prev_state_before_pause = self.state
            self.state = 'PAUSED'
        elif cmd == 'RESUME' and self.state == 'PAUSED':
            self.state = self.prev_state_before_pause

    def draw_lidar_3d_panel(self, width=640, height=300):
        panel = np.full((height, width, 3), 14, dtype=np.uint8)
        cx, cy = width // 2, int(height * 0.68)
        scale = 3.2

        def proj(dx, dy, dz):
            u = cx + int((dx * 0.85 - dy * 0.85) * scale)
            v = cy - int((dz * 1.15 - (dx + dy) * 0.35) * scale)
            return u, v

        dz_floor = -self.ekf_x[2]
        for g in range(-40, 41, 10):
            cv2.line(panel, proj(g, -40, dz_floor), proj(g, 40, dz_floor), (30, 42, 30), 1)
            cv2.line(panel, proj(-40, g, dz_floor), proj(40, g, dz_floor), (30, 42, 30), 1)

        p0 = proj(0, 0, 0)
        cv2.line(panel, p0, proj(8, 0, 0), (60, 60, 220), 2)
        cv2.line(panel, p0, proj(0, 8, 0), (60, 220, 60), 2)
        cv2.line(panel, p0, proj(0, 0, 8), (220, 120, 60), 2)

        for (wx, wy, wz) in self.lidar_3d_points:
            dx = wx - self.ekf_x[0]
            dy = wy - self.ekf_x[1]
            dz = wz - self.ekf_x[2]
            if abs(dx) < 65.0 and abs(dy) < 65.0:
                u, v = proj(dx, dy, dz)
                if 0 <= u < width and 0 <= v < height:
                    z_norm = np.clip(wz / 75.0, 0.0, 1.0)
                    col = (int(255 * (1.0 - z_norm)), int(220 * (1.0 - abs(z_norm - 0.5) * 1.6)), int(255 * z_norm))
                    cv2.circle(panel, (u, v), 2, col, -1)

        cv2.circle(panel, p0, 5, (0, 255, 255), -1)

        overlay = panel.copy()
        cv2.rectangle(overlay, (8, 8), (350, 84), (18, 18, 18), -1)
        cv2.addWeighted(overlay, 0.72, panel, 0.28, 0, panel)
        alert = self.ceiling_guard_active or self.obstacle_avoid_timer > 0.0
        cv2.rectangle(panel, (8, 8), (350, 84), (0, 0, 255) if alert else (0, 210, 140), 1)

        l_top = f'{self.lidar_top_min:.1f}m' if math.isfinite(self.lidar_top_min) else '>40m'
        l_frt = f'{self.lidar_front_dist:.1f}m' if math.isfinite(self.lidar_front_dist) else '>60m'
        cv2.putText(panel, f'LIDAR 3D ({self.mapa.upper()}) | Nube: {len(self.lidar_3d_points)} pts', (16, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 160), 1)
        cv2.putText(panel, f'Frontal: {l_frt} | Techo: {l_top}', (16, 48),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (220, 220, 220), 1)
        obs_txt = 'EVASION ACTIVA!' if self.obstacle_avoid_timer > 0.0 else 'RUTA LIBRE'
        cv2.putText(panel, f'Estado LiDAR: {obs_txt} | EMI: {self.emi_level*100:.0f}%', (16, 70),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 120, 255) if alert else (180, 255, 180), 1)
        return panel

    def draw_gps_ekf_panel(self, width=640, height=180):
        panel = np.full((height, width, 3), 18, dtype=np.uint8)
        cv2.line(panel, (0, 0), (width, 0), (90, 90, 90), 2)

        xs = [t[0] for t in self.towers]
        ys = [t[1] for t in self.towers]
        x_min, x_max = min(xs) - 80.0, max(xs) + 80.0
        y_span = max(80.0, max(abs(min(ys)), abs(max(ys))) + 60.0)

        margin_x = 30
        map_w = width - 2 * margin_x
        map_cy = int(height * 0.65)

        def to_px(wx, wy):
            px = int(margin_x + ((wx - x_min) / (x_max - x_min)) * map_w)
            py = int(map_cy - (wy / y_span) * 52.0)
            return max(5, min(width - 5, px)), max(48, min(height - 8, py))

        # Polilínea del corredor de torres
        for i in range(len(self.towers) - 1):
            p1 = to_px(self.towers[i][0], self.towers[i][1])
            p2 = to_px(self.towers[i + 1][0], self.towers[i + 1][1])
            cv2.line(panel, p1, p2, (110, 110, 160), 2)

        for idx, (tx_w, ty_w, th_w) in enumerate(self.towers):
            tx, ty = to_px(tx_w, ty_w)
            col = (0, 215, 255) if (idx + 1) == self.target_towers else (70, 70, 220)
            cv2.rectangle(panel, (tx - 4, ty - 4), (tx + 4, ty + 4), col, -1)
            cv2.putText(panel, f'T{idx+1}({int(th_w)}m)', (tx - 16, ty + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (200, 200, 200), 1)

        for gx, gy in self.raw_gps_trail:
            cv2.circle(panel, to_px(gx, gy), 1, (60, 60, 240), -1)

        pts = list(self.ekf_trail)
        for i in range(1, len(pts)):
            cv2.line(panel, to_px(*pts[i - 1]), to_px(*pts[i]), (0, 235, 255), 2)

        cv2.circle(panel, to_px(self.ekf_x[0], self.ekf_x[1]), 5, (0, 255, 255), -1)

        cv2.putText(panel, f'MAPA: {self.mapa.upper()} | EKF (Amarillo) vs GPS+EMI (Rojo)',
                    (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 230, 255), 1)
        cv2.putText(panel, f'Brujula+EMI: {self.raw_mag_heading_deg:+.1f} deg | EKF Yaw: {math.degrees(self.ekf_x[3]):+.1f} deg',
                    (12, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (215, 215, 215), 1)
        return panel

    def camera_callback(self, msg: Image):
        if msg.width == 0 or msg.height == 0:
            return

        img = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        cam_bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if 'rgb' in msg.encoding.lower() else img.copy()

        hsv = cv2.cvtColor(cam_bgr, cv2.COLOR_BGR2HSV)
        mask1 = cv2.inRange(hsv, np.array([0, 95, 70]), np.array([12, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([168, 95, 70]), np.array([180, 255, 255]))
        self.cam_red_ratio = float(np.count_nonzero(cv2.bitwise_or(mask1, mask2))) / float(msg.width * msg.height)

        cam_panel = cv2.resize(cam_bgr, (640, 480))
        overlay = cam_panel.copy()
        cv2.rectangle(overlay, (8, 8), (395, 108), (15, 15, 15), -1)
        cv2.addWeighted(overlay, 0.65, cam_panel, 0.35, 0, cam_panel)
        cv2.rectangle(cam_panel, (8, 8), (395, 108), (0, 215, 255), 1)

        r, p, y = self.imu_rpy_deg
        cv2.putText(cam_panel, f'CAM 4T | {self.state} (T{self.towers_counted}/T{self.target_towers})',
                    (16, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (0, 255, 255), 1)
        cv2.putText(cam_panel, f'EKF POS: X={self.ekf_x[0]:.1f} Y={self.ekf_x[1]:.1f} Z={self.ekf_x[2]:.1f} m',
                    (16, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (255, 255, 255), 1)
        cv2.putText(cam_panel, f'IMU RPY: ({r:+.1f}, {p:+.1f}, {y:+.1f}) deg',
                    (16, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (220, 220, 220), 1)
        cv2.putText(cam_panel, f'EMI 500kV: {self.emi_level*100:.0f}% | Gimbal: ESTABILIZADO',
                    (16, 88), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (120, 255, 120), 1)
        cv2.putText(cam_panel, f'Viento Lateral: {self.wind_y:+.2f} m/s',
                    (16, 103), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (0, 190, 255), 1)

        wx0, wy0 = 540, 48
        cv2.rectangle(cam_panel, (460, 12), (625, 84), (20, 20, 20), -1)
        cv2.rectangle(cam_panel, (460, 12), (625, 84), (0, 190, 255), 1)
        cv2.putText(cam_panel, f'VIENTO {abs(self.wind_y):.1f} m/s', (474, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 210, 255), 1)
        arrow_len = int(np.clip(self.wind_y * 14.0, -65, 65))
        cv2.arrowedLine(cam_panel, (wx0, wy0 + 12), (wx0 + arrow_len, wy0 + 12), (0, 220, 255), 3, tipLength=0.35)

        right_panel = np.vstack((self.draw_lidar_3d_panel(640, 300), self.draw_gps_ekf_panel(640, 180)))
        composite = np.hstack((cam_panel, right_panel))

        if self.state != 'COMPLETED':
            if self.video_writer is None:
                fourcc = cv2.VideoWriter_fourcc(*'XVID')
                self.video_writer = cv2.VideoWriter(self.video_path, fourcc, 15.0, (1280, 480))
            self.video_writer.write(composite)
            self.frame_count += 1

    def publish_tilt_and_gimbal(self, vx_body, vy_body):
        chassis_pitch = float(np.clip(0.012 * vx_body, -0.35, 0.35))
        chassis_roll = float(np.clip(-0.012 * vy_body, -0.35, 0.35))
        self.current_chassis_pitch = chassis_pitch

        p_msg = Float64(); p_msg.data = chassis_pitch
        r_msg = Float64(); r_msg.data = chassis_roll
        self.pub_pitch.publish(p_msg)
        self.pub_roll.publish(r_msg)

        if self.state in ['INSPECT_RIGHT_ARC', 'INSPECT_LEFT_ARC']:
            th = self.towers[self.target_towers - 1][2]
            dz = self.ekf_x[2] - (th * 0.6)
            desired_world_pitch = math.atan2(dz, self.arc_radius)
        else:
            desired_world_pitch = 0.65

        g_msg = Float64()
        g_msg.data = float(np.clip(desired_world_pitch - chassis_pitch, -0.35, 1.40))
        self.pub_gimbal.publish(g_msg)

    def span_cruise_alt(self, idx_a, idx_b):
        """Calcula altitud segura interpolada a lo largo del vano entre dos torres."""
        x1, y1, h1 = self.towers[idx_a]
        x2, y2, h2 = self.towers[idx_b]
        vx, vy = x2 - x1, y2 - y1
        seg_len2 = max(1.0, vx * vx + vy * vy)
        u = float(np.clip(((self.ekf_x[0] - x1) * vx + (self.ekf_x[1] - y1) * vy) / seg_len2, 0.0, 1.0))
        base_alt = (h1 + u * (h2 - h1)) + self.clearance_z

        # Si el LiDAR detectó un obstáculo frontal alto, elevar la cota temporalmente
        if self.obstacle_avoid_timer > 0.0:
            base_alt += 14.0
        return base_alt

    def move_to_point(self, tx, ty, tz, target_yaw=None, max_xy=20.0, max_z=6.0):
        ex = tx - self.ekf_x[0]
        ey = ty - self.ekf_x[1]
        ez = tz - self.ekf_x[2]
        dist_xy = math.hypot(ex, ey)

        cmd = Twist()
        if target_yaw is None:
            target_yaw = math.atan2(ey, ex) if dist_xy > 2.5 else self.ekf_x[3]

        yaw_err = math.atan2(math.sin(target_yaw - self.ekf_x[3]), math.cos(target_yaw - self.ekf_x[3]))
        cmd.angular.z = float(np.clip(1.8 * yaw_err, -1.5, 1.5))

        vx_w = float(np.clip(0.8 * ex, -max_xy, max_xy))
        vy_w = float(np.clip(0.8 * ey, -max_xy, max_xy))

        vy_w_total = vy_w + (self.wind_y if self.ekf_x[2] > 5.0 else 0.0)
        vz_w = float(np.clip(1.2 * ez, -max_z, max_z))

        # Escudo de techo LiDAR superior
        if self.lidar_top_min < self.top_safe_clearance and vz_w > 0.0:
            self.ceiling_guard_active = True
            vz_w = 0.0
            vy_w_total += 4.0 if self.ekf_x[1] >= 0.0 else -4.0
        else:
            self.ceiling_guard_active = False

        cy, sy = math.cos(self.ekf_x[3]), math.sin(self.ekf_x[3])
        cmd.linear.x = float(vx_w * cy + vy_w_total * sy)
        cmd.linear.y = float(-vx_w * sy + vy_w_total * cy)
        cmd.linear.z = vz_w

        self.ekf_predict(vx_w, vy_w_total, vz_w, cmd.angular.z)
        return cmd, dist_xy, ez

    def control_loop(self):
        if not self.odom_received or self.state == 'COMPLETED':
            return

        self.sim_time += self.dt
        self.wind_y = 2.2 * math.sin(0.35 * self.sim_time) + 1.8 * math.sin(1.1 * self.sim_time)

        if self.obstacle_avoid_timer > 0.0:
            self.obstacle_avoid_timer = max(0.0, self.obstacle_avoid_timer - self.dt)

        # Detección reactiva de obstáculos altos (grúa, antena, árbol) durante crucero o retorno
        if self.state in ['FLYING_OUT', 'RETURNING'] and self.lidar_front_dist < 24.0:
            # Ignorar si ya estamos muy cerca de una torre (su cúspide es esperada)
            near_tower = any(math.hypot(self.ekf_x[0] - tx, self.ekf_x[1] - ty) < 25.0 for tx, ty, _ in self.towers)
            if not near_tower:
                self.obstacle_avoid_timer = 3.0
                self.get_logger().warn(
                    f'[EVASION LIDAR] Obstáculo frontal a {self.lidar_front_dist:.1f} m. Elevando altitud...',
                    throttle_duration_sec=1.5
                )

        if self.state == 'PAUSED':
            self.pub_cmd.publish(Twist())
            self.publish_tilt_and_gimbal(0.0, 0.0)
            return

        cmd = Twist()
        t0_x, t0_y, t0_h = self.towers[0]
        t_obj_x, t_obj_y, t_obj_h = self.towers[self.target_towers - 1]
        t_obj_yaw = self.tower_yaws[self.target_towers - 1]
        t_obj_top_z = t_obj_h + self.clearance_z
        t_obj_min_z = max(18.0, t_obj_h - 32.0)

        # 1. DESPEGUE DESDE EL SUELO JUNTO A T1
        if self.state == 'TAKEOFF_ASCEND':
            cmd, _, ez = self.move_to_point(t0_x, self.home_pad_y, t0_h + self.clearance_z, target_yaw=self.tower_yaws[0], max_xy=5.0, max_z=6.0)
            if abs(ez) < 1.0:
                self.state = 'TAKEOFF_ALIGN'

        # 2. ALINEACIÓN SOBRE T1
        elif self.state == 'TAKEOFF_ALIGN':
            cmd, dist_xy, _ = self.move_to_point(t0_x, t0_y, t0_h + self.clearance_z, target_yaw=self.tower_yaws[0], max_xy=10.0)
            if dist_xy < 2.0:
                self.current_target_idx = 1
                self.towers_counted = 1
                self.state = 'FLYING_OUT'
                self.get_logger().info(f'Iniciando recorrido en mapa [{self.mapa}] hacia T{self.target_towers}...')

        # 3. VUELO DE IDA SIGUIENDO EL CORREDOR (RECTO, CURVO, ALTURAS O CON OBSTÁCULOS)
        elif self.state == 'FLYING_OUT':
            tx, ty, th = self.towers[self.current_target_idx]
            tz = self.span_cruise_alt(self.current_target_idx - 1, self.current_target_idx)
            cmd, dist_xy, _ = self.move_to_point(tx, ty, tz, max_xy=self.cruise_speed, max_z=7.0)

            if dist_xy < 6.0:
                self.towers_counted = self.current_target_idx + 1
                self.get_logger().info(
                    f'[TORRE ALCANZADA] T{self.towers_counted}/{self.target_towers} en ({tx:.0f}, {ty:.0f}, H={th:.0f}m).'
                )
                if self.towers_counted >= self.target_towers:
                    self.state = 'ENTER_RIGHT_SIDE'
                    self.get_logger().info('Iniciando inspección bilateral segura en torre objetivo...')
                else:
                    self.current_target_idx += 1

        # 4. SALIDA LATERAL DERECHA ORIENTADA AL RUMBO LOCAL DE LA TORRE OBJETIVO
        elif self.state == 'ENTER_RIGHT_SIDE':
            ang = t_obj_yaw + math.radians(50.0)
            tx = t_obj_x + self.arc_radius * math.cos(ang)
            ty = t_obj_y + self.arc_radius * math.sin(ang)
            yaw_t = math.atan2(t_obj_y - self.ekf_x[1], t_obj_x - self.ekf_x[0])
            cmd, dist_xy, _ = self.move_to_point(tx, ty, t_obj_top_z, target_yaw=yaw_t, max_xy=10.0)
            if dist_xy < 2.2:
                self.arc_progress = 0.0
                self.state = 'INSPECT_RIGHT_ARC'

        # 5. INSPECCIÓN HELICOIDAL COSTADO DERECHO (SIN CRUZAR LOS CABLES)
        elif self.state == 'INSPECT_RIGHT_ARC':
            self.arc_progress += self.arc_rate * self.dt
            if self.arc_progress <= 1.0:
                ang = t_obj_yaw + math.radians(50.0 + 80.0 * self.arc_progress)
                tz = t_obj_top_z - self.arc_progress * (t_obj_top_z - t_obj_min_z)
            elif self.arc_progress <= 2.0:
                frac = self.arc_progress - 1.0
                ang = t_obj_yaw + math.radians(130.0 - 80.0 * frac)
                tz = t_obj_min_z + frac * (t_obj_top_z - t_obj_min_z)
            else:
                self.state = 'CROSS_OVER_TOP'
                return
            tx = t_obj_x + self.arc_radius * math.cos(ang)
            ty = t_obj_y + self.arc_radius * math.sin(ang)
            yaw_t = math.atan2(t_obj_y - self.ekf_x[1], t_obj_x - self.ekf_x[0])
            cmd, _, _ = self.move_to_point(tx, ty, tz, target_yaw=yaw_t, max_xy=12.0, max_z=6.0)

        # 6. CRUCE POR ENCIMA DE LAS LÍNEAS AL COSTADO IZQUIERDO
        elif self.state == 'CROSS_OVER_TOP':
            ang = t_obj_yaw + math.radians(230.0)
            tx = t_obj_x + self.arc_radius * math.cos(ang)
            ty = t_obj_y + self.arc_radius * math.sin(ang)
            yaw_t = math.atan2(t_obj_y - self.ekf_x[1], t_obj_x - self.ekf_x[0])
            cmd, dist_xy, _ = self.move_to_point(tx, ty, t_obj_top_z, target_yaw=yaw_t, max_xy=12.0)
            if dist_xy < 2.5 and abs(self.ekf_x[2] - t_obj_top_z) < 2.0:
                self.arc_progress = 0.0
                self.state = 'INSPECT_LEFT_ARC'

        # 7. INSPECCIÓN HELICOIDAL COSTADO IZQUIERDO
        elif self.state == 'INSPECT_LEFT_ARC':
            self.arc_progress += self.arc_rate * self.dt
            if self.arc_progress <= 1.0:
                ang = t_obj_yaw + math.radians(230.0 + 80.0 * self.arc_progress)
                tz = t_obj_top_z - self.arc_progress * (t_obj_top_z - t_obj_min_z)
            elif self.arc_progress <= 2.0:
                frac = self.arc_progress - 1.0
                ang = t_obj_yaw + math.radians(310.0 - 80.0 * frac)
                tz = t_obj_min_z + frac * (t_obj_top_z - t_obj_min_z)
            else:
                self.state = 'EXIT_TO_LINE'
                return
            tx = t_obj_x + self.arc_radius * math.cos(ang)
            ty = t_obj_y + self.arc_radius * math.sin(ang)
            yaw_t = math.atan2(t_obj_y - self.ekf_x[1], t_obj_x - self.ekf_x[0])
            cmd, _, _ = self.move_to_point(tx, ty, tz, target_yaw=yaw_t, max_xy=12.0, max_z=6.0)

        # 8. REINCORPORARSE SOBRE LA TORRE OBJETIVO E INICIAR RETORNO POR EL CORREDOR
        elif self.state == 'EXIT_TO_LINE':
            cmd, dist_xy, _ = self.move_to_point(t_obj_x, t_obj_y, t_obj_top_z, target_yaw=t_obj_yaw + math.pi, max_xy=10.0)
            if dist_xy < 3.0:
                self.return_target_idx = self.target_towers - 2
                self.state = 'RETURNING'
                self.get_logger().info('Retornando por el corredor hacia T1...')

        # 9. RETORNO SIGUIENDO LAS TORRES EN ORDEN INVERSO
        elif self.state == 'RETURNING':
            tx, ty, _ = self.towers[self.return_target_idx]
            tz = self.span_cruise_alt(self.return_target_idx + 1, self.return_target_idx)
            cmd, dist_xy, _ = self.move_to_point(tx, ty, tz, max_xy=self.cruise_speed, max_z=7.0)
            if dist_xy < 6.0:
                if self.return_target_idx == 0:
                    self.state = 'LANDING_OFFSET'
                else:
                    self.return_target_idx -= 1

        # 10. SALIDA LATERAL Y ATERRIZAJE EN SUELO JUNTO A T1
        elif self.state == 'LANDING_OFFSET':
            cmd, dist_xy, _ = self.move_to_point(t0_x, self.home_pad_y, t0_h + self.clearance_z, target_yaw=0.0, max_xy=10.0)
            if dist_xy < 2.0:
                self.state = 'LANDING_DESCEND'

        elif self.state == 'LANDING_DESCEND':
            cmd, _, ez = self.move_to_point(t0_x, self.home_pad_y, self.ground_z, target_yaw=0.0, max_xy=4.0, max_z=6.0)
            if abs(ez) < 0.25:
                self.pub_cmd.publish(Twist())
                self.publish_tilt_and_gimbal(0.0, 0.0)
                self.state = 'COMPLETED'
                self.finish_video()
                return

        self.pub_cmd.publish(cmd)
        self.publish_tilt_and_gimbal(cmd.linear.x, cmd.linear.y)

    def finish_video(self):
        if self.video_writer is not None:
            self.video_writer.release()
            self.video_writer = None
            self.get_logger().info(f'Video guardado ({self.frame_count} cuadros) en {self.video_path}')

    def destroy_node(self):
        self.finish_video()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HybridLineInspector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub_cmd.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
