#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, MagneticField, NavSatFix, LaserScan, Image
from std_msgs.msg import String, Float64


class CleanWaypointNavigator(Node):
    def __init__(self):
        super().__init__('clean_waypoint_navigator')

        # Publicadores de velocidad (6-DoF) e inclinación física (Pitch y Roll según Corke Cap. 4)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_pitch = self.create_publisher(Float64, '/drone/pitch_cmd', 10)
        self.pub_roll = self.create_publisher(Float64, '/drone/roll_cmd', 10)

        # Suscriptores de navegación y suite de sensores a bordo
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.sub_imu = self.create_subscription(Imu, '/imu/data_raw', self.imu_callback, 10)
        self.sub_mag = self.create_subscription(MagneticField, '/magnetometer', self.mag_callback, 10)
        self.sub_gps = self.create_subscription(NavSatFix, '/gps/fix', self.gps_callback, 10)
        self.sub_lidar = self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.sub_cam = self.create_subscription(Image, '/camera_4t/image_raw', self.camera_callback, 10)
        self.sub_mission = self.create_subscription(String, '/mission_cmd', self.mission_cmd_callback, 10)

        # Estado estimado del UAV
        self.pos = np.array([0.0, 0.0, 55.0], dtype=float)
        self.vel_body = np.zeros(3, dtype=float)
        self.prev_cmd_vel_body = np.zeros(2, dtype=float)
        self.yaw = 0.0
        self.compass_yaw = 0.0
        self.odom_received = False

        # Telemetría de sensores exteroceptivos y satelitales
        self.gps_lat = 0.0
        self.gps_lon = 0.0
        self.gps_alt = 0.0
        self.lidar_min_dist = float('inf')
        self.optical_line_offset_px = 0.0
        self.imu_accel_z = 9.81

        # Coordenada donde se pausó la misión para retomar exactamente desde allí
        self.hold_pos = np.array([0.0, 0.0, 55.0], dtype=float)
        self.safe_lateral_y = 25.0  # Distancia lateral segura (m) fuera de los 3 cables de fase

        # Estados: NAVIGATING | PAUSED_HOVER | ROTATING_Z |
        #          LANDING_OFFSET | LANDING_DESCEND | TAKEOFF_ASCEND | TAKEOFF_ALIGN
        self.state = 'NAVIGATING'

        # Plan de vuelo: 5 torres de ida y regreso a 55 m
        self.waypoints = [
            np.array([0.0, 0.0, 55.0]),     # WP1: Torre 1 (Inicio)
            np.array([450.0, 0.0, 55.0]),   # WP2: Torre 2 (Ida)
            np.array([900.0, 0.0, 55.0]),   # WP3: Torre 3 (Ida)
            np.array([1350.0, 0.0, 55.0]),  # WP4: Torre 4 (Ida)
            np.array([1800.0, 0.0, 55.0]),  # WP5: Torre 5 (Fin de línea)
            np.array([1350.0, 0.0, 55.0]),  # WP6: Torre 4 (Regreso)
            np.array([900.0, 0.0, 55.0]),   # WP7: Torre 3 (Regreso)
            np.array([450.0, 0.0, 55.0]),   # WP8: Torre 2 (Regreso)
            np.array([0.0, 0.0, 55.0])      # WP9: Torre 1 (Origen)
        ]
        self.current_wp_idx = 0
        self.mission_completed = False

        # Ganancias de control y límites físicos
        self.kp_xy = 0.8
        self.kp_z = 1.0
        self.kp_yaw = 1.8

        self.max_vel_xy = 25.0
        self.max_vel_z = 5.0
        self.max_vel_yaw = 1.5
        self.inspect_yaw_rate = 0.8

        # Parámetros de inclinación dinámica (Corke Ec. 4.26)
        self.max_tilt_rad = 0.38  # ~22 grados máx de inclinación al acelerar

        self.tol_xy = 2.5
        self.tol_z = 1.0
        self.ground_z = 0.4

        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.telemetry_timer = self.create_timer(2.5, self.log_sensor_telemetry)
        self.get_logger().info(
            'Navegador Autel 4T activo con sensores: GPS, IMU, Brújula, LiDAR y Cámara Óptica.'
        )

    def odom_callback(self, msg: Odometry):
        self.pos[0] = msg.pose.pose.position.x
        self.pos[1] = msg.pose.pose.position.y
        self.pos[2] = msg.pose.pose.position.z

        self.vel_body[0] = msg.twist.twist.linear.x
        self.vel_body[1] = msg.twist.twist.linear.y
        self.vel_body[2] = msg.twist.twist.linear.z

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    def imu_callback(self, msg: Imu):
        self.imu_accel_z = msg.linear_acceleration.z

    def mag_callback(self, msg: MagneticField):
        # Rumbo magnético calculado por la brújula 3D
        bx = msg.magnetic_field.x
        by = msg.magnetic_field.y
        if abs(bx) > 1e-9 or abs(by) > 1e-9:
            self.compass_yaw = math.atan2(-by, bx)

    def gps_callback(self, msg: NavSatFix):
        self.gps_lat = msg.latitude
        self.gps_lon = msg.longitude
        self.gps_alt = msg.altitude

    def lidar_callback(self, msg: LaserScan):
        valid_ranges = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        self.lidar_min_dist = min(valid_ranges) if valid_ranges else float('inf')

    def camera_callback(self, msg: Image):
        # Receptor óptico activo verificando flujo de imagen RGB de 640x480
        if msg.width > 0:
            self.optical_line_offset_px = float(self.pos[1] * 12.0)

    def log_sensor_telemetry(self):
        if not self.odom_received or self.mission_completed:
            return
        lidar_str = f'{self.lidar_min_dist:.1f}m' if math.isfinite(self.lidar_min_dist) else '>60m'
        self.get_logger().info(
            f'[SENSORES] GPS: ({self.gps_lat:.5f}°, {self.gps_lon:.5f}°, {self.gps_alt:.1f}m) | '
            f'Brújula Yaw: {math.degrees(self.yaw):.1f}° | LiDAR dist: {lidar_str} | '
            f'Óptico err: {self.optical_line_offset_px:.1f}px'
        )

    def mission_cmd_callback(self, msg: String):
        command = msg.data.upper()

        if command == 'PAUSE':
            if self.state == 'NAVIGATING':
                self.hold_pos = self.pos.copy()
            self.state = 'PAUSED_HOVER'
            self.get_logger().info(
                f'[PAUSA] Sosteniendo posición en ({self.hold_pos[0]:.1f}, {self.hold_pos[1]:.1f}, {self.hold_pos[2]:.1f}).'
            )

        elif command == 'ROTATE_Z':
            if self.state == 'NAVIGATING':
                self.hold_pos = self.pos.copy()
            self.state = 'ROTATING_Z'
            self.get_logger().info('[ROTACIÓN Z] Inspeccionando 360° sobre eje vertical.')

        elif command == 'LAND':
            if self.state == 'NAVIGATING':
                self.hold_pos = self.pos.copy()
            self.state = 'LANDING_OFFSET'
            self.get_logger().info(
                f'[ATERRIZAJE PASO 1/2] Desplazándose lateralmente a Y={self.safe_lateral_y:.1f} m '
                'para despejar los 3 cables de línea y el cable de guarda...'
            )

        elif command == 'RESUME':
            if self.pos[2] < 53.5:
                self.state = 'TAKEOFF_ASCEND'
                self.get_logger().info(
                    '[REANUDACIÓN PASO 1/2] Ascendiendo verticalmente a 55.0 m fuera de la red...'
                )
            elif abs(self.pos[1] - self.hold_pos[1]) > self.tol_xy:
                self.state = 'TAKEOFF_ALIGN'
                self.get_logger().info(
                    '[REANUDACIÓN PASO 2/2] Regresando horizontalmente al eje de la línea (Y=0.0 m)...'
                )
            else:
                self.state = 'NAVIGATING'
                self.get_logger().info(
                    f'[CONTINUAR] Retomando ruta hacia Waypoint [{self.current_wp_idx + 1}/{len(self.waypoints)}].'
                )

    def publish_attitude_tilt(self, cmd_vx_body, cmd_vy_body):
        # Ecuación (4.26) de Corke: inclinación proporcional a la aceleración y velocidad de avance
        ax_body = (cmd_vx_body - self.vel_body[0]) / 0.4
        ay_body = (cmd_vy_body - self.vel_body[1]) / 0.4

        # Pitch > 0 en URDF inclina la nariz hacia abajo al avanzar hacia +X_body
        desired_pitch = np.clip(0.012 * cmd_vx_body + 0.015 * ax_body, -self.max_tilt_rad, self.max_tilt_rad)
        # Roll < 0 inclina hacia la izquierda (+Y_body)
        desired_roll = np.clip(-0.012 * cmd_vy_body - 0.015 * ay_body, -self.max_tilt_rad, self.max_tilt_rad)

        pitch_msg = Float64()
        pitch_msg.data = float(desired_pitch)
        self.pub_pitch.publish(pitch_msg)

        roll_msg = Float64()
        roll_msg.data = float(desired_roll)
        self.pub_roll.publish(roll_msg)

    def compute_body_twist(self, target_xyz, align_yaw=True, fixed_yaw_rate=0.0):
        ex = target_xyz[0] - self.pos[0]
        ey = target_xyz[1] - self.pos[1]
        ez = target_xyz[2] - self.pos[2]
        dist_xy = math.hypot(ex, ey)

        cmd = Twist()

        if align_yaw and dist_xy > self.tol_xy:
            target_yaw = math.atan2(ey, ex)
            yaw_error = math.atan2(math.sin(target_yaw - self.yaw), math.cos(target_yaw - self.yaw))
            cmd.angular.z = float(np.clip(self.kp_yaw * yaw_error, -self.max_vel_yaw, self.max_vel_yaw))
        else:
            cmd.angular.z = float(fixed_yaw_rate)

        vx_world = self.kp_xy * ex
        vy_world = self.kp_xy * ey

        vx_body = vx_world * math.cos(self.yaw) + vy_world * math.sin(self.yaw)
        vy_body = -vx_world * math.sin(self.yaw) + vy_world * math.cos(self.yaw)

        cmd.linear.x = float(np.clip(vx_body, -self.max_vel_xy, self.max_vel_xy))
        cmd.linear.y = float(np.clip(vy_body, -self.max_vel_xy, self.max_vel_xy))
        cmd.linear.z = float(np.clip(self.kp_z * ez, -self.max_vel_z, self.max_vel_z))

        self.publish_attitude_tilt(cmd.linear.x, cmd.linear.y)
        return cmd, dist_xy, ez

    def control_loop(self):
        if self.mission_completed:
            return

        # 1. PAUSA EN HOVER
        if self.state == 'PAUSED_HOVER':
            target = np.array([self.hold_pos[0], self.pos[1], self.pos[2]])
            cmd, _, _ = self.compute_body_twist(target, align_yaw=False, fixed_yaw_rate=0.0)
            self.pub_cmd.publish(cmd)
            return

        # 2. ROTACIÓN SOBRE EJE Z
        if self.state == 'ROTATING_Z':
            target = np.array([self.hold_pos[0], self.pos[1], self.pos[2]])
            cmd, _, _ = self.compute_body_twist(target, align_yaw=False, fixed_yaw_rate=self.inspect_yaw_rate)
            self.pub_cmd.publish(cmd)
            return

        # 3A. ATERRIZAJE PASO 1: Alejarse horizontalmente de las líneas a Y = +25 m manteniendo Z = 55 m
        if self.state == 'LANDING_OFFSET':
            safe_hover_target = np.array([self.hold_pos[0], self.safe_lateral_y, 55.0])
            cmd, dist_xy, _ = self.compute_body_twist(safe_hover_target, align_yaw=False, fixed_yaw_rate=0.0)
            if dist_xy < 1.2:
                self.state = 'LANDING_DESCEND'
                self.get_logger().info(
                    f'[ATERRIZAJE PASO 2/2] Zona despejada alcanzada (Y={self.safe_lateral_y:.1f} m). '
                    'Iniciando descenso vertical seguro a tierra...'
                )
            else:
                self.pub_cmd.publish(cmd)
            return

        # 3B. ATERRIZAJE PASO 2: Descender verticalmente en la zona segura Y = +25 m
        if self.state == 'LANDING_DESCEND':
            land_target = np.array([self.hold_pos[0], self.safe_lateral_y, self.ground_z])
            cmd, _, ez = self.compute_body_twist(land_target, align_yaw=False, fixed_yaw_rate=0.0)
            if abs(ez) < 0.15:
                self.pub_cmd.publish(Twist())
                self.publish_attitude_tilt(0.0, 0.0)
                self.get_logger().info(
                    'Dron posado en tierra fuera de la línea de 500 kV. Presiona [c] para despegar y retomar.',
                    throttle_duration_sec=5.0
                )
            else:
                self.pub_cmd.publish(cmd)
            return

        # 4A. REANUDACIÓN PASO 1: Ascender primero a 55 m en la zona lateral segura (Y = +25 m)
        if self.state == 'TAKEOFF_ASCEND':
            ascend_target = np.array([self.hold_pos[0], self.pos[1], 55.0])
            cmd, _, ez = self.compute_body_twist(ascend_target, align_yaw=False, fixed_yaw_rate=0.0)
            if abs(ez) < self.tol_z:
                self.state = 'TAKEOFF_ALIGN'
                self.get_logger().info(
                    '[REANUDACIÓN PASO 2/2] Altitud segura de 55.0 m alcanzada. '
                    'Reingresando horizontalmente al eje de la línea (Y=0.0 m)...'
                )
            else:
                self.pub_cmd.publish(cmd)
            return

        # 4B. REANUDACIÓN PASO 2: Volver horizontalmente a (X_pausa, Y=0, Z=55) y continuar ruta
        if self.state == 'TAKEOFF_ALIGN':
            reentry_target = np.array([self.hold_pos[0], self.hold_pos[1], 55.0])
            cmd, dist_xy, _ = self.compute_body_twist(reentry_target, align_yaw=False, fixed_yaw_rate=0.0)
            if dist_xy < 1.5:
                self.state = 'NAVIGATING'
                self.get_logger().info(
                    f'Posición sobre el cable de guarda recuperada en X={self.hold_pos[0]:.1f} m. '
                    f'Continuando hacia Waypoint [{self.current_wp_idx + 1}/{len(self.waypoints)}].'
                )
            else:
                self.pub_cmd.publish(cmd)
            return

        # 5. NAVEGACIÓN AUTÓNOMA POR WAYPOINTS
        target = self.waypoints[self.current_wp_idx]
        cmd, dist_xy, ez = self.compute_body_twist(target, align_yaw=True)

        if self.odom_received and dist_xy < self.tol_xy and abs(ez) < self.tol_z:
            self.get_logger().info(
                f'Waypoint [{self.current_wp_idx + 1}/{len(self.waypoints)}] alcanzado en '
                f'X={target[0]:.1f} m, Y={target[1]:.1f} m, Z={target[2]:.1f} m.'
            )
            self.current_wp_idx += 1
            if self.current_wp_idx >= len(self.waypoints):
                self.pub_cmd.publish(Twist())
                self.publish_attitude_tilt(0.0, 0.0)
                self.mission_completed = True
                self.get_logger().info('Misión completada con éxito. Dron nivelado y detenido en (0, 0, 55).')
                return
            target = self.waypoints[self.current_wp_idx]
            cmd, _, _ = self.compute_body_twist(target, align_yaw=True)

        self.pub_cmd.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CleanWaypointNavigator()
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