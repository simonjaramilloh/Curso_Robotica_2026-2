#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField, NavSatFix, LaserScan, Image


class SensorMonitor(Node):
    def __init__(self):
        super().__init__('sensor_monitor')

        # Si deseas omitir el procesamiento de cámara por ahora, pon SHOW_CAMERA = False
        self.show_camera = True

        self.imu_rpy = (0.0, 0.0, 0.0)
        self.imu_acc = (0.0, 0.0, 0.0)
        self.mag_uT = (0.0, 0.0, 0.0)
        self.mag_heading_deg = 0.0
        self.gps_lla = (0.0, 0.0, 0.0)
        self.lidar_min = float('inf')
        self.lidar_count = 0
        self.cam_info = 'OMITIDA' if not self.show_camera else 'SIN DATOS'

        self.create_subscription(Imu, '/imu/data_raw', self.imu_cb, 10)
        self.create_subscription(MagneticField, '/magnetometer', self.mag_cb, 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.gps_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.lidar_cb, 10)
        if self.show_camera:
            self.create_subscription(Image, '/camera_4t/image_raw', self.cam_cb, 10)

        self.create_timer(1.0, self.print_summary)
        self.get_logger().info('Monitor de sensores iniciado (1 Hz).')

    @staticmethod
    def quat_to_rpy(q):
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

    def imu_cb(self, msg: Imu):
        self.imu_rpy = self.quat_to_rpy(msg.orientation)
        self.imu_acc = (
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        )

    def mag_cb(self, msg: MagneticField):
        # Gazebo publica en Teslas; convertimos a microTeslas (uT)
        mx = msg.magnetic_field.x * 1e6
        my = msg.magnetic_field.y * 1e6
        mz = msg.magnetic_field.z * 1e6
        self.mag_uT = (mx, my, mz)
        if abs(mx) > 1e-9 or abs(my) > 1e-9:
            self.mag_heading_deg = math.degrees(math.atan2(-my, mx))

    def gps_cb(self, msg: NavSatFix):
        self.gps_lla = (msg.latitude, msg.longitude, msg.altitude)

    def lidar_cb(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        self.lidar_count = len(valid)
        self.lidar_min = min(valid) if valid else float('inf')

    def cam_cb(self, msg: Image):
        self.cam_info = f'{msg.width}x{msg.height} ({msg.encoding})'

    def print_summary(self):
        r, p, y = self.imu_rpy
        ax, ay, az = self.imu_acc
        mx, my, mz = self.mag_uT
        lat, lon, alt = self.gps_lla
        lidar_str = f'{self.lidar_min:.2f} m ({self.lidar_count} pts)' if math.isfinite(self.lidar_min) else f'Sin eco ({self.lidar_count} pts)'

        print('\n--- TELEMETRÍA DE SENSORES (AUTEL EVO MAX 4T) ---')
        print(f'1. IMU        | RPY: ({r:+.1f}°, {p:+.1f}°, {y:+.1f}°) | Acc: ({ax:+.2f}, {ay:+.2f}, {az:+.2f}) m/s²')
        print(f'2. Brújula/Mag| B: ({mx:+.1f}, {my:+.1f}, {mz:+.1f}) uT | Rumbo: {self.mag_heading_deg:+.1f}°')
        print(f'3. GPS        | Lat: {lat:.6f}°, Lon: {lon:.6f}°, Alt: {alt:.1f} m')
        print(f'4. LiDAR      | Dist. mín: {lidar_str}')
        print(f'5. Cámara 4T  | {self.cam_info}')


def main(args=None):
    rclpy.init(args=args)
    node = SensorMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
