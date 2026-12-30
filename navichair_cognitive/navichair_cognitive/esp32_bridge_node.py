import math
import socket
import struct
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster


def _build_crc8_table(poly: int = 0x4D) -> List[int]:
    """Generate LDROBOT LD14 standard CRC-8 lookup table (polynomial 0x4D)."""
    table: List[int] = []
    for i in range(256):
        crc = i
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ poly) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
        table.append(crc)
    return table


CRC8_TABLE = _build_crc8_table(0x4D)
LD14_FRAME_LEN = 47


def verify_ld14_crc8(frame: bytes) -> bool:
    if len(frame) != LD14_FRAME_LEN or frame[0] != 0x54 or (frame[1] & 0x1F) != 12:
        return False
    crc = 0
    for b in frame[:46]:
        crc = CRC8_TABLE[(crc ^ b) & 0xFF]
    return crc == frame[46]


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class Esp32BridgeNode(Node):
    """
    ROS 2 Hardware Bridge for NaviChair AI:
      - Option 1 (default): Connects via Wi-Fi UDP to ESP32 (works across Windows WSL2 NAT
        automatically because this node initiates outbound UDP packets to esp32_ip:esp32_port).
      - Option 2 / Bench test (`lidar_source:=serial`): Reads LD14 directly from USB-TTL CP2102
        adapter (e.g. /dev/ttyUSB0 on Laptop or Jetson Nano).
    """

    def __init__(self):
        super().__init__("esp32_bridge_node")

        # Connection parameters
        self.declare_parameter("esp32_ip", "192.168.4.1")
        self.declare_parameter("esp32_port", 8888)
        self.declare_parameter("lidar_source", "esp32_udp")  # "esp32_udp" or "serial"
        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("serial_baud", 115200)

        # Frame & LiDAR geometry parameters
        self.declare_parameter("laser_frame_id", "laser_frame")
        self.declare_parameter("imu_frame_id", "imu_link")
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_footprint")
        self.declare_parameter("publish_odom_tf", True)
        self.declare_parameter("lidar_yaw_offset_deg", 0.0)
        self.declare_parameter("clockwise_lidar", True)
        self.declare_parameter("min_intensity", 5)
        self.declare_parameter("range_min_m", 0.12)
        self.declare_parameter("range_max_m", 8.00)
        self.declare_parameter("dry_run", False)

        self.esp32_ip = self.get_parameter("esp32_ip").value
        self.esp32_port = int(self.get_parameter("esp32_port").value)
        self.lidar_source = self.get_parameter("lidar_source").value
        self.serial_port = self.get_parameter("serial_port").value
        self.serial_baud = int(self.get_parameter("serial_baud").value)

        self.laser_frame_id = self.get_parameter("laser_frame_id").value
        self.imu_frame_id = self.get_parameter("imu_frame_id").value
        self.odom_frame_id = self.get_parameter("odom_frame_id").value
        self.base_frame_id = self.get_parameter("base_frame_id").value
        self.publish_odom_tf = bool(self.get_parameter("publish_odom_tf").value)
        self.yaw_offset_rad = math.radians(float(self.get_parameter("lidar_yaw_offset_deg").value))
        self.clockwise_lidar = bool(self.get_parameter("clockwise_lidar").value)
        self.min_intensity = int(self.get_parameter("min_intensity").value)
        self.range_min = float(self.get_parameter("range_min_m").value)
        self.range_max = float(self.get_parameter("range_max_m").value)
        self.dry_run = bool(self.get_parameter("dry_run").value)

        # Publishers & TF broadcaster
        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscribers
        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_callback, 10)
        self.create_subscription(Bool, "/emergency_stop", self.estop_callback, 10)

        # Command state
        self.cmd_lin_x = 0.0
        self.cmd_ang_z = 0.0
        self.last_cmd_time = time.monotonic()
        self.estop_active = False

        # Scan accumulator (360 bins covering [-pi, pi))
        self.num_bins = 360
        self.scan_ranges = [float("inf")] * self.num_bins
        self.scan_intensities = [0.0] * self.num_bins
        self.prev_ld14_angle_deg: Optional[float] = None
        self.accumulated_points = 0
        self.last_scan_pub_mono = time.monotonic()

        # IMU calibration & dead-reckoning odometry state (match hospital_graph Reception start)
        self.gyro_z_bias = 0.0
        self.gyro_calib_samples: List[float] = []
        self.imu_calibrated = False
        self.latest_gyro_z = 0.0
        self.has_live_imu = False

        self.odom_x = -1.8
        self.odom_y = -1.4
        self.odom_yaw = 0.0
        self.last_odom_mono = time.monotonic()

        # Diagnostics
        self.rx_udp_packets = 0
        self.lost_udp_packets = 0
        self.last_seq: Optional[int] = None
        self.valid_lidar_frames = 0
        self.bad_crc_frames = 0
        self.published_scans = 0
        self.last_rx_mono = 0.0

        # Non-blocking UDP socket for ESP32 communication
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.resolved_addr: Optional[Tuple[str, int]] = None
        self._resolve_esp32_target()

        # Optional direct USB Serial reader (CP2102 fallback / Option 2 Jetson)
        self.serial_dev = None
        self.serial_buf = bytearray()
        if self.lidar_source == "serial":
            self._open_serial_port()

        # Timers: 200 Hz UDP/Serial poll, 20 Hz cmd_vel heartbeat, 30 Hz odom, 0.2 Hz diagnostics
        self.create_timer(0.005, self.poll_io)
        self.create_timer(0.05, self.send_cmd_heartbeat)
        self.create_timer(1.0 / 30.0, self.update_and_publish_odom)
        self.create_timer(5.0, self.log_diagnostics)

        self.get_logger().info(
            f"ESP32 Bridge started | target={self.esp32_ip}:{self.esp32_port} | "
            f"lidar_source={self.lidar_source} | dry_run={self.dry_run}"
        )

    def _resolve_esp32_target(self):
        try:
            ip = socket.gethostbyname(self.esp32_ip)
            self.resolved_addr = (ip, self.esp32_port)
        except socket.gaierror as exc:
            self.get_logger().warn(f"Could not resolve ESP32 host '{self.esp32_ip}': {exc}")
            self.resolved_addr = None

    def _open_serial_port(self):
        try:
            import serial  # pyserial
            self.serial_dev = serial.Serial(self.serial_port, self.serial_baud, timeout=0.0)
            self.get_logger().info(f"Opened direct LD14 serial port {self.serial_port} @ {self.serial_baud}")
        except Exception as exc:
            self.get_logger().error(
                f"Failed to open serial port {self.serial_port}: {exc} (install python3-serial & check permissions)"
            )

    def cmd_vel_callback(self, msg: Twist):
        self.cmd_lin_x = float(msg.linear.x)
        self.cmd_ang_z = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def estop_callback(self, msg: Bool):
        self.estop_active = bool(msg.data)
        if self.estop_active:
            self.send_cmd_heartbeat()

    def send_cmd_heartbeat(self):
        if self.resolved_addr is None:
            self._resolve_esp32_target()
            if self.resolved_addr is None:
                return

        # Zero out stale cmd_vel if upstream publisher stopped (> 0.6 s) or dry_run enabled
        stale = (time.monotonic() - self.last_cmd_time) > 0.6
        if stale or self.dry_run or self.estop_active:
            lin_x, ang_z = 0.0, 0.0
        else:
            lin_x, ang_z = self.cmd_lin_x, self.cmd_ang_z

        flags = 0x01 if (self.estop_active or self.dry_run) else 0x00
        pkt = struct.pack("<4sffB", b"NCC1", lin_x, ang_z, flags)
        try:
            self.sock.sendto(pkt, self.resolved_addr)
        except OSError:
            pass

    def poll_io(self):
        # 1. Poll incoming UDP packets from ESP32
        while True:
            try:
                data, _ = self.sock.recvfrom(2048)
            except BlockingIOError:
                break
            except OSError:
                break
            self._handle_udp_packet(data)

        # 2. Poll direct USB serial port if configured (`lidar_source:=serial`)
        if self.serial_dev is not None:
            try:
                chunk = self.serial_dev.read(1024)
                if chunk:
                    self.serial_buf.extend(chunk)
                    self._consume_serial_buffer()
            except Exception:
                pass

    def _consume_serial_buffer(self):
        while len(self.serial_buf) >= LD14_FRAME_LEN:
            if self.serial_buf[0] != 0x54 or (self.serial_buf[1] & 0x1F) != 12:
                del self.serial_buf[0]
                continue
            candidate = bytes(self.serial_buf[:LD14_FRAME_LEN])
            if verify_ld14_crc8(candidate):
                del self.serial_buf[:LD14_FRAME_LEN]
                self._process_ld14_frame(candidate)
            else:
                self.bad_crc_frames += 1
                del self.serial_buf[0]

    def _handle_udp_packet(self, data: bytes):
        if len(data) < 23 or data[:4] != b"NCL1":
            return

        self.last_rx_mono = time.monotonic()
        self.rx_udp_packets += 1

        seq, _esp_ms, ax, ay, az, gx, gy, gz, flags_count = struct.unpack("<IH6hB", data[4:23])

        if self.last_seq is not None:
            expected = (self.last_seq + 1) & 0xFFFFFFFF
            if seq > expected and (seq - expected) < 1000:
                self.lost_udp_packets += (seq - expected)
        self.last_seq = seq

        imu_valid = bool(flags_count & 0x80)
        frame_count = flags_count & 0x7F

        if imu_valid:
            self._process_imu_raw(ax, ay, az, gx, gy, gz)

        if self.lidar_source == "esp32_udp":
            offset = 23
            for _ in range(frame_count):
                if offset + LD14_FRAME_LEN > len(data):
                    break
                frame = data[offset: offset + LD14_FRAME_LEN]
                offset += LD14_FRAME_LEN
                if verify_ld14_crc8(frame):
                    self.valid_lidar_frames += 1
                    self._process_ld14_frame(frame)
                else:
                    self.bad_crc_frames += 1

    def _process_imu_raw(self, ax: int, ay: int, az: int, gx: int, gy: int, gz: int):
        # MPU-6050 sensitivities at +/-2g (16384 LSB/g) and +/-250 deg/s (131 LSB/(deg/s))
        accel_scale = 9.80665 / 16384.0
        gyro_scale = math.radians(1.0 / 131.0)

        gx_rad = gx * gyro_scale
        gy_rad = gy * gyro_scale
        gz_rad = gz * gyro_scale

        # Auto-calibrate stationary gyro Z bias over first 40 samples
        if not self.imu_calibrated:
            if abs(self.cmd_lin_x) < 0.01 and abs(self.cmd_ang_z) < 0.01:
                self.gyro_calib_samples.append(gz_rad)
                if len(self.gyro_calib_samples) >= 40:
                    self.gyro_z_bias = sum(self.gyro_calib_samples) / len(self.gyro_calib_samples)
                    self.imu_calibrated = True
                    self.get_logger().info(f"MPU-6050 gyro calibrated (bias={self.gyro_z_bias:.4f} rad/s)")
            return

        self.latest_gyro_z = gz_rad - self.gyro_z_bias
        self.has_live_imu = True

        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = self.imu_frame_id
        imu_msg.orientation = yaw_to_quaternion(self.odom_yaw)
        imu_msg.angular_velocity.x = gx_rad
        imu_msg.angular_velocity.y = gy_rad
        imu_msg.angular_velocity.z = self.latest_gyro_z
        imu_msg.linear_acceleration.x = ax * accel_scale
        imu_msg.linear_acceleration.y = ay * accel_scale
        imu_msg.linear_acceleration.z = az * accel_scale
        self.imu_pub.publish(imu_msg)

    def _process_ld14_frame(self, frame: bytes):
        # Unpack header: 0x54, ver_len, speed (uint16), start_angle (uint16 in 0.01 deg)
        _hdr, _ver, _speed, start_hundredths = struct.unpack_from("<BBHH", frame, 0)
        end_hundredths, _timestamp = struct.unpack_from("<HH", frame, 42)

        start_deg = (start_hundredths % 36000) / 100.0
        end_deg = (end_hundredths % 36000) / 100.0

        diff_deg = end_deg - start_deg
        if diff_deg < 0.0:
            diff_deg += 360.0
        step_deg = diff_deg / 11.0

        for i in range(12):
            dist_mm, intensity = struct.unpack_from("<HB", frame, 6 + i * 3)
            angle_deg = (start_deg + i * step_deg) % 360.0

            # Detect 360 -> 0 revolution wraparound to publish completed scan
            if (
                self.prev_ld14_angle_deg is not None
                and angle_deg < 90.0
                and self.prev_ld14_angle_deg > 270.0
                and self.accumulated_points >= 120
            ):
                self._publish_scan()

            self.prev_ld14_angle_deg = angle_deg

            if dist_mm == 0 or intensity < self.min_intensity:
                continue

            dist_m = dist_mm / 1000.0
            if not (self.range_min <= dist_m <= self.range_max):
                continue

            # Convert LD14 angle (clockwise) into ROS right-hand rule (counter-clockwise, [-pi, pi))
            angle_rad = math.radians(-angle_deg if self.clockwise_lidar else angle_deg) + self.yaw_offset_rad
            # Wrap into [-pi, pi)
            angle_rad = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi

            bin_idx = int(((angle_rad + math.pi) / (2.0 * math.pi)) * self.num_bins)
            bin_idx = max(0, min(self.num_bins - 1, bin_idx))

            if dist_m < self.scan_ranges[bin_idx]:
                self.scan_ranges[bin_idx] = dist_m
                self.scan_intensities[bin_idx] = float(intensity)
            self.accumulated_points += 1

    def _publish_scan(self):
        now_mono = time.monotonic()
        scan_dt = max(0.05, min(0.5, now_mono - self.last_scan_pub_mono))
        self.last_scan_pub_mono = now_mono

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.laser_frame_id
        msg.angle_min = -math.pi
        msg.angle_max = math.pi - (2.0 * math.pi / self.num_bins)
        msg.angle_increment = (2.0 * math.pi) / self.num_bins
        msg.time_increment = scan_dt / self.num_bins
        msg.scan_time = scan_dt
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = list(self.scan_ranges)
        msg.intensities = list(self.scan_intensities)

        self.scan_pub.publish(msg)
        self.published_scans += 1

        # Reset accumulator for next revolution
        self.scan_ranges = [float("inf")] * self.num_bins
        self.scan_intensities = [0.0] * self.num_bins
        self.accumulated_points = 0

    def update_and_publish_odom(self):
        now_mono = time.monotonic()
        dt = min(0.1, max(0.0, now_mono - self.last_odom_mono))
        self.last_odom_mono = now_mono

        stale = (now_mono - self.last_cmd_time) > 0.6
        v = 0.0 if (stale or self.dry_run or self.estop_active) else self.cmd_lin_x

        # Prefer real MPU-6050 yaw rate when available; fall back to commanded angular.z
        if self.has_live_imu:
            w = self.latest_gyro_z if abs(self.latest_gyro_z) > 0.015 else 0.0
        else:
            w = 0.0 if (stale or self.dry_run or self.estop_active) else self.cmd_ang_z

        self.odom_yaw = (self.odom_yaw + w * dt + math.pi) % (2.0 * math.pi) - math.pi
        self.odom_x += v * math.cos(self.odom_yaw) * dt
        self.odom_y += v * math.sin(self.odom_yaw) * dt

        stamp = self.get_clock().now().to_msg()
        quat = yaw_to_quaternion(self.odom_yaw)

        if self.publish_odom_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame_id
            tf_msg.child_frame_id = self.base_frame_id
            tf_msg.transform.translation.x = self.odom_x
            tf_msg.transform.translation.y = self.odom_y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation = quat
            self.tf_broadcaster.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation = quat
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

    def log_diagnostics(self):
        connected = (time.monotonic() - self.last_rx_mono) < 2.0
        total_udp = self.rx_udp_packets + self.lost_udp_packets
        loss_pct = (100.0 * self.lost_udp_packets / total_udp) if total_udp > 0 else 0.0

        if self.lidar_source == "esp32_udp" and not connected:
            self.get_logger().warn(
                f"Waiting for ESP32 UDP reply from {self.esp32_ip}:{self.esp32_port} ... "
                "(Verify ESP32 Serial Monitor IP & same Wi-Fi hotspot)"
            )
        else:
            self.get_logger().info(
                f"[Link OK] scans_pub={self.published_scans} | ld14_frames={self.valid_lidar_frames} "
                f"(crc_err={self.bad_crc_frames}) | udp_rx={self.rx_udp_packets} (loss={loss_pct:.1f}%) | "
                f"imu={'OK' if self.has_live_imu else 'N/A'}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
