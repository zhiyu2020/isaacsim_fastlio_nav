#!/usr/bin/env python3
"""
H1 ROS2 Bridge Node (Python 3.12)
===================================
Receives RTX LiDAR + IMU data from Isaac Sim via TCP, publishes to ROS2.
Adapted from fastlio_sim for H1: publishes TF with pelvis as parent frame.

Protocol (JSON lines over TCP):
  {"type":"lidar","ts_ns":...,"n":...,"pts_b64":"..."}
  {"type":"imu","ts_ns":...,"ang":[x,y,z],"acc":[x,y,z]}
  {"type":"tf","lidar_offset":[...],"imu_offset":[...]}

Usage:
  source /opt/ros/jazzy/setup.bash
  python3 h1_ros2_bridge.py [--port 9876]
"""

import socket, json, base64, sys, time, threading
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField, Imu
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class H1SensorBridge(Node):
    def __init__(self):
        super().__init__("h1_sensor_bridge")

        # Publishers
        self.pub_pc2 = self.create_publisher(PointCloud2, "/livox/lidar/pointcloud", 10)
        self.pub_imu = self.create_publisher(Imu, "/imu/data", 100)
        # NOTE: do NOT publish to /imu here. /imu is the H1 controller's input and
        # must come from Isaac's action-graph IMU (same sim-time base as /joint_states).
        # This bridge's IMU uses a different, accumulated timebase and breaks the
        # controller's TimeSynchronizer. Keep Fast-LIO IMU on /imu/data only.
        self.tf_bc = TransformBroadcaster(self)

        # LiDAR field definitions (xyz + intensity)
        self._pc_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        # Stats
        self._lidar_count = 0
        self._imu_count = 0
        self._last_report = time.time()

        self.get_logger().info("H1 Sensor Bridge ready")
        self.get_logger().info("  Pub: /livox/lidar/pointcloud, /imu/data")
        self.get_logger().info("  TF: pelvis -> livox_frame, pelvis -> imu_frame")

    def handle_message(self, data):
        try:
            msg = json.loads(data)
            mtype = msg.get("type")
            if mtype == "lidar":
                self._publish_lidar(msg)
                self._lidar_count += 1
            elif mtype == "imu":
                self._publish_imu(msg)
                self._imu_count += 1
            elif mtype == "tf":
                self._publish_tf(msg)
        except Exception as e:
            self.get_logger().error(f"Message error: {e}")

        now = time.time()
        if now - self._last_report > 5.0:
            self.get_logger().info(
                f"LiDAR: {self._lidar_count} frames, IMU: {self._imu_count} msgs"
            )
            self._last_report = now

    def _publish_lidar(self, msg):
        n = msg["n"]
        if n == 0:
            return
        raw = base64.b64decode(msg["pts_b64"])
        pts = np.frombuffer(raw, dtype=np.float32).reshape(-1, 3)
        n = len(pts)
        if n == 0:
            return
        pts_4 = np.column_stack([pts, np.full((n, 1), 128.0, dtype=np.float32)])

        pc2 = PointCloud2()
        pc2.header = Header(frame_id="livox_frame")
        pc2.header.stamp.sec = msg["ts_ns"] // 1_000_000_000
        pc2.header.stamp.nanosec = msg["ts_ns"] % 1_000_000_000
        pc2.height = 1
        pc2.width = n
        pc2.fields = self._pc_fields
        pc2.point_step = 16
        pc2.row_step = 16 * n
        pc2.is_dense = True
        pc2.data = pts_4.tobytes()
        self.pub_pc2.publish(pc2)

    def _publish_imu(self, msg):
        imu = Imu()
        imu.header = Header(frame_id="imu_frame")
        imu.header.stamp.sec = msg["ts_ns"] // 1_000_000_000
        imu.header.stamp.nanosec = msg["ts_ns"] % 1_000_000_000
        ang = msg["ang"]
        acc = msg["acc"]
        imu.angular_velocity.x = ang[0]
        imu.angular_velocity.y = ang[1]
        imu.angular_velocity.z = ang[2]
        imu.linear_acceleration.x = acc[0]
        imu.linear_acceleration.y = acc[1]
        imu.linear_acceleration.z = acc[2]
        imu.angular_velocity_covariance = [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01]
        imu.linear_acceleration_covariance = [0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1]
        self.pub_imu.publish(imu)
        # (removed) do not republish to /imu — see publisher setup note above.

    def _publish_tf(self, msg):
        now = self.get_clock().now().to_msg()

        # pelvis -> livox_frame
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "pelvis"
        t.child_frame_id = "livox_frame"
        off = msg.get("lidar_offset", [0.3, 0.0, 0.8])
        t.transform.translation.x = off[0]
        t.transform.translation.y = off[1]
        t.transform.translation.z = off[2]
        t.transform.rotation.w = 1.0
        self.tf_bc.sendTransform(t)

        # pelvis -> imu_frame
        t2 = TransformStamped()
        t2.header.stamp = now
        t2.header.frame_id = "pelvis"
        t2.child_frame_id = "imu_frame"
        off2 = msg.get("imu_offset", [0.0, 0.0, 0.4])
        t2.transform.translation.x = off2[0]
        t2.transform.translation.y = off2[1]
        t2.transform.translation.z = off2[2]
        t2.transform.rotation.w = 1.0
        self.tf_bc.sendTransform(t2)


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 9876

    rclpy.init(args=sys.argv)
    node = H1SensorBridge()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", port))
    server.listen(1)
    node.get_logger().info(f"TCP server listening on 127.0.0.1:{port}")

    conn, addr = server.accept()
    node.get_logger().info(f"Isaac Sim connected from {addr}")

    spin_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    buf = b""
    try:
        while True:
            data = conn.recv(65536)
            if not data:
                break
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if line.strip():
                    node.handle_message(line.decode("utf-8"))
    except KeyboardInterrupt:
        pass
    finally:
        conn.close()
        server.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
