#!/usr/bin/env python3
"""
ROS 2 Node: imu_processing_node
TCP Port 9001 — Mirrors the architectural design of emg_processing_node.

Processes three main categories of structured incoming messages:

  1. INFO  { "DataType": "INFO", "SensorID": X }
           → Dynamically instantiates 6 distinct ROS 2 topic publishers:
             /accxX  /accyX  /acczX
             /gyroxX /gyroyX /gyrozX

  2. IMU_CALIB { "DataType": "IMU_CALIB" }
           → Publishes a boolean 'True' value onto the /imu_calibration_trigger topic.
             The downstream drone_controller captures this trigger to record baseline acc_ref profiles.

  3. Data  { "DataType": "ACC_X"|"ACC_Y"|...|"GYRO_Z",
             "SensorID": X, "TimeStamp": t, "DataValue": v }
           → Publishes structural metrics directly onto the corresponding mapped sensor topic.
"""

import rclpy
from rclpy.node import Node
import socket
import threading
import json

from std_msgs.msg import Bool
from delsys_interfaces.msg import DelsysSensorData

# Mapping: Hardware Data Type String → Topic Nomenclature Suffix
DTYPE_TO_TOPIC = {
    'ACC_X':  'accx',
    'ACC_Y':  'accy',
    'ACC_Z':  'accz',
    'GYRO_X': 'gyrox',
    'GYRO_Y': 'gyroy',
    'GYRO_Z': 'gyroz',
}

class IMUProcessingNode(Node):

    def __init__(self, port: int = 9001):
        super().__init__('imu_processing_node')
        self.port = port
        self.lock = threading.Lock()

        # Dynamic memory allocation map: (sensor_id, dtype) tuple -> rclpy.Publisher instance
        self.publishers_ = {}

        # Outgoing signal interface dedicated to broadcast hardware IMU calibration sequences
        self.calib_pub = self.create_publisher(Bool, '/imu_calibration_trigger', 10)
 
        # Configure synchronous, multi-threaded TCP network sockets bound to Port 9001
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(('0.0.0.0', self.port))
        self.server.listen()
        self.get_logger().info(f'IMU Server active and listening on TCP port: {self.port}')

        # Fire up parallel connection monitoring lifecycle thread
        threading.Thread(target=self._accept_loop, daemon=True).start()

    # ------------------------------------------------------------------
    # Publisher
    # ------------------------------------------------------------------

    def _get_publisher(self, sensor_id: int, dtype: str):
        """
        Thread-safe dynamic publisher look-up engine.
        Allocates /accxX, /gyroyX, etc. at the receipt of the initial unique message frame,
        then recycles that cached instance for subsequent pipelines.
        """
        key = (sensor_id, dtype)
        with self.lock:
            if key not in self.publishers_:
                suffix = DTYPE_TO_TOPIC.get(dtype)
                if suffix is None:
                    return None
                topic = f'/{suffix}{sensor_id}'
                self.publishers_[key] = self.create_publisher(
                    DelsysSensorData, topic, 200
                )
                self.get_logger().info(f'Dynamic resource allocation: Publisher initialized on target interface -> {topic}')
            return self.publishers_[key]

    def _create_all_publishers(self, sensor_id: int):
        """Pre-emptively provisions all 6 coordinate axis publishers upon parsing an INFO frame."""
        for dtype in DTYPE_TO_TOPIC:
            self._get_publisher(sensor_id, dtype)

    # ------------------------------------------------------------------
    # Server TCP
    # ------------------------------------------------------------------

    def _accept_loop(self):
        while rclpy.ok():
            try:
                conn, addr = self.server.accept()
                self.get_logger().info(f'Hardware bridge network device connection accepted from: {addr}')
                threading.Thread(
                    target=self._handle_client,
                    args=(conn,),
                    daemon=True
                ).start()
            except Exception as e:
                if rclpy.ok():
                    self.get_logger().error(f'Accept error: {e}')

    def _handle_client(self, conn):
        buffer = ''
        with conn:
            while rclpy.ok():
                try:
                    data = conn.recv(4096)
                except Exception:
                    break
                if not data:
                    break

                buffer += data.decode('utf-8', errors='replace')

                # Segment uninterrupted stream bytes into individual line-break delimited entries
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = json.loads(line)
                        dtype     = msg.get('DataType', '')

                       # 1. INFO Frame Processing → Bulk provision all 6 telemetry publishing outputs
                        if dtype == 'INFO':
                            sensor_id = int(msg['SensorID'])
                            self._create_all_publishers(sensor_id)
                            self.get_logger().info(
                                f'INFO Handshake: IMU tracking topics successfully generated for SensorID={sensor_id} '
                                f'(/accx{sensor_id} through /gyroz{sensor_id})'
                            )
 
                        # 2. IMU_CALIB Frame Processing → Forward downstream calibration trigger to the drone controller
                        elif dtype == 'IMU_CALIB':
                            trigger = Bool()
                            trigger.data = True
                            self.calib_pub.publish(trigger)
                            self.get_logger().info(
                                'IMU_CALIB instruction processed → Dispatched signal frame out on topic: /imu_calibration_trigger'
                            )

                        # 3. IMU Metrics Frame Processing → Extract payload values and publish to target coordinate topic
                        elif dtype in DTYPE_TO_TOPIC:
                            sensor_id = int(msg['SensorID'])
                            pub = self._get_publisher(sensor_id, dtype)
                            if pub is None:
                                continue
 
                            ros_msg = DelsysSensorData()
                            ros_msg.header.stamp = self.get_clock().now().to_msg()
                            ros_msg.data_type    = dtype
                            ros_msg.guid         = ''
                            ros_msg.time_stamp   = float(msg['TimeStamp'])
                            ros_msg.data_value   = float(msg['DataValue'])
                            pub.publish(ros_msg)

                        if dtype not in DTYPE_TO_TOPIC:
                            continue

                    except (KeyError, ValueError, json.JSONDecodeError) as e:
                        self.get_logger().error(f'Parse error: {e} | "{line[:80]}"')

    def destroy_node(self):
        """Clean shutdown block intercepting and releasing system sockets."""
        try:
            self.server.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = IMUProcessingNode(port=9001)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()