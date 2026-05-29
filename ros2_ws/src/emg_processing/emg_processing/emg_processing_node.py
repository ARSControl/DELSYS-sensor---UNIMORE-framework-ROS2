#!/usr/bin/env python3
"""
ROS 2 Node: emg_processing_node
TCP Port 9002 — processes three types of structured messages sequentially:

  1. INFO  { "DataType": "INFO", "SensorID": X }
           → Dynamically initializes and caches the ROS 2 publisher: /emgX

  2. MVC   { "DataType": "MVC",  "SensorID": X, "MVC": value }
           → Registers the calibration profile for envelope normalization

  3. EMG   { "DataType": "EMG",  "SensorID": X,
             "TimeStamp": t, "DataValue": v }
           → Dispatches to /emgX with data_value normalized into the [0.0, 1.0] envelope boundary
             (computed as: data_value / MVC, clamped to a maximum ceiling of 1.0)
"""

import rclpy
from rclpy.node import Node
import socket
import threading
import json

from delsys_interfaces.msg import DelsysSensorData


class EMGProcessingNode(Node):

    def __init__(self, port: int = 9002):
        super().__init__('emg_processing_node')
        self.port = port
        self.lock = threading.Lock()

        # Dynamic mapping registers: sensor_id -> rclpy.Publisher
        self.publishers_ = {}
        # Calibration state tracking lookup: sensor_id -> float (MVC threshold, default 1.0 = fallback bypass normalization)
        self.mvc_map = {}

        # Initialize synchronous multi-threaded TCP network stack on Port 9002
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(('0.0.0.0', self.port))
        self.server.listen()
        self.get_logger().info(f'EMG server in ascolto su porta {self.port}')

        # Fire up background network socket acceptance lifecycle thread
        threading.Thread(target=self._accept_loop, daemon=True).start()

    # ------------------------------------------------------------------
    # Thread-Safe Memory Access Helpers
    # ------------------------------------------------------------------

    def _get_publisher(self, sensor_id: int):
        """Thread-safe instantiation and lookup engine for ROS 2 publishing channels."""
        with self.lock:
            if sensor_id not in self.publishers_:
                topic = f'/emg{sensor_id}'
                self.publishers_[sensor_id] = self.create_publisher(DelsysSensorData, topic, 200)
                self.get_logger().info(f'Dynamic resource allocation: Publisher initialized on target interface -> {topic}')
            return self.publishers_[sensor_id]

    def _set_mvc(self, sensor_id: int, mvc: float):
        """Thread-safe write accessor for updates to Maximum Voluntary Contraction (MVC) maps."""
        with self.lock:
            # Shield division pipeline routines against mathematical division-by-zero crashes
            self.mvc_map[sensor_id] = mvc if mvc > 0.0 else 1.0

    def _get_mvc(self, sensor_id: int) -> float:
        """Thread-safe read accessor querying active calibration scalar variables."""
        with self.lock:
            return self.mvc_map.get(sensor_id, 1.0)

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

                # Delimit continuous network bytes into separated structural JSON strings
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = json.loads(line)
                        dtype = msg.get('DataType', '')
                        sensor_id = int(msg['SensorID'])

                        # 1. INFO Frame Processing → Dynamically allocate publisher nodes
                        if dtype == 'INFO':
                            self._get_publisher(sensor_id)
                            self.get_logger().info(f'INFO Handshake: Routing destination /emg{sensor_id} validated and active.')

                        # 2. MVC Frame Processing → Update normalization scaling lookup databases
                        elif dtype == 'MVC':
                            mvc = float(msg['MVC'])
                            self._set_mvc(sensor_id, mvc)
                            self.get_logger().info(f'MVC Profile Registry Update: SensorID={sensor_id}, MVC Scalar Limit={mvc:.6f}')

                        # 3. EMG Frame Processing → Absolute normalization filtering and message dispatch
                        elif dtype == 'EMG':
                            pub = self._get_publisher(sensor_id)
                            mvc = self._get_mvc(sensor_id)
                            raw = float(msg['DataValue'])

                            # Standardize raw voltage entries into absolute envelope maps bounded inside [0.0, 1.0]
                            normalized = min(abs(raw) / mvc, 1.0)

                            ros_msg = DelsysSensorData()
                            ros_msg.header.stamp = self.get_clock().now().to_msg()
                            ros_msg.data_type = 'EMG'
                            ros_msg.guid = ''
                            ros_msg.time_stamp = float(msg['TimeStamp'])
                            ros_msg.data_value = normalized
                            pub.publish(ros_msg)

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
    node = EMGProcessingNode(port=9002)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()