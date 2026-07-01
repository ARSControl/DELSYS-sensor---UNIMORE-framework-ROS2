#!/usr/bin/env python3

"""
ROS 2 Node: ReadDataNode
Description: This node acts as an asynchronous TCP server that receives JSON-encoded 
             biomedical data from a Delsys Hardware Bridge. It maps unique hardware 
             GUIDs to logical sensor IDs and publishes the data to specific ROS 2 topics.
"""

import rclpy
from rclpy.node import Node
import asyncio
import json
import os

# Import custom message types defined in the delsys_interfaces package
from delsys_interfaces.msg import DelsysSensorData, DelsysSensorInfo

# This class defines a ROS2 node that reads data from TCP sockets and publishes it to ROS2 topics.
class ReadDataNode(Node):
    def __init__(self):
        """
        Initializes the node, declares parameters, and sets up publishers and mappings.
        """
        super().__init__('read_data_node')

        # --- PARAMETER DECLARATION ---
        self.declare_parameter('timer_value', 60)
        self.declare_parameter('timer_flag', False)
        self.declare_parameter('num_sensors', 2)

        self.timer_duration = self.get_parameter('timer_value').get_parameter_value().integer_value
        self.flag_timer = self.get_parameter('timer_flag').get_parameter_value().bool_value
        self.num_sensors = self.get_parameter('num_sensors').get_parameter_value().integer_value

        self.get_logger().info(f"Timer flag: {self.flag_timer}, Timer duration: {self.timer_duration}s, Number of sensors: {self.num_sensors}")

        # Configurable sensor GUID 
        self.declare_parameter('emg_guid', '')
        self.declare_parameter('acc_guid', '')
        self.declare_parameter('gyro_guid', '')
        self.emg_guid = self.get_parameter('emg_guid').get_parameter_value().string_value
        self.acc_guid = self.get_parameter('acc_guid').get_parameter_value().string_value
        self.gyro_guid = self.get_parameter('gyro_guid').get_parameter_value().string_value

        # --- MAPPING CONFIGURATION ---
        self.port_type_map = {
            9001: 'info',  
            9002: 'emg',   
            9003: 'acc',   
            9004: 'gyro',  
        }

        self.component_to_sensor_id = self.load_component_map()
        
        self.get_logger().info("Component ID map -> Fixed Component ID initialized.")
        self.guid_to_component_id = {}
        self.get_logger().info("GUID map -> Dynamic sensor ID inizialized.")

        # --- PUBLISHER INITIALIZATION ---
        self.port_publishers = {}  
        self.data_publishers = {}  
        self.servers = []          

        data_types = ['emg', 'acc', 'gyro']

        for data_type in data_types:
            for sensor_id in range(1, self.num_sensors + 1):
                topic_name = f"{data_type}{sensor_id}" 
                key = (data_type, sensor_id)
                self.data_publishers[key] = self.create_publisher(DelsysSensorData, topic_name, 1000) 
                self.get_logger().info(f"Created publisher for topic: {topic_name}")

        for port, data_type in self.port_type_map.items():
            if data_type == 'info':
                self.port_publishers[port] = self.create_publisher(DelsysSensorInfo, 'info_data', 1000)
                self.get_logger().info(f"Created publisher for topic: info_data (Porta {port})")
            else:
                self.port_publishers[port] = None

    async def start(self):
        await self.start_servers()
        asyncio.create_task(self.spin_ros())

    async def spin_ros(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)   
            await asyncio.sleep(0)

    @staticmethod
    def norm_guid(guid) -> str:
        return str(guid).strip().lower().strip('{}')

    def load_component_map(self):
        app_root = os.environ.get(
            "DELSYS_APP_ROOT",
            os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, os.pardir, os.pardir))
        )
        config_path = os.environ.get("SENSOR_CONFIG_PATH", os.path.join(app_root, "config", "sensors.json"))

        try:
            with open(config_path, "r") as f:
                raw = json.load(f)
        except FileNotFoundError:
            self.get_logger().warn(
                f"Sensor config not found at {config_path}; legacy component GUID mapping is empty."
            )
            return {}
        except json.JSONDecodeError:
            self.get_logger().warn(
                f"Sensor config at {config_path} is invalid; legacy component GUID mapping is empty."
            )
            return {}

        mapping = {}
        for entry in raw.get("sensors", []):
            guid_prefix = self.norm_guid(entry.get("guid_prefix", entry.get("guid", "")))
            sensor_id = entry.get("sensor_id")
            if guid_prefix and isinstance(sensor_id, int):
                mapping[guid_prefix] = sensor_id
        return mapping

    def sensor_id_from_component(self, component_id):
        component_norm = self.norm_guid(component_id)
        for prefix, sensor_id in self.component_to_sensor_id.items():
            if component_norm.startswith(prefix):
                return sensor_id
        return None

    def publish_info_data(self, port, msg):
        component_id = msg.get('Sensor') 
        guid = msg.get('GUID') 

        if component_id and guid:
            if self.guid_to_component_id.get(guid) != component_id:
                self.guid_to_component_id[guid] = component_id
                sensor_id = self.sensor_id_from_component(component_id)
                if sensor_id is not None:
                    self.get_logger().info(f"[MAPPING] GUID {guid} mapped on Component {component_id} -> Sensor ID {sensor_id}")
                else:
                    self.get_logger().warn(f"[MAPPING] GUID {guid} mapped on Component {component_id}, but Component ID not mapped.")

        ros_msg = DelsysSensorInfo()
        ros_msg.sensor = component_id if component_id is not None else '' 
        ros_msg.channel = msg.get('Channel', '')
        ros_msg.guid = guid if guid is not None else ''
        ros_msg.data_type = msg.get('DataType', '')
        self.port_publishers[port].publish(ros_msg)
        self.get_logger().info(f"[PORT {port}] Published info: {msg}")

    def publish_data(self, port, msg):
        guid = msg.get('GUID')
        data_type = msg.get('DataType', '').lower() 
        
        if not guid or not data_type:
            return
        
        component_id = self.guid_to_component_id.get(guid)
        if component_id is None:
            return
            
        sensor_id = self.sensor_id_from_component(component_id)
        if sensor_id is None or not (1 <= sensor_id <= self.num_sensors):
            return

        upper_data_type = data_type.upper()
        if upper_data_type not in ['EMG', 'ACC', 'GYRO']:
            return
        
        publisher_key = (data_type, sensor_id)
        publisher = self.data_publishers.get(publisher_key)

        if publisher:
            ros_msg = DelsysSensorData()
            ros_msg.header.stamp = self.get_clock().now().to_msg()
            ros_msg.data_type = upper_data_type
            ros_msg.guid = guid
            ros_msg.time_stamp = msg['TimeStamp']
            ros_msg.data_value = msg['DataValue']
            publisher.publish(ros_msg)

    async def start_servers(self):
        for port, data_type in self.port_type_map.items():
            server = await asyncio.start_server(
                self._make_handler(port, data_type),
                host='0.0.0.0',
                port=port
            )
            self.servers.append(server)
            self.get_logger().info(f"[PORT {port}] Async TCP server started for {data_type.upper()} data")

    def _make_handler(self, port, data_type):
        async def handler(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
            addr = writer.get_extra_info('peername')
            self.get_logger().info(f"[PORT {port}] New connection from {addr}")
            try:
                while True:
                    data = await reader.readline()
                    if not data:
                        break
                    msg_str = data.decode('utf-8').strip()
                    msg = json.loads(msg_str)

                    if not isinstance(msg, dict):
                        continue

                    if data_type == 'info':
                        self.publish_info_data(port, msg)
                    else:
                        self.publish_data(port, msg) 

            except Exception as e:
                self.get_logger().error(f"[PORT {port}] Error with client {addr}: {e}")
            finally:
                writer.close()
                await writer.wait_closed()
        return handler
    
    def destroy_node(self):
        for server in self.servers:
            server.close()
        return super().destroy_node()

async def main_loop():
    while rclpy.ok():
        await asyncio.sleep(0.1)

async def main_async():
    rclpy.init()
    node = ReadDataNode()
    await node.start()

    try:
        if node.flag_timer:
            await asyncio.wait_for(main_loop(), timeout=float(node.timer_duration))
        else:
            await main_loop()
    except (asyncio.CancelledError, asyncio.TimeoutError):
        node.get_logger().info("Shutting down.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

def main():
    try:
        asyncio.run(main_async())
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()
