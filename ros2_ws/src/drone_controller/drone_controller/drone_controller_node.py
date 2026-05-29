#!/usr/bin/env python3
"""
ROS 2 Node: drone_controller_node
TCP Port 9003 — receives data packets from the external hardware bridge:

  INFO            { "DataType": "INFO", "SensorID": X, "Role": "EMG"|"IMU" }
                  → Dynamically instantiates ROS 2 subscribers: /emgX or /accxX.../gyrozX

  MVC             { "DataType": "MVC", "SensorID": X, "MVC": v }
                  → Logs validation configuration metrics

  IMU_CALIB       { "DataType": "IMU_CALIB" }
                  → Triggers 1-second sample gathering window for ACC profiles, evaluating acc_ref

  RECORDING_START → Activates the telemetric 'cmd_vel' publishing thread gateway
  RECORDING_STOP  → Deactivates the publisher and flushes velocities immediately to zero

Publishes:
  /drone/cmd_vel  (geometry_msgs/Twist)
  — Dispatched EXCLUSIVELY while an active recording session is validated
"""

import math
import socket
import threading
import time
import json

import rclpy
from rclpy import qos
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from delsys_interfaces.msg import DelsysSensorData
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Int32
from std_msgs.msg import Float32MultiArray

class DroneControllerNode(Node):

    def __init__(self):
        super().__init__('drone_controller_node')

        # ------------------------------------------------------------------
        # Configuration Parameters
        # ------------------------------------------------------------------
        self.declare_parameter('ctrl_port',      9003)                  # TCP network port mapping for telemetry data streams
        self.declare_parameter('cmd_vel_topic',  '/drone/cmd_vel')      # Target topic interface routed out to the simulation workspace
        self.declare_parameter('max_velocity',   10.0)                  # Maximum scaled kinematic flight speed upper bound
        self.declare_parameter('min_velocity',   0.1)                   # Minimum operational baseline idling velocity floor
        self.declare_parameter('max_angle_deg',  60.0)                  # Maximum allowable tilting inclination angle envelope
        self.declare_parameter('dead_exit',      0.2)                   # Upper threshold boundary exiting the muscle 'dead zone'
        self.declare_parameter('normal_entry',   0.3)                   # Lower target threshold confirming 'normal zone' activation
        self.declare_parameter('boost_exit',     0.7)                   # Lower boundary threshold collapsing back down from 'boost zone'
        self.declare_parameter('boost_entry',    0.8)                   # Target threshold threshold to transition into high performance 'boost zone'
        self.declare_parameter('decay_factor',   0.85)                  # Signal filtering signal decay attenuation coefficient
        self.declare_parameter('publish_rate',   50.0)                  # Periodic loop processing frequency (Hertz)
        self.declare_parameter('imu_alpha',      0.3)                   # Smoothing exponential filter parameter for raw IMU arrays
        self.declare_parameter('gyro_scale',     0.5)                   # Angular rotational scaling factor assigned to gyroscope tracking
        self.declare_parameter('calib_duration', 3.0)                   # Timeline window configuration allocated to hardware calibration

        self.ctrl_port      = self.get_parameter('ctrl_port').value
        self.cmd_topic      = self.get_parameter('cmd_vel_topic').value
        self.max_vel        = self.get_parameter('max_velocity').value
        self.min_vel        = self.get_parameter('min_velocity').value
        self.max_angle      = math.radians(self.get_parameter('max_angle_deg').value) # Convert degrees to radians for mathematical processing
        self.dead_exit      = self.get_parameter('dead_exit').value
        self.norm_entry     = self.get_parameter('normal_entry').value
        self.boost_exit     = self.get_parameter('boost_exit').value
        self.boost_entry    = self.get_parameter('boost_entry').value
        self.decay          = self.get_parameter('decay_factor').value
        self.publish_rate   = self.get_parameter('publish_rate').value
        self.imu_alpha      = self.get_parameter('imu_alpha').value
        self.gyro_scale     = self.get_parameter('gyro_scale').value
        self.calib_duration = self.get_parameter('calib_duration').value

        # Transient QoS Setups to cache configurations for delayed interface bindings 
        qos = QoSProfile(depth=10)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL 
        self.info_pub = self.create_publisher(String, '/sensor_info', qos)

        self.recording_pub = self.create_publisher(Bool, '/recording_trigger', 10)
        self.score_pub = self.create_publisher(Int32, '/score', 10)
        self.create_subscription(Bool, '/game_over', self._game_over_cb, 10)
        self.orientation_pub = self.create_publisher(Float32MultiArray, '/drone/orientation', 10)

        # ------------------------------------------------------------------
        # Electromyography (EMG) State Registers
        # ------------------------------------------------------------------
        self.current_emg = 0.0 # Active filtered real-time muscle envelope signal value
        self.current_vel = 0.0 # Calculated linear speed command tracking variable
        self.zone        = 'dead'

        # ------------------------------------------------------------------
        # Inertial Measurement Unit (IMU) State Registers
        # ------------------------------------------------------------------
        self.acc    = {'x': 0.0, 'y': 0.0, 'z': 1.0} # Smoothed low-pass filtered accelerometer vectors
        self.gyro_z = 0.0

        self.acc_ref        = {'x': 0.0, 'y': 0.0, 'z': 1.0}
        self.imu_calibrated = False
        self._calib_active  = False
        self._calib_samples = {'x': [], 'y': [], 'z': []}
        self._calib_lock    = threading.Lock()

        # ------------------------------------------------------------------
        # Session Flow Gates
        # ------------------------------------------------------------------
        self.is_recording = False

        # ------------------------------------------------------------------
        # Dynamic Subscription Tracking Registries
        # ------------------------------------------------------------------
        self._sub_lock = threading.Lock()
        self._subs     = {}

        # Fallback tracking callback hooked directly onto standard ROS 2 message topics
        self.create_subscription(Bool, '/recording_trigger', self._recording_trigger_cb, 10)

        # ------------------------------------------------------------------
        # Publishing Loop Initialization
        # ------------------------------------------------------------------
        self.pub_cmd    = self.create_publisher(Twist, self.cmd_topic, 10) # Outgoing command channel directing drone kinematics
        self._log_count = 0
        self.create_timer(1.0 / self.publish_rate, self._publish_cmd)

        # ------------------------------------------------------------------
        # Synchronous TCP Socket Configuration (Port 9003)
        # ------------------------------------------------------------------
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(('0.0.0.0', self.ctrl_port))
        self.server.listen()
        threading.Thread(target=self._accept_loop, daemon=True).start()

        self.get_logger().info(
            f'DroneController initialized and listening on TCP port: {self.ctrl_port}\n'
            f'  Awaiting structural hardware setup INFO configuration matrices to allocate dynamic subscribers...\n'
            f'  Kinematic command maps (cmd_vel) are published strictly during active recording sessions (hotkey s)'
        )

    # ------------------------------------------------------------------
    # TCP server
    # ------------------------------------------------------------------

    def _game_over_cb(self, msg): 
        """Safely stops and neutralizes the drone tracking states on session end."""
        if msg.data:
            self.is_recording = False
            self.current_vel = 0.0
            self.get_logger().info("Game Over event captured locally → Halting drone motion profiles immediately.")

    def publish_score(self, value):
        """Dispatches current telemetry score points down the ROS pipe."""
        msg = Int32()
        msg.data = value
        self.score_pub.publish(msg)

    def _accept_loop(self):
        while rclpy.ok():
            try:
                conn, addr = self.server.accept()
                self.get_logger().info(f'Hardware bridge network device handshake validated from: {addr}')
                threading.Thread(
                    target=self._handle_client,
                    args=(conn,), daemon=True
                ).start()
            except Exception as e:
                if rclpy.ok():
                    self.get_logger().error(f'Inbound network socket connection accept error: {e}')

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
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg   = json.loads(line)
                        dtype = msg.get('DataType', '')

                        if dtype == 'INFO':
                            self._handle_info(
                                int(msg['SensorID']),
                                msg.get('Role', '')
                            )

                        elif dtype == 'IMU_CALIB':
                            threading.Thread(
                                target=self._run_calibration,
                                daemon=True
                            ).start()

                        elif dtype == 'RECORDING_START':
                            self.is_recording = True
                            msg = Bool()
                            msg.data = True
                            self.recording_pub.publish(msg)
                            self.get_logger().info('Recording ON')

                        elif dtype == 'RECORDING_STOP':
                            self.is_recording = False
                            msg = Bool()
                            msg.data = False
                            self.recording_pub.publish(msg)
                            self.current_vel  = 0.0
                            self.get_logger().info(
                                'Recording OFF — velocity zeroed'
                            )

                        elif dtype == 'MVC':
                            self.get_logger().info(
                                f'MVC SensorID={msg["SensorID"]} '
                                f'value={float(msg["MVC"]):.6f}'
                            )
                        elif dtype == 'EMG_CALIB_START':
                            if not self.is_recording:
                                threading.Thread(
                                    target=self._run_calibration,
                                    daemon=True
                                ).start()
                                self.get_logger().info('EMG_CALIB_START instruction processed from UI application pipeline.')
                            else:
                                self.get_logger().warn(
                                    'EMG_CALIB_START execution bypass triggered — command rejected during active recording session.'
                                )


                    except (KeyError, ValueError, json.JSONDecodeError) as e:
                        self.get_logger().error(
                            f'JSON packet structural parsing anomaly encountered: {e} | Raw string excerpt: "{line[:80]}"')

    # ------------------------------------------------------------------
    # Dynamic Hardware Subscriber Discovery Engines
    # ------------------------------------------------------------------

    def _handle_info(self, sensor_id: int, role: str): 
        """Dynamically hooks subscribers onto hardware streams discovered at runtime."""
        if role == 'EMG':
            self._subscribe_emg(sensor_id)
        elif role == 'IMU':
            self._subscribe_imu(sensor_id)
        msg = String()
        msg.data = json.dumps({
            "SensorID": sensor_id,
            "Role": role
        })
        self.info_pub.publish(msg)

    def _subscribe_emg(self, sensor_id: int):
        topic = f'/emg{sensor_id}'
        with self._sub_lock:
            if topic in self._subs:
                return
            self._subs[topic] = self.create_subscription(
                DelsysSensorData, topic, self._emg_callback, 200
            )
        self.get_logger().info(f'Dynamic resource allocation: EMG listener mapped to interface -> {topic}')
        
    def _subscribe_imu(self, sensor_id: int):
        axes = {
            f'/accx{sensor_id}':  self._acc_x_cb,
            f'/accy{sensor_id}':  self._acc_y_cb,
            f'/accz{sensor_id}':  self._acc_z_cb,
            f'/gyrox{sensor_id}': lambda m: None,
            f'/gyroy{sensor_id}': lambda m: None,
            f'/gyroz{sensor_id}': self._gyro_z_cb,
        }
        with self._sub_lock:
            for topic, cb in axes.items():
                if topic not in self._subs:
                    self._subs[topic] = self.create_subscription(
                        DelsysSensorData, topic, cb, 200
                    )
        self.get_logger().info(
            f'Dynamic resource allocation: IMU listeners mapped to interfaces -> '
            f'/accx{sensor_id} ... /gyroz{sensor_id}'
        )

    # ------------------------------------------------------------------
    # Network Signal Fallback Gateway (Triggered if TCP pipe skips drops)
    # ------------------------------------------------------------------

    def _recording_trigger_cb(self, msg: Bool):
        self.is_recording = msg.data
        if self.is_recording:
            self.get_logger().info('Recording Gate opened (via ROS fallback channel)')
        else:
            self.current_vel = 0.0
            self.get_logger().info('Recording Gate locked (via ROS fallback channel)')

    # ------------------------------------------------------------------
    # Inertial Signal Processing (Low-Pass Filter)
    # ------------------------------------------------------------------

    def _smooth(self, current: float, new: float) -> float:
        a = self.imu_alpha
        return a * new + (1.0 - a) * current

    def _acc_x_cb(self, msg: DelsysSensorData):
        self.acc['x'] = self._smooth(self.acc['x'], msg.data_value)
        with self._calib_lock:
            if self._calib_active:
                self._calib_samples['x'].append(msg.data_value)

    def _acc_y_cb(self, msg: DelsysSensorData):
        self.acc['y'] = self._smooth(self.acc['y'], msg.data_value)
        with self._calib_lock:
            if self._calib_active:
                self._calib_samples['y'].append(msg.data_value)

    def _acc_z_cb(self, msg: DelsysSensorData):
        self.acc['z'] = self._smooth(self.acc['z'], msg.data_value)
        with self._calib_lock:
            if self._calib_active:
                self._calib_samples['z'].append(msg.data_value)

    def _gyro_z_cb(self, msg: DelsysSensorData):
        self.gyro_z = self._smooth(self.gyro_z, msg.data_value)

    # ------------------------------------------------------------------
    # IMU Calibration — 3s window
    # ------------------------------------------------------------------

    def _run_calibration(self):
        if self._calib_active:
            self.get_logger().warn('Calibration worker already running — execution ignored.')
            return

        self.get_logger().info(
            f'Inertial hardware profile calculation underway — '
            f'Please hold your arm completely motionless for {self.calib_duration:.1f} seconds...'
        )

        with self._calib_lock:
            self._calib_samples = {'x': [], 'y': [], 'z': []}
            self._calib_active  = True

        time.sleep(self.calib_duration)

        with self._calib_lock:
            self._calib_active = False
            samples = {k: list(v) for k, v in self._calib_samples.items()}

        result = {}
        for axis, vals in samples.items():
            if vals:
                result[axis] = sum(vals) / len(vals)
            else:
                result[axis] = self.acc[axis]
                self.get_logger().warn(
                    f'ACC_{axis.upper()} input lane processed zero collection steps. '
                    f'Verify configuration INFO packets reach the runtime target environment before execution commands.'
                )

        self.acc_ref        = result
        self.imu_calibrated = True
        n = {k: len(v) for k, v in samples.items()}
        self.get_logger().info(
            f'Inertial baseline profiling tracking sequence finalized:\n'
            f'Calculated Reference Matrix values -> x={self.acc_ref["x"]:+.4f}  '
            f'y={self.acc_ref["y"]:+.4f}  '
            f'z={self.acc_ref["z"]:+.4f}\n'
            f'  Total sample array volume collected: x={n["x"]}  y={n["y"]}  z={n["z"]}'
        )

    # ------------------------------------------------------------------
    # Muscle Signal Evaluation Hysteresis Engine
    # ------------------------------------------------------------------

    def _emg_callback(self, msg: DelsysSensorData):
        emg = max(0.0, min(1.0, float(msg.data_value)))
        self.current_emg = emg

        # Core state engine processing boundary conditions with noise mitigation thresholds
        if self.zone == 'dead':
            if emg >= self.norm_entry:
                self.zone = 'normal'
        elif self.zone == 'normal':
            if emg < self.dead_exit:
                self.zone = 'dead'
            elif emg >= self.boost_entry:
                self.zone = 'boost'
        elif self.zone == 'boost':
            if emg < self.boost_exit:
                self.zone = 'normal'

    def _emg_to_speed(self, emg: float) -> float:
        if self.zone == 'dead':
            return self.min_vel
        elif self.zone == 'normal':
            t = (emg - self.norm_entry) / (self.boost_exit - self.norm_entry)
            t = max(0.0, min(1.0, t))
            return self.min_vel + t * (0.70 - self.min_vel)
        elif self.zone == 'boost':
            t = (emg - self.boost_entry) / (1.0 - self.boost_entry)
            t = max(0.0, min(1.0, t))
            return 0.70 + (t ** 0.4) * 0.30
        return self.min_vel

    # ------------------------------------------------------------------
    # IMU Kinematic Angle Solver
    # ------------------------------------------------------------------

    def _get_angles(self):
        # Mapping verification profiles indicate X represents structural roll (lateral adjustments)
        # while Y isolates structural pitch changes (vertical flight adjustments)
        ax = self.acc['x'] - self.acc_ref['x']
        ay = self.acc['y'] - self.acc_ref['y']
        az = self.acc['z']

        # Trigonometric angular space resolution calculations
        pitch = -math.atan2(ay, math.sqrt(ax*ax + az*az))
        roll  = math.atan2(ax, math.sqrt(ay*ay + az*az))

        # Normalized output boundary clamps
        pitch_norm = max(-1.0, min(1.0, pitch / self.max_angle))
        roll_norm  = max(-1.0, min(1.0, roll  / self.max_angle))
        return pitch_norm, roll_norm

    # ------------------------------------------------------------------
    # Main Periodic Dispatch Loop Thread
    # ------------------------------------------------------------------

    def _publish_cmd(self):
        
        # --- Baseline operational throttle state ---
        base_speed = self.min_vel

        # Evaluate muscle control expansion offsets
        emg_speed = self._emg_to_speed(self.current_emg)

        # Blend processing pass: maintain minimum baseline tracking or integrate muscular acceleration values
        self.current_vel = max(base_speed, emg_speed)

        if self.imu_calibrated:
            pitch_norm, roll_norm = self._get_angles()
            yaw_norm = max(-1.0, min(1.0, self.gyro_z * self.gyro_scale))
        else:
            pitch_norm, roll_norm, yaw_norm = 0.0, 0.0, 0.0

        msg = Float32MultiArray()
        msg.data = [pitch_norm, roll_norm]
        self.orientation_pub.publish(msg)

        if not self.is_recording:
            return
        
        # Deadzone filter routine for system stabilizer alignment
        def dz(v, t=0.1):
            return 0.0 if abs(v) < t else v

        vertical = dz(pitch_norm)
        lateral  = dz(roll_norm)

        # Create Twist kinematics package structured for downstream processing
        twist = Twist() 
        # EMG metrics dictate straight line longitudinal surge velocities
        twist.linear.x = emg_speed 
        # Pitch configurations govern vertical elevation displacements
        twist.linear.y = vertical 
        # Roll orientations manage lateral translation adjustments
        twist.linear.z = lateral 
        
        # Angular.z tracking is currently bypassed by design
        twist.angular.z = 0.0
        self.pub_cmd.publish(twist)

        # Handle log throttling to prevent console floods
        self._log_count += 1
        if self._log_count % int(self.publish_rate * 1) == 0:
            p, r = self._get_angles() if self.imu_calibrated else (0.0, 0.0)
            cal_str = 'RACCOLTA...' if self._calib_active else \
                      ('OK' if self.imu_calibrated else 'NO')
            self.get_logger().info(
                f'zone={self.zone:6s} | emg={self.current_emg:.3f} | '
                f'speed={self.current_vel:.2f} | '
                f'pitch={p:+.2f} roll={r:+.2f} | '
                f'imu_cal={cal_str} | '
                f'twist: lin_x={twist.linear.x:.2f} lin_y={twist.linear.y:.2f} lin_z={twist.linear.z:.2f} ang_z={twist.angular.z:.2f}'
            )
            
    def destroy_node(self):
        try:
            self.server.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DroneControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
