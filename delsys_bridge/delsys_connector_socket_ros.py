#!/usr/bin/env python3
"""
Delsys Bridge — Option A (standalone, sudo mode)

Interactive terminal commands:
  c  → EMG 3-second calibration (MVC), saves mvc_config.json, sends MVC to node
  i  → IMU calibration (instantaneous), sends IMU_CALIB on socket 9001
  s  → start / stop data recording
"""

import threading
import time
import socket
import json
import os

# Proprietary Delsys SDK libraries for interfacing with the Trigno base receiver
from AeroPy.TrignoBase import TrignoBase
from AeroPy.DataManager import DataKernel

# Local JSON file for persisting EMG Maximum Voluntary Contraction (MVC) calibration data
MVC_FILE = 'mvc_config.json'

APP_ROOT = os.environ.get(
    "DELSYS_APP_ROOT",
    os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir))
)
SENSOR_CONFIG_PATH = os.environ.get(
    "SENSOR_CONFIG_PATH",
    os.path.join(APP_ROOT, "config", "sensors.json")
)
VALID_SENSOR_ROLES = {"EMG", "IMU"}

class DelsysRosBridge:
    def __init__(self):
        print("[INFO] Inizializzazione Delsys Bridge...")

        # Initialize Delsys SDK components for hardware management and data stream handling
        self.base = TrignoBase(self)
        self.data_handler = DataKernel(self.base)
        self.DataHandler = self.data_handler
        self.base.DataHandler = self.data_handler

        # Configure SDK native streaming and trigger flags
        self.base.start_trigger = False
        self.base.stop_trigger = False
        self.streamYTData = True
        self.EMGplot = None

        # Operation mode string (defines sampling frequencies, ranges, and filters for sensors)
        self.desired_mode = (
            'EMG RMS (148Hz, 100ms win), skin (74Hz), '
            'ACC 2g (296Hz), GYRO 250dps (296Hz), +/-11mv, 20-450Hz'
        )

        # Streaming loop state and active recording session flags
        self.streaming = False
        self.is_recording = False
        self.start_timestamp = None  # Base timestamp for time normalization (t=0)
        self.thread = None            # Background thread for the hardware data streaming loop

        # Data structures for logical channels -> sensors -> roles mapping
        self.guid_channel_map = {}
        self.sensor_role_map = {}
        self.component_to_sensor_id, self.sensor_role_config = self._load_sensor_config()
        self.mvc_map = self._load_mvc() # Load historical MVC configurations if available

        # Network configuration to communicate with the local ROS 2 nodes and controller
        self.ros_host = '127.0.0.1'
        self.port_map = {'IMU': 9001, 'EMG': 9002, 'CTRL': 9003}
        self.sockets = {}

    # ------------------------------------------------------------------
    # MVC persistence
    # ------------------------------------------------------------------

    def _load_mvc(self) -> dict:
        """Tries to load previously saved MVC values from the JSON configuration file."""
        if os.path.exists(MVC_FILE):
            try:
                with open(MVC_FILE, 'r') as f:
                    raw = json.load(f)
                # Convert dictionary keys back to integers (Sensor ID)
                mvc = {int(k): float(v) for k, v in raw.items()}
                print(f"[INFO] MVC successfully loaded from {MVC_FILE}: {mvc}")
                return mvc
            except Exception as e:
                print(f"[WARN] Error reading {MVC_FILE}: {e} — fallback MVC=1.0")
        else:
            print("[INFO] No MVC file found — fallback MVC=1.0")
        return {}

    def _save_mvc(self):
        """Saves current MVC calibration values to the local JSON file for future sessions."""
        try:
            with open(MVC_FILE, 'w') as f:
                # Convert keys to strings for standard JSON serialization
                json.dump({str(k): v for k, v in self.mvc_map.items()}, f, indent=2)
            print(f"[INFO] MVC successfully saved to {MVC_FILE}")
        except Exception as e:
            print(f"[WARN] Error saving MVC: {e}")

    def _get_mvc(self, sensor_id: int) -> float:
        return self.mvc_map.get(sensor_id, 1.0)

    # ------------------------------------------------------------------
    # Utility
    # ------------------------------------------------------------------

    def _load_sensor_config(self):
        """
        Loads Delsys sensor GUID prefix -> logical sensor ID/role mappings.

        The real file is intentionally untracked. Copy config/sensors.example.json
        to config/sensors.json and replace the placeholder GUID prefixes.
        """
        try:
            with open(SENSOR_CONFIG_PATH, 'r') as f:
                raw = json.load(f)
        except FileNotFoundError as exc:
            raise RuntimeError(
                f"Sensor config not found: {SENSOR_CONFIG_PATH}. "
                "Copy config/sensors.example.json to config/sensors.json "
                "and fill in your Delsys sensor GUID prefixes."
            ) from exc
        except json.JSONDecodeError as exc:
            raise RuntimeError(f"Invalid sensor config JSON: {SENSOR_CONFIG_PATH}") from exc

        sensors = raw.get("sensors", [])
        if not isinstance(sensors, list) or not sensors:
            raise RuntimeError(f"Sensor config must define a non-empty 'sensors' list: {SENSOR_CONFIG_PATH}")

        component_to_sensor_id = {}
        sensor_role_config = {}

        for entry in sensors:
            guid_prefix = self._norm(entry.get("guid_prefix", entry.get("guid", "")))
            sensor_id = entry.get("sensor_id")
            role = str(entry.get("role", "")).strip().upper()

            if not guid_prefix:
                raise RuntimeError("Each sensor config entry must define guid_prefix.")
            if not isinstance(sensor_id, int):
                raise RuntimeError(f"Sensor config entry for {guid_prefix} must define integer sensor_id.")
            if role not in VALID_SENSOR_ROLES:
                raise RuntimeError(
                    f"Sensor {sensor_id} must define role as one of {sorted(VALID_SENSOR_ROLES)}."
                )

            component_to_sensor_id[guid_prefix] = sensor_id
            sensor_role_config[sensor_id] = role

        print(f"[INFO] Sensor config loaded from {SENSOR_CONFIG_PATH}")
        return component_to_sensor_id, sensor_role_config

    @staticmethod
    def _norm(guid) -> str:
        """Normalizes GUID strings by stripping spaces/braces and converting to lowercase."""
        return str(guid).strip().lower().strip('{}')

    def _sensor_id_from_guid(self, guid_norm: str):
        """Identifies the logical sticker ID based on the hardware GUID prefix."""
        for prefix, sid in self.component_to_sensor_id.items():
            if guid_norm.startswith(prefix):
                return sid
        return None

    # ------------------------------------------------------------------
    # Setup
    # ------------------------------------------------------------------

    def setup(self):
        """Establishes connection with the Trigno Base, scans for sensors, and maps output channels."""
        self.base.Connect_Callback()
        sensors = self.base.Scan_Callback()
        print(f"[INFO] Sensori trovati: {len(sensors)}")

        # Apply desired sampling mode and bandwidth to every discovered sensor
        for i in range(len(sensors)):
            self.base.setSampleMode(i, self.desired_mode)

        # Confirm and initialize data streaming configurations from the hardware
        self.base.ConfigureCollectionOutput()
        print("[INFO] Mappatura canali...")

        # Iterate through all active sensors to map internal sub-channels (EMG, ACC, GYRO)
        for i in range(self.base.SensorCount):
            sensor = self.base.TrigBase.GetSensorObject(i)
            sensor_guid_norm = self._norm(sensor.Id)
            sensor_id = self._sensor_id_from_guid(sensor_guid_norm)

            if sensor_id is None:
                print(f"[WARN] Sensore GUID={sensor_guid_norm[:24]} non in mappa — saltato")
                continue

            port_key = self.sensor_role_config[sensor_id]
            self.sensor_role_map[sensor_id] = port_key
            print(f"  Sticker {sensor_id} -> {port_key}")

            # Enable and evaluate each sub-channel generated by the physical sensor
            for channel in sensor.TrignoChannels:
                channel.IsEnabled = True
                guid_norm = self._norm(channel.Id)
                name = channel.Name.lower()

                # Parse data data type from the SDK channel descriptor string
                if 'acc x' in name:     dtype = 'ACC_X'
                elif 'acc y' in name:   dtype = 'ACC_Y'
                elif 'acc z' in name:   dtype = 'ACC_Z'
                elif 'gyro x' in name:  dtype = 'GYRO_X'
                elif 'gyro y' in name:  dtype = 'GYRO_Y'
                elif 'gyro z' in name:  dtype = 'GYRO_Z'
                elif 'emg' in name:     dtype = 'EMG'
                else:                   dtype = str(channel.Type).upper()

                # Coherency check: Discard IMU channels on EMG sensors and vice-versa
                if port_key == 'EMG' and dtype != 'EMG':
                    continue
                if port_key == 'IMU' and dtype == 'EMG':
                    continue

                # Register channel metadata into the global decoding map
                self.guid_channel_map[guid_norm] = {
                    'dtype': dtype,
                    'sensor_id': sensor_id,
                    'port_key': port_key,
                }
                print(f"    [{port_key}] {dtype:8s}  guid={guid_norm[:24]}...")

        print(f"[INFO] Setup finished — {len(self.guid_channel_map)} individual channels mapped.")

    # ------------------------------------------------------------------
    # Socket (TCP communications with GUI and ROS2 infrastructure)
    # ------------------------------------------------------------------

    def connect_to_ros(self):
        """Establishes TCP client connections to ROS 2 processing pipelines and controller."""
        print("[INFO] Connecting to local ROS server sockets...")
        for role, port in self.port_map.items():
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.connect((self.ros_host, port))
                self.sockets[role] = s
                print(f"[INFO] Connected to {role} on port {port}")
            except Exception as e:
                print(f"[WARN] Connection rejected {role} port {port}: {e}")

    def _send_ctrl(self, payload: dict):
        """Sends control JSON packages to port 9003 (drone_controller handling)."""
        sock = self.sockets.get('CTRL')
        if sock is None:
            return
        try:
            sock.sendall((json.dumps(payload) + '\n').encode('utf-8'))
        except Exception as e:
            print(f"[WARN] Error sending CTRL: {e}")

    def send_info(self):
        """
        Dispatches 'INFO' discovery messages to initialize ROS topics and allow 
        the drone controller to dynamically detect connected sensor hardware.
        """
        print("[INFO] Sending INFO messages...")
        for sensor_id, port_key in self.sensor_role_map.items():
            # Send info message to the role-specific pipeline (9001 for IMU, 9002 for EMG)
            sock = self.sockets.get(port_key)
            if sock:
                payload = {'DataType': 'INFO', 'SensorID': sensor_id,
                           'Role': port_key}
                try:
                    sock.sendall((json.dumps(payload) + '\n').encode('utf-8'))
                    print(f"[INFO] INFO -> {port_key} (SensorID={sensor_id})")
                except Exception as e:
                    print(f"[WARN] Error sending INFO for sensor {sensor_id}: {e}")

            # Notify the drone controller central hub on port 9003
            self._send_ctrl({'DataType': 'INFO', 'SensorID': sensor_id, 'Role': port_key})

    def _send_mvc(self, sensor_id: int):
        """Transmits the computed MVC limit value to normalization nodes and the controller."""
        # Deliver to EMG processing port (9002)
        sock = self.sockets.get('EMG')
        if sock:
            payload = {
                'DataType': 'MVC',
                'SensorID': sensor_id,
                'MVC': self._get_mvc(sensor_id),
            }
            try:
                sock.sendall((json.dumps(payload) + '\n').encode('utf-8'))
                print(f"[INFO] MVC -> SensorID={sensor_id}, "
                      f"MVC={self._get_mvc(sensor_id):.6f}")
            except Exception as e:
                print(f"[WARN] Error sending MVC for sensor {sensor_id}: {e}")

        # Mirror notification to the controller loop for synchronization/logs
        self._send_ctrl({'DataType': 'MVC', 'SensorID': sensor_id,
                         'MVC': self._get_mvc(sensor_id)})

    def send_imu_calib(self):
        """Sends an IMU orientation reset trigger to both the processing pipeline and the controller."""
        sock = self.sockets.get('IMU')
        if sock:
            try:
                sock.sendall(
                    (json.dumps({'DataType': 'IMU_CALIB'}) + '\n').encode('utf-8')
                )
                print("[INFO] IMU_CALIB sent -> imu_processing_node")
            except Exception as e:
                print(f"[WARN] Error sending IMU_CALIB on port 9001: {e}")

        # Send directly to the controller
        self._send_ctrl({'DataType': 'IMU_CALIB'})

    # ------------------------------------------------------------------
    # EMG Calibration (Maximum Voluntary Contraction calculation routine)
    # ------------------------------------------------------------------

    def calibrate_emg(self, duration: float = 3.0):
        """Captures raw rectified EMG data for a brief duration to determine the peak threshold (MVC)."""
        print(f"\n[CAL EMG] Contract the bicep to maximum for {duration:.0f}s...")
        print("[CAL EMG] " + "-" * 36)

        # Detect all connected sensors currently acting as muscle interfaces
        emg_sensor_ids = [sid for sid, role in self.sensor_role_map.items() if role == 'EMG']
        samples = {sid: [] for sid in emg_sensor_ids}

        t_start = time.time()
        while True:
            remaining = duration - (time.time() - t_start)
            if remaining <= 0:
                break
            print(f"\r[CAL EMG] {remaining:.1f}s  ", end='', flush=True)

            # Check if the hardware data queues have incoming packages
            if not self.base.TrigBase.CheckYTDataQueue():
                time.sleep(0.0005) # Mitigate high CPU resource usage (busy waiting prevention)
                continue

            data_out = self.base.TrigBase.PollYTData()
            for guid in data_out.Keys:
                guid_norm = self._norm(guid)
                info = self.guid_channel_map.get(guid_norm)
                # Filter out everything except valid EMG signals
                if info is None or info['dtype'] != 'EMG':
                    continue
                sid = info['sensor_id']
                for sample in data_out[guid]:
                    # Extract absolute value (rectification of raw bipolar surface EMG)
                    samples[sid].append(abs(sample.Item2))

        print()

        calibration_ok = False
        # Extract the highest muscular burst value recorded during the exertion window
        for sid, vals in samples.items():
            if vals:
                mvc = max(vals)
                self.mvc_map[sid] = mvc
                print(f"[CAL EMG] Sticker {sid} — {len(vals)} samples, MVC={mvc:.6f}")
                self._send_mvc(sid) # Broadcast the updated scaling threshold
                calibration_ok = True
            else:
                print(f"[WARN] Sticker {sid} — no samples. MVC={self._get_mvc(sid):.6f} (unchanged)")

        # Persist calculations if valid entries were processed
        if calibration_ok:
            self._save_mvc()
            print("[CAL EMG] Completed and saved.")
        else:
            print("[WARN] EMG calibration failed.")

    # ------------------------------------------------------------------
    # Pipeline (Asynchronous hardware data routing engine)
    # ------------------------------------------------------------------

    def start_hardware_pipeline(self):
        if self.streaming:
            return
        self.streaming = True
        self.base.TrigBase.Start(True)
        # Launched as a daemon thread to automatically clean up when the main app exits
        self.thread = threading.Thread(target=self.streaming_loop, daemon=True)
        self.thread.start()
        print("[INFO] Pipeline hardware started.")

    def streaming_loop(self):
        """Infinite loop processing real-time frames from the SDK queue and writing to TCP channels."""
        while self.streaming:
            if not self.base.TrigBase.CheckYTDataQueue():
                time.sleep(0.0005)
                continue

            # Poll available Y-T frames out of the Delsys base stack
            data_out = self.base.TrigBase.PollYTData()

            for guid in data_out.Keys:
                guid_norm = self._norm(guid)
                info = self.guid_channel_map.get(guid_norm)
                if info is None:
                    continue # Safely ignore unmapped sensor channels
                pass

                sock = self.sockets.get(info['port_key'])
                if sock is None:
                    continue

                for sample in data_out[guid]:
                    raw_ts = sample.Item1 # Raw hardware device timestamp
                    if self.start_timestamp is None:
                        self.start_timestamp = raw_ts

                    # Normalize timestamps relative to the data stream launch (t=0)
                    ts = (raw_ts - self.start_timestamp
                          if self.start_timestamp else 0.0)
                    # Package telemetry data into an informative JSON dictionary
                    payload = {
                        'SensorID': info['sensor_id'],
                        'DataType': info['dtype'],
                        'TimeStamp': ts,
                        'DataValue': sample.Item2,
                    }
                    try:
                        sock.sendall(
                            (json.dumps(payload) + '\n').encode('utf-8')
                        )
                    except Exception as e:
                        print(f"[WARN] Errore invio {info['port_key']}: {e}")

    def start_command_server(self):
        """Spawns an internal TCP server on port 9004 to monitor commands received from the PyQt5 GUI."""
        
        def server_loop():
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1) # Clear port immediately in case of runtime crashes
            srv.bind(('127.0.0.1', 9004))
            srv.listen(5)
            print("[INFO] Command server GUI attivo su 9004")

            while True:
                conn, addr = srv.accept()
                try:
                    data = conn.recv(4096).decode('utf-8').strip()
                    if not data:
                        conn.close()
                        continue

                    print(f"[GUI CMD] {data}")
                    payload = json.loads(data)
                    dtype = payload.get('DataType')

                    # Capture remote calibration triggers fired from the control panel
                    if dtype == 'EMG_CALIB':

                        if self.is_recording:
                            print("[WARN] Stop recording before calibration")
                        else:
                            # Dispatched inside an isolated thread to preserve non-blocking behaviors
                            threading.Thread(
                                target=self.calibrate_emg,
                                kwargs={'duration': 3.0},
                                daemon=True
                            ).start()

                except Exception as e:
                    print(f"[CMD SERVER ERROR] {e}")

                finally:
                    conn.close()

        threading.Thread(target=server_loop, daemon=True).start()

    # ------------------------------------------------------------------
    # Stop
    # ------------------------------------------------------------------

    def stop(self):
        """Gracefully disables streaming buffers, synchronizes worker threads, and terminates sockets."""
        self.is_recording = False
        self.streaming = False
        if self.thread:
            self.thread.join(timeout=2.0)
        try:
            self.base.Stop_Callback() # Signal hardware collection termination to the physical device
        except Exception:
            pass
        # Sequential cleanup of active client sockets
        for s in self.sockets.values():
            try:
                s.close() 
            except Exception:
                pass
        print("[INFO] Bridge arrestato.")

# ----------------------------------------------------------------------
# MAIN (Application entry point & interactive CLI execution)
# ----------------------------------------------------------------------

if __name__ == '__main__':
    bridge = DelsysRosBridge()

    # Boot the hardware drivers and network links
    bridge.setup()
    bridge.connect_to_ros()
    bridge.start_hardware_pipeline()
    bridge.start_command_server()
    
    # Critical structural sleep giving wireless Delsys architecture room to stabilize RF connection links
    print("[INFO] Sincronizzazione RF (4s)...")
    time.sleep(4)

    # Broadcast initial sensor structural configuration packets to the system
    bridge.send_info()
    time.sleep(0.1)

    # Render operational manual and dashboard specifications to the user
    print("\n" + "=" * 45)
    print(" CORE PIPELINE SYSTEM ONLINE — Topics Initialized")
    for sid, role in bridge.sensor_role_map.items():
        if role == 'EMG':
            mvc = bridge._get_mvc(sid)
            src = "calibrate" if sid in bridge.mvc_map else "fallback"
            print(f"  Sticker {sid} EMG  MVC={mvc:.6f} ({src})")
        else:
            print(f"  Sticker {sid} IMU")
    print()
    print("  c  →  Trigger EMG calibration (3s bicep MVC effort)")
    print("  i  →  Trigger IMU orientation reset (keep wrist in neutral position)")
    print("  s  →  Start / Stop data recording session")
    print("=" * 45 + "\n")

    def handle_emg_calibration():
        """Helper utility ensuring execution constraints are verified before starting calibration."""
        if bridge.is_recording:
            print("[WARN] Cannot calibrate while recording is running. Press (s) to halt.")
            return

        bridge.calibrate_emg(duration=3.0)

    try:
        # Core operational loop evaluating user terminal feedback
        while True:
            cmd = input(">>> ").strip().lower()

            if cmd == 'c':
                handle_emg_calibration()

            elif cmd == 'i':
                if bridge.is_recording:
                    print("[WARN] Cannot reset IMU while recording session is active. Press (s) to halt.")
                    continue
                imu_calib_duration = 3.0
                print(f"[CAL IMU] Hold your wrist completely steady in neutral position for {imu_calib_duration:.0f}s... ")
                bridge.send_imu_calib()
                # Text-based visual countdown tracker for kinematic calibration window
                for remaining in range(int(imu_calib_duration), 0, -1):
                    print(f"\r[CAL IMU] {remaining}s  ", end='', flush=True)
                    time.sleep(1.0)
                print(f"\r[CAL IMU] Kinematic orientation calibrated.           ")

            elif cmd == 's':
                # Toggle recording states to engage or suspend trajectory/telemetry files storage
                if not bridge.is_recording:
                    bridge.start_timestamp = None # Reset clock timeline on new session start
                    bridge.is_recording = True
                    bridge._send_ctrl({'DataType': 'RECORDING_START'})
                    print("[LIVE] Registrazione ON")
                else:
                    bridge.is_recording = False
                    bridge._send_ctrl({'DataType': 'RECORDING_STOP'})
                    print("[INFO] Registrazione OFF")

    except KeyboardInterrupt:
        # Handle manual execution termination via standard Ctrl+C combinations
        print("\n[INFO] Termination signal captured by user request.")
    finally:
        # Trigger desolators and resource de-allocation loops to avoid orphan sockets or device locks
        bridge.stop()
        print("[INFO] Shutdown routine completed successfully.")
