#!/usr/bin/env python3
"""
HUD — Visual Control Panel for the Delsys Drone game.
Separate standalone window positioned on the left side of the screen.

Subscribes to ROS2 topics:
  /emgX                  → EMG data stream bar
  /accxX /accyX /acczX   → IMU direction arrows
  /drone/cmd_vel         → Real-time flight velocity parameters

Execution requirements:
  source /opt/ros/humble/setup.bash
  python3 hud.py
"""

import tkinter as tk
import tkinter.font as tkfont
import threading
import math
import time
from geometry_msgs import msg
import rclpy
from rclpy.node import Node
from delsys_interfaces.msg import DelsysSensorData
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_msgs.msg import Bool
import json
import socket
from std_msgs.msg import Int32
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Float32MultiArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# ─────────────────────────────────────────────
# Configurations & Thresholds
# ─────────────────────────────────────────────

ACC_REF        = {'x': 0.0, 'y': 0.0, 'z': 1.0}   # IMU base calibration orientation reference
MAX_ANGLE_DEG  = 60.0
GAME_DURATION  = 60   # Seconds per active session

# EMG activation thresholds
DEAD_THRESH    = 0.2
BOOST_THRESH   = 0.7

# Color Palette
BG             = '#0a0f1e'
PANEL_BG       = '#111827'
ACCENT         = '#00d4ff'
GREEN          = '#00ff88'
ORANGE         = '#ff8c00'
RED_C          = '#ff3355'
WHITE          = '#f0f4ff'
GREY           = '#3a4560'
ARROW_OFF      = '#1a2540'
ARROW_ON       = '#00d4ff'
ARROW_WARN     = '#ff8c00'

# ROS2 Quality of Service Profiles
qos_transient = QoSProfile(depth=10)
qos_transient.durability = DurabilityPolicy.TRANSIENT_LOCAL

# ─────────────────────────────────────────────
# ROS2 Subscriber Node
# ─────────────────────────────────────────────
class HUDNode(Node):
    def __init__(self, state: dict):
        super().__init__('hud_node')
        self.state = state

        # Subscription monitoring structures to support dynamic sensor discovery
        self._subs = {} 
        self._sub_lock = threading.Lock()

        # Standard subscriptions setup
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.create_subscription(Int32, '/score', self._score_cb, 10)
        self.create_subscription(Twist, '/drone/cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(Bool, '/recording_trigger', self._trigger_cb, 10)
        self.create_subscription(String, '/sensor_info', self._dynamic_info_cb, qos_transient)
        self.create_subscription(Float32MultiArray, '/drone/orientation', self._orientation_cb, qos)
        self.create_subscription(String, '/emg_calibration_status', self._emg_calib_status_cb, 10)

        # Publisher to trigger game over states across other nodes
        self.game_over_pub = self.create_publisher(Bool, '/game_over', 10)

    def _trigger_cb(self, msg: Bool):
        """Monitors when recording starts or stops to control the visual countdown clock."""
        self.state['recording_active'] = msg.data
        if msg.data:
            self.state['start_time'] = time.time()

    def _orientation_cb(self, msg: Float32MultiArray):
        """Processes calculated pitch and roll coordinates to tilt UI indicators."""
        if len(msg.data) >= 2:
            self.state['pitch'] = msg.data[0]
            self.state['roll'] = msg.data[1]
            self.state['ros_ok'] = True

    def _dynamic_info_cb(self, msg):
        """Parses runtime JSON notifications indicating hardware sensor identities and types."""
        data = json.loads(msg.data)
        self._setup_subs(data['SensorID'], data['Role'])
    
    def _score_cb(self, msg):
        print("Score update packet received:", msg.data)
        self.state['score'] += msg.data

    def _emg_cb(self, msg):
        """Caps normalized EMG amplitude entries securely between 0.0 and 1.0."""
        self.state['emg'] = max(0.0, min(1.0, float(msg.data_value)))
    
    def _emg_calib_status_cb(self, msg: String):
        """Unlocks the graphical EMG gauge upon receiving a confirmation signature."""
        if "calibrato" in msg.data or "MVC" in msg.data:
            self.state['emg_calibrated'] = True

    def make_acc_cb(self, axis):
        """Generates decoupled callback scopes handling coordinate assignments per axis."""
        def cb(msg):
            self.state['acc'][axis] = float(msg.data_value)
        return cb

    def _cmd_vel_cb(self, msg):
        """Tracks the direct control velocities requested by the automated scripts/user inputs."""
        self.state['cmd_lx'] = msg.linear.x
        self.state['cmd_ly'] = msg.linear.y
        self.state['cmd_lz'] = msg.linear.z
        self.state['cmd_az'] = msg.angular.z

    def _setup_subs(self, sid, role):
        """Dynamically instantiates subscribers targeting specific sensor hardware topics."""
        with self._sub_lock:
            if role == 'EMG':
                topic = f'/emg{sid}'
                if topic not in self._subs:
                    self._subs[topic] = self.create_subscription(DelsysSensorData, topic, self._emg_cb, 200)
                    self.get_logger().info(f"HUD: Dynamically subscribed to EMG topic {topic}")
            elif role == 'IMU':
                for ax in ['x', 'y', 'z']:
                    topic = f'/acc{ax}{sid}'
                    if topic not in self._subs:
                        self._subs[topic] = self.create_subscription(DelsysSensorData, topic, self.make_acc_cb(ax), 200)
                self.get_logger().info(f"HUD: Dynamically subscribed to IMU sensor ID {sid}")

# ─────────────────────────────────────────────
# HUD Tkinter Graphical Layout
# ─────────────────────────────────────────────
class HUD:
    def __init__(self, state: dict, node):
        self.state = state
        self.node = node
        self.root  = tk.Tk()
        self.root.configure(bg=BG)
        self.root.resizable(False, False)
        
        # Dock window permanently to the leftmost column of the display viewports
        W, H = 380, 720
        self.root.geometry(f'{W}x{H}+0+80')
        self.root.attributes('-topmost', True)

        self._build_ui()
        self._update()

    #  UI Construction 
    def _build_ui(self):
        root = self.root

        # App Header Section
        title_frame = tk.Frame(root, bg=BG)
        title_frame.pack(fill='x', padx=16, pady=(16, 4))

        tk.Label(title_frame, text='DELSYS - UNIMORE', bg=BG, fg=ACCENT, font=('Courier', 22, 'bold')).pack()
        self._sep(root)

        subtitle_frame = tk.Frame(root, bg=PANEL_BG, bd=0)
        subtitle_frame.pack(fill='x', padx=9, pady=6)
        tk.Label(subtitle_frame, text=' DRONE CONTROL', bg=BG, fg=WHITE, font=('Courier', 14)).pack()
        self._sep(root)

        # Score & Timer
        score_frame = tk.Frame(root, bg=PANEL_BG, bd=0)
        score_frame.pack(fill='x', padx=12, pady=6)

        left = tk.Frame(score_frame, bg=PANEL_BG)
        left.pack(side='left', expand=True, fill='both', padx=12, pady=8)
        tk.Label(left, text='SCORE', bg=PANEL_BG, fg=WHITE, font=('Courier', 9)).pack()
        self.lbl_score = tk.Label(left, text='0', bg=PANEL_BG, fg=GREEN, font=('Courier', 36, 'bold'))
        self.lbl_score.pack()

        right = tk.Frame(score_frame, bg=PANEL_BG)
        right.pack(side='right', expand=True, fill='both', padx=12, pady=8)
        tk.Label(right, text='TIMER', bg=PANEL_BG, fg=WHITE, font=('Courier', 9)).pack()
        self.lbl_timer = tk.Label(right, text='60', bg=PANEL_BG, fg=WHITE, font=('Courier', 36, 'bold'))
        self.lbl_timer.pack()

        self._sep(root)

        # EMG Visualizer 
        emg_frame = tk.Frame(root, bg=BG)
        emg_frame.pack(fill='x', padx=12, pady=6)

        hdr = tk.Frame(emg_frame, bg=BG)
        hdr.pack(fill='x')
        tk.Label(hdr, text='EMG', bg=BG, fg=WHITE, font=('Courier', 19)).pack(side='left')
        self.lbl_emg_pct = tk.Label(hdr, text='0%', bg=BG, fg=WHITE, font=('Courier', 9, 'bold'))
        self.lbl_emg_pct.pack(side='right')

        # Main EMG intensity bar canvas
        self.emg_canvas = tk.Canvas(emg_frame, width=356, height=36, bg=PANEL_BG, highlightthickness=0)
        self.emg_canvas.pack(pady=4)
        # Scalable fill element block
        self.emg_bar = self.emg_canvas.create_rectangle(2, 2, 2, 34, fill=GREEN, outline='')
        # Threshold boundary dash marks
        dead_x  = int(356 * DEAD_THRESH)
        boost_x = int(356 * BOOST_THRESH)
        self.emg_canvas.create_line(dead_x,  0, dead_x,  36, fill=ORANGE, width=1, dash=(4, 3))
        self.emg_canvas.create_line(boost_x, 0, boost_x, 36, fill=RED_C,  width=1, dash=(4, 3))
        self.emg_canvas.create_text(dead_x + 4,  8, text='20%', fill=ORANGE, font=('Courier', 7), anchor='w')
        self.emg_canvas.create_text(boost_x + 4, 8, text='70%', fill=RED_C,  font=('Courier', 7), anchor='w')

        self._sep(root)

        # IMU Kinematics direction arrows
        self.canvas_imu = tk.Canvas(self.root, width=300, height=200, bg=PANEL_BG, highlightthickness=0)
        self.canvas_imu.pack(pady=10)
        self.arr_up = self.canvas_imu.create_polygon([150, 20, 130, 50, 170, 50], fill=ARROW_OFF)
        self.arr_dn = self.canvas_imu.create_polygon([150, 180, 130, 150, 170, 150], fill=ARROW_OFF)
        self.arr_lf = self.canvas_imu.create_polygon([20, 100, 50, 80, 50, 120], fill=ARROW_OFF)
        self.arr_rt = self.canvas_imu.create_polygon([280, 100, 250, 80, 250, 120], fill=ARROW_OFF)

        # Active command velocities
        vel_frame = tk.Frame(root, bg=BG)
        vel_frame.pack(fill='x', padx=12, pady=6)

        tk.Label(vel_frame, text='DRONE VELOCITY COMMAND (cmd_vel)', bg=BG, fg=ACCENT, font=('Courier', 12)).pack()

        vf = tk.Frame(vel_frame, bg=BG)
        vf.pack()
        self.lbl_vx = tk.Label(vf, text='X:  0.000', bg=BG, fg=ACCENT, font=('Courier', 11))
        self.lbl_vx.pack(side='left', padx=10)
        self.lbl_vy = tk.Label(vf, text='Y:  0.000', bg=BG, fg=ACCENT, font=('Courier', 11))
        self.lbl_vy.pack(side='left', padx=10)
        self.lbl_vz = tk.Label(vf, text='YAW: 0.000', bg=BG, fg=ACCENT, font=('Courier', 11))
        self.lbl_vz.pack(side='left', padx=10)

        # Status footer  
        self.lbl_status = tk.Label(root, text='⬤ WAITING FOR ROS2 NODES...', bg=BG, fg=GREY, font=('Courier', 9))
        self.lbl_status.pack(side='bottom', pady=8)

    def _sep(self, parent):
        """Generates flat aesthetic separating rules across content modules."""
        tk.Frame(parent, bg=GREY, height=1).pack(fill='x', padx=12, pady=4)

    # Operational Update Loops
    def _show_game_over(self):
        """Spawns an overlay modal notification capturing performance metrics upon clock expiration."""
        ovl = tk.Toplevel(self.root)
        ovl.geometry("380x200+0+200") # Center aligned directly overlapping upper sections
        ovl.config(bg=BG)
        ovl.attributes('-topmost', True)
        tk.Label(ovl, text="GAME OVER", font=('Courier', 30, 'bold'), fg=RED_C, bg=BG).pack(pady=20)
        tk.Label(ovl, text=f"Punteggio Finale: {self.state.get('score', 0)}", font=('Courier', 15), fg=WHITE, bg=BG).pack()

    def _update(self):
        """Main periodic refresh execution tracking shared metrics at 20 Hz."""
        s = self.state

        # Update Score values
        self.lbl_score.config(text=str(s.get('score', 0)))

        # Process Countdown Timeline
        if s['recording_active']:
            elapsed = time.time() - s['start_time']
            rem = max(0, GAME_DURATION - int(elapsed))
            self.lbl_timer.config(text=str(rem), fg=RED_C if rem < 10 else WHITE)

            # Trigger session wrap up when time runs out
            if rem <= 0 and not s.get('game_over_sent', False):
                self.lbl_timer.config(text='0')
                s['recording_active'] = False
                s['game_over_sent'] = True

                # Broadcast game over alert payload across ROS networks
                msg = Bool()
                msg.data = True
                self.node.game_over_pub.publish(msg)
                self._show_game_over()

        # EMG Amplitude evaluation filter
        if not s.get('emg_calibrated', False):
            valore_emg = 0.0
            zone_text = 'NON CALIBRATO'
            bar_color = GREY
        else:
            valore_emg = s.get('emg', 0.0)
            if s['emg'] < DEAD_THRESH:
                bar_color = GREY
                zone_text = 'DEAD ZONE'
                zone_color = WHITE
            elif s['emg'] < BOOST_THRESH:
                bar_color = GREEN
                zone_text = '▶ NORMALE'
                zone_color = GREEN
            else:
                bar_color = RED_C
                zone_text = '⚡ BOOST'
                zone_color = RED_C

        # Animate and recolor graphical progress bars based on signal tiers
        bar_w = max(2, int(356 * valore_emg))
        self.emg_canvas.coords(self.emg_bar, 2, 2, bar_w, 34)
        self.emg_canvas.itemconfig(self.emg_bar, fill=bar_color)
        self.lbl_emg_pct.config(text=f'{int(valore_emg * 100)}%')

        # Evaluate IMU kinematics to toggle directional arrow illumination
        p, r = s['pitch'], s['roll']
        th = 0.1

        up    = ARROW_ON if p > th else ARROW_OFF
        down  = ARROW_ON if p < -th else ARROW_OFF
        right = ARROW_ON if r > th else ARROW_OFF
        left  = ARROW_ON if r < -th else ARROW_OFF

        self.canvas_imu.itemconfig(self.arr_up, fill=up) # if p > th else ARROW_OFF)
        self.canvas_imu.itemconfig(self.arr_dn, fill=down) # if p < -th else ARROW_OFF)
        self.canvas_imu.itemconfig(self.arr_rt, fill=right) # if r > th else ARROW_OFF)
        self.canvas_imu.itemconfig(self.arr_lf, fill=left) # if r < -th else ARROW_OFF)
  
        # Update velocity command outputs
        lx = s.get('cmd_lx', 0.0)
        ly = s.get('cmd_ly', 0.0)
        lz = s.get('cmd_lz', 0.0)
        az = s.get('cmd_az', 0.0)
        self.lbl_vx.config(text=f'X: {lx:+.3f}')
        self.lbl_vy.config(text=f'Y: {ly:+.3f}')
        self.lbl_vz.config(text=f'Z: {lz:+.3f}')
        
        # Refresh connectivity status dashboard indicators
        ros_ok = s.get('ros_ok', False)
        self.lbl_status.config(
            text='⬤ ROS2 NETWORK CONNECTED' if ros_ok else '⬤ WAITING FOR ROS2 NODES...',
            fg=GREEN if ros_ok else GREY
        )

        self.root.after(50, self._update)  # Schedule next cycle (20 Hz)

    def run(self):
        self.root.mainloop()

# ─────────────────────────────────────────────
# Execution Initializer
# ─────────────────────────────────────────────

def ros_thread(state, node_holder):
    """Worker background thread isolating standard blocking ROS spin cycles."""
    rclpy.init()
    node = HUDNode(state)
    node_holder['node'] = node
    state['ros_ok'] = True
    try:
        rclpy.spin(node)
    except Exception:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        state['ros_ok'] = False


if __name__ == '__main__':
    # Inter-thread shared storage dictionary linking GUI widgets with ROS updates
    shared_state = {
        'emg': 0.0, 'acc': {'x': 0.0, 'y': 0.0, 'z': 1.0},
        'pitch': 0.0, 'roll': 0.0, 'cmd_lx': 0.0, 'cmd_ly': 0.0, 'cmd_lz': 0.0, 'cmd_az': 0.0,
        'score': 0, 'start_time': time.time(), 'recording_active': False, 'game_over_sent': False, 'emg_calibrated': False 
    }

    # Spin up network tasks safely away from Tkinter UI assets
    node_holder = {}
    t = threading.Thread(target=ros_thread, args=(shared_state, node_holder), daemon=True)
    t.start()

    # Block until background components confirm initialization handles are built
    while 'node' not in node_holder:
        time.sleep(0.1)

    # Invoke graphics frameworks safely bound on main core execution spaces
    hud = HUD(shared_state, node_holder['node'])
    hud.run()