# ========================================================================
# PROJECT: ISO 23247 Hardware-in-the-Loop DEP eVTOL Digital Twin
# FILE:    Main_Code_18.py  (Streamlit Web Edition — Evaluator Commented)
#
# PHYSICAL TEST BENCH HARDWARE STACK:
#   - Microcontroller: ESP32-WROOM-32 (115200 baud JSON UART @ 50 Hz)
#   - Propulsion:      A2212 1000KV BLDC Motor + 1045 Prop + 30A ESC + 12V SMPS
#   - Sensors:         HX711 5 kg Load Cell (thrust_g) + INA219 (voltage, current_A, power_W)
#   - Structure:       3D-Printed PLA Horizontal Cantilever Motor Mount (Tg ~ 60°C)
#
# EVALUATOR ARCHITECTURE GUIDE:
#   1. Dedicated 50 Hz Background OS Thread (TelemetryEngine via @st.cache_resource):
#      Decouples USB-Serial I/O, MQTT co-simulation (Ansys Twin Builder), LPTN
#      thermal ODE stepping, and lossless data logging from Streamlit's UI thread.
#      Slider drags or tab switches NEVER interrupt 50 Hz serial acquisition.
#   2. Collision-Free Multi-Rate UI (Max 2 @st.fragment Timers):
#      - Fragment 1 (Left pane, default 2 FPS): PLA safety banner, hardware &
#        thermal KPIs, 8-rotor eVTOL extrapolation, and 4 lightweight Plotly dicts.
#      - Fragment 2 (Right pane, default every 3.0 s): White-canvas 3D CAD thermal map.
#      - Zero background timers inside hidden st.tabs() prevents React delta crashes.
#      - CSS overrides [data-stale="true"] opacity dimming to eliminate chart flashing.
#   3. Real-Time Physics Layer (BLDCThermalModel):
#      Solves coupled 2-node Stator/Bell thermal ODEs on every hardware sample and
#      enforces 48°C Caution and 55°C Critical alerts to protect the PLA mount.
#   4. Automatic WebGL Protection (_simplify_mesh_numpy):
#      Voxel vertex clustering caps each uploaded STL at 3,500 triangles so high-poly
#      Fusion 360 exports stream reliably without crashing browser WebGL memory.
#
# CHANGELOG / REVISION HISTORY:
# Includes Polynomial Regression, Calibration of Load Cell, MQTT Broker
# --- EDITED: Added Zero-Lag Serial Sync, Safe E-Stop Disarm, Static
#     Chart Persistence, CSV Export, and 8-Rotor eVTOL Extrapolation ---
# --- EDITED: Integrated Seaborn Statistical Suite ---
# --- EDITED: Added Automated Mission Profile (Autonomous Flight Cycle) ---
# --- EDITED: Added Two-Way Ansys Twin Builder Interface & MQTT Callbacks ---
# --- FIXED: Background Thread safe MQTT Callback data store (Cache Resource) ---
# --- FIXED: Cached Persistent Serial Object to survive Slider Reruns ---
# --- FIXED: Manual PWM Sync inside live loop & Dedicated Voltage KPI ---
# --- EDITED: Integrated Python LPTN 3D Motor Thermal Model & 55°C PLA Mount Alert ---
# --- EDITED: Upgraded 3D Thermal Twin to Exact CAD Assembly (.stl) Mesh3d Mapping ---
# --- EDITED: Added Motor CAD Orientation/Offset Controls & Ansys Turbo Palette ---
# --- EDITED: Replaced Sidebar with Individual Settings Tabs + Pinned Safety Bar ---
# --- EDITED: Split Layout — All 2D/Seaborn Graphs on Left | Live 3D Thermal Twin on Right ---
# --- EDITED: Moved Ansys Twin Builder Feedback (ROM Predictions) into its own Tab ---
# --- EDITED: Added Independent PLA Mount CAD Orientation & Offset Controls ---
# --- EDITED: Dual-Buffer Logging (200-sample Live Window + Unbounded Full-Run CSV Log) ---
# --- EDITED: Set 3D Thermal Simulation Canvas to White Background (theme=None) ---
# --- OPTIMIZED: Background 50 Hz I/O Thread + @st.fragment Multi-Rate UI +
#     In-Place Figure Mutation (<1 ms) + Static Plotly Keys + Deferred CSV ---
# --- FIXED (v18 Streamlit): Collapsed 6 competing @st.fragment timers down to 2
#     (removed hidden tab timers) to eliminate React delta white-screen crashes ---
# --- FIXED (v18 Streamlit): Disabled [data-stale="true"] opacity dimming via CSS,
#     removed stateful keys on live st.plotly_chart, and switched to plain-dict figures ---
# --- OPTIMIZED (v18 Streamlit): Added NumPy voxel mesh decimation (<=3,500 tris/part)
#     and auto-detection for 3D_Model/Motor Mount.stl to prevent WebGL OOM freezes ---
# --- DOCS (v18 Streamlit): Added evaluator architecture header & inline physics/CAD comments ---
# ========================================================================

# --- Library Imports ---
import streamlit as st                      # Web dashboard framework & @st.fragment partial reruns
import paho.mqtt.client as mqtt             # Asynchronous MQTT client for Ansys Twin Builder co-simulation
import serial                               # PySerial for bidirectional USB-UART link with the ESP32
import pandas as pd                         # Tabular data structures for CSV export & Seaborn stats
import json                                 # Serialization/deserialization of ESP32 & MQTT JSON packets
import time                                 # High-resolution timers for mission profiling & rate tracking
import io                                   # In-memory byte streams for uploaded CAD files
import os                                   # Local filesystem checks for auto-loading STLs
import struct                               # Low-level binary unpacking for built-in STL parser fallback
import threading                            # Dedicated 50 Hz background I/O thread + thread-safe locks
import numpy as np                          # Vectorized math, LPTN ODEs, 3D transforms, mesh decimation, polyfit
import collections                          # Fixed-length deque for O(1) sliding-window live buffering
import seaborn as sns                       # Statistical plotting (Pearson correlation heatmap & CI regression)
import matplotlib.pyplot as plt             # Rendering backend for Seaborn figures

# Optional trimesh library: supports both .stl and .obj meshes cleanly.
# Falls back automatically to the built-in NumPy binary/ASCII STL parser if absent.
try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False

# ==========================================
# 1. PAGE CONFIGURATION & ANTI-FLICKER CSS
# ==========================================
st.set_page_config(page_title="DEP Digital Twin", layout="wide", initial_sidebar_state="collapsed")

# Align Matplotlib/Seaborn styling with Streamlit's dark dashboard theme
plt.style.use("dark_background")
sns.set_theme(style="darkgrid", rc={
    "axes.facecolor": "#121212",
    "figure.facecolor": "#0E1117",
    "grid.color": "#2A2A2A",
    "text.color": "#FFFFFF",
    "axes.labelcolor": "#CCCCCC",
    "xtick.color": "#CCCCCC",
    "ytick.color": "#CCCCCC"
})

# Anti-flicker CSS: disables Streamlit's built-in stale-element opacity dimming during fragment ticks
# (which was causing KPI cards and Plotly charts to visibly flash on every update).
st.markdown("""
    <style>
    [data-stale="true"] {
        opacity: 1 !important;
        transition: none !important;
    }
    .stPlotlyChart, div[data-testid="stPlotlyChart"], div[data-testid="metric-container"] {
        transition: none !important;
    }
    div[data-testid="metric-container"] {
        background-color: #1E1E1E;
        border: 1px solid #333;
        padding: 12px 15px;
        border-radius: 8px;
        box-shadow: 0 4px 6px rgba(0, 0, 0, 0.3);
    }
    .ansys-header { color: #F2C94C; font-weight: bold; margin-bottom: 4px; }
    .thermal-header { color: #FF5733; font-weight: bold; margin-bottom: 4px; }
    button[data-baseweb="tab"] {
        font-weight: 600;
        padding: 8px 14px;
    }
    </style>
""", unsafe_allow_html=True)

st.title("🚁 DEP Digital Twin Analytics Engine")
st.markdown("Real-time Bidirectional Cyber-Physical Telemetry & Exact CAD 3D Thermal Dashboard")

# ==========================================
# 2. PHYSICS MODEL (LPTN) & 50 Hz BACKGROUND ENGINE
# ==========================================
# Thermal safety limits for the 3D-printed PLA horizontal cantilever motor mount (Tg ~ 60°C)
PLA_CAUTION_TEMP_C = 48.0
PLA_CRITICAL_TEMP_C = 55.0

# Characteristic exponential conduction decay length along the PLA mount (mm)
PLA_THERMAL_DECAY_MM = 22.0

# Lightweight live plot point caps (full 50 Hz dataset is still archived losslessly in full_log)
LIVE_TIME_WINDOW_SAMPLES = 150   # ~3 seconds of smooth rolling 50 Hz data
LIVE_SWEEP_MAX_POINTS = 200      # Preserves all prior throttle steps without SVG slowdown
DEFAULT_MAX_FACES_PER_PART = 3500  # Keeps 3D WebSocket payloads ~150 KB to prevent WebGL crashes


class BLDCThermalModel:
    """
    Real-time 2-node Lumped-Parameter Thermal Network (LPTN) for an A2212 1000KV BLDC motor.

    Governing Equations:
      - Heat Generation:  P_loss = I^2 * R_25 * [1 + alpha * (T_s - 25)] + 0.05 * P_elec
      - Prop Convection:  h_conv = 12.0 + 4.5 * sqrt(Thrust_g)
      - Stator Node ODE:  C_s * dT_s/dt = P_loss - (T_s - T_b)/R_gap - (T_s - T_amb)/R_mount
      - Bell Node ODE:    C_b * dT_b/dt = (T_s - T_b)/R_gap - h_conv * A_b * (T_b - T_amb)
    """
    def __init__(self, t_amb=25.0):
        self.t_amb = float(t_amb)
        self.t_stator = float(t_amb)    # Node 1: Inner copper stator windings (°C)
        self.t_bell = float(t_amb)      # Node 2: Outer spinning rotor bell (°C)
        self.t_mount = float(t_amb)     # Derived interface: Stator base / PLA mount contact face (°C)

        self.r_25 = 0.12                # Effective winding resistance at 25°C (Ohms)
        self.alpha_cu = 0.00393         # Copper temperature coefficient of resistance (1/°C)
        self.c_stator = 14.0            # Stator copper/iron thermal capacitance (J/K)
        self.c_bell = 10.5              # Rotor bell + magnet thermal capacitance (J/K)
        self.r_gap = 1.8                # Air-gap thermal resistance from stator to bell (K/W)
        self.r_mount = 8.5              # Conductive resistance from stator base to PLA mount (K/W)
        self.area_bell = 0.0023         # External convective area of Ø27.5mm x 20mm rotor bell (m²)

    def reset(self, t_amb=None):
        """Resets all thermal nodes back to ambient room temperature."""
        if t_amb is not None:
            self.t_amb = float(t_amb)
        self.t_stator = self.t_amb
        self.t_bell = self.t_amb
        self.t_mount = self.t_amb

    def step(self, current_a, power_w, thrust_g, dt):
        """Advances the coupled thermal ODEs forward by exact hardware time step dt (seconds)."""
        # Guard against non-positive or >1 s timestamp jumps (e.g., reconnects) that destabilize Euler integration
        if dt <= 0.0 or dt > 1.0:
            return

        # 1. Copper winding resistance rises linearly with stator temperature: R(T) = R_25 * [1 + alpha * (T_s - 25)]
        r_eff = self.r_25 * (1.0 + self.alpha_cu * (self.t_stator - 25.0))
        # 2. Total internal motor heat loss (W): I^2*R Joule heating + ~5% magnetic core/switching loss
        p_loss = (max(current_a, 0.0) ** 2) * r_eff + 0.05 * max(power_w, 0.0)
        # 3. Forced convective heat-transfer coefficient (W/m^2-K) boosted by propeller downwash (~sqrt(Thrust))
        h_conv = 12.0 + 4.5 * np.sqrt(max(thrust_g, 0.0))

        # 4. Heat transfer pathways (Watts) between the 2 lumped thermal nodes and the ambient/mount sinks
        q_stator_to_bell = (self.t_stator - self.t_bell) / self.r_gap           # Across internal air gap
        q_stator_to_mount = (self.t_stator - self.t_amb) / self.r_mount         # Conducted into PLA mount
        q_conv_bell = h_conv * self.area_bell * (self.t_bell - self.t_amb)      # Convected to propwash air

        # 5. Forward-Euler time-stepping of the coupled thermal capacitances (J/K)
        self.t_stator += ((p_loss - q_stator_to_bell - q_stator_to_mount) / self.c_stator) * dt
        self.t_bell += ((q_stator_to_bell - q_conv_bell) / self.c_bell) * dt
        # Empirical interface coupling (45% of stator rise) estimating the stator-base / PLA mount face temperature
        self.t_mount = self.t_amb + 0.45 * (self.t_stator - self.t_amb)


class TelemetryEngine:
    """
    Thread-safe 50 Hz background cyber-physical acquisition & control engine.
    Decouples USB Serial I/O, MQTT publishing, and LPTN physics completely from the UI thread.
    """
    def __init__(self, t_amb=25.0):
        # Separate mutex locks ensure UI snapshot reads never block on USB-Serial hardware I/O
        self._data_lock = threading.Lock()      # Protects telemetry buffers, thermal state, and setpoints
        self._serial_lock = threading.Lock()    # Protects exclusive PySerial port open/read/write/close
        self._stop_event = threading.Event()    # Signals clean shutdown to the 50 Hz worker thread
        self._thread = None                     # Handle to the daemonized background I/O thread

        self.ser = None
        self.mqtt_client = None
        self.mqtt_connected = False

        self.serial_port = "COM6"
        self.baud_rate = 115200
        self.mqtt_ip = "127.0.0.1"
        self.mqtt_port = 1883

        self.is_connected = False
        self.is_running = False
        self.estop_triggered = False

        self.target_pwm = 1000
        self.cal_factor = 1.0
        self._pending_tare = False
        self._last_sent_pwm = None
        self._last_sent_cal = None

        self.mission_active = False
        self.mission_start_time = 0.0

        # Dual-Buffer Lossless Logging:
        #   - data_buffer: O(1) sliding window (150 samples ~ 3 s @ 50 Hz) for smooth live time-series plots
        #   - full_log:    unbounded archive storing every hardware packet for full-run CSV export & Seaborn stats
        self.data_buffer = collections.deque(maxlen=LIVE_TIME_WINDOW_SAMPLES)
        self.full_log = []
        self.start_millis = None                # ESP32 millis() reference captured on first valid sample
        self.last_thermal_time = None           # Previous sample timestamp (s) for exact ODE dt integration
        self.thermal_model = BLDCThermalModel(t_amb=t_amb)

        self.ansys_data = {
            "rom_temp_c": 0.0,
            "rom_predicted_thrust": 0.0,
            "rom_status": "Waiting..."
        }

        self._recent_rx_times = collections.deque(maxlen=60)
        self.rx_hz = 0.0
        self.last_error = None
        self.notice = None

    def probe_serial(self, port, baud):
        """Verifies the ESP32 COM port exists without triggering a board reboot."""
        with self._serial_lock:
            test_ser = serial.Serial()
            test_ser.port = port
            test_ser.baudrate = baud
            test_ser.timeout = 0.1
            # Disable DTR/RTS before opening so the ESP32 USB-UART bridge does NOT auto-reset the board/ESC
            test_ser.setDTR(False)
            test_ser.setRTS(False)
            test_ser.open()
            test_ser.close()
            self.serial_port = port
            self.baud_rate = baud
            self.is_connected = True
            self.last_error = None

    def set_target_pwm(self, pwm):
        with self._data_lock:
            self.target_pwm = int(pwm)

    def set_cal_factor(self, cal):
        with self._data_lock:
            self.cal_factor = float(cal)

    def set_ambient_temp(self, t_amb):
        with self._data_lock:
            self.thermal_model.t_amb = float(t_amb)

    def reset_thermal(self, t_amb):
        with self._data_lock:
            self.thermal_model.reset(float(t_amb))
            self.last_thermal_time = None

    def request_tare(self):
        with self._data_lock:
            self._pending_tare = True

    def start_mission(self):
        with self._data_lock:
            if self.is_running:
                self.mission_active = True
                self.mission_start_time = time.time()
                self._last_sent_pwm = None

    def clear_data(self, t_amb):
        with self._data_lock:
            self.data_buffer.clear()
            self.full_log.clear()
            self.start_millis = None
            self.last_thermal_time = None
            self._recent_rx_times.clear()
            self.rx_hz = 0.0
            self.thermal_model.reset(float(t_amb))

    def start(self, port, baud, mqtt_ip, mqtt_port):
        if self.is_running and self._thread is not None and self._thread.is_alive():
            return

        self.serial_port = port
        self.baud_rate = baud
        self.mqtt_ip = mqtt_ip
        self.mqtt_port = int(mqtt_port)
        self.estop_triggered = False
        self.last_error = None
        self.notice = None
        with self._data_lock:
            self.last_thermal_time = None
            self._last_sent_pwm = None
            self._last_sent_cal = None

        self._stop_event.clear()
        self.is_running = True
        self._thread = threading.Thread(target=self._io_loop, name="DEP_50Hz_IO", daemon=True)
        self._thread.start()

    def stop(self):
        self.is_running = False
        self.mission_active = False
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._close_serial()
        self._disconnect_mqtt()

    def emergency_stop(self):
        """Hardware-priority E-STOP: flushes 1000 µs disarm directly before stopping the thread."""
        self.target_pwm = 1000
        self.mission_active = False
        self.estop_triggered = True
        self.is_running = False
        self._stop_event.set()

        err_msg = None
        with self._serial_lock:
            try:
                if self.ser is not None and self.ser.is_open:
                    cmd = {"pwm": 1000, "cal": self.cal_factor, "tare": 0}
                    self.ser.write((json.dumps(cmd) + "\n").encode())
                    self.ser.flush()
            except Exception as e:
                err_msg = str(e)

        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=0.8)
        self._close_serial()
        self._disconnect_mqtt()
        return err_msg

    def _close_serial(self):
        with self._serial_lock:
            try:
                if self.ser is not None and self.ser.is_open:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None

    def _disconnect_mqtt(self):
        try:
            if self.mqtt_client is not None:
                self.mqtt_client.loop_stop()
                self.mqtt_client.disconnect()
        except Exception:
            pass
        self.mqtt_client = None
        self.mqtt_connected = False

    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties):
        client.subscribe("evtol/rotor1/predictions")
        with self._data_lock:
            self.ansys_data["rom_status"] = "Connected"

    def _on_mqtt_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode())
            with self._data_lock:
                if "rom_temp_c" in payload:
                    self.ansys_data["rom_temp_c"] = float(payload["rom_temp_c"])
                if "rom_thrust_g" in payload:
                    self.ansys_data["rom_predicted_thrust"] = float(payload["rom_thrust_g"])
        except Exception:
            pass

    def _send_serial_cmd(self, pwm, cal, tare):
        with self._serial_lock:
            if self.ser is not None and self.ser.is_open:
                cmd = {"pwm": int(pwm), "cal": float(cal), "tare": int(tare)}
                self.ser.write((json.dumps(cmd) + "\n").encode())
                self.ser.flush()

    def _io_loop(self):
        """Dedicated 50 Hz cyber-physical loop running off the Streamlit UI thread."""
        try:
            with self._serial_lock:
                self.ser = serial.Serial()
                self.ser.port = self.serial_port
                self.ser.baudrate = self.baud_rate
                self.ser.timeout = 0.03
                self.ser.setDTR(False)
                self.ser.setRTS(False)
                self.ser.open()
                self.ser.reset_input_buffer()

            try:
                self.mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "DEP_Dashboard_Node")
                self.mqtt_client.on_connect = self._on_mqtt_connect
                self.mqtt_client.on_message = self._on_mqtt_message
                self.mqtt_client.connect(self.mqtt_ip, self.mqtt_port, keepalive=60)
                self.mqtt_client.loop_start()
                self.mqtt_connected = True
                self.notice = None
            except Exception:
                with self._data_lock:
                    self.ansys_data["rom_status"] = "Offline"
                self.notice = (
                    f"⚠️ MQTT Broker not found at {self.mqtt_ip}:{self.mqtt_port} — "
                    "running with local Python 3D thermal twin."
                )

            while not self._stop_event.is_set() and self.is_running:
                try:
                    # --- A. COMMAND UPLINK (Dashboard -> ESP32) ---
                    with self._data_lock:
                        mission_on = self.mission_active
                        mission_t0 = self.mission_start_time
                        desired_pwm = self.target_pwm
                        desired_cal = self.cal_factor
                        tare_flag = 1 if self._pending_tare else 0
                        self._pending_tare = False

                    if mission_on:
                        elapsed = time.time() - mission_t0
                        if elapsed < 5.0:
                            desired_pwm = 1200   # Phase 1: Spool-up (0–5 s)
                        elif elapsed < 8.0:
                            desired_pwm = 1800   # Phase 2: Peak climb thrust (5–8 s)
                        elif elapsed < 18.0:
                            desired_pwm = 1500   # Phase 3: Sustained hover (8–18 s)
                        elif elapsed < 22.0:
                            desired_pwm = 1200   # Phase 4: Controlled descent (18–22 s)
                        else:
                            desired_pwm = 1000   # Phase 5: Disarm (>22 s)
                            with self._data_lock:
                                self.mission_active = False
                                self.target_pwm = 1000

                    # Change-only command transmission: avoids saturating ESP32 UART RX during steady throttle
                    if (
                        self._last_sent_pwm != desired_pwm
                        or self._last_sent_cal != desired_cal
                        or tare_flag == 1
                    ):
                        self._send_serial_cmd(desired_pwm, desired_cal, tare_flag)
                        self._last_sent_pwm = desired_pwm
                        self._last_sent_cal = desired_cal

                    # --- B. TELEMETRY DOWNLINK (ESP32 -> Dashboard) ---
                    raw_line = b""
                    with self._serial_lock:
                        if self.ser is not None and self.ser.is_open:
                            # Flush stale OS serial backlog (>512 bytes) so dashboard always shows live hardware state
                            if self.ser.in_waiting > 512:
                                self.ser.reset_input_buffer()
                            raw_line = self.ser.readline()

                    line = raw_line.decode("utf-8", errors="ignore").strip()
                    if line:
                        payload = json.loads(line)

                        if self.mqtt_connected and self.mqtt_client is not None:
                            self.mqtt_client.publish("evtol/rotor1/telemetry", line)

                        now_wall = time.time()
                        now_s = payload["time"] / 1000.0
                        power_w = float(payload["power_W"])
                        thrust_g = float(payload["thrust_g"])
                        eff = thrust_g / power_w if power_w > 0.5 else 0.0

                        with self._data_lock:
                            if self.last_thermal_time is not None:
                                dt = now_s - self.last_thermal_time
                                self.thermal_model.step(
                                    float(payload["current_A"]), power_w, thrust_g, dt
                                )
                            self.last_thermal_time = now_s

                            if self.start_millis is None:
                                self.start_millis = payload["time"]

                            time_s = (payload["time"] - self.start_millis) / 1000.0
                            tm = self.thermal_model
                            sample = {
                                "time_s": time_s,
                                "thrust_g": thrust_g,
                                "voltage": float(payload["voltage"]),
                                "current_A": float(payload["current_A"]),
                                "power_W": power_w,
                                "pwm": int(payload["pwm"]),
                                "efficiency_g_W": eff,
                                "stator_temp_c": round(tm.t_stator, 2),
                                "bell_temp_c": round(tm.t_bell, 2),
                                "mount_temp_c": round(tm.t_mount, 2)
                            }
                            self.data_buffer.append(sample)
                            self.full_log.append(sample)

                            self._recent_rx_times.append(now_wall)
                            if len(self._recent_rx_times) >= 5:
                                span = self._recent_rx_times[-1] - self._recent_rx_times[0]
                                if span > 0:
                                    self.rx_hz = (len(self._recent_rx_times) - 1) / span
                    else:
                        time.sleep(0.002)

                except (json.JSONDecodeError, KeyError, ValueError):
                    pass

        except Exception as e:
            self.last_error = f"Serial Connection Failed: {e}"
            self.is_running = False
            self.is_connected = False
            self.mission_active = False
        finally:
            self._close_serial()
            self._disconnect_mqtt()

    def get_snapshot(self, max_sweep_points=LIVE_SWEEP_MAX_POINTS):
        """Returns a fast thread-safe copy of live & strided telemetry plus thermal/ROM state."""
        with self._data_lock:
            live_list = list(self.data_buffer)
            n_full = len(self.full_log)
            if n_full <= max_sweep_points:
                sweep_list = list(self.full_log)
            else:
                step = max(1, n_full // max_sweep_points)
                sweep_list = self.full_log[::step]
                if sweep_list[-1] is not self.full_log[-1]:
                    sweep_list.append(self.full_log[-1])

            tm = self.thermal_model
            return {
                "live": live_list,
                "sweep": sweep_list,
                "full_count": n_full,
                "live_count": len(live_list),
                "duration_s": self.full_log[-1]["time_s"] if n_full > 0 else 0.0,
                "t_stator": tm.t_stator,
                "t_bell": tm.t_bell,
                "t_mount": tm.t_mount,
                "t_amb": tm.t_amb,
                "ansys": dict(self.ansys_data),
                "mission_active": self.mission_active,
                "rx_hz": self.rx_hz,
                "active_pwm": self._last_sent_pwm if self._last_sent_pwm is not None else self.target_pwm,
                "is_running": self.is_running,
                "is_connected": self.is_connected,
                "last_error": self.last_error,
                "notice": self.notice
            }

    def get_thermal_snapshot(self):
        with self._data_lock:
            tm = self.thermal_model
            return tm.t_stator, tm.t_bell, tm.t_mount, tm.t_amb

    def get_full_log_copy(self):
        with self._data_lock:
            return list(self.full_log)


# Singleton resource persisted across Streamlit reruns so the 50 Hz thread and COM handle stay alive
@st.cache_resource
def get_telemetry_engine():
    return TelemetryEngine(t_amb=25.0)


engine = get_telemetry_engine()


# ==========================================
# CAD LOADER, AUTO-DECIMATION & THERMAL WEIGHTS
# ==========================================
@st.cache_data(show_spinner=False)
def _read_local_file_cached(path, mtime):
    with open(path, "rb") as f:
        return f.read()


def _parse_stl_numpy(file_bytes):
    """Zero-dependency fallback parser supporting both Binary and ASCII .stl files."""
    # Standard Binary STL layout: 80-byte header + 4-byte uint32 triangle count + 50 bytes per triangle
    if len(file_bytes) >= 84:
        tri_count = struct.unpack("<I", file_bytes[80:84])[0]
        if len(file_bytes) == 84 + tri_count * 50:
            stl_dtype = np.dtype([
                ("normal", "<f4", (3,)),
                ("v0", "<f4", (3,)),
                ("v1", "<f4", (3,)),
                ("v2", "<f4", (3,)),
                ("attr", "<u2")
            ])
            raw = np.frombuffer(file_bytes, dtype=stl_dtype, offset=84, count=tri_count)
            all_verts = np.hstack([raw["v0"], raw["v1"], raw["v2"]]).reshape(-1, 3).astype(np.float32)
            verts, inv = np.unique(all_verts, axis=0, return_inverse=True)
            faces = inv.reshape(-1, 3).astype(np.int32)
            return verts, faces

    text = file_bytes.decode("utf-8", errors="ignore")
    coords = []
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("vertex "):
            parts = stripped.split()
            if len(parts) >= 4:
                coords.append((float(parts[1]), float(parts[2]), float(parts[3])))
    if len(coords) < 3:
        raise ValueError("No valid triangle vertices found in STL file.")
    all_verts = np.asarray(coords, dtype=np.float32)
    n_tris = len(all_verts) // 3
    all_verts = all_verts[:n_tris * 3]
    verts, inv = np.unique(all_verts, axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3).astype(np.int32)
    return verts, faces


def _simplify_mesh_numpy(verts, faces, max_faces=DEFAULT_MAX_FACES_PER_PART):
    """
    Fast, dependency-free voxel vertex clustering to keep CAD triangle counts WebGL-safe.
    Prevents multi-megabyte WebSocket floods that crash browser tabs to a white screen.
    """
    if max_faces <= 0 or len(faces) <= max_faces:
        return verts, faces

    bbox_min = verts.min(axis=0)
    bbox_span = np.maximum(verts.max(axis=0) - bbox_min, 1e-3)
    diag = float(np.linalg.norm(bbox_span))

    # Binary search over voxel grid size (10 iterations) to land tightly below max_faces
    # while preserving CAD silhouette and smooth vertex centroids
    best_v, best_f = verts, faces
    lo, hi = diag / 250.0, diag / 10.0
    for _ in range(10):
        cell = 0.5 * (lo + hi)
        # Quantize vertices into 3D voxel cells and average vertices inside each occupied cell
        q = np.floor((verts - bbox_min) / cell).astype(np.int32)
        _, uniq_idx, inv_map = np.unique(q, axis=0, return_index=True, return_inverse=True)
        n_cells = len(uniq_idx)
        sums = np.zeros((n_cells, 3), dtype=np.float64)
        counts = np.bincount(inv_map, minlength=n_cells).astype(np.float64)
        np.add.at(sums, inv_map, verts)
        new_verts = (sums / counts[:, None]).astype(np.float32)

        remapped = inv_map[faces]
        valid = (
            (remapped[:, 0] != remapped[:, 1])
            & (remapped[:, 1] != remapped[:, 2])
            & (remapped[:, 0] != remapped[:, 2])
        )
        new_faces = remapped[valid].astype(np.int32)
        if len(new_faces) > 0:
            sorted_f = np.sort(new_faces, axis=1)
            _, f_uniq = np.unique(sorted_f, axis=0, return_index=True)
            new_faces = new_faces[f_uniq]

        if len(new_faces) <= max_faces and len(new_faces) >= 4:
            best_v, best_f = new_verts, new_faces
            hi = cell
        else:
            lo = cell
    return best_v, best_f


def _min_dist_to_cloud(query_pts, target_pts, max_targets=400, chunk_size=1024):
    if len(target_pts) > max_targets:
        idx = np.linspace(0, len(target_pts) - 1, max_targets, dtype=int)
        ref = target_pts[idx]
    else:
        ref = target_pts

    dists = np.empty(len(query_pts), dtype=np.float32)
    for start in range(0, len(query_pts), chunk_size):
        end = min(start + chunk_size, len(query_pts))
        diff = query_pts[start:end, None, :] - ref[None, :, :]
        dists[start:end] = np.sqrt(np.min(np.sum(diff * diff, axis=2), axis=1))
    return dists


def _transform_verts(verts, rot_deg=(0.0, 0.0, 0.0), offset_mm=(0.0, 0.0, 0.0)):
    rx, ry, rz = np.radians(rot_deg)
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)

    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=np.float32)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=np.float32)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=np.float32)

    R = Rz @ Ry @ Rx
    return np.round((verts @ R.T) + np.asarray(offset_mm, dtype=np.float32), 2)


@st.cache_data(show_spinner=False)
def load_cad_mesh(file_bytes, file_ext="stl", scale_to_mm=1.0, max_faces=DEFAULT_MAX_FACES_PER_PART):
    """Parses, optionally simplifies, and caches deduplicated (verts, faces, raw_tris) in RAM."""
    if HAS_TRIMESH:
        loaded = trimesh.load(io.BytesIO(file_bytes), file_type=file_ext, force="mesh")
        if isinstance(loaded, trimesh.Scene):
            loaded = trimesh.util.concatenate(list(loaded.geometry.values()))
        verts = np.asarray(loaded.vertices, dtype=np.float32) * float(scale_to_mm)
        faces = np.asarray(loaded.faces, dtype=np.int32)
    else:
        if file_ext.lower() != "stl":
            raise ImportError("Install trimesh ('pip install trimesh') to load non-STL files.")
        verts, faces = _parse_stl_numpy(file_bytes)
        verts = verts * float(scale_to_mm)

    raw_tris = len(faces)
    if max_faces > 0 and raw_tris > max_faces:
        verts, faces = _simplify_mesh_numpy(verts, faces, max_faces=max_faces)
    return verts, faces, raw_tris


@st.cache_data(show_spinner=False)
def precompute_cad_thermal_fields(
    motor_bytes, motor_ext, mount_bytes, mount_ext,
    scale_to_mm=1.0,
    motor_rot=(0.0, 0.0, 0.0), motor_offset=(0.0, 0.0, 0.0),
    mount_rot=(0.0, 0.0, 0.0), mount_offset=(0.0, 0.0, 0.0),
    max_faces=DEFAULT_MAX_FACES_PER_PART
):
    """Precomputes static spatial heat-transfer weights once per CAD/alignment change."""
    result = {"motor": None, "mount": None, "raw_tris": 0, "opt_tris": 0}
    motor_verts = None
    mount_verts = None

    if motor_bytes is not None:
        motor_verts, motor_faces, raw_m = load_cad_mesh(motor_bytes, motor_ext, scale_to_mm, max_faces)
        motor_verts = _transform_verts(motor_verts, motor_rot, motor_offset)
        result["motor"] = {"verts": motor_verts, "faces": motor_faces}
        result["raw_tris"] += raw_m
        result["opt_tris"] += len(motor_faces)

    if mount_bytes is not None:
        mount_verts, mount_faces, raw_p = load_cad_mesh(mount_bytes, mount_ext, scale_to_mm, max_faces)
        mount_verts = _transform_verts(mount_verts, mount_rot, mount_offset)
        result["mount"] = {"verts": mount_verts, "faces": mount_faces}
        result["raw_tris"] += raw_p
        result["opt_tris"] += len(mount_faces)

    if motor_verts is not None:
        m_center = motor_verts.mean(axis=0)
        if mount_verts is not None:
            d_motor_to_mount = _min_dist_to_cloud(motor_verts, mount_verts)
            contact_mask = d_motor_to_mount <= (d_motor_to_mount.min() + 3.0)
            contact_pt = motor_verts[contact_mask].mean(axis=0)
            axis_vec = m_center - contact_pt
            norm = np.linalg.norm(axis_vec)
            axis_dir = axis_vec / norm if norm > 1e-3 else np.array([0.0, 0.0, 1.0], dtype=np.float32)
            proj = (motor_verts - contact_pt) @ axis_dir
        else:
            centered = motor_verts - m_center
            _, _, vt = np.linalg.svd(centered[:min(len(centered), 2000)], full_matrices=False)
            axis_dir = vt[0].astype(np.float32)
            proj = centered @ axis_dir

        p_min, p_max = float(proj.min()), float(proj.max())
        u_axial = (proj - p_min) / max(p_max - p_min, 1e-3)

        vec_from_center = motor_verts - m_center
        radial_vec = vec_from_center - np.outer(vec_from_center @ axis_dir, axis_dir)
        r_dist = np.linalg.norm(radial_vec, axis=1)
        r_norm = r_dist / max(float(r_dist.max()), 1e-3)

        # Precompute dimensionless spatial thermal weights [0..1] ONCE on CAD load so live frames are fast vector ops:
        #   - w_core:   Gaussian hotspot centered at axial u=0.42 (internal copper stator windings)
        #   - w_flange: Conductive heat-sink coupling near the motor base mounting flange (u -> 0)
        #   - w_shaft:  Convective tip cooling toward the exposed upper rotor shaft/prop adapter (u > 0.72)
        stator_peak = np.exp(-((u_axial - 0.42) / 0.28) ** 2)
        result["motor"]["w_core"] = ((1.0 - 0.55 * r_norm) * stator_peak).astype(np.float32)
        result["motor"]["w_flange"] = (0.65 * np.exp(-(u_axial / 0.14) ** 2)).astype(np.float32)
        result["motor"]["w_shaft"] = (0.25 * np.clip((u_axial - 0.72) / 0.28, 0.0, 1.0)).astype(np.float32)

    if mount_verts is not None:
        # Compute shortest Euclidean distance from each PLA mount vertex to the motor contact zone
        if motor_verts is not None:
            d_mount_to_motor = _min_dist_to_cloud(mount_verts, motor_verts)
            d_eff = np.maximum(0.0, d_mount_to_motor - float(d_mount_to_motor.min()))
        else:
            z_max = float(mount_verts[:, 2].max())
            d_eff = np.maximum(0.0, z_max - mount_verts[:, 2])

        # 1D exponential fin-conduction decay along the 3D-printed PLA cantilever arm (lambda = 22 mm)
        result["mount"]["decay_weight"] = np.exp(-d_eff / PLA_THERMAL_DECAY_MM).astype(np.float32)

    return result


# ==========================================
# ULTRA-LIGHTWEIGHT PLOTLY DICT BUILDERS (NO BLOATED TEMPLATE JSON)
# ==========================================
PLOTLY_CONFIG_2D = {"displayModeBar": "hover", "responsive": True}
PLOTLY_CONFIG_3D = {"displayModeBar": "hover", "responsive": True}


def _dark_layout(title, x_title, y1_title, uirev, y2_title=None, empty_msg=None):
    layout = {
        "title": {"text": title, "font": {"color": "#FFFFFF", "size": 14}},
        "paper_bgcolor": "#0E1117",
        "plot_bgcolor": "#121212",
        "font": {"color": "#CCCCCC", "size": 11},
        "height": 300,
        "margin": {"l": 48, "r": 48 if y2_title else 16, "t": 40, "b": 38},
        "uirevision": uirev,
        "xaxis": {"title": {"text": x_title}, "gridcolor": "#2A2A2A", "zerolinecolor": "#3A3A3A"},
        "yaxis": {"title": {"text": y1_title}, "gridcolor": "#2A2A2A", "zerolinecolor": "#3A3A3A"},
        "legend": {"orientation": "h", "yanchor": "bottom", "y": 1.01, "xanchor": "right", "x": 1},
    }
    if y2_title:
        layout["yaxis2"] = {
            "title": {"text": y2_title},
            "overlaying": "y",
            "side": "right",
            "showgrid": False,
        }
    if empty_msg:
        layout["annotations"] = [{
            "text": empty_msg,
            "xref": "paper", "yref": "paper", "x": 0.5, "y": 0.5,
            "showarrow": False, "font": {"color": "#888888", "size": 13}
        }]
    return layout


def build_2d_figures(live_records, sweep_records):
    """
    Constructs all 4 Plotly 2D charts as lightweight dicts (~5 ms total, zero template bloat)
    plus the live 2nd-degree thrust regression equation string.
    """
    if not live_records:
        empty_msg = "Waiting for telemetry — click Start Link"
        return (
            {"data": [], "layout": _dark_layout("Transient Response", "Time (s)", "Thrust (g)", "tr", "Power (W)", empty_msg)},
            {"data": [], "layout": _dark_layout("Electrical Health", "Time (s)", "Current (A)", "el", "Voltage (V)", empty_msg)},
            {"data": [], "layout": _dark_layout("Aerodynamic Profile (Thrust Curve)", "PWM Signal (us)", "Thrust (g)", "th", empty_msg=empty_msg)},
            {"data": [], "layout": _dark_layout("System Efficiency Profile", "PWM Signal (us)", "Efficiency (g/W)", "ef", empty_msg=empty_msg)},
            "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
        )

    t_arr = np.fromiter((r["time_s"] for r in live_records), dtype=np.float32)
    thr_l = np.fromiter((r["thrust_g"] for r in live_records), dtype=np.float32)
    pwr_l = np.fromiter((r["power_W"] for r in live_records), dtype=np.float32)
    cur_l = np.fromiter((r["current_A"] for r in live_records), dtype=np.float32)
    vlt_l = np.fromiter((r["voltage"] for r in live_records), dtype=np.float32)

    pwm_s = np.fromiter((r["pwm"] for r in sweep_records), dtype=np.float32)
    thr_s = np.fromiter((r["thrust_g"] for r in sweep_records), dtype=np.float32)
    pwr_s = np.fromiter((r["power_W"] for r in sweep_records), dtype=np.float32)
    eff_s = np.fromiter((r["efficiency_g_W"] for r in sweep_records), dtype=np.float32)

    fig_transient = {
        "data": [
            {"type": "scatter", "x": np.round(t_arr, 2), "y": np.round(thr_l, 1), "name": "Thrust (g)",
             "mode": "lines", "line": {"color": "#00F0FF", "width": 2}, "yaxis": "y"},
            {"type": "scatter", "x": np.round(t_arr, 2), "y": np.round(pwr_l, 1), "name": "Power (W)",
             "mode": "lines", "line": {"color": "#FF0055", "width": 2}, "yaxis": "y2"},
        ],
        "layout": _dark_layout("Transient Response", "Time (s)", "Thrust (g)", "tr", "Power (W)")
    }

    fig_elec = {
        "data": [
            {"type": "scatter", "x": np.round(t_arr, 2), "y": np.round(cur_l, 2), "name": "Current (A)",
             "mode": "lines", "line": {"color": "#FFB300", "width": 2}, "yaxis": "y"},
            {"type": "scatter", "x": np.round(t_arr, 2), "y": np.round(vlt_l, 2), "name": "Voltage (V)",
             "mode": "lines", "line": {"color": "#B300FF", "width": 2}, "yaxis": "y2"},
        ],
        "layout": _dark_layout("Electrical Health", "Time (s)", "Current (A)", "el", "Voltage (V)")
    }

    # Quadratic thrust regression (computed once for both chart and eVTOL banner)
    poly_str = "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
    thrust_traces = [{
        "type": "scatter", "x": pwm_s, "y": np.round(thr_s, 1), "mode": "markers",
        "name": "Physical Thrust Data", "marker": {"color": "#00F0FF", "size": 5, "opacity": 0.55}
    }]
    if len(np.unique(pwm_s)) > 3:
        try:
            c = np.polyfit(pwm_s, thr_s, 2)
            x_tr = np.linspace(float(pwm_s.min()), float(pwm_s.max()), 40)
            y_tr = np.poly1d(c)(x_tr)
            thrust_traces.append({
                "type": "scatter", "x": np.round(x_tr, 1), "y": np.round(y_tr, 1),
                "mode": "lines", "name": "Physical Regression",
                "line": {"color": "#FFFFFF", "width": 3}
            })
            poly_str = f"Fitted Twin Model: Thrust(g) = ({c[0]:.4e})·PWM² + ({c[1]:.3f})·PWM + ({c[2]:.1f})"
        except Exception:
            pass
    fig_thrust = {
        "data": thrust_traces,
        "layout": _dark_layout("Aerodynamic Profile (Thrust Curve)", "PWM Signal (us)", "Thrust (g)", "th")
    }

    # Efficiency scatter + filtered quadratic regression (power_W > 1.0)
    eff_traces = [{
        "type": "scatter", "x": pwm_s, "y": np.round(eff_s, 2), "mode": "markers",
        "name": "Live Sensor Data", "marker": {"color": "#00FF44", "size": 5, "opacity": 0.55}
    }]
    clean_mask = pwr_s > 1.0
    pwm_c, eff_c = pwm_s[clean_mask], eff_s[clean_mask]
    if len(np.unique(pwm_c)) > 3:
        try:
            ce = np.polyfit(pwm_c, eff_c, 2)
            x_ef = np.linspace(float(pwm_c.min()), float(pwm_c.max()), 40)
            y_ef = np.poly1d(ce)(x_ef)
            eff_traces.append({
                "type": "scatter", "x": np.round(x_ef, 1), "y": np.round(y_ef, 2),
                "mode": "lines", "name": "Regression Curve",
                "line": {"color": "#FFFFFF", "width": 3}
            })
        except Exception:
            pass
    fig_eff = {
        "data": eff_traces,
        "layout": _dark_layout("System Efficiency Profile", "PWM Signal (us)", "Efficiency (g/W)", "ef")
    }

    return fig_transient, fig_elec, fig_thrust, fig_eff, poly_str


def build_3d_cad_figure(cad_bundle, t_stator, t_bell, t_mount, t_amb=25.0):
    """
    Constructs a lightweight white-background 3D thermal figure dict with Ansys Turbo colors.
    Uses auto-simplified CAD meshes so WebSocket payloads stay ~100–250 KB.
    """
    axis_style = {
        "backgroundcolor": "white",
        "gridcolor": "#D3D3D3",
        "zerolinecolor": "#A0A0A0",
        "showbackground": True,
        "color": "#222222",
    }
    traces = []

    if cad_bundle is not None:
        lighting = {"ambient": 0.55, "diffuse": 0.80, "roughness": 0.50, "specular": 0.25, "fresnel": 0.15}
        colorbar = {"title": {"text": "Temp (°C)", "font": {"color": "#111111"}}, "len": 0.75, "tickfont": {"color": "#111111"}}
        has_cb = False

        if cad_bundle["motor"] is not None:
            m = cad_bundle["motor"]
            v, f = m["verts"], m["faces"]
            m_temp = (
                t_bell
                + (t_stator - t_bell) * m["w_core"]
                - (t_bell - t_mount) * m["w_flange"]
                - (t_bell - t_amb) * m["w_shaft"]
            )
            m_temp = np.round(np.clip(m_temp, t_amb, max(t_stator, t_amb)), 1)
            traces.append({
                "type": "mesh3d",
                "x": v[:, 0], "y": v[:, 1], "z": v[:, 2],
                "i": f[:, 0], "j": f[:, 1], "k": f[:, 2],
                "intensity": m_temp,
                "colorscale": "Turbo", "cauto": False, "cmin": float(t_amb), "cmax": 120.0,
                "showscale": True, "colorbar": colorbar,
                "lighting": lighting, "flatshading": False,
                "name": "A2212 BLDC Motor",
                "hovertemplate": "Motor CAD: %{intensity:.1f} °C<extra></extra>",
            })
            has_cb = True

        if cad_bundle["mount"] is not None:
            p = cad_bundle["mount"]
            v, f = p["verts"], p["faces"]
            p_temp = np.round(t_amb + (t_mount - t_amb) * p["decay_weight"], 1)
            trace_m = {
                "type": "mesh3d",
                "x": v[:, 0], "y": v[:, 1], "z": v[:, 2],
                "i": f[:, 0], "j": f[:, 1], "k": f[:, 2],
                "intensity": p_temp,
                "colorscale": "Turbo", "cauto": False, "cmin": float(t_amb), "cmax": 120.0,
                "showscale": not has_cb,
                "lighting": lighting, "flatshading": False,
                "name": "PLA Motor Mount",
                "hovertemplate": "PLA Mount CAD: %{intensity:.1f} °C<extra></extra>",
            }
            if not has_cb:
                trace_m["colorbar"] = colorbar
            traces.append(trace_m)

        title_txt = f"Stator: {t_stator:.1f}°C | Bell: {t_bell:.1f}°C | PLA Mount: {t_mount:.1f}°C"
        height_px = 680
    else:
        theta = np.linspace(0, 2 * np.pi, 28)
        z_bell = np.linspace(6.0, 26.0, 14)
        T_grid, Z_bell = np.meshgrid(theta, z_bell)
        X_bell = np.round(13.75 * np.cos(T_grid), 2)
        Y_bell = np.round(13.75 * np.sin(T_grid), 2)
        temp_bell = np.round(t_bell + (t_stator - t_bell) * 0.25 * np.exp(-((Z_bell - 16.0) / 10.0) ** 2), 1)
        traces.append({
            "type": "surface",
            "x": X_bell, "y": Y_bell, "z": Z_bell, "surfacecolor": temp_bell,
            "colorscale": "Turbo", "cauto": False, "cmin": float(t_amb), "cmax": 120.0,
            "colorbar": {"title": {"text": "Temp (°C)", "font": {"color": "#111111"}}, "len": 0.75, "tickfont": {"color": "#111111"}},
            "hovertemplate": "Fallback Bell: %{surfacecolor:.1f} °C<extra></extra>",
        })
        title_txt = f"Fallback Preview (Upload STLs in CAD Tab) | Stator: {t_stator:.1f}°C"
        height_px = 640

    return {
        "data": traces,
        "layout": {
            "title": {"text": title_txt, "font": {"color": "#111111", "size": 14}},
            "paper_bgcolor": "white",
            "plot_bgcolor": "white",
            "font": {"color": "#111111"},
            "height": height_px,
            "margin": {"l": 0, "r": 0, "t": 40, "b": 0},
            "uirevision": "motor_3d_keep",
            "scene": {
                "bgcolor": "white",
                "xaxis": {"title": {"text": "X (mm)"}, **axis_style},
                "yaxis": {"title": {"text": "Y (mm)"}, **axis_style},
                "zaxis": {"title": {"text": "Z (mm)"}, **axis_style},
                "aspectmode": "data",
            },
        },
    }


def get_seaborn_heatmap(df):
    """Generates a 6x6 Pearson correlation matrix across PWM, thrust, electrical, and efficiency metrics."""
    fig, ax = plt.subplots(figsize=(5.5, 4.0))
    cols = ["pwm", "thrust_g", "voltage", "current_A", "power_W", "efficiency_g_W"]
    corr = df[cols].corr().fillna(0)
    sns.heatmap(
        corr, annot=True, fmt=".2f", cmap="mako", vmin=-1, vmax=1,
        ax=ax, cbar_kws={"shrink": 0.8}, linewidths=0.5, linecolor="#222222"
    )
    ax.set_title("Multi-Variate Parameter Correlation Matrix", color="white", fontsize=10, pad=10)
    fig.tight_layout()
    return fig


def get_seaborn_regplot(df):
    """Generates an order-2 polynomial thrust regression with 95% confidence band (n_boot=100 for fast render)."""
    fig, ax = plt.subplots(figsize=(5.5, 4.0))
    has_variance = len(df["pwm"].unique()) > 3
    sns.regplot(
        data=df, x="pwm", y="thrust_g",
        order=2 if has_variance else 1,
        fit_reg=has_variance,
        n_boot=100,
        ax=ax,
        scatter_kws={"color": "#00F0FF", "alpha": 0.6, "s": 25},
        line_kws={"color": "#FF0055", "linewidth": 2}
    )
    ax.set_title("Order-2 Polynomial Fit & 95% Confidence Band", color="white", fontsize=10, pad=10)
    ax.set_xlabel("PWM Command (us)")
    ax.set_ylabel("Thrust (g)")
    fig.tight_layout()
    return fig


# ==========================================
# SESSION STATE DEFAULTS & INSTANT CALLBACKS
# ==========================================
if "pwm_slider" not in st.session_state:
    st.session_state.pwm_slider = engine.target_pwm
if "cal_input" not in st.session_state:
    st.session_state.cal_input = engine.cal_factor
if "ambient_temp_c" not in st.session_state:
    st.session_state.ambient_temp_c = engine.thermal_model.t_amb
if "csv_snapshot_bytes" not in st.session_state:
    st.session_state.csv_snapshot_bytes = None
if "csv_snapshot_rows" not in st.session_state:
    st.session_state.csv_snapshot_rows = 0


# Non-blocking Streamlit widget callbacks: push updated setpoints directly to the 50 Hz background thread
def _on_pwm_change():
    engine.set_target_pwm(st.session_state.pwm_slider)


def _on_cal_change():
    engine.set_cal_factor(st.session_state.cal_input)


def _on_ambient_change():
    engine.set_ambient_temp(st.session_state.ambient_temp_c)


# ==========================================
# 3. PINNED SAFETY BAR & 8 INDIVIDUAL TABS (ZERO BACKGROUND TIMERS IN TABS)
# ==========================================
bar_col1, bar_col2, bar_col3, bar_col4 = st.columns([1.4, 1.0, 1.0, 1.8])

with bar_col1:
    if st.button("🚨 EMERGENCY STOP", type="primary", use_container_width=True):
        st.session_state.pwm_slider = 1000
        err = engine.emergency_stop()
        if err:
            st.error(f"E-Stop Comms Failure: {err}")
        else:
            st.success("🚨 E-STOP TRIGGERED. Motor Disarmed (1000 PWM).")
        st.rerun()

with bar_col2:
    start_clicked = st.button("▶️ Start Link", use_container_width=True)

with bar_col3:
    if st.button("⏹️ Stop Link", use_container_width=True):
        engine.stop()
        st.session_state.csv_snapshot_bytes = None
        st.rerun()

with bar_col4:
    # Static status summary (live Hz & sample count also shown inside the single live fragment below)
    esp_badge = "🟢 ESP32 Ready" if engine.is_connected else "🔴 ESP32 Disconnected"
    link_badge = "🟢 Streaming" if engine.is_running else "⏸️ Paused"
    st.info(f"**System:** {esp_badge} | {link_badge} | **Target PWM:** `{st.session_state.pwm_slider} µs`")

# --- Dedicated Horizontal Tabs (No hidden run_every timers!) ---
(
    tab_flight,
    tab_esp32,
    tab_mqtt,
    tab_ansys,
    tab_cal,
    tab_cad,
    tab_thermal,
    tab_data
) = st.tabs([
    "✈️ Flight & Mission",
    "⚙️ ESP32 Serial",
    "🌐 MQTT Broker",
    "🔮 Ansys ROM Feedback",
    "⚖️ Load Cell Calibration",
    "🧩 CAD Assembly (.STL)",
    "🔥 Thermal & Stats",
    "💾 Data & Export"
])

# --- TAB 1: Manual Throttle & Automated Hover Cycle ---
with tab_flight:
    fl_col1, fl_col2 = st.columns([2.2, 1.0])
    with fl_col1:
        target_pwm = st.slider(
            "Throttle Override (PWM µs)",
            min_value=1000,
            max_value=2000,
            step=10,
            key="pwm_slider",
            on_change=_on_pwm_change,
            disabled=engine.mission_active
        )
    with fl_col2:
        st.write("")
        if st.button("🤖 Run Hover Cycle Test", use_container_width=True):
            if engine.is_running:
                engine.start_mission()
                st.rerun()
            else:
                st.error("⚠️ Click 'Start Link' first!")
        if engine.mission_active:
            st.success("✅ Mission Active: Hands off controls!")

# --- TAB 2: ESP32 Serial Port Configuration ---
with tab_esp32:
    esp_c1, esp_c2, esp_c3 = st.columns([1.2, 1.2, 1.2])
    with esp_c1:
        serial_port = st.text_input("COM Port", value=engine.serial_port)
    with esp_c2:
        baud_options = [115200, 9600, 57600]
        baud_idx = baud_options.index(engine.baud_rate) if engine.baud_rate in baud_options else 0
        baud_rate = st.selectbox("Baud Rate", baud_options, index=baud_idx)
    with esp_c3:
        st.write("")
        if st.button("🔌 Connect to ESP32", use_container_width=True):
            try:
                engine.probe_serial(serial_port, baud_rate)
                st.toast(f"✅ Connected to {serial_port}")
                st.rerun()
            except Exception as e:
                engine.is_connected = False
                st.error(f"❌ Connection Failed: {e}")

# --- TAB 3: MQTT Broker Settings ---
with tab_mqtt:
    mq_c1, mq_c2, mq_c3 = st.columns([1.4, 1.0, 1.2])
    with mq_c1:
        mqtt_broker_ip = st.text_input("Broker IP Address", value=engine.mqtt_ip)
    with mq_c2:
        mqtt_broker_port = st.number_input("Broker Port", value=engine.mqtt_port, step=1)
    with mq_c3:
        st.write("")
        if st.button("🔌 Verify MQTT Broker", use_container_width=True):
            try:
                test_mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "Test_Connection")
                test_mqtt.connect(mqtt_broker_ip, int(mqtt_broker_port), keepalive=2)
                test_mqtt.disconnect()
                st.success(f"✅ Broker active at {mqtt_broker_ip}:{int(mqtt_broker_port)}")
            except Exception:
                st.error("❌ Connection Refused: Ensure Mosquitto is running.")

if start_clicked:
    if engine.is_connected:
        engine.start(serial_port, baud_rate, mqtt_broker_ip, int(mqtt_broker_port))
        st.rerun()
    else:
        st.error("⚠️ Connect ESP32 first (see ESP32 Serial tab).")

# --- TAB 4: Dedicated Ansys Twin Builder ROM Predictions (No hidden background timer) ---
with tab_ansys:
    ans_hdr_c1, ans_hdr_c2 = st.columns([3.0, 1.0])
    with ans_hdr_c1:
        st.markdown("<h4 class='ansys-header'>🔮 Ansys Twin Builder Feedback (ROM Predictions via MQTT)</h4>", unsafe_allow_html=True)
    with ans_hdr_c2:
        st.button("🔄 Refresh ROM", use_container_width=True)

    snap_ans = engine.get_snapshot(max_sweep_points=5)
    ansys_store = snap_ans["ansys"]
    phys_thrust = snap_ans["live"][-1]["thrust_g"] if len(snap_ans["live"]) > 0 else 0.0
    virt_thrust = ansys_store["rom_predicted_thrust"]
    dev = virt_thrust - phys_thrust if phys_thrust > 0 else 0.0

    ac1, ac2, ac3 = st.columns(3)
    ac1.metric("Co-Sim Status", ansys_store["rom_status"])
    ac2.metric("ROM Motor Temp", f"{ansys_store['rom_temp_c']:.1f} °C")
    ac3.metric(
        "ROM Predicted Thrust",
        f"{virt_thrust:.1f} g",
        f"{dev:.1f} g error" if virt_thrust > 0 else None,
        delta_color="inverse"
    )

# --- TAB 5: HX711 Load Cell Calibration & Safety-Locked Tare ---
with tab_cal:
    cal_c1, cal_c2 = st.columns([1.4, 1.2])
    with cal_c1:
        cal_factor = st.number_input(
            "HX711 Calibration Factor",
            step=1.0, format="%.2f", key="cal_input", on_change=_on_cal_change
        )
    with cal_c2:
        st.write("")
        if st.button("⚖️ Zero / Tare Scale", use_container_width=True):
            if st.session_state.pwm_slider > 1000 or engine.mission_active:
                st.error("❌ Motor must be OFF (1000 PWM) to tare the scale.")
            else:
                engine.request_tare()
                st.warning("Taring Scale... (Command queued to ESP32)")

# --- TAB 6: Exact CAD Assembly (.STL) Upload, Auto-Decimation & Alignment ---
with tab_cad:
    cad_top1, cad_top2, cad_top3, cad_top4 = st.columns([1.0, 1.3, 1.3, 1.1])
    with cad_top1:
        cad_unit_choice = st.selectbox("CAD Export Units", ["Millimeters (mm)", "Meters (m)", "Centimeters (cm)"], index=0)
        cad_scale_to_mm = {"Millimeters (mm)": 1.0, "Meters (m)": 1000.0, "Centimeters (cm)": 10.0}[cad_unit_choice]
    with cad_top2:
        uploaded_motor_stl = st.file_uploader("Upload Motor CAD (motor.stl)", type=["stl", "obj"])
    with cad_top3:
        uploaded_mount_stl = st.file_uploader("Upload PLA Mount CAD (pla_mount.stl)", type=["stl", "obj"])
    with cad_top4:
        optimize_stl = st.checkbox("Auto-Optimize Mesh", value=True, help="Caps each STL at 3,500 triangles to stop WebGL white-screen crashes.")
        max_faces_budget = DEFAULT_MAX_FACES_PER_PART if optimize_stl else 0

    st.caption("🧭 **Motor CAD Orientation & Offset** (rotates & shifts `motor.stl`)")
    m_c1, m_c2, m_c3, m_c4, m_c5, m_c6 = st.columns(6)
    motor_rot_x = m_c1.number_input("Rot X (°)", value=90, step=15, key="motor_rot_x")
    motor_rot_y = m_c2.number_input("Rot Y (°)", value=0, step=15, key="motor_rot_y")
    motor_rot_z = m_c3.number_input("Rot Z (°)", value=0, step=15, key="motor_rot_z")
    motor_off_x = m_c4.number_input("Off X (mm)", value=0.0, step=1.0, key="motor_off_x")
    motor_off_y = m_c5.number_input("Off Y (mm)", value=0.0, step=1.0, key="motor_off_y")
    motor_off_z = m_c6.number_input("Off Z (mm)", value=0.0, step=1.0, key="motor_off_z")

    st.caption("🧱 **PLA Motor Mount Orientation & Offset** (rotates & shifts `pla_mount.stl`)")
    p_c1, p_c2, p_c3, p_c4, p_c5, p_c6 = st.columns(6)
    mount_rot_x = p_c1.number_input("Rot X (°)", value=0, step=15, key="mount_rot_x")
    mount_rot_y = p_c2.number_input("Rot Y (°)", value=0, step=15, key="mount_rot_y")
    mount_rot_z = p_c3.number_input("Rot Z (°)", value=0, step=15, key="mount_rot_z")
    mount_off_x = p_c4.number_input("Off X (mm)", value=0.0, step=1.0, key="mount_off_x")
    mount_off_y = p_c5.number_input("Off Y (mm)", value=0.0, step=1.0, key="mount_off_y")
    mount_off_z = p_c6.number_input("Off Z (mm)", value=0.0, step=1.0, key="mount_off_z")

    # Auto-detect local STLs (including repo's 3D_Model/Motor Mount.stl) with mtime caching
    motor_bytes, motor_ext = None, "stl"
    mount_bytes, mount_ext = None, "stl"

    if uploaded_motor_stl is not None:
        motor_bytes = uploaded_motor_stl.getvalue()
        motor_ext = uploaded_motor_stl.name.rsplit(".", 1)[-1].lower()
    else:
        for cand in ["motor.stl", os.path.join("3D_Model", "motor.stl")]:
            if os.path.exists(cand):
                motor_bytes = _read_local_file_cached(cand, os.path.getmtime(cand))
                break

    if uploaded_mount_stl is not None:
        mount_bytes = uploaded_mount_stl.getvalue()
        mount_ext = uploaded_mount_stl.name.rsplit(".", 1)[-1].lower()
    else:
        for cand in ["pla_mount.stl", "Motor Mount.stl", os.path.join("3D_Model", "Motor Mount.stl")]:
            if os.path.exists(cand):
                mount_bytes = _read_local_file_cached(cand, os.path.getmtime(cand))
                break

    cad_data = None
    if motor_bytes is not None or mount_bytes is not None:
        try:
            cad_data = precompute_cad_thermal_fields(
                motor_bytes, motor_ext, mount_bytes, mount_ext,
                cad_scale_to_mm,
                motor_rot=(float(motor_rot_x), float(motor_rot_y), float(motor_rot_z)),
                motor_offset=(float(motor_off_x), float(motor_off_y), float(motor_off_z)),
                mount_rot=(float(mount_rot_x), float(mount_rot_y), float(mount_rot_z)),
                mount_offset=(float(mount_off_x), float(mount_off_y), float(mount_off_z)),
                max_faces=max_faces_budget
            )
            if cad_data["raw_tris"] != cad_data["opt_tris"]:
                st.success(
                    f"✅ Exact CAD Loaded & Optimized for WebGL: "
                    f"**{cad_data['opt_tris']:,} triangles** (down from {cad_data['raw_tris']:,})"
                )
            else:
                st.success(f"✅ Exact CAD Loaded ({cad_data['opt_tris']:,} triangles)")
        except Exception as e:
            st.error(f"❌ CAD Load Error: {e}")
            cad_data = None
    else:
        st.caption("Tip: Upload `motor.stl` and `Motor Mount.stl` above or place them in this folder to replace the fallback preview.")

# --- TAB 7: 3D Thermal Twin & Performance Controls ---
with tab_thermal:
    th_c1, th_c2, th_c3, th_c4 = st.columns([1.0, 1.2, 1.3, 1.0])
    with th_c1:
        ambient_temp = st.number_input(
            "Ambient Temp (°C)", min_value=10.0, max_value=45.0, step=0.5,
            key="ambient_temp_c", on_change=_on_ambient_change
        )
    with th_c2:
        ui_fps_label = st.selectbox("2D Refresh Rate", ["2 FPS (0.5s — Recommended)", "3 FPS (0.35s)", "1 FPS (1.0s)"], index=0)
        ui_refresh_s = {"2 FPS (0.5s — Recommended)": 0.5, "3 FPS (0.35s)": 0.35, "1 FPS (1.0s)": 1.0}[ui_fps_label]
    with th_c3:
        cad_rate_label = st.selectbox("3D Thermal CAD Update", ["Every 3.0s (Recommended)", "Every 2.0s", "Every 5.0s", "Pause Only (Max Speed)"], index=0)
        cad_refresh_s = {
            "Every 3.0s (Recommended)": 3.0,
            "Every 2.0s": 2.0,
            "Every 5.0s": 5.0,
            "Pause Only (Max Speed)": None
        }[cad_rate_label]
    with th_c4:
        st.write("")
        if st.button("❄️ Reset Thermal", use_container_width=True):
            engine.reset_thermal(st.session_state.ambient_temp_c)
            st.info(f"Thermal nodes reset to {st.session_state.ambient_temp_c:.1f} °C")

# --- TAB 8: Full-Run Data Management & Deferred CSV Export (No hidden background timer) ---
with tab_data:
    dat_c1, dat_c2, dat_c3 = st.columns([1.1, 1.4, 1.8])
    with dat_c1:
        if st.button("🗑️ Clear Recorded Data", use_container_width=True):
            engine.clear_data(st.session_state.ambient_temp_c)
            st.session_state.csv_snapshot_bytes = None
            st.session_state.csv_snapshot_rows = 0
            st.success("Cleared live buffer and full run log.")

    with dat_c2:
        if not engine.is_running:
            full_copy = engine.get_full_log_copy()
            if len(full_copy) > 0:
                if st.session_state.csv_snapshot_rows != len(full_copy) or st.session_state.csv_snapshot_bytes is None:
                    st.session_state.csv_snapshot_bytes = pd.DataFrame(full_copy).to_csv(index=False).encode("utf-8")
                    st.session_state.csv_snapshot_rows = len(full_copy)
                st.download_button(
                    label=f"📥 Export Full Run CSV ({len(full_copy):,} rows)",
                    data=st.session_state.csv_snapshot_bytes,
                    file_name=f"dep_full_telemetry_{int(time.time())}.csv",
                    mime="text/csv",
                    use_container_width=True
                )
            else:
                st.button("📥 Export Full Run CSV", disabled=True, use_container_width=True)
        else:
            if st.button("📸 Prepare Live CSV Snapshot", use_container_width=True):
                full_copy = engine.get_full_log_copy()
                if len(full_copy) > 0:
                    st.session_state.csv_snapshot_bytes = pd.DataFrame(full_copy).to_csv(index=False).encode("utf-8")
                    st.session_state.csv_snapshot_rows = len(full_copy)
            if st.session_state.csv_snapshot_bytes is not None:
                st.download_button(
                    label=f"📥 Download Snapshot ({st.session_state.csv_snapshot_rows:,} rows)",
                    data=st.session_state.csv_snapshot_bytes,
                    file_name=f"dep_snapshot_{int(time.time())}.csv",
                    mime="text/csv",
                    use_container_width=True
                )

    with dat_c3:
        snap_buf = engine.get_snapshot(max_sweep_points=5)
        st.info(
            f"**Live Window:** `{snap_buf['live_count']} / {LIVE_TIME_WINDOW_SAMPLES}` | "
            f"**Full CSV Log:** `{snap_buf['full_count']:,} samples` (`{snap_buf['duration_s']:.1f} s`)"
        )

st.markdown("---")

# ==========================================
# 4. COLLISION-FREE SPLIT-VIEW LIVE DASHBOARD (MAX 2 FRAGMENTS TOTAL)
# ==========================================
# Split View: Left (~59%) holds KPIs + 2x2 Plotly + Seaborn | Right (~41%) holds 3D CAD Thermal Viewer
left_main_col, right_3d_col = st.columns([1.45, 1.0], gap="medium")

# --- FRAGMENT 1 (Single Coordinated Live Telemetry & 2D Chart Pass) ---
with left_main_col:
    @st.fragment(run_every=ui_refresh_s if engine.is_running else None)
    def render_live_telemetry_fragment():
        max_pts = LIVE_SWEEP_MAX_POINTS if engine.is_running else 1200
        snap = engine.get_snapshot(max_sweep_points=max_pts)
        t_stator, t_bell, t_mount = snap["t_stator"], snap["t_bell"], snap["t_mount"]
        margin = PLA_CRITICAL_TEMP_C - t_mount

        # Live runtime diagnostics (Hz, buffer count, MQTT notice, serial errors)
        if snap["last_error"]:
            st.error(snap["last_error"])
        if snap["notice"]:
            st.caption(snap["notice"])

        # 1. Two-stage PLA Mount Thermal Safety Banner (48°C Caution / 55°C Critical)
        if t_mount >= PLA_CRITICAL_TEMP_C:
            st.error(
                f"🚨 **PLA MOUNT THERMAL ALERT ({t_mount:.1f} °C ≥ {PLA_CRITICAL_TEMP_C:.0f} °C):** "
                "PLA mount approaching glass transition (60 °C)! Reduce throttle or press **EMERGENCY STOP**."
            )
        elif t_mount >= PLA_CAUTION_TEMP_C:
            st.warning(
                f"⚠️ **PLA Mount Warming Up ({t_mount:.1f} °C):** Approaching {PLA_CRITICAL_TEMP_C:.0f} °C safety threshold."
            )

        # 2. Physical Hardware KPIs (5 columns)
        rate_str = f"🟢 {snap['rx_hz']:.0f} Hz" if snap["is_running"] else "⏸️ Paused"
        st.markdown(
            f"<h4 class='ansys-header'>🌐 Physical Hardware Telemetry "
            f"<span style='font-size:0.85rem; color:#AAA; font-weight:normal;'>"
            f"({rate_str} | PWM: {snap['active_pwm']} µs | Logged: {snap['full_count']:,})</span></h4>",
            unsafe_allow_html=True
        )
        k1, k2, k3, k4, k5 = st.columns(5)
        if len(snap["live"]) > 0:
            latest = snap["live"][-1]
            k1.metric("Thrust (g)", f"{latest['thrust_g']:.1f}")
            k2.metric("Power (W)", f"{latest['power_W']:.1f}")
            k3.metric("Voltage (V)", f"{latest['voltage']:.2f}")
            k4.metric("Current (A)", f"{latest['current_A']:.2f}")
            k5.metric("Efficiency", f"{latest['efficiency_g_W']:.2f} g/W")
        else:
            k1.metric("Thrust (g)", "0.0")
            k2.metric("Power (W)", "0.0")
            k3.metric("Voltage (V)", "0.00")
            k4.metric("Current (A)", "0.00")
            k5.metric("Efficiency", "0.00 g/W")

        # 3. Python LPTN Thermal Twin KPIs (3 columns)
        st.markdown("<h4 class='thermal-header'>🔥 Python LPTN Thermal Twin & PLA Safety Monitor</h4>", unsafe_allow_html=True)
        t1, t2, t3 = st.columns(3)
        t1.metric("Stator Winding", f"{t_stator:.1f} °C")
        t2.metric("Rotor Bell", f"{t_bell:.1f} °C")
        t3.metric(
            "PLA Mount Face",
            f"{t_mount:.1f} °C",
            f"{margin:+.1f} °C to 55°C",
            delta_color="normal" if margin > 0 else "inverse"
        )

        # 4. Build lightweight dict figures + quadratic thrust equation once per tick
        live_recs = snap["live"] if snap["is_running"] else snap["sweep"]
        fig_tr, fig_el, fig_th, fig_ef, poly_str = build_2d_figures(live_recs, snap["sweep"])

        if len(snap["live"]) > 0:
            latest = snap["live"][-1]
            evtol_lift_kg = (latest["thrust_g"] * 8.0) / 1000.0
            evtol_power_kw = (latest["power_W"] * 8.0) / 1000.0
            mission_status = "🟢 HOVER CYCLE ACTIVE" if snap["mission_active"] else "🛸 8-Rotor eVTOL Extrapolation"
            st.info(
                f"**{mission_status}:** Lift: **`{evtol_lift_kg:.2f} kg`** | "
                f"Power: **`{evtol_power_kw:.2f} kW`** | `{poly_str}`"
            )

        # 5. Always mount all 4 stateless Plotly charts (no widget keys -> zero selection-state flash!)
        c1, c2 = st.columns(2)
        with c1:
            st.plotly_chart(fig_tr, use_container_width=True, theme=None, config=PLOTLY_CONFIG_2D)
            st.plotly_chart(fig_th, use_container_width=True, theme=None, config=PLOTLY_CONFIG_2D)
        with c2:
            st.plotly_chart(fig_el, use_container_width=True, theme=None, config=PLOTLY_CONFIG_2D)
            st.plotly_chart(fig_ef, use_container_width=True, theme=None, config=PLOTLY_CONFIG_2D)

    render_live_telemetry_fragment()

    # Seaborn Statistics (Zero background timer: auto-renders full dataset on Pause, or on button click)
    st.markdown("---")
    sns_hdr1, sns_hdr2 = st.columns([2.6, 1.0])
    with sns_hdr1:
        st.subheader("📊 Seaborn Statistical Telemetry Analysis")
    with sns_hdr2:
        refresh_sns_now = st.button("🔄 Compute Seaborn Stats", use_container_width=True)

    if (not engine.is_running) or refresh_sns_now:
        records = engine.get_full_log_copy() if not engine.is_running else engine.get_snapshot(max_sweep_points=300)["sweep"]
        if len(records) > 2:
            df_sns = pd.DataFrame(records)
            sc1, sc2 = st.columns(2)
            with sc1:
                fig_corr = get_seaborn_heatmap(df_sns)
                st.pyplot(fig_corr, use_container_width=True)
                plt.close(fig_corr)
            with sc2:
                fig_reg = get_seaborn_regplot(df_sns)
                st.pyplot(fig_reg, use_container_width=True)
                plt.close(fig_reg)
        else:
            st.info("📊 Click **Start Link** and record >2 samples (Seaborn renders automatically when paused or on button click).")
    else:
        st.info("📊 Seaborn paused during live streaming for smooth FPS — click **🔄 Compute Seaborn Stats** or **⏹️ Stop Link** to inspect.")

# --- FRAGMENT 2 (Slow, Low-Poly 3D CAD Thermal Viewer on White Background) ---
with right_3d_col:
    cad_hdr1, cad_hdr2 = st.columns([2.4, 1.0])
    with cad_hdr1:
        st.subheader("🔥 Live 3D Thermal Simulation (CAD)")
    with cad_hdr2:
        st.button("🔄 Refresh 3D", use_container_width=True)

    @st.fragment(run_every=cad_refresh_s if (engine.is_running and cad_refresh_s is not None) else None)
    def render_3d_cad_fragment():
        t_stator, t_bell, t_mount, t_amb = engine.get_thermal_snapshot()
        fig_3d = build_3d_cad_figure(cad_data, t_stator, t_bell, t_mount, t_amb)
        st.plotly_chart(
            fig_3d,
            use_container_width=True,
            theme=None,
            config=PLOTLY_CONFIG_3D
        )

    render_3d_cad_fragment()
