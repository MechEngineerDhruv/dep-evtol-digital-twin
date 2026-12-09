# ========================================================================
# DEP Digital Twin Analytics Engine - Zero-Lag Real-Time Dashboard
# File: Main_Code_17.py
#
# ARCHITECTURE OVERVIEW (ISO 23247 Cyber-Physical Digital Twin):
#   1. Dedicated Background I/O Engine (50 Hz OS Thread via @st.cache_resource):
#      Decouples USB Serial uplink/downlink, MQTT co-simulation, LPTN thermal
#      ODE stepping, and dual-buffer logging from Streamlit's UI thread.
#      Slider drags or tab switches NEVER interrupt serial/MQTT streaming.
#   2. Multi-Rate @st.fragment UI Rendering + Persistent Figure Shells:
#      - Pre-built Plotly figure shells stored in st.session_state are mutated
#        in-place (<1 ms/frame vs ~190 ms rebuilding from scratch).
#      - Static widget keys (transient_static, elec_static, thrust_static,
#        eff_static, motor_3d_static) allow Plotly.react in-place DOM/WebGL
#        updates without destroying GPU contexts or resetting camera orbit.
#      - Independent refresh timers: 4–5 Hz for KPIs & 2D charts, 1 Hz for 3D
#        CAD thermal mesh, and 0.5 Hz opt-in for Seaborn (n_boot=100).
#   3. Local Physics Layer (Python LPTN): 2-node thermal solver enforcing
#      48°C Caution and 55°C Critical alerts for the 3D-printed PLA mount (Tg~60°C).
#   4. Dual-Buffer Lossless Logging: 200-sample live rolling window + unbounded
#      full-run archive with deferred CSV serialization (zero slider-drag stall).
#
# CHANGELOG / REVISION HISTORY:
# Includes Polynomial Regression, Calibration of Load Cell, MQTT Broker
# --- EDITED: Added Zero-Lag Serial Sync, Safe E-Stop Disarm, Static
# Chart Persistence, CSV Export, and 8-Rotor eVTOL Extrapolation ---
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
# ========================================================================

# --- Library Imports ---
import streamlit as st                      # Web dashboard framework & partial-rerun @st.fragment engine
import paho.mqtt.client as mqtt             # Asynchronous MQTT client for Ansys Twin Builder co-simulation
import serial                               # PySerial for bidirectional USB-UART link with the ESP32
import pandas as pd                         # Tabular data structures for plotting & full-run CSV export
import json                                 # Serialization/deserialization of ESP32 & MQTT JSON packets
import time                                 # High-resolution timers for mission profiling & telemetry rate tracking
import io                                   # In-memory byte streams for parsing browser-uploaded CAD files
import os                                   # Local filesystem checks for auto-loading motor.stl / pla_mount.stl
import struct                               # Low-level binary unpacking for the built-in STL parser fallback
import threading                            # Dedicated 50 Hz background I/O thread + thread-safe locks
import numpy as np                          # Vectorized math, LPTN thermal solver, 3D transforms, polyfit regression
import collections                          # Fixed-length deque for O(1) sliding-window live telemetry buffering
import plotly.graph_objects as go           # Interactive 2D charts and WebGL 3D CAD mesh visualization
import seaborn as sns                       # Statistical plotting (Pearson correlation heatmap & CI regression)
import matplotlib.pyplot as plt             # Rendering backend for Seaborn figures

# Optional trimesh library: supports both .stl and .obj meshes cleanly.
# If not installed on a lab PC, the app falls back seamlessly to _parse_stl_numpy().
try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False

# ==========================================
# 1. PAGE CONFIGURATION & CUSTOM CSS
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

# Lightweight CSS to frame KPI metric cards and bold horizontal tab labels
st.markdown("""
    <style>
    div[data-testid="metric-container"] {
        background-color: #1E1E1E;
        border: 1px solid #333;
        padding: 15px;
        border-radius: 8px;
        box-shadow: 0 4px 6px rgba(0, 0, 0, 0.3);
    }
    .ansys-header { color: #F2C94C; font-weight: bold; }
    .thermal-header { color: #FF5733; font-weight: bold; }
    button[data-baseweb="tab"] {
        font-weight: 600;
        padding: 8px 14px;
    }
    </style>
""", unsafe_allow_html=True)

st.title("🚁 DEP Digital Twin Analytics Engine")
st.markdown("Real-time Bidirectional Cyber-Physical Telemetry & Exact CAD 3D Thermal Dashboard")

# ==========================================
# 2. PHYSICS MODEL (LPTN), CAD LOADER & BACKGROUND ENGINE
# ==========================================
# Thermal safety limits for the 3D-printed PLA horizontal cantilever motor mount (Tg ~ 60°C)
PLA_CAUTION_TEMP_C = 48.0
PLA_CRITICAL_TEMP_C = 55.0

# Characteristic exponential conduction decay length along the PLA mount (mm)
PLA_THERMAL_DECAY_MM = 22.0

# Maximum points rendered on live full-sweep scatter/regression plots during streaming
LIVE_SWEEP_MAX_POINTS = 300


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

        # Lumped thermal parameters estimated for an A2212 1000KV outrunner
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
        if dt <= 0.0 or dt > 1.0:
            return

        r_eff = self.r_25 * (1.0 + self.alpha_cu * (self.t_stator - 25.0))
        p_loss = (max(current_a, 0.0) ** 2) * r_eff + 0.05 * max(power_w, 0.0)
        h_conv = 12.0 + 4.5 * np.sqrt(max(thrust_g, 0.0))

        q_stator_to_bell = (self.t_stator - self.t_bell) / self.r_gap
        q_stator_to_mount = (self.t_stator - self.t_amb) / self.r_mount
        q_conv_bell = h_conv * self.area_bell * (self.t_bell - self.t_amb)

        self.t_stator += ((p_loss - q_stator_to_bell - q_stator_to_mount) / self.c_stator) * dt
        self.t_bell += ((q_stator_to_bell - q_conv_bell) / self.c_bell) * dt
        self.t_mount = self.t_amb + 0.45 * (self.t_stator - self.t_amb)


class TelemetryEngine:
    """
    Thread-safe background cyber-physical acquisition & control engine.

    Decouples 50 Hz PySerial I/O, MQTT publishing, and LPTN physics from Streamlit's
    UI thread. Dragging sliders or switching tabs never drops serial packets or
    tears down the MQTT broker connection.
    """
    def __init__(self, t_amb=25.0):
        self._data_lock = threading.Lock()
        self._serial_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None

        # Persistent hardware & network handles
        self.ser = None
        self.mqtt_client = None
        self.mqtt_connected = False

        # Connection & control state
        self.serial_port = "COM6"
        self.baud_rate = 115200
        self.mqtt_ip = "127.0.0.1"
        self.mqtt_port = 1883

        self.is_connected = False
        self.is_running = False
        self.estop_triggered = False

        # Live command setpoints (updated immediately by UI callbacks)
        self.target_pwm = 1000
        self.cal_factor = 1.0
        self._pending_tare = False
        self._last_sent_pwm = None
        self._last_sent_cal = None

        # Autonomous hover cycle state machine
        self.mission_active = False
        self.mission_start_time = 0.0

        # Dual-buffer telemetry storage & thermal physics solver
        self.data_buffer = collections.deque(maxlen=200)  # Fast 4-second live window @ 50 Hz
        self.full_log = []                                # Complete lossless run archive for CSV
        self.start_millis = None
        self.last_thermal_time = None
        self.thermal_model = BLDCThermalModel(t_amb=t_amb)

        # Ansys Twin Builder ROM feedback (updated asynchronously by paho-mqtt thread)
        self.ansys_data = {
            "rom_temp_c": 0.0,
            "rom_predicted_thrust": 0.0,
            "rom_status": "Waiting..."
        }

        # Diagnostics & live telemetry rate monitor
        self._recent_rx_times = collections.deque(maxlen=60)
        self.rx_hz = 0.0
        self.last_error = None
        self.notice = None

    def probe_serial(self, port, baud):
        """Briefly verifies that the ESP32 COM port exists without triggering a board reboot."""
        with self._serial_lock:
            test_ser = serial.Serial()
            test_ser.port = port
            test_ser.baudrate = baud
            test_ser.timeout = 0.1
            test_ser.setDTR(False)  # Prevent ESP32 auto-reset circuit from rebooting ESC
            test_ser.setRTS(False)
            test_ser.open()
            test_ser.close()
            self.serial_port = port
            self.baud_rate = baud
            self.is_connected = True
            self.last_error = None

    def set_target_pwm(self, pwm):
        """Thread-safe manual throttle update; background thread transmits within milliseconds."""
        with self._data_lock:
            self.target_pwm = int(pwm)

    def set_cal_factor(self, cal):
        """Thread-safe HX711 calibration scalar update."""
        with self._data_lock:
            self.cal_factor = float(cal)

    def set_ambient_temp(self, t_amb):
        """Updates ambient baseline temperature for the LPTN thermal solver."""
        with self._data_lock:
            self.thermal_model.t_amb = float(t_amb)

    def reset_thermal(self, t_amb):
        """Resets all LPTN thermal nodes to ambient room temperature."""
        with self._data_lock:
            self.thermal_model.reset(float(t_amb))
            self.last_thermal_time = None

    def request_tare(self):
        """Queues a one-shot scale tare packet for the next serial write cycle."""
        with self._data_lock:
            self._pending_tare = True

    def start_mission(self):
        """Starts the 22-second automated hover profile."""
        with self._data_lock:
            if self.is_running:
                self.mission_active = True
                self.mission_start_time = time.time()
                self._last_sent_pwm = None

    def clear_data(self, t_amb):
        """Clears both live and full-run telemetry buffers and resets the thermal model."""
        with self._data_lock:
            self.data_buffer.clear()
            self.full_log.clear()
            self.start_millis = None
            self.last_thermal_time = None
            self._recent_rx_times.clear()
            self.rx_hz = 0.0
            self.thermal_model.reset(float(t_amb))

    def start(self, port, baud, mqtt_ip, mqtt_port):
        """Starts the persistent 50 Hz background serial/MQTT/physics worker thread."""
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
        """Stops the background worker thread and cleanly releases the COM port and MQTT socket."""
        self.is_running = False
        self.mission_active = False
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._close_serial()
        self._disconnect_mqtt()

    def emergency_stop(self):
        """
        Hardware-priority E-STOP: immediately disarms the ESC (1000 µs) directly over the
        active serial handle before terminating the worker thread.
        """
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
                    self.ser.write((json.dumps(cmd) + '\n').encode())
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
        """Writes a compact JSON command line to the ESP32 under the serial lock."""
        with self._serial_lock:
            if self.ser is not None and self.ser.is_open:
                cmd = {"pwm": int(pwm), "cal": float(cal), "tare": int(tare)}
                self.ser.write((json.dumps(cmd) + '\n').encode())
                self.ser.flush()

    def _io_loop(self):
        """Dedicated 50 Hz cyber-physical loop (runs entirely off the Streamlit UI thread)."""
        try:
            # 1. Open persistent serial connection
            with self._serial_lock:
                self.ser = serial.Serial()
                self.ser.port = self.serial_port
                self.ser.baudrate = self.baud_rate
                self.ser.timeout = 0.03  # 30 ms timeout keeps command uplink & stop instant
                self.ser.setDTR(False)
                self.ser.setRTS(False)
                self.ser.open()
                self.ser.reset_input_buffer()

            # 2. Connect asynchronous MQTT broker (gracefully degrades if Mosquitto is offline)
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

            # 3. Main high-frequency acquisition & control loop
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

                    # Transmit only when PWM, calibration factor, or tare flag changes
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
                            if self.ser.in_waiting > 512:
                                self.ser.reset_input_buffer()
                            raw_line = self.ser.readline()

                    line = raw_line.decode("utf-8", errors="ignore").strip()
                    if line:
                        payload = json.loads(line)

                        # Forward live sensor packet to Ansys Twin Builder over MQTT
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

                            # Compute rolling actual packet reception rate (Hz)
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
        """Returns a fast, thread-safe copy of telemetry and thermal state for UI rendering."""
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
        """Microsecond lock-read strictly for the 1 Hz 3D CAD mesh fragment."""
        with self._data_lock:
            tm = self.thermal_model
            return tm.t_stator, tm.t_bell, tm.t_mount, tm.t_amb

    def get_full_log_copy(self):
        """Returns a complete shallow copy of full_log strictly on export/pause."""
        with self._data_lock:
            return list(self.full_log)


@st.cache_resource
def get_telemetry_engine():
    """Creates a single persistent TelemetryEngine shared across all Streamlit reruns."""
    return TelemetryEngine(t_amb=25.0)


engine = get_telemetry_engine()


# ==========================================
# CAD LOADING & THERMAL WEIGHT PRECOMPUTATION
# ==========================================
@st.cache_data(show_spinner=False)
def _read_local_file_cached(path, mtime):
    """Caches local STL disk reads keyed on modification time so reruns do zero disk I/O."""
    with open(path, "rb") as f:
        return f.read()


def _parse_stl_numpy(file_bytes):
    """Zero-dependency fallback parser supporting both Binary and ASCII .stl files."""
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


def _min_dist_to_cloud(query_pts, target_pts, max_targets=400, chunk_size=1024):
    """Chunked NumPy Euclidean distance helper (zero SciPy dependency)."""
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
    """Applies XYZ Euler rotation (degrees) and 3D translation (mm) to CAD mesh vertices."""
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
def load_cad_mesh(file_bytes, file_ext="stl", scale_to_mm=1.0):
    """Parses a CAD mesh (.stl/.obj) once and caches deduplicated (verts, faces) in RAM."""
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
    return verts, faces


@st.cache_data(show_spinner=False)
def precompute_cad_thermal_fields(
    motor_bytes, motor_ext, mount_bytes, mount_ext,
    scale_to_mm=1.0,
    motor_rot=(0.0, 0.0, 0.0), motor_offset=(0.0, 0.0, 0.0),
    mount_rot=(0.0, 0.0, 0.0), mount_offset=(0.0, 0.0, 0.0)
):
    """
    Precomputes static spatial heat-transfer weights for every vertex of the CAD assembly.
    Runs ONLY ONCE whenever CAD files or alignment settings change.
    """
    result = {"motor": None, "mount": None}
    motor_verts = None
    mount_verts = None

    if motor_bytes is not None:
        motor_verts, motor_faces = load_cad_mesh(motor_bytes, motor_ext, scale_to_mm)
        motor_verts = _transform_verts(motor_verts, motor_rot, motor_offset)
        result["motor"] = {"verts": motor_verts, "faces": motor_faces}

    if mount_bytes is not None:
        mount_verts, mount_faces = load_cad_mesh(mount_bytes, mount_ext, scale_to_mm)
        mount_verts = _transform_verts(mount_verts, mount_rot, mount_offset)
        result["mount"] = {"verts": mount_verts, "faces": mount_faces}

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

        # Precompute static weights so live 1 Hz updates are just 3 vector multiplies
        stator_peak = np.exp(-((u_axial - 0.42) / 0.28) ** 2)
        result["motor"]["w_core"] = ((1.0 - 0.55 * r_norm) * stator_peak).astype(np.float32)
        result["motor"]["w_flange"] = (0.65 * np.exp(-(u_axial / 0.14) ** 2)).astype(np.float32)
        result["motor"]["w_shaft"] = (0.25 * np.clip((u_axial - 0.72) / 0.28, 0.0, 1.0)).astype(np.float32)

    if mount_verts is not None:
        if motor_verts is not None:
            d_mount_to_motor = _min_dist_to_cloud(mount_verts, motor_verts)
            d_eff = np.maximum(0.0, d_mount_to_motor - float(d_mount_to_motor.min()))
        else:
            z_max = float(mount_verts[:, 2].max())
            d_eff = np.maximum(0.0, z_max - mount_verts[:, 2])

        result["mount"]["decay_weight"] = np.exp(-d_eff / PLA_THERMAL_DECAY_MM).astype(np.float32)

    return result


# ==========================================
# PRE-BUILT PERSISTENT PLOTLY FIGURE SHELLS (<1 ms IN-PLACE MUTATION)
# ==========================================
# Creating fresh go.Figure() objects every frame triggers ~190 ms of schema validation in Python.
# Building each figure shell ONCE in st.session_state and mutating only .x/.y/.intensity
# cuts Python chart construction time by >200x (down to ~0.8 ms total for all 4 2D plots).

def _init_2d_figure_shells():
    """Creates reusable dark-mode Plotly 2D shells once per browser session."""
    fig_transient = go.Figure(
        data=[
            go.Scatter(x=[], y=[], name="Thrust (g)", mode="lines",
                       line=dict(color="#00F0FF", width=2), yaxis="y"),
            go.Scatter(x=[], y=[], name="Power (W)", mode="lines",
                       line=dict(color="#FF0055", width=2), yaxis="y2"),
        ],
        layout=go.Layout(
            title="Transient Response", template="plotly_dark", height=320,
            margin=dict(l=0, r=0, t=40, b=0), uirevision="transient_keep",
            yaxis=dict(title="Thrust (g)"),
            yaxis2=dict(title="Power (W)", overlaying="y", side="right", showgrid=False),
            legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1)
        )
    )

    fig_elec = go.Figure(
        data=[
            go.Scatter(x=[], y=[], name="Current (A)", mode="lines",
                       line=dict(color="#FFB300", width=2), yaxis="y"),
            go.Scatter(x=[], y=[], name="Voltage (V)", mode="lines",
                       line=dict(color="#B300FF", width=2), yaxis="y2"),
        ],
        layout=go.Layout(
            title="Electrical Health", template="plotly_dark", height=320,
            margin=dict(l=0, r=0, t=40, b=0), uirevision="elec_keep",
            yaxis=dict(title="Current (A)"),
            yaxis2=dict(title="Voltage (V)", overlaying="y", side="right", showgrid=False),
            legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1)
        )
    )

    fig_thrust = go.Figure(
        data=[
            go.Scatter(x=[], y=[], mode="markers", name="Physical Thrust Data",
                       marker=dict(color="#00F0FF", size=5, opacity=0.5)),
            go.Scatter(x=[], y=[], mode="lines", name="Physical Regression",
                       line=dict(color="#FFFFFF", width=3)),
        ],
        layout=go.Layout(
            title="Aerodynamic Profile (Thrust Curve)", template="plotly_dark", height=320,
            margin=dict(l=0, r=0, t=40, b=0), xaxis_title="PWM Signal (us)", yaxis_title="Thrust (g)",
            uirevision="thrust_keep",
            legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1)
        )
    )

    fig_eff = go.Figure(
        data=[
            go.Scatter(x=[], y=[], mode="markers", name="Live Sensor Data",
                       marker=dict(color="#00FF44", size=5, opacity=0.5)),
            go.Scatter(x=[], y=[], mode="lines", name="Regression Curve",
                       line=dict(color="#FFFFFF", width=3)),
        ],
        layout=go.Layout(
            title="System Efficiency Profile", template="plotly_dark", height=320,
            margin=dict(l=0, r=0, t=40, b=0), xaxis_title="PWM Signal (us)", yaxis_title="Efficiency (g/W)",
            uirevision="eff_keep",
            legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1)
        )
    )

    return {
        "transient": fig_transient,
        "elec": fig_elec,
        "thrust": fig_thrust,
        "eff": fig_eff
    }


def _build_3d_figure_shell(cad_bundle, t_amb=25.0):
    """
    Creates the white-background 3D Plotly shell ONCE per CAD geometry/alignment change.
    During live 1 Hz streaming, only the vertex intensity arrays and title text are updated.
    """
    fig = go.Figure()
    axis_style = dict(
        backgroundcolor="white",
        gridcolor="#D3D3D3",
        zerolinecolor="#A0A0A0",
        showbackground=True
    )

    if cad_bundle is not None:
        mesh_lighting = dict(ambient=0.55, diffuse=0.80, roughness=0.50, specular=0.25, fresnel=0.15)
        colorbar_cfg = dict(title="Temp (°C)", len=0.75)
        has_colorbar = False

        if cad_bundle["motor"] is not None:
            m = cad_bundle["motor"]
            verts, faces = m["verts"], m["faces"]
            fig.add_trace(go.Mesh3d(
                x=verts[:, 0], y=verts[:, 1], z=verts[:, 2],
                i=faces[:, 0], j=faces[:, 1], k=faces[:, 2],
                intensity=np.full(len(verts), t_amb, dtype=np.float32),
                colorscale="Turbo", cauto=False, cmin=t_amb, cmax=120.0,
                showscale=True, colorbar=colorbar_cfg,
                lighting=mesh_lighting, flatshading=False,
                name="A2212 BLDC Motor",
                hovertemplate="Motor CAD: %{intensity:.1f} °C<extra></extra>"
            ))
            has_colorbar = True

        if cad_bundle["mount"] is not None:
            p = cad_bundle["mount"]
            verts, faces = p["verts"], p["faces"]
            fig.add_trace(go.Mesh3d(
                x=verts[:, 0], y=verts[:, 1], z=verts[:, 2],
                i=faces[:, 0], j=faces[:, 1], k=faces[:, 2],
                intensity=np.full(len(verts), t_amb, dtype=np.float32),
                colorscale="Turbo", cauto=False, cmin=t_amb, cmax=120.0,
                showscale=not has_colorbar,
                colorbar=colorbar_cfg if not has_colorbar else None,
                lighting=mesh_lighting, flatshading=False,
                name="PLA Motor Mount",
                hovertemplate="PLA Mount CAD: %{intensity:.1f} °C<extra></extra>"
            ))

        fig.update_layout(
            title="Stator: 25.0°C | Bell: 25.0°C | PLA Mount: 25.0°C",
            template="plotly_white", paper_bgcolor="white", plot_bgcolor="white",
            font=dict(color="#111111"), height=700, margin=dict(l=0, r=0, t=40, b=0),
            uirevision="motor_3d_static",
            scene=dict(
                bgcolor="white",
                xaxis=dict(title="X (mm)", **axis_style),
                yaxis=dict(title="Y (mm)", **axis_style),
                zaxis=dict(title="Z (mm)", **axis_style),
                aspectmode="data"
            )
        )
    else:
        # Lightweight fallback cylinder preview until motor.stl / pla_mount.stl are loaded
        theta = np.linspace(0, 2 * np.pi, 32)
        z_bell = np.linspace(6.0, 26.0, 16)
        T_grid, Z_bell = np.meshgrid(theta, z_bell)
        X_bell = 13.75 * np.cos(T_grid)
        Y_bell = 13.75 * np.sin(T_grid)

        fig.add_trace(go.Surface(
            x=X_bell, y=Y_bell, z=Z_bell,
            surfacecolor=np.full_like(Z_bell, t_amb),
            colorscale="Turbo", cauto=False, cmin=t_amb, cmax=120.0,
            colorbar=dict(title="Temp (°C)", len=0.75),
            hovertemplate="Fallback Bell: %{surfacecolor:.1f} °C<extra></extra>"
        ))
        fig.update_layout(
            title="Fallback Preview (Upload STLs in CAD Tab) | Stator: 25.0°C",
            template="plotly_white", paper_bgcolor="white", plot_bgcolor="white",
            font=dict(color="#111111"), height=660, margin=dict(l=0, r=0, t=40, b=0),
            uirevision="motor_3d_static",
            scene=dict(
                bgcolor="white",
                xaxis=dict(title="X (mm)", **axis_style),
                yaxis=dict(title="Y (mm)", **axis_style),
                zaxis=dict(title="Z (mm)", **axis_style),
                aspectmode="data"
            )
        )
    return fig


def update_3d_figure_inplace(fig_3d, cad_bundle, t_stator, t_bell, t_mount, t_amb=25.0):
    """Mutates only vertex temperatures & title on the cached 3D figure (<0.3 ms)."""
    if cad_bundle is not None:
        trace_idx = 0
        if cad_bundle["motor"] is not None:
            m = cad_bundle["motor"]
            motor_temps = (
                t_bell
                + (t_stator - t_bell) * m["w_core"]
                - (t_bell - t_mount) * m["w_flange"]
                - (t_bell - t_amb) * m["w_shaft"]
            )
            fig_3d.data[trace_idx].intensity = np.round(np.clip(motor_temps, t_amb, max(t_stator, t_amb)), 1)
            fig_3d.data[trace_idx].cmin = t_amb
            trace_idx += 1

        if cad_bundle["mount"] is not None:
            p = cad_bundle["mount"]
            mount_temps = t_amb + (t_mount - t_amb) * p["decay_weight"]
            fig_3d.data[trace_idx].intensity = np.round(mount_temps, 1)
            fig_3d.data[trace_idx].cmin = t_amb

        fig_3d.layout.title.text = (
            f"Stator: {t_stator:.1f}°C | Bell: {t_bell:.1f}°C | PLA Mount: {t_mount:.1f}°C"
        )
    else:
        z_bell = fig_3d.data[0].z
        temp_bell = t_bell + (t_stator - t_bell) * 0.25 * np.exp(-((z_bell - 16.0) / 10.0) ** 2)
        fig_3d.data[0].surfacecolor = np.round(temp_bell, 1)
        fig_3d.data[0].cmin = t_amb
        fig_3d.layout.title.text = f"Fallback Preview (Upload STLs in CAD Tab) | Stator: {t_stator:.1f}°C"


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
if "figs_2d" not in st.session_state:
    st.session_state.figs_2d = _init_2d_figure_shells()
if "fig_3d_shell" not in st.session_state:
    st.session_state.fig_3d_shell = None
if "fig_3d_cad_sig" not in st.session_state:
    st.session_state.fig_3d_cad_sig = None


def _on_pwm_change():
    """Instant non-blocking callback pushing slider changes straight to the 50 Hz thread."""
    engine.set_target_pwm(st.session_state.pwm_slider)


def _on_cal_change():
    engine.set_cal_factor(st.session_state.cal_input)


def _on_ambient_change():
    engine.set_ambient_temp(st.session_state.ambient_temp_c)


# ==========================================
# 3. PINNED SAFETY BAR & INDIVIDUAL TABS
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

with bar_col2:
    start_clicked = st.button("▶️ Start Link", use_container_width=True)

with bar_col3:
    if st.button("⏹️ Stop Link", use_container_width=True):
        engine.stop()
        st.session_state.csv_snapshot_bytes = None

with bar_col4:
    @st.fragment(run_every=0.5 if engine.is_running else None)
    def render_status_bar():
        snap = engine.get_snapshot(max_sweep_points=10)
        esp_badge = "🟢 ESP32 Ready" if snap["is_connected"] else "🔴 ESP32 Disconnected"
        link_badge = f"🟢 {snap['rx_hz']:.0f} Hz" if snap["is_running"] else "⏸️ Paused"
        st.info(f"**Status:** {esp_badge} | {link_badge} | **PWM:** `{snap['active_pwm']} µs`")
        if snap["notice"]:
            st.warning(snap["notice"])
        if snap["last_error"]:
            st.error(snap["last_error"])

    render_status_bar()

# --- Dedicated Horizontal Tabs for All Configuration & Ansys Co-Simulation Panels ---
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

# Handle Start Link button now that serial & MQTT inputs are defined
if start_clicked:
    if engine.is_connected:
        engine.start(serial_port, baud_rate, mqtt_broker_ip, int(mqtt_broker_port))
        st.rerun()
    else:
        st.error("⚠️ Connect ESP32 first (see ESP32 Serial tab).")

# --- TAB 4: Dedicated Ansys Twin Builder ROM Predictions ---
with tab_ansys:
    st.markdown("<h4 class='ansys-header'>🔮 Ansys Twin Builder Feedback (ROM Predictions via MQTT)</h4>", unsafe_allow_html=True)

    @st.fragment(run_every=1.0 if engine.is_running else None)
    def render_ansys_tab_fragment():
        snap = engine.get_snapshot(max_sweep_points=5)
        ansys_store = snap["ansys"]
        phys_thrust = snap["live"][-1]["thrust_g"] if len(snap["live"]) > 0 else 0.0
        virt_thrust = ansys_store["rom_predicted_thrust"]
        dev = virt_thrust - phys_thrust if phys_thrust > 0 else 0.0

        c1, c2, c3 = st.columns(3)
        c1.metric("Co-Sim Status", ansys_store["rom_status"])
        c2.metric("ROM Motor Temp", f"{ansys_store['rom_temp_c']:.1f} °C")
        c3.metric(
            "ROM Predicted Thrust",
            f"{virt_thrust:.1f} g",
            f"{dev:.1f} g error" if virt_thrust > 0 else None,
            delta_color="inverse"
        )

    render_ansys_tab_fragment()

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

# --- TAB 6: Exact CAD Assembly (.STL) Upload & Alignment ---
with tab_cad:
    cad_top1, cad_top2, cad_top3 = st.columns([1.0, 1.4, 1.4])
    with cad_top1:
        cad_unit_choice = st.selectbox("CAD Export Units", ["Millimeters (mm)", "Meters (m)", "Centimeters (cm)"], index=0)
        cad_scale_to_mm = {"Millimeters (mm)": 1.0, "Meters (m)": 1000.0, "Centimeters (cm)": 10.0}[cad_unit_choice]
    with cad_top2:
        uploaded_motor_stl = st.file_uploader("Upload Motor CAD (motor.stl)", type=["stl", "obj"])
    with cad_top3:
        uploaded_mount_stl = st.file_uploader("Upload PLA Mount CAD (pla_mount.stl)", type=["stl", "obj"])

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

    # Cached local STL auto-detection (avoids repeated disk reads on slider drags)
    motor_bytes, motor_ext = None, "stl"
    mount_bytes, mount_ext = None, "stl"

    if uploaded_motor_stl is not None:
        motor_bytes = uploaded_motor_stl.getvalue()
        motor_ext = uploaded_motor_stl.name.rsplit(".", 1)[-1].lower()
    elif os.path.exists("motor.stl"):
        motor_bytes = _read_local_file_cached("motor.stl", os.path.getmtime("motor.stl"))

    if uploaded_mount_stl is not None:
        mount_bytes = uploaded_mount_stl.getvalue()
        mount_ext = uploaded_mount_stl.name.rsplit(".", 1)[-1].lower()
    elif os.path.exists("pla_mount.stl"):
        mount_bytes = _read_local_file_cached("pla_mount.stl", os.path.getmtime("pla_mount.stl"))

    cad_data = None
    if motor_bytes is not None or mount_bytes is not None:
        try:
            cad_data = precompute_cad_thermal_fields(
                motor_bytes, motor_ext, mount_bytes, mount_ext,
                cad_scale_to_mm,
                motor_rot=(float(motor_rot_x), float(motor_rot_y), float(motor_rot_z)),
                motor_offset=(float(motor_off_x), float(motor_off_y), float(motor_off_z)),
                mount_rot=(float(mount_rot_x), float(mount_rot_y), float(mount_rot_z)),
                mount_offset=(float(mount_off_x), float(mount_off_y), float(mount_off_z))
            )
            total_tris = 0
            if cad_data["motor"] is not None:
                total_tris += len(cad_data["motor"]["faces"])
            if cad_data["mount"] is not None:
                total_tris += len(cad_data["mount"]["faces"])
            st.success(f"✅ Exact CAD Loaded ({total_tris:,} triangles)")
            if total_tris > 15000:
                st.warning("⚠️ High poly count (>15k). Export with 'Low' refinement in Fusion 360 for smoother 1 FPS updates.")
        except Exception as e:
            st.error(f"❌ CAD Load Error: {e}")
            cad_data = None
    else:
        st.caption("Tip: Place `motor.stl` and `pla_mount.stl` in this folder or upload above to replace the fallback preview.")

# Rebuild cached 3D figure shell ONLY when CAD files or alignment settings actually change
cad_sig = (
    cad_scale_to_mm,
    (uploaded_motor_stl.name, len(motor_bytes)) if uploaded_motor_stl is not None else (os.path.getmtime("motor.stl") if os.path.exists("motor.stl") else None),
    (uploaded_mount_stl.name, len(mount_bytes)) if uploaded_mount_stl is not None else (os.path.getmtime("pla_mount.stl") if os.path.exists("pla_mount.stl") else None),
    motor_rot_x, motor_rot_y, motor_rot_z,
    motor_off_x, motor_off_y, motor_off_z,
    mount_rot_x, mount_rot_y, mount_rot_z,
    mount_off_x, mount_off_y, mount_off_z,
    cad_data is not None
)
if st.session_state.fig_3d_shell is None or st.session_state.fig_3d_cad_sig != cad_sig:
    st.session_state.fig_3d_shell = _build_3d_figure_shell(cad_data, st.session_state.ambient_temp_c)
    st.session_state.fig_3d_cad_sig = cad_sig

# --- TAB 7: 3D Thermal Twin & Performance Controls ---
with tab_thermal:
    th_c1, th_c2, th_c3, th_c4, th_c5 = st.columns([1.0, 1.1, 1.2, 1.1, 1.0])
    with th_c1:
        ambient_temp = st.number_input(
            "Ambient Temp (°C)", min_value=10.0, max_value=45.0, step=0.5,
            key="ambient_temp_c", on_change=_on_ambient_change
        )
    with th_c2:
        ui_fps_label = st.selectbox("2D Chart Rate", ["5 FPS (0.2s)", "4 FPS (0.25s)", "2 FPS (0.5s)"], index=0)
        ui_refresh_s = {"5 FPS (0.2s)": 0.2, "4 FPS (0.25s)": 0.25, "2 FPS (0.5s)": 0.5}[ui_fps_label]
    with th_c3:
        st.write("")
        live_3d_thermal = st.checkbox("Live 3D Thermal (1 FPS)", value=True)
    with th_c4:
        st.write("")
        live_seaborn = st.checkbox("Live Seaborn (0.5 FPS)", value=False)
    with th_c5:
        st.write("")
        if st.button("❄️ Reset Thermal", use_container_width=True):
            engine.reset_thermal(st.session_state.ambient_temp_c)
            st.info(f"Thermal nodes reset to {st.session_state.ambient_temp_c:.1f} °C")

# --- TAB 8: Full-Run Data Management & Deferred Zero-Lag CSV Export ---
with tab_data:
    dat_c1, dat_c2, dat_c3 = st.columns([1.1, 1.4, 1.8])
    with dat_c1:
        if st.button("🗑️ Clear Recorded Data", use_container_width=True):
            engine.clear_data(st.session_state.ambient_temp_c)
            st.session_state.csv_snapshot_bytes = None
            st.session_state.csv_snapshot_rows = 0
            st.success("Cleared live buffer and full run log.")

    with dat_c2:
        # Deferred CSV encoding prevents slider-drag stalls on large runs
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
        @st.fragment(run_every=1.0 if engine.is_running else None)
        def render_buffer_stats():
            snap = engine.get_snapshot(max_sweep_points=5)
            st.info(
                f"**Live Chart Window:** `{snap['live_count']} / 200` | "
                f"**Full CSV Log:** `{snap['full_count']:,} samples` (`{snap['duration_s']:.1f} s`)"
            )
        render_buffer_stats()

st.markdown("---")


# ==========================================
# 4. SEABORN STATISTICAL PLOTTERS (OPTIMIZED)
# ==========================================
def get_seaborn_heatmap(df):
    """Generates a 6x6 Pearson correlation matrix across electrical and aerodynamic parameters."""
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
    """Order-2 polynomial fit + 95% confidence band with n_boot=100 (~7x faster than default 1000)."""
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
# 5. MULTI-RATE @st.fragment LIVE DASHBOARD
# ==========================================
# Fragment 1 (Fast 5 Hz): Top PLA Safety Banner, Hardware KPIs, LPTN Thermal KPIs, eVTOL Banner
@st.fragment(run_every=ui_refresh_s if engine.is_running else None)
def render_top_kpis_fragment():
    snap = engine.get_snapshot(max_sweep_points=LIVE_SWEEP_MAX_POINTS)
    t_stator, t_bell, t_mount = snap["t_stator"], snap["t_bell"], snap["t_mount"]
    margin = PLA_CRITICAL_TEMP_C - t_mount

    # 1. Two-stage PLA Mount Thermal Safety Banner (48°C Caution / 55°C Critical)
    if t_mount >= PLA_CRITICAL_TEMP_C:
        st.error(
            f"🚨 **PLA MOUNT THERMAL ALERT ({t_mount:.1f} °C ≥ {PLA_CRITICAL_TEMP_C:.0f} °C):** "
            "3D-printed PLA motor mount is approaching glass transition (60 °C) and risks structural softening! "
            "Reduce throttle immediately or press **EMERGENCY STOP**."
        )
    elif t_mount >= PLA_CAUTION_TEMP_C:
        st.warning(
            f"⚠️ **PLA Mount Warming Up ({t_mount:.1f} °C):** "
            f"Approaching the {PLA_CRITICAL_TEMP_C:.0f} °C PLA safety threshold. Monitor sustained high-throttle runs closely."
        )

    # 2. Physical Hardware KPIs
    st.markdown("<h4 class='ansys-header'>🌐 Physical Hardware Telemetry</h4>", unsafe_allow_html=True)
    k1, k2, k3, k4, k5 = st.columns(5)
    if len(snap["live"]) > 0:
        latest = snap["live"][-1]
        k1.metric("Thrust (g)", f"{latest['thrust_g']:.1f}")
        k2.metric("Power (W)", f"{latest['power_W']:.1f}")
        k3.metric("Voltage (V)", f"{latest['voltage']:.2f}")
        k4.metric("Current (A)", f"{latest['current_A']:.2f}")
        k5.metric("Efficiency (g/W)", f"{latest['efficiency_g_W']:.2f}")
    else:
        k1.metric("Thrust (g)", "0.0")
        k2.metric("Power (W)", "0.0")
        k3.metric("Voltage (V)", "0.00")
        k4.metric("Current (A)", "0.00")
        k5.metric("Efficiency (g/W)", "0.00")

    st.markdown("---")
    # 3. Python LPTN Thermal Twin KPIs
    st.markdown("<h4 class='thermal-header'>🔥 Python LPTN Thermal Twin & PLA Mount Safety Monitor</h4>", unsafe_allow_html=True)
    t1, t2, t3 = st.columns(3)
    t1.metric("Stator Winding Temp", f"{t_stator:.1f} °C")
    t2.metric("Rotor Bell Temp", f"{t_bell:.1f} °C")
    t3.metric(
        "PLA Mount Interface Temp",
        f"{t_mount:.1f} °C",
        f"{margin:+.1f} °C to 55°C limit",
        delta_color="normal" if margin > 0 else "inverse"
    )

    # 4. 8-Rotor eVTOL Extrapolation Banner + Live Polynomial Equation
    if len(snap["live"]) > 0:
        latest = snap["live"][-1]
        evtol_lift_kg = (latest["thrust_g"] * 8.0) / 1000.0
        evtol_power_kw = (latest["power_W"] * 8.0) / 1000.0

        poly_str = "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
        df_sweep = pd.DataFrame(snap["sweep"])
        if len(df_sweep["pwm"].unique()) > 3:
            try:
                c = np.polyfit(df_sweep["pwm"].to_numpy(), df_sweep["thrust_g"].to_numpy(), 2)
                poly_str = f"Fitted Twin Model: Thrust(g) = ({c[0]:.4e})·PWM² + ({c[1]:.3f})·PWM + ({c[2]:.1f})"
            except Exception:
                pass

        mission_status = "🟢 AUTONOMOUS HOVER CYCLE ACTIVE" if snap["mission_active"] else "🛸 8-Rotor eVTOL Virtual Extrapolation"
        st.info(
            f"**{mission_status}:** Projected Total Lift: **`{evtol_lift_kg:.2f} kg`** | "
            f"Projected Total Power: **`{evtol_power_kw:.2f} kW`** | `{poly_str}`"
        )


render_top_kpis_fragment()

st.markdown("---")

# --- SPLIT DASHBOARD VIEW: All 2D & Seaborn Graphs on Left | Live 3D CAD Thermal Twin on Right ---
left_graphs_col, right_3d_col = st.columns([1.45, 1.0], gap="medium")

with left_graphs_col:
    st.subheader("📈 Live Telemetry & Aerodynamic Profiles")

    # Fragment 2 (Fast 5 Hz): In-place mutation of pre-built 2D Plotly shells + static keys
    @st.fragment(run_every=ui_refresh_s if engine.is_running else None)
    def render_2d_charts_fragment():
        max_pts = LIVE_SWEEP_MAX_POINTS if engine.is_running else 1500
        snap = engine.get_snapshot(max_sweep_points=max_pts)
        has_data = len(snap["live"]) > 0 if engine.is_running else snap["full_count"] > 0

        c1, c2 = st.columns(2)
        if has_data:
            df_live = pd.DataFrame(snap["live"] if engine.is_running else snap["sweep"])
            df_sweep = pd.DataFrame(snap["sweep"])
            figs = st.session_state.figs_2d

            # 1. Mutate Transient Response shell in-place
            t_live = df_live["time_s"].to_numpy()
            figs["transient"].data[0].x = t_live
            figs["transient"].data[0].y = df_live["thrust_g"].to_numpy()
            figs["transient"].data[1].x = t_live
            figs["transient"].data[1].y = df_live["power_W"].to_numpy()

            # 2. Mutate Electrical Health shell in-place
            figs["elec"].data[0].x = t_live
            figs["elec"].data[0].y = df_live["current_A"].to_numpy()
            figs["elec"].data[1].x = t_live
            figs["elec"].data[1].y = df_live["voltage"].to_numpy()

            # 3. Mutate Thrust Curve shell + quadratic fit in-place
            pwm_s = df_sweep["pwm"].to_numpy()
            thr_s = df_sweep["thrust_g"].to_numpy()
            figs["thrust"].data[0].x = pwm_s
            figs["thrust"].data[0].y = thr_s
            if len(np.unique(pwm_s)) > 3:
                try:
                    c_thr = np.polyfit(pwm_s, thr_s, 2)
                    x_tr = np.linspace(float(pwm_s.min()), float(pwm_s.max()), 50)
                    figs["thrust"].data[1].x = x_tr
                    figs["thrust"].data[1].y = np.poly1d(c_thr)(x_tr)
                except Exception:
                    figs["thrust"].data[1].x, figs["thrust"].data[1].y = [], []
            else:
                figs["thrust"].data[1].x, figs["thrust"].data[1].y = [], []

            # 4. Mutate Efficiency Curve shell + filtered quadratic fit in-place
            eff_s = df_sweep["efficiency_g_W"].to_numpy()
            figs["eff"].data[0].x = pwm_s
            figs["eff"].data[0].y = eff_s
            mask_clean = df_sweep["power_W"].to_numpy() > 1.0
            pwm_c, eff_c = pwm_s[mask_clean], eff_s[mask_clean]
            if len(np.unique(pwm_c)) > 3:
                try:
                    c_eff = np.polyfit(pwm_c, eff_c, 2)
                    x_ef = np.linspace(float(pwm_c.min()), float(pwm_c.max()), 50)
                    figs["eff"].data[1].x = x_ef
                    figs["eff"].data[1].y = np.poly1d(c_eff)(x_ef)
                except Exception:
                    figs["eff"].data[1].x, figs["eff"].data[1].y = [], []
            else:
                figs["eff"].data[1].x, figs["eff"].data[1].y = [], []

            with c1:
                st.plotly_chart(figs["transient"], use_container_width=True, key="transient_static")
                st.plotly_chart(figs["thrust"], use_container_width=True, key="thrust_static")
            with c2:
                st.plotly_chart(figs["elec"], use_container_width=True, key="elec_static")
                st.plotly_chart(figs["eff"], use_container_width=True, key="eff_static")
        else:
            with c1:
                st.info("📈 Transient Response — click **Start Link** to stream.")
                st.info("🌀 Thrust Curve — click **Start Link** to stream.")
            with c2:
                st.info("⚡ Electrical Health — click **Start Link** to stream.")
                st.info("🔋 Efficiency Profile — click **Start Link** to stream.")

    render_2d_charts_fragment()

    st.markdown("---")
    st.subheader("📊 Seaborn Statistical Telemetry Analysis")

    # Fragment 3 (0.5 Hz opt-in while live, full dataset when paused)
    @st.fragment(run_every=2.0 if (engine.is_running and live_seaborn) else None)
    def render_seaborn_fragment():
        if engine.is_running and not live_seaborn:
            st.info("📊 Live Seaborn paused for maximum FPS — enable in **🔥 Thermal & Stats** or click **⏹️ Stop Link** to inspect full run.")
            return

        records = engine.get_snapshot(max_sweep_points=LIVE_SWEEP_MAX_POINTS)["sweep"] if engine.is_running else engine.get_full_log_copy()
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
            sc1, sc2 = st.columns(2)
            sc1.info("📊 Seaborn Correlation Matrix — waiting for >2 telemetry samples.")
            sc2.info("📉 Seaborn Polynomial Fit — waiting for >2 telemetry samples.")

    render_seaborn_fragment()

with right_3d_col:
    st.subheader("🔥 Live 3D Thermal Simulation (CAD)")

    # Fragment 4 (1 Hz while live): Mutates cached 3D WebGL shell in-place (<0.3 ms) + static key
    @st.fragment(run_every=1.0 if (engine.is_running and live_3d_thermal) else None)
    def render_3d_cad_fragment():
        t_stator, t_bell, t_mount, t_amb = engine.get_thermal_snapshot()
        update_3d_figure_inplace(st.session_state.fig_3d_shell, cad_data, t_stator, t_bell, t_mount, t_amb)
        st.plotly_chart(
            st.session_state.fig_3d_shell,
            use_container_width=True,
            theme=None,            # Preserves white 3D canvas inside Streamlit's dark dashboard
            key="motor_3d_static"  # Static key prevents WebGL context teardown & keeps live camera orbit smooth
        )

    render_3d_cad_fragment()
