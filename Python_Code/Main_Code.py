# ========================================================================
# PROJECT: ISO 23247 Hardware-in-the-Loop DEP eVTOL Digital Twin
# FILE:    Main_Code_19_NiceGUI.py  (Standalone Windows App + Explicit Turbo 3D — Evaluator Commented)
#
# PHYSICAL TEST BENCH HARDWARE STACK:
#   - Microcontroller: ESP32-WROOM-32 (115200 baud JSON UART @ 50 Hz)
#   - Propulsion:      A2212 1000KV BLDC Motor + 1045 Prop + 30A ESC + 12V SMPS
#   - Sensors:         HX711 5 kg Load Cell (thrust_g) + INA219 (voltage, current_A, power_W)
#   - Structure:       3D-Printed PLA Horizontal Cantilever Motor Mount (Tg ~ 60°C)
#
# EVALUATOR GUIDE — PRODUCTION UPGRADES OVER Main_Code_18_NiceGUI.py:
#   1. Standalone Windows Desktop Window (pywebview + Edge WebView2):
#      - app.native.start_args["gui"] = "edgechromium" enforces Chromium WebGL.
#      - app.native.settings["ALLOW_DOWNLOADS"] = True enables native CSV export.
#      - ui.run(native=True) opens a 1600x950 desktop window with no browser tabs.
#   2. Explicit 15-Stop Ansys/Google TURBO_COLORSCALE:
#      NiceGUI transmits raw dicts directly to Plotly.js (bypassing plotly.py's
#      named-scale expansion). Supplying explicit hex stops (#30123b -> #7a0402)
#      plus locked cauto=False and cmax=120.0 guarantees consistent Ansys-style
#      thermal mapping on every live Plotly.restyle() frame.
#   3. Zero-Flicker Architecture & 50 Hz Hardware Thread:
#      Retains the 50 Hz TelemetryEngine OS thread, 2-node LPTN thermal solver
#      (48°C Caution / 55°C Critical PLA alerts), auto-decimated STL loader,
#      and delta-only Plotly.restyle() updates for all 4 2D charts and 3D CAD.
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
# --- MIGRATED (v18 NiceGUI): Ported full dashboard from Streamlit to event-driven
#     NiceGUI (FastAPI + Vue/Quasar WebSockets) with zero script reruns or dimming ---
# --- OPTIMIZED (v18 NiceGUI): Switched all 4 2D charts and 3D CAD viewer to in-place
#     Plotly.restyle() / Plotly.relayout() delta updates (3D sends intensity only) ---
# --- ADDED (v18 NiceGUI): Draggable ui.splitter(value=58) workspace, headless Agg
#     Seaborn PNG data-URI rendering, NiceGUI 2.x/3.x shims, and clean app.on_shutdown ---
# --- DOCS (v18 NiceGUI): Added evaluator architecture header & inline physics/CAD comments ---
# --- UPGRADED (v19 NiceGUI): Configured standalone Windows desktop window mode via
#     pywebview + Edge WebView2 (native=True, 1600x950, ALLOW_DOWNLOADS=True) ---
# --- FIXED (v19 NiceGUI): Replaced named "Turbo" string with explicit 15-stop Ansys/Google
#     TURBO_COLORSCALE hex array + locked cauto=False / cmax=120.0 in live restyle ---
# --- DOCS (v19 NiceGUI): Updated header filename, added evaluator guide & inline comments ---
# ========================================================================

# --- Library Imports ---
import base64                               # Encoding publication-grade Seaborn PNG plots for NiceGUI ui.image
import collections                          # Fixed-length deque for O(1) sliding-window live telemetry buffering
import io                                   # In-memory byte streams for STL parsing & Matplotlib PNG export
import json                                 # Serialization/deserialization of ESP32 & MQTT JSON packets
import os                                   # Local filesystem checks for auto-loading STLs
import struct                               # Low-level binary unpacking for built-in STL parser fallback
import threading                            # Dedicated 50 Hz background I/O thread + thread-safe locks
import time                                 # High-resolution timers for mission profiling & rate tracking

import matplotlib
matplotlib.use("Agg")                       # Headless backend prevents Tcl/Tk thread crashes on Windows
import matplotlib.pyplot as plt             # Rendering backend for Seaborn figures
import numpy as np                          # Vectorized math, LPTN ODEs, 3D transforms, decimation, polyfit
import paho.mqtt.client as mqtt             # Asynchronous MQTT client for Ansys Twin Builder co-simulation
import pandas as pd                         # Tabular data structures for CSV export & Seaborn stats
import seaborn as sns                       # Statistical plotting (Pearson correlation heatmap & CI regression)
import serial                               # PySerial for bidirectional USB-UART link with the ESP32
from nicegui import app, ui                 # Event-driven FastAPI + Vue/Quasar real-time UI framework

# Optional trimesh library: supports both .stl and .obj meshes cleanly.
# Falls back automatically to the built-in NumPy binary/ASCII STL parser if absent.
try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False

# ==========================================
# 1. CONSTANTS & MATPLOTLIB DARK THEME
# ==========================================
# Thermal safety limits for the 3D-printed PLA horizontal cantilever motor mount (Tg ~ 60°C)
PLA_CAUTION_TEMP_C = 48.0
PLA_CRITICAL_TEMP_C = 55.0

# Characteristic exponential conduction decay length along the PLA mount (mm)
PLA_THERMAL_DECAY_MM = 22.0

# Live plot point caps (full 50 Hz dataset is always archived losslessly in full_log)
LIVE_TIME_WINDOW_SAMPLES = 150              # ~3 seconds of rolling 50 Hz time-series data
LIVE_SWEEP_MAX_POINTS = 250                 # Preserves all prior throttle steps without SVG slowdown
DEFAULT_MAX_FACES_PER_PART = 3500           # Keeps 3D STL geometry lightweight for smooth WebGL orbit

# Explicit 15-stop Ansys/Google Turbo colorscale array.
# NiceGUI sends raw Python dicts directly to Plotly.js (bypassing plotly.py's named-scale lookup),
# and Plotly.js does not bundle "Turbo" as a built-in string name — passing explicit stops guarantees
# true deep-blue -> cyan -> green -> yellow -> dark-red Turbo mapping in both browsers and pywebview.
TURBO_COLORSCALE = [
    [0.0, "#30123b"],
    [0.0714, "#4145ab"],
    [0.1429, "#4675ed"],
    [0.2143, "#39a2fc"],
    [0.2857, "#1bcfd4"],
    [0.3571, "#24eca6"],
    [0.4286, "#61fc6c"],
    [0.5, "#a4fc3b"],
    [0.5714, "#d1e834"],
    [0.6429, "#f3c63a"],
    [0.7143, "#fe9b2d"],
    [0.7857, "#f36315"],
    [0.8571, "#d93806"],
    [0.9286, "#b11901"],
    [1.0, "#7a0402"],
]

plt.style.use("dark_background")
sns.set_theme(style="darkgrid", rc={
    "axes.facecolor": "#121212",
    "figure.facecolor": "#0E1117",
    "grid.color": "#2A2A2A",
    "text.color": "#FFFFFF",
    "axes.labelcolor": "#CCCCCC",
    "xtick.color": "#CCCCCC",
    "ytick.color": "#CCCCCC",
})


# ==========================================
# 2. PHYSICS MODEL (LPTN) & 50 Hz BACKGROUND ENGINE
# ==========================================
class BLDCThermalModel:
    """
    Real-time 2-node Lumped-Parameter Thermal Network (LPTN) for an A2212 1000KV BLDC motor.

    Governing Equations:
      - Heat Generation:  P_loss_W = I_A^2 * R_25_ohm * [1 + alpha_cu * (T_stator_C - 25)] + 0.05 * P_elec_W
      - Prop Convection:  h_conv_W_m2K = 12.0 + 4.5 * sqrt(thrust_g)
      - Stator Node ODE:  C_stator * dT_s/dt = P_loss - (T_s - T_b)/R_gap - (T_s - T_amb)/R_mount
      - Bell Node ODE:    C_bell   * dT_b/dt = (T_s - T_b)/R_gap - h_conv * A_bell * (T_b - T_amb)
    """
    def __init__(self, t_amb_C: float = 25.0):
        self.t_amb = float(t_amb_C)
        self.t_stator = float(t_amb_C)      # Node 1: Inner copper stator windings (°C)
        self.t_bell = float(t_amb_C)        # Node 2: Outer spinning rotor bell (°C)
        self.t_mount = float(t_amb_C)       # Derived interface: Stator base / PLA mount face (°C)

        self.r_25 = 0.12                    # Effective winding resistance at 25°C (Ohms)
        self.alpha_cu = 0.00393             # Copper temperature coefficient of resistance (1/°C)
        self.c_stator = 14.0                # Stator copper/iron thermal capacitance (J/K)
        self.c_bell = 10.5                  # Rotor bell + magnet thermal capacitance (J/K)
        self.r_gap = 1.8                    # Air-gap thermal resistance from stator to bell (K/W)
        self.r_mount = 8.5                  # Conductive resistance from stator base to PLA mount (K/W)
        self.area_bell = 0.0023             # External convective area of Ø27.5mm x 20mm rotor bell (m²)

    def reset(self, t_amb_C=None):
        """Resets all thermal nodes back to ambient room temperature."""
        if t_amb_C is not None:
            self.t_amb = float(t_amb_C)
        self.t_stator = self.t_amb
        self.t_bell = self.t_amb
        self.t_mount = self.t_amb

    def step(self, current_A: float, power_W: float, thrust_g: float, dt_s: float):
        """Advances the coupled thermal ODEs forward by exact hardware time step dt_s (seconds)."""
        # Guard against non-positive or >1 s timestamp jumps (e.g., reconnects) that destabilize Euler integration
        if dt_s <= 0.0 or dt_s > 1.0:
            return

        # 1. Copper winding resistance rises linearly with stator temperature: R(T) = R_25 * [1 + alpha * (T_s - 25)]
        r_eff_ohm = self.r_25 * (1.0 + self.alpha_cu * (self.t_stator - 25.0))
        # 2. Total internal motor heat loss (W): I^2*R Joule heating + ~5% magnetic core/switching loss
        p_loss_W = (max(current_A, 0.0) ** 2) * r_eff_ohm + 0.05 * max(power_W, 0.0)
        # 3. Forced convective heat-transfer coefficient (W/m^2-K) boosted by propeller downwash (~sqrt(Thrust))
        h_conv_W_m2K = 12.0 + 4.5 * np.sqrt(max(thrust_g, 0.0))

        # 4. Heat flux pathways (Watts) between the two lumped thermal nodes and the ambient/mount sinks
        q_stator_to_bell_W = (self.t_stator - self.t_bell) / self.r_gap             # Across internal air gap
        q_stator_to_mount_W = (self.t_stator - self.t_amb) / self.r_mount          # Conducted into PLA mount
        q_conv_bell_W = h_conv_W_m2K * self.area_bell * (self.t_bell - self.t_amb) # Convected to propwash air

        # 5. Forward-Euler integration of the coupled 2-node thermal capacitance ODEs
        self.t_stator += ((p_loss_W - q_stator_to_bell_W - q_stator_to_mount_W) / self.c_stator) * dt_s
        self.t_bell += ((q_stator_to_bell_W - q_conv_bell_W) / self.c_bell) * dt_s
        # Empirical thermal coupling factor (45% of stator rise) estimating the stator-base / PLA interface temperature
        self.t_mount = self.t_amb + 0.45 * (self.t_stator - self.t_amb)


class TelemetryEngine:
    """
    Thread-safe 50 Hz background cyber-physical acquisition & control engine.
    Runs completely independently of NiceGUI's asyncio UI loop so serial acquisition
    and MQTT publishing stay rock-steady regardless of browser interactions.
    """
    def __init__(self, t_amb_C: float = 25.0):
        # Separate mutex locks prevent UI reads from waiting on USB-Serial blocking I/O
        self._data_lock = threading.Lock()      # Protects telemetry buffers, thermal state, and setpoints
        self._serial_lock = threading.Lock()    # Protects exclusive PySerial port open/read/write/close
        self._stop_event = threading.Event()    # Signals clean exit to the 50 Hz worker thread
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

        # Dual-Buffer Architecture:
        #   - data_buffer: O(1) fixed-length sliding window for responsive real-time time-series plots
        #   - full_log:    unbounded lossless archive capturing every 50 Hz packet for post-run CSV & Seaborn analysis
        self.data_buffer = collections.deque(maxlen=LIVE_TIME_WINDOW_SAMPLES)
        self.full_log = []
        self.start_millis = None                # ESP32 millis() offset captured on the first valid packet
        self.last_thermal_time = None           # Previous packet timestamp (s) used to compute exact ODE dt
        self.thermal_model = BLDCThermalModel(t_amb_C=t_amb_C)

        # Latest Reduced Order Model (ROM) predictions streamed back from Ansys Twin Builder over MQTT
        self.ansys_data = {
            "rom_temp_c": 0.0,
            "rom_predicted_thrust": 0.0,
            "rom_status": "Waiting...",
        }

        self._recent_rx_times = collections.deque(maxlen=60)
        self.rx_hz = 0.0
        self.last_error = None
        self.notice = None

    def probe_serial(self, port: str, baud: int):
        """Verifies the ESP32 COM port exists without triggering a board reboot."""
        with self._serial_lock:
            test_ser = serial.Serial()
            test_ser.port = port
            test_ser.baudrate = int(baud)
            test_ser.timeout = 0.1
            # Deassert DTR/RTS before opening so the ESP32 auto-reset transistor does NOT reboot the board/ESC
            test_ser.setDTR(False)
            test_ser.setRTS(False)
            test_ser.open()
            test_ser.close()
            self.serial_port = port
            self.baud_rate = int(baud)
            self.is_connected = True
            self.last_error = None

    # --- Thread-Safe Control Setters (invoked immediately by UI callbacks without blocking) ---
    def set_target_pwm(self, pwm: int):
        with self._data_lock:
            self.target_pwm = int(pwm)  # Target ESC pulse width in microseconds (1000=disarmed .. 2000=full)

    def set_cal_factor(self, cal: float):
        with self._data_lock:
            self.cal_factor = float(cal)  # HX711 load-cell scale divisor (counts per gram)

    def set_ambient_temp(self, t_amb_C: float):
        with self._data_lock:
            self.thermal_model.t_amb = float(t_amb_C)  # Updates LPTN room-temperature sink baseline (°C)

    def reset_thermal(self, t_amb_C: float):
        with self._data_lock:
            self.thermal_model.reset(float(t_amb_C))   # Re-initializes stator, bell, and mount nodes to T_amb
            self.last_thermal_time = None

    def request_tare(self):
        with self._data_lock:
            self._pending_tare = True  # Queues a one-shot {"tare": 1} zeroing command for the ESP32

    def start_mission(self):
        with self._data_lock:
            if self.is_running:
                self.mission_active = True
                self.mission_start_time = time.time()  # Wall-clock epoch for the 22 s autonomous hover profile
                self._last_sent_pwm = None             # Force immediate transmission of Phase 1 PWM

    def clear_data(self, t_amb_C: float):
        with self._data_lock:
            self.data_buffer.clear()
            self.full_log.clear()
            self.start_millis = None
            self.last_thermal_time = None
            self._recent_rx_times.clear()
            self.rx_hz = 0.0
            self.thermal_model.reset(float(t_amb_C))

    def start(self, port: str, baud: int, mqtt_ip: str, mqtt_port: int):
        # Prevent spawning duplicate worker threads if the telemetry link is already active
        if self.is_running and self._thread is not None and self._thread.is_alive():
            return

        self.serial_port = port
        self.baud_rate = int(baud)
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
        # Gracefully signals the 50 Hz thread to exit, waits up to 1 s, and releases COM + MQTT handles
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

    # --- Asynchronous Paho-MQTT Callbacks (executed on paho's internal network thread) ---
    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties):
        # Subscribe to Ansys Twin Builder's virtual ROM prediction topic upon broker handshake
        client.subscribe("evtol/rotor1/predictions")
        with self._data_lock:
            self.ansys_data["rom_status"] = "Connected"

    def _on_mqtt_message(self, client, userdata, msg):
        # Decode incoming virtual sensor predictions (temperature & thrust) into thread-safe state
        try:
            payload = json.loads(msg.payload.decode())
            with self._data_lock:
                if "rom_temp_c" in payload:
                    self.ansys_data["rom_temp_c"] = float(payload["rom_temp_c"])
                if "rom_thrust_g" in payload:
                    self.ansys_data["rom_predicted_thrust"] = float(payload["rom_thrust_g"])
        except Exception:
            pass

    def _send_serial_cmd(self, pwm: int, cal: float, tare: int):
        with self._serial_lock:
            if self.ser is not None and self.ser.is_open:
                cmd = {"pwm": int(pwm), "cal": float(cal), "tare": int(tare)}
                self.ser.write((json.dumps(cmd) + "\n").encode())
                self.ser.flush()

    def _io_loop(self):
        """Dedicated 50 Hz cyber-physical loop running off the UI thread."""
        try:
            # Step 1: Open persistent USB-Serial port with short 30 ms read timeout for responsive uplink/E-Stop
            with self._serial_lock:
                self.ser = serial.Serial()
                self.ser.port = self.serial_port
                self.ser.baudrate = self.baud_rate
                self.ser.timeout = 0.03
                self.ser.setDTR(False)         # Prevent ESP32 hardware reset on connect
                self.ser.setRTS(False)
                self.ser.open()
                self.ser.reset_input_buffer()  # Discard stale boot/partial serial bytes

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
                        elapsed_s = time.time() - mission_t0
                        if elapsed_s < 5.0:
                            desired_pwm = 1200   # Phase 1: Spool-up (0–5 s)
                        elif elapsed_s < 8.0:
                            desired_pwm = 1800   # Phase 2: Peak climb thrust (5–8 s)
                        elif elapsed_s < 18.0:
                            desired_pwm = 1500   # Phase 3: Sustained hover (8–18 s)
                        elif elapsed_s < 22.0:
                            desired_pwm = 1200   # Phase 4: Controlled descent (18–22 s)
                        else:
                            desired_pwm = 1000   # Phase 5: Disarm (>22 s)
                            with self._data_lock:
                                self.mission_active = False
                                self.target_pwm = 1000

                    # Change-only command uplink: avoids flooding the ESP32 UART RX buffer during steady hover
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
                            # Flush OS serial backlog if >512 bytes accumulate so live plots never lag behind hardware
                            if self.ser.in_waiting > 512:
                                self.ser.reset_input_buffer()
                            raw_line = self.ser.readline()

                    line = raw_line.decode("utf-8", errors="ignore").strip()
                    if line:
                        payload = json.loads(line)

                        # Mirror raw ESP32 JSON telemetry to Ansys Twin Builder via local Mosquitto MQTT broker
                        if self.mqtt_connected and self.mqtt_client is not None:
                            self.mqtt_client.publish("evtol/rotor1/telemetry", line)

                        now_wall = time.time()
                        now_s = payload["time"] / 1000.0        # Convert ESP32 millis() to seconds
                        power_W = float(payload["power_W"])     # Measured electrical input power (W) from INA219
                        thrust_g = float(payload["thrust_g"])   # Measured axial thrust (grams-force) from HX711
                        # Guard efficiency calculation against divide-by-zero noise when motor is disarmed (<0.5 W)
                        eff_g_W = thrust_g / power_W if power_W > 0.5 else 0.0

                        with self._data_lock:
                            if self.last_thermal_time is not None:
                                dt_s = now_s - self.last_thermal_time
                                self.thermal_model.step(
                                    float(payload["current_A"]), power_W, thrust_g, dt_s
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
                                "power_W": power_W,
                                "pwm": int(payload["pwm"]),
                                "efficiency_g_W": eff_g_W,
                                "stator_temp_c": round(tm.t_stator, 2),
                                "bell_temp_c": round(tm.t_bell, 2),
                                "mount_temp_c": round(tm.t_mount, 2),
                            }
                            self.data_buffer.append(sample)
                            self.full_log.append(sample)

                            self._recent_rx_times.append(now_wall)
                            if len(self._recent_rx_times) >= 5:
                                span_s = self._recent_rx_times[-1] - self._recent_rx_times[0]
                                if span_s > 0:
                                    self.rx_hz = (len(self._recent_rx_times) - 1) / span_s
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

    def get_snapshot(self, max_sweep_points: int = LIVE_SWEEP_MAX_POINTS) -> dict:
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
                "notice": self.notice,
            }

    def get_thermal_snapshot(self):
        with self._data_lock:
            tm = self.thermal_model
            return tm.t_stator, tm.t_bell, tm.t_mount, tm.t_amb

    def get_full_log_copy(self):
        with self._data_lock:
            return list(self.full_log)


# Module-level singleton shared across browser tabs; closed cleanly on Ctrl+C shutdown
engine = TelemetryEngine(t_amb_C=25.0)
app.on_shutdown(engine.stop)

# Native Windows Desktop Window Configuration (pywebview + Edge WebView2)
# Placed at module scope so both __main__ and __mp_main__ child processes inherit these settings.
app.native.window_args["resizable"] = True
app.native.window_args["min_size"] = (1200, 720)
app.native.start_args["gui"] = "edgechromium"   # Forces Edge WebView2 (Chromium) for WebGL & Plotly
app.native.start_args["debug"] = False
app.native.settings["ALLOW_DOWNLOADS"] = True   # Required so 'Export Full Run CSV' works in native mode


# ==========================================
# 3. CAD LOADER, AUTO-DECIMATION & THERMAL WEIGHTS
# ==========================================
def _parse_stl_numpy(file_bytes: bytes):
    """Zero-dependency fallback parser supporting both Binary and ASCII .stl files."""
    # Standard Binary STL format: 80-byte header + 4-byte uint32 triangle count + 50 bytes per triangle
    if len(file_bytes) >= 84:
        tri_count = struct.unpack("<I", file_bytes[80:84])[0]
        if len(file_bytes) == 84 + tri_count * 50:
            stl_dtype = np.dtype([
                ("normal", "<f4", (3,)),
                ("v0", "<f4", (3,)),
                ("v1", "<f4", (3,)),
                ("v2", "<f4", (3,)),
                ("attr", "<u2"),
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


def _simplify_mesh_numpy(verts: np.ndarray, faces: np.ndarray, max_faces: int = DEFAULT_MAX_FACES_PER_PART):
    """Fast, dependency-free voxel vertex clustering to keep CAD triangle counts WebGL-safe."""
    if max_faces <= 0 or len(faces) <= max_faces:
        return verts, faces

    bbox_min = verts.min(axis=0)
    bbox_span = np.maximum(verts.max(axis=0) - bbox_min, 1e-3)
    diag = float(np.linalg.norm(bbox_span))

    # Binary search over voxel grid cell size (10 iterations) to land tightly below max_faces
    # while preserving maximum CAD surface fidelity and silhouette accuracy
    best_v, best_f = verts, faces
    lo, hi = diag / 250.0, diag / 10.0
    for _ in range(10):
        cell = 0.5 * (lo + hi)
        # Quantize vertices into 3D voxel cells and replace each cell with the centroid of its vertices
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

        if 4 <= len(new_faces) <= max_faces:
            best_v, best_f = new_verts, new_faces
            hi = cell
        else:
            lo = cell
    return best_v, best_f


def _min_dist_to_cloud(query_pts: np.ndarray, target_pts: np.ndarray, max_targets: int = 400, chunk_size: int = 1024):
    """Chunked NumPy Euclidean nearest-neighbor distance (avoids large O(N*M) RAM spikes & SciPy dependency)."""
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


def _transform_verts(verts: np.ndarray, rot_deg=(0.0, 0.0, 0.0), offset_mm=(0.0, 0.0, 0.0)):
    """Applies intrinsic XYZ Euler rotations (degrees) followed by 3D translation (mm) to CAD mesh vertices."""
    rx, ry, rz = np.radians(rot_deg)
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)

    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=np.float32)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=np.float32)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=np.float32)

    R = Rz @ Ry @ Rx
    return np.round((verts @ R.T) + np.asarray(offset_mm, dtype=np.float32), 2)


def load_cad_mesh(file_bytes: bytes, file_ext: str = "stl", scale_to_mm: float = 1.0, max_faces: int = DEFAULT_MAX_FACES_PER_PART):
    """Parses and optionally decimates a CAD mesh (.stl or .obj)."""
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


def precompute_cad_thermal_fields(
    motor_bytes, motor_ext, mount_bytes, mount_ext,
    scale_to_mm=1.0,
    motor_rot=(0.0, 0.0, 0.0), motor_offset=(0.0, 0.0, 0.0),
    mount_rot=(0.0, 0.0, 0.0), mount_offset=(0.0, 0.0, 0.0),
    max_faces=DEFAULT_MAX_FACES_PER_PART,
):
    """Precomputes static spatial heat-transfer weights once whenever CAD files or alignment change."""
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

        # Precompute dimensionless spatial thermal weights [0..1] ONCE on CAD load so live updates are O(N) multiplies:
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


def _autodetect_local_stls():
    """Auto-detects local motor.stl and pla_mount.stl / 3D_Model/Motor Mount.stl on startup."""
    m_bytes, m_ext, p_bytes, p_ext = None, "stl", None, "stl"
    for cand in ["motor.stl", os.path.join("3D_Model", "motor.stl")]:
        if os.path.exists(cand):
            with open(cand, "rb") as f:
                m_bytes = f.read()
            break
    for cand in ["pla_mount.stl", "Motor Mount.stl", os.path.join("3D_Model", "Motor Mount.stl")]:
        if os.path.exists(cand):
            with open(cand, "rb") as f:
                p_bytes = f.read()
            break
    return m_bytes, m_ext, p_bytes, p_ext


# ==========================================
# 4. ZERO-FLICKER PLOTLY FIGURE & RESTYLE HELPERS
# ==========================================
def _dark_layout(title: str, x_title: str, y1_title: str, uirev: str, y2_title=None, show_waiting: bool = True) -> dict:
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
    if show_waiting:
        layout["annotations"] = [{
            "text": "Waiting for telemetry — click Start Link",
            "xref": "paper", "yref": "paper", "x": 0.5, "y": 0.5,
            "showarrow": False, "font": {"color": "#888888", "size": 13},
        }]
    return layout


def build_initial_2d_figures() -> dict:
    """Builds the 4 permanent dark-mode Plotly 2D shells (mounted ONCE, updated via restyle)."""
    return {
        "transient": {
            "data": [
                {"type": "scatter", "x": [], "y": [], "name": "Thrust (g)", "mode": "lines",
                 "line": {"color": "#00F0FF", "width": 2}, "yaxis": "y"},
                {"type": "scatter", "x": [], "y": [], "name": "Power (W)", "mode": "lines",
                 "line": {"color": "#FF0055", "width": 2}, "yaxis": "y2"},
            ],
            "layout": _dark_layout("Transient Response", "Time (s)", "Thrust (g)", "tr", "Power (W)"),
        },
        "elec": {
            "data": [
                {"type": "scatter", "x": [], "y": [], "name": "Current (A)", "mode": "lines",
                 "line": {"color": "#FFB300", "width": 2}, "yaxis": "y"},
                {"type": "scatter", "x": [], "y": [], "name": "Voltage (V)", "mode": "lines",
                 "line": {"color": "#B300FF", "width": 2}, "yaxis": "y2"},
            ],
            "layout": _dark_layout("Electrical Health", "Time (s)", "Current (A)", "el", "Voltage (V)"),
        },
        "thrust": {
            "data": [
                {"type": "scatter", "x": [], "y": [], "mode": "markers", "name": "Physical Thrust Data",
                 "marker": {"color": "#00F0FF", "size": 5, "opacity": 0.55}},
                {"type": "scatter", "x": [], "y": [], "mode": "lines", "name": "Physical Regression",
                 "line": {"color": "#FFFFFF", "width": 3}},
            ],
            "layout": _dark_layout("Aerodynamic Profile (Thrust Curve)", "PWM Signal (us)", "Thrust (g)", "th"),
        },
        "eff": {
            "data": [
                {"type": "scatter", "x": [], "y": [], "mode": "markers", "name": "Live Sensor Data",
                 "marker": {"color": "#00FF44", "size": 5, "opacity": 0.55}},
                {"type": "scatter", "x": [], "y": [], "mode": "lines", "name": "Regression Curve",
                 "line": {"color": "#FFFFFF", "width": 3}},
            ],
            "layout": _dark_layout("System Efficiency Profile", "PWM Signal (us)", "Efficiency (g/W)", "ef"),
        },
    }


def compute_2d_restyle_payloads(live_records: list, sweep_records: list) -> dict:
    """
    Computes compact JSON-serializable restyle dicts for all 4 2D Plotly charts
    and the live 2nd-degree aerodynamic regression equation string.
    """
    if not live_records:
        empty = {"x": [[], []], "y": [[], []]}
        return {
            "transient": empty,
            "elec": empty,
            "thrust": empty,
            "eff": empty,
            "poly_str": "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model...",
        }

    t_arr = np.round(np.fromiter((r["time_s"] for r in live_records), dtype=np.float32), 2).tolist()
    thr_l = np.round(np.fromiter((r["thrust_g"] for r in live_records), dtype=np.float32), 1).tolist()
    pwr_l = np.round(np.fromiter((r["power_W"] for r in live_records), dtype=np.float32), 1).tolist()
    cur_l = np.round(np.fromiter((r["current_A"] for r in live_records), dtype=np.float32), 2).tolist()
    vlt_l = np.round(np.fromiter((r["voltage"] for r in live_records), dtype=np.float32), 2).tolist()

    pwm_s = np.fromiter((r["pwm"] for r in sweep_records), dtype=np.float32)
    thr_s = np.fromiter((r["thrust_g"] for r in sweep_records), dtype=np.float32)
    pwr_s = np.fromiter((r["power_W"] for r in sweep_records), dtype=np.float32)
    eff_s = np.fromiter((r["efficiency_g_W"] for r in sweep_records), dtype=np.float32)

    # Fit real-time 2nd-degree aerodynamic thrust model Thrust(PWM) = a*PWM^2 + b*PWM + c once >3 distinct PWM points exist
    poly_str = "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
    x_tr_list, y_tr_list = [], []
    if len(np.unique(pwm_s)) > 3:
        try:
            c = np.polyfit(pwm_s, thr_s, 2)
            x_tr = np.linspace(float(pwm_s.min()), float(pwm_s.max()), 40)
            y_tr = np.poly1d(c)(x_tr)
            x_tr_list = np.round(x_tr, 1).tolist()
            y_tr_list = np.round(y_tr, 1).tolist()
            poly_str = f"Fitted Twin Model: Thrust(g) = ({c[0]:.4e})·PWM² + ({c[1]:.3f})·PWM + ({c[2]:.1f})"
        except Exception:
            pass

    # Fit propulsive efficiency curve (g/W vs PWM) strictly on powered samples (>1.0 W) to ignore idle noise
    x_ef_list, y_ef_list = [], []
    clean_mask = pwr_s > 1.0
    pwm_c, eff_c = pwm_s[clean_mask], eff_s[clean_mask]
    if len(np.unique(pwm_c)) > 3:
        try:
            ce = np.polyfit(pwm_c, eff_c, 2)
            x_ef = np.linspace(float(pwm_c.min()), float(pwm_c.max()), 40)
            y_ef = np.poly1d(ce)(x_ef)
            x_ef_list = np.round(x_ef, 1).tolist()
            y_ef_list = np.round(y_ef, 2).tolist()
        except Exception:
            pass

    pwm_list = pwm_s.tolist()
    return {
        "transient": {"x": [t_arr, t_arr], "y": [thr_l, pwr_l]},
        "elec": {"x": [t_arr, t_arr], "y": [cur_l, vlt_l]},
        "thrust": {"x": [pwm_list, x_tr_list], "y": [np.round(thr_s, 1).tolist(), y_tr_list]},
        "eff": {"x": [pwm_list, x_ef_list], "y": [np.round(eff_s, 2).tolist(), y_ef_list]},
        "poly_str": poly_str,
    }


def _compute_cad_vertex_temps(cad_bundle: dict, t_stator: float, t_bell: float, t_mount: float, t_amb: float):
    """Computes rounded per-vertex temperature lists for each active CAD trace."""
    motor_temps = None
    mount_temps = None
    if cad_bundle is not None:
        if cad_bundle["motor"] is not None:
            m = cad_bundle["motor"]
            arr = (
                t_bell
                + (t_stator - t_bell) * m["w_core"]
                - (t_bell - t_mount) * m["w_flange"]
                - (t_bell - t_amb) * m["w_shaft"]
            )
            motor_temps = np.round(np.clip(arr, t_amb, max(t_stator, t_amb)), 1).tolist()
        if cad_bundle["mount"] is not None:
            p = cad_bundle["mount"]
            mount_temps = np.round(t_amb + (t_mount - t_amb) * p["decay_weight"], 1).tolist()
    return motor_temps, mount_temps


def build_3d_cad_figure(cad_bundle, t_stator: float, t_bell: float, t_mount: float, t_amb: float = 25.0):
    """
    Builds the white-background 3D CAD figure dict ONCE per geometry/alignment change.
    Returns (fig_dict, trace_roles) where trace_roles tracks active trace indices for restyle.
    """
    axis_style = {
        "backgroundcolor": "white",
        "gridcolor": "#D3D3D3",
        "zerolinecolor": "#A0A0A0",
        "showbackground": True,
        "color": "#222222",
    }
    traces = []
    trace_roles = []

    if cad_bundle is not None:
        lighting = {"ambient": 0.55, "diffuse": 0.80, "roughness": 0.50, "specular": 0.25, "fresnel": 0.15}
        colorbar = {
            "title": {"text": "Temp (°C)", "font": {"color": "#111111"}},
            "len": 0.75,
            "tickfont": {"color": "#111111"},
        }
        motor_temps, mount_temps = _compute_cad_vertex_temps(cad_bundle, t_stator, t_bell, t_mount, t_amb)
        has_cb = False

        if cad_bundle["motor"] is not None:
            m = cad_bundle["motor"]
            v, f = m["verts"], m["faces"]
            traces.append({
                "type": "mesh3d",
                "x": v[:, 0].tolist(), "y": v[:, 1].tolist(), "z": v[:, 2].tolist(),
                "i": f[:, 0].tolist(), "j": f[:, 1].tolist(), "k": f[:, 2].tolist(),
                "intensity": motor_temps,
                "colorscale": TURBO_COLORSCALE, "cauto": False, "cmin": float(t_amb), "cmax": 120.0,
                "showscale": True, "colorbar": colorbar,
                "lighting": lighting, "flatshading": False,
                "name": "A2212 BLDC Motor",
                "hovertemplate": "Motor CAD: %{intensity:.1f} °C<extra></extra>",
            })
            trace_roles.append("motor")
            has_cb = True

        if cad_bundle["mount"] is not None:
            p = cad_bundle["mount"]
            v, f = p["verts"], p["faces"]
            trace_m = {
                "type": "mesh3d",
                "x": v[:, 0].tolist(), "y": v[:, 1].tolist(), "z": v[:, 2].tolist(),
                "i": f[:, 0].tolist(), "j": f[:, 1].tolist(), "k": f[:, 2].tolist(),
                "intensity": mount_temps,
                "colorscale": TURBO_COLORSCALE, "cauto": False, "cmin": float(t_amb), "cmax": 120.0,
                "showscale": not has_cb,
                "lighting": lighting, "flatshading": False,
                "name": "PLA Motor Mount",
                "hovertemplate": "PLA Mount CAD: %{intensity:.1f} °C<extra></extra>",
            }
            if not has_cb:
                trace_m["colorbar"] = colorbar
            traces.append(trace_m)
            trace_roles.append("mount")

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
            "x": X_bell.tolist(), "y": Y_bell.tolist(), "z": Z_bell.tolist(),
            "surfacecolor": temp_bell.tolist(),
            "colorscale": TURBO_COLORSCALE, "cauto": False, "cmin": float(t_amb), "cmax": 120.0,
            "colorbar": {
                "title": {"text": "Temp (°C)", "font": {"color": "#111111"}},
                "len": 0.75,
                "tickfont": {"color": "#111111"},
            },
            "hovertemplate": "Fallback Bell: %{surfacecolor:.1f} °C<extra></extra>",
        })
        trace_roles.append("fallback")
        title_txt = f"Fallback Preview (Upload STLs in CAD Tab) | Stator: {t_stator:.1f}°C"
        height_px = 640

    fig = {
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
    return fig, trace_roles


def compute_3d_restyle_payload(cad_bundle, trace_roles: list, t_stator: float, t_bell: float, t_mount: float, t_amb: float):
    """
    Returns (restyle_dict, trace_indices, title_text) containing ONLY vertex temperatures
    (zero STL triangle geometry resent over the WebSocket during live updates).
    """
    # Delta-only WebSocket payload: updates vertex temperature scalars (intensity) in-place
    # and locks cauto=False, cmax=120.0 so the Turbo colorbar scale never auto-rescales mid-flight
    if cad_bundle is not None and trace_roles != ["fallback"]:
        motor_temps, mount_temps = _compute_cad_vertex_temps(cad_bundle, t_stator, t_bell, t_mount, t_amb)
        intensities = []
        cmins = []
        indices = []
        for idx, role in enumerate(trace_roles):
            if role == "motor" and motor_temps is not None:
                intensities.append(motor_temps)
                cmins.append(float(t_amb))
                indices.append(idx)
            elif role == "mount" and mount_temps is not None:
                intensities.append(mount_temps)
                cmins.append(float(t_amb))
                indices.append(idx)
        title_txt = f"Stator: {t_stator:.1f}°C | Bell: {t_bell:.1f}°C | PLA Mount: {t_mount:.1f}°C"
        return {
            "intensity": intensities,
            "cauto": [False] * len(indices),
            "cmin": cmins,
            "cmax": [120.0] * len(indices),
        }, indices, title_txt

    # Fallback cylinder surface update
    theta = np.linspace(0, 2 * np.pi, 28)
    z_bell = np.linspace(6.0, 26.0, 14)
    _, Z_bell = np.meshgrid(theta, z_bell)
    temp_bell = np.round(t_bell + (t_stator - t_bell) * 0.25 * np.exp(-((Z_bell - 16.0) / 10.0) ** 2), 1)
    title_txt = f"Fallback Preview (Upload STLs in CAD Tab) | Stator: {t_stator:.1f}°C"
    return {"surfacecolor": [temp_bell.tolist()], "cauto": [False], "cmin": [float(t_amb)], "cmax": [120.0]}, [0], title_txt


def _render_fig_to_data_uri(fig) -> str:
    """Renders a Matplotlib figure to a base64 PNG data URI and closes it immediately."""
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=160, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    encoded = base64.b64encode(buf.getvalue()).decode("ascii")
    return f"data:image/png;base64,{encoded}"


def render_seaborn_heatmap_uri(df: pd.DataFrame) -> str:
    """Computes a 6x6 Pearson correlation matrix across electrical & aerodynamic telemetry and encodes as PNG."""
    fig, ax = plt.subplots(figsize=(5.5, 4.0))
    cols = ["pwm", "thrust_g", "voltage", "current_A", "power_W", "efficiency_g_W"]
    corr = df[cols].corr().fillna(0)
    sns.heatmap(
        corr, annot=True, fmt=".2f", cmap="mako", vmin=-1, vmax=1,
        ax=ax, cbar_kws={"shrink": 0.8}, linewidths=0.5, linecolor="#222222",
    )
    ax.set_title("Multi-Variate Parameter Correlation Matrix", color="white", fontsize=10, pad=10)
    fig.tight_layout()
    return _render_fig_to_data_uri(fig)


def render_seaborn_regplot_uri(df: pd.DataFrame) -> str:
    """Renders an order-2 polynomial thrust regression with a 95% bootstrap confidence band (n_boot=100 for speed)."""
    fig, ax = plt.subplots(figsize=(5.5, 4.0))
    has_variance = len(df["pwm"].unique()) > 3
    sns.regplot(
        data=df, x="pwm", y="thrust_g",
        order=2 if has_variance else 1,
        fit_reg=has_variance,
        n_boot=100,
        ax=ax,
        scatter_kws={"color": "#00F0FF", "alpha": 0.6, "s": 25},
        line_kws={"color": "#FF0055", "linewidth": 2},
    )
    ax.set_title("Order-2 Polynomial Fit & 95% Confidence Band", color="white", fontsize=10, pad=10)
    ax.set_xlabel("PWM Command (us)")
    ax.set_ylabel("Thrust (g)")
    fig.tight_layout()
    return _render_fig_to_data_uri(fig)


# ==========================================
# 5. VERSION-SAFE NICEGUI HELPERS (2.x & 3.x COMPATIBLE)
# ==========================================
def _plotly_call(plot_el, method: str, *args):
    """
    Calls Plotly.js methods (restyle / relayout) directly in the browser without remounting DOM.
    Uses NiceGUI 3.13+ run_plot_method() when available, falling back to getHtmlElement() JS.
    """
    if hasattr(plot_el, "run_plot_method"):
        plot_el.run_plot_method(method, *args)
    else:
        js_args = ", ".join(json.dumps(a) for a in args)
        ui.run_javascript(
            f"(() => {{ const el = getHtmlElement({plot_el.id}); "
            f"if (el && window.Plotly) {{ Plotly.{method}(el, {js_args}); }} }})();"
        )


def _plotly_replace_figure(plot_el, new_fig: dict):
    """Replaces full Plotly geometry (used ONLY when uploading/re-aligning CAD STLs)."""
    if hasattr(plot_el, "update_figure"):
        plot_el.update_figure(new_fig)
    else:
        plot_el.figure.clear()
        plot_el.figure.update(new_fig)
        plot_el.update()


async def _read_upload_event(e):
    """Handles both NiceGUI 3.x (e.file.read) and NiceGUI 2.x (e.content.read) uploads."""
    if hasattr(e, "file"):
        return e.file.name, await e.file.read()
    return e.name, e.content.read()


def _download_csv_bytes(data: bytes, filename: str):
    """Triggers a browser CSV download on both NiceGUI 2.14+ and 3.x."""
    if hasattr(ui.download, "content"):
        ui.download.content(data, filename, media_type="text/csv")
    else:
        ui.download(data, filename)


# ==========================================
# 6. MAIN NICEGUI DASHBOARD PAGE
# ==========================================
@ui.page("/")
def main_page():
    """Builds the complete single-page NiceGUI dashboard ONCE per session (no full-script reruns)."""
    ui.dark_mode().enable()
    ui.add_head_html("""
        <style>
        body { background-color: #0E1117; color: #FFFFFF; }
        .kpi-card {
            background-color: #1A1D24;
            border: 1px solid #303642;
            border-radius: 8px;
            padding: 10px 14px;
        }
        .section-title-gold { color: #F2C94C; font-weight: 700; font-size: 1.05rem; }
        .section-title-heat { color: #FF5733; font-weight: 700; font-size: 1.05rem; }
        </style>
    """)

    # Per-page CAD state (auto-loads local STLs if found)
    init_m_bytes, init_m_ext, init_p_bytes, init_p_ext = _autodetect_local_stls()
    cad_state = {
        "motor_bytes": init_m_bytes,
        "motor_ext": init_m_ext,
        "mount_bytes": init_p_bytes,
        "mount_ext": init_p_ext,
        "scale_to_mm": 1.0,
        "optimize": True,
        "motor_rot": [90.0, 0.0, 0.0],
        "motor_off": [0.0, 0.0, 0.0],
        "mount_rot": [0.0, 0.0, 0.0],
        "mount_off": [0.0, 0.0, 0.0],
        "cad_data": None,
        "trace_roles": ["fallback"],
    }

    if cad_state["motor_bytes"] is not None or cad_state["mount_bytes"] is not None:
        try:
            cad_state["cad_data"] = precompute_cad_thermal_fields(
                cad_state["motor_bytes"], cad_state["motor_ext"],
                cad_state["mount_bytes"], cad_state["mount_ext"],
                scale_to_mm=cad_state["scale_to_mm"],
                motor_rot=tuple(cad_state["motor_rot"]),
                motor_offset=tuple(cad_state["motor_off"]),
                mount_rot=tuple(cad_state["mount_rot"]),
                mount_offset=tuple(cad_state["mount_off"]),
                max_faces=DEFAULT_MAX_FACES_PER_PART,
            )
        except Exception:
            cad_state["cad_data"] = None

    ui_state = {
        "has_cleared_empty_annotations": False,
        "cad_refresh_s": 2.0,
        "last_3d_update_t": 0.0,
    }

    # --- Helper: KPI Card Builder ---
    def make_kpi_card(title: str, initial_val: str, sub_text: str = ""):
        with ui.card().classes("kpi-card flex-1 min-w-[120px] shadow-md"):
            ui.label(title).classes("text-xs text-gray-400 uppercase tracking-wide")
            val_lbl = ui.label(initial_val).classes("text-2xl font-bold text-white leading-tight mt-1")
            sub_lbl = ui.label(sub_text).classes("text-xs text-gray-400 mt-0.5")
            if not sub_text:
                sub_lbl.set_visibility(False)
        return val_lbl, sub_lbl

    # ==========================================
    # A. PINNED TOP SAFETY HEADER
    # ==========================================
    with ui.header(elevated=True).classes("bg-[#11141B] border-b border-gray-800 px-4 py-2 items-center justify-between gap-3"):
        with ui.row().classes("items-center gap-3"):
            ui.label("🚁 DEP Digital Twin").classes("text-lg font-bold text-white")
            lbl_header_status = ui.badge("🔴 ESP32 Disconnected | ⏸️ Paused | PWM: 1000 µs", color="grey-9").classes("text-xs px-3 py-1")

        with ui.row().classes("items-center gap-2"):
            btn_estop = ui.button("🚨 EMERGENCY STOP", color="negative").classes("font-bold px-4")
            btn_start = ui.button("▶️ Start Link", color="positive")
            btn_stop = ui.button("⏹️ Stop Link", color="warning")

    # ==========================================
    # B. 8 HORIZONTAL SETTINGS & ANSYS TABS
    # ==========================================
    with ui.column().classes("w-full px-3 pt-2 pb-4 gap-2"):
        with ui.tabs().classes("w-full bg-[#161A22] rounded-t-lg border border-gray-800") as tabs:
            t_flight = ui.tab("✈️ Flight & Mission")
            t_esp32 = ui.tab("⚙️ ESP32 Serial")
            t_mqtt = ui.tab("🌐 MQTT Broker")
            t_ansys = ui.tab("🔮 Ansys ROM Feedback")
            t_cal = ui.tab("⚖️ Load Cell Calibration")
            t_cad = ui.tab("🧩 CAD Assembly (.STL)")
            t_thermal = ui.tab("🔥 Thermal & Stats")
            t_data = ui.tab("💾 Data & Export")

        with ui.tab_panels(tabs, value=t_flight).classes("w-full bg-[#161A22] rounded-b-lg border-x border-b border-gray-800 p-3"):
            # --- TAB 1: Flight & Mission ---
            with ui.tab_panel(t_flight).classes("p-1"):
                with ui.row().classes("w-full items-center gap-6 flex-wrap"):
                    with ui.column().classes("flex-1 min-w-[280px] gap-1"):
                        with ui.row().classes("w-full justify-between items-center"):
                            ui.label("Throttle Override (PWM µs)").classes("text-sm text-gray-300 font-medium")
                            lbl_pwm_readout = ui.label(f"{engine.target_pwm} µs").classes("text-sm font-mono font-bold text-cyan-400")
                        slider_pwm = ui.slider(min=1000, max=2000, step=10, value=engine.target_pwm).classes("w-full")

                    with ui.row().classes("items-center gap-3"):
                        btn_mission = ui.button("🤖 Run Hover Cycle Test", color="primary")
                        lbl_mission_badge = ui.badge("Idle", color="grey-8").classes("px-3 py-1")

            # --- TAB 2: ESP32 Serial ---
            with ui.tab_panel(t_esp32).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_com = ui.input("COM Port", value=engine.serial_port).classes("w-40")
                    sel_baud = ui.select([115200, 9600, 57600], value=engine.baud_rate, label="Baud Rate").classes("w-40")
                    btn_connect_esp = ui.button("🔌 Connect to ESP32", color="primary")
                    lbl_esp_msg = ui.label("").classes("text-sm text-gray-300")

            # --- TAB 3: MQTT Broker ---
            with ui.tab_panel(t_mqtt).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_mqtt_ip = ui.input("Broker IP Address", value=engine.mqtt_ip).classes("w-48")
                    inp_mqtt_port = ui.number("Broker Port", value=engine.mqtt_port, step=1, format="%.0f").classes("w-32")
                    btn_verify_mqtt = ui.button("🔌 Verify MQTT Broker", color="primary")
                    lbl_mqtt_msg = ui.label("").classes("text-sm text-gray-300")

            # --- TAB 4: Ansys ROM Feedback ---
            with ui.tab_panel(t_ansys).classes("p-1"):
                ui.label("🔮 Ansys Twin Builder Feedback (ROM Predictions via MQTT)").classes("section-title-gold mb-2")
                with ui.row().classes("w-full gap-3 flex-wrap"):
                    lbl_rom_status, _ = make_kpi_card("Co-Sim Status", "Waiting...")
                    lbl_rom_temp, _ = make_kpi_card("ROM Motor Temp", "0.0 °C")
                    lbl_rom_thrust, lbl_rom_err = make_kpi_card("ROM Predicted Thrust", "0.0 g", "No ROM data yet")

            # --- TAB 5: Load Cell Calibration ---
            with ui.tab_panel(t_cal).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_cal = ui.number("HX711 Calibration Factor", value=engine.cal_factor, step=1.0, format="%.2f").classes("w-56")
                    btn_tare = ui.button("⚖️ Zero / Tare Scale", color="secondary")
                    ui.label("Safety Lock: Motor must be OFF (1000 µs) to tare.").classes("text-xs text-gray-400")

            # --- TAB 6: CAD Assembly (.STL) & 6-DOF Alignment ---
            with ui.tab_panel(t_cad).classes("p-1"):
                with ui.row().classes("w-full items-center gap-4 flex-wrap"):
                    sel_cad_units = ui.select(
                        {"mm": "Millimeters (mm)", "m": "Meters (m)", "cm": "Centimeters (cm)"},
                        value="mm", label="CAD Export Units",
                    ).classes("w-44")
                    chk_opt_mesh = ui.checkbox("Auto-Optimize Mesh (≤3.5k tris/part)", value=True)
                    lbl_cad_status = ui.label("").classes("text-sm text-emerald-400 font-medium")

                with ui.row().classes("w-full gap-4 mt-2 flex-wrap"):
                    up_motor = ui.upload(
                        label="Upload Motor CAD (motor.stl / .obj)",
                        auto_upload=True, max_files=1,
                    ).props('accept=".stl,.obj" flat bordered').classes("flex-1 min-w-[240px]")
                    up_mount = ui.upload(
                        label="Upload PLA Mount CAD (pla_mount.stl / .obj)",
                        auto_upload=True, max_files=1,
                    ).props('accept=".stl,.obj" flat bordered').classes("flex-1 min-w-[240px]")

                ui.label("🧭 Motor CAD Orientation & Offset (motor.stl)").classes("text-xs text-gray-400 mt-3")
                with ui.row().classes("w-full gap-2 flex-wrap"):
                    m_rx = ui.number("Rot X (°)", value=90.0, step=15.0).classes("w-28")
                    m_ry = ui.number("Rot Y (°)", value=0.0, step=15.0).classes("w-28")
                    m_rz = ui.number("Rot Z (°)", value=0.0, step=15.0).classes("w-28")
                    m_ox = ui.number("Off X (mm)", value=0.0, step=1.0).classes("w-28")
                    m_oy = ui.number("Off Y (mm)", value=0.0, step=1.0).classes("w-28")
                    m_oz = ui.number("Off Z (mm)", value=0.0, step=1.0).classes("w-28")

                ui.label("🧱 PLA Motor Mount Orientation & Offset (pla_mount.stl)").classes("text-xs text-gray-400 mt-2")
                with ui.row().classes("w-full gap-2 flex-wrap"):
                    p_rx = ui.number("Rot X (°)", value=0.0, step=15.0).classes("w-28")
                    p_ry = ui.number("Rot Y (°)", value=0.0, step=15.0).classes("w-28")
                    p_rz = ui.number("Rot Z (°)", value=0.0, step=15.0).classes("w-28")
                    p_ox = ui.number("Off X (mm)", value=0.0, step=1.0).classes("w-28")
                    p_oy = ui.number("Off Y (mm)", value=0.0, step=1.0).classes("w-28")
                    p_oz = ui.number("Off Z (mm)", value=0.0, step=1.0).classes("w-28")

            # --- TAB 7: Thermal & Performance Controls ---
            with ui.tab_panel(t_thermal).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_amb = ui.number("Ambient Temp (°C)", value=engine.thermal_model.t_amb, min=10.0, max=45.0, step=0.5).classes("w-40")
                    sel_2d_fps = ui.select(
                        {0.2: "5 FPS (0.2s — Smooth)", 0.25: "4 FPS (0.25s)", 0.5: "2 FPS (0.5s)", 1.0: "1 FPS (1.0s)"},
                        value=0.25, label="2D Restyle Rate",
                    ).classes("w-52")
                    sel_3d_fps = ui.select(
                        {1.0: "Every 1.0s (Live Restyle)", 2.0: "Every 2.0s (Balanced)", 3.0: "Every 3.0s", 0.0: "Pause Only"},
                        value=2.0, label="3D Thermal Restyle Rate",
                    ).classes("w-56")
                    btn_reset_thermal = ui.button("❄️ Reset Thermal", color="info")

            # --- TAB 8: Data & Export ---
            with ui.tab_panel(t_data).classes("p-1"):
                with ui.row().classes("w-full items-center gap-4 flex-wrap"):
                    btn_clear_data = ui.button("🗑️ Clear Recorded Data", color="negative")
                    btn_export_csv = ui.button("📥 Export Full Run CSV", color="positive")
                    lbl_buf_stats = ui.label(f"Live Window: 0 / {LIVE_TIME_WINDOW_SAMPLES} | Full CSV Log: 0 samples (0.0 s)").classes("text-sm text-cyan-300")

        # ==========================================
        # C. SAFETY ALERT & DIAGNOSTICS STRIP
        # ==========================================
        alert_banner = ui.row().classes("w-full rounded-lg px-4 py-2 items-center font-semibold text-sm")
        alert_banner.set_visibility(False)
        with alert_banner:
            lbl_alert_text = ui.label("")

        lbl_runtime_notice = ui.label("").classes("text-xs text-amber-400")
        lbl_runtime_notice.set_visibility(False)

        # ==========================================
        # D. DRAGGABLE SPLIT-SCREEN WORKSPACE (LEFT 2D/STATS | RIGHT 3D CAD)
        # ==========================================
        with ui.splitter(value=58).classes("w-full min-h-[760px]") as main_splitter:
            # --- LEFT PANE: KPIs, eVTOL Banner, 2x2 Plotly Charts, Seaborn Stats ---
            with main_splitter.before:
                with ui.column().classes("w-full pr-3 gap-3"):
                    # Physical Hardware KPIs
                    ui.label("🌐 Physical Hardware Telemetry").classes("section-title-gold")
                    with ui.row().classes("w-full gap-2 flex-wrap"):
                        lbl_thrust, _ = make_kpi_card("Thrust", "0.0 g")
                        lbl_power, _ = make_kpi_card("Power", "0.0 W")
                        lbl_voltage, _ = make_kpi_card("Voltage", "0.00 V")
                        lbl_current, _ = make_kpi_card("Current", "0.00 A")
                        lbl_eff, _ = make_kpi_card("Efficiency", "0.00 g/W")

                    # Python LPTN Thermal Twin KPIs
                    ui.label("🔥 Python LPTN Thermal Twin & PLA Safety Monitor").classes("section-title-heat")
                    with ui.row().classes("w-full gap-2 flex-wrap"):
                        lbl_t_stator, _ = make_kpi_card("Stator Winding", f"{engine.thermal_model.t_stator:.1f} °C")
                        lbl_t_bell, _ = make_kpi_card("Rotor Bell", f"{engine.thermal_model.t_bell:.1f} °C")
                        lbl_t_mount, lbl_t_margin = make_kpi_card(
                            "PLA Mount Face",
                            f"{engine.thermal_model.t_mount:.1f} °C",
                            f"+{PLA_CRITICAL_TEMP_C - engine.thermal_model.t_mount:.1f} °C to 55°C limit",
                        )

                    # 8-Rotor eVTOL Extrapolation Banner
                    with ui.card().classes("w-full bg-[#132238] border border-cyan-900 py-2 px-3"):
                        lbl_evtol = ui.label(
                            "🛸 8-Rotor eVTOL Extrapolation: Projected Lift: 0.00 kg | Power: 0.00 kW | "
                            "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
                        ).classes("text-xs text-cyan-200 font-mono")

                    # 2x2 Dark-Mode Plotly Telemetry Grid (Mounted ONCE, updated via restyle)
                    init_2d = build_initial_2d_figures()
                    with ui.element("div").classes("w-full grid grid-cols-1 xl:grid-cols-2 gap-3"):
                        plot_transient = ui.plotly(init_2d["transient"]).classes("w-full h-[300px]")
                        plot_elec = ui.plotly(init_2d["elec"]).classes("w-full h-[300px]")
                        plot_thrust = ui.plotly(init_2d["thrust"]).classes("w-full h-[300px]")
                        plot_eff = ui.plotly(init_2d["eff"]).classes("w-full h-[300px]")

                    # Seaborn Statistical Telemetry Analysis (On-demand & Auto-on-Pause)
                    ui.separator().classes("my-1")
                    with ui.row().classes("w-full items-center justify-between"):
                        ui.label("📊 Seaborn Statistical Telemetry Analysis").classes("text-base font-bold text-white")
                        btn_compute_sns = ui.button("🔄 Compute Seaborn Stats", color="secondary").props("dense")

                    lbl_sns_hint = ui.label(
                        "Click '🔄 Compute Seaborn Stats' or '⏹️ Stop Link' after recording >2 samples to render correlation heatmap & 95% CI fit."
                    ).classes("text-xs text-gray-400")

                    with ui.element("div").classes("w-full grid grid-cols-1 xl:grid-cols-2 gap-3") as sns_grid:
                        img_sns_heat = ui.image("").classes("w-full rounded-lg border border-gray-800")
                        img_sns_reg = ui.image("").classes("w-full rounded-lg border border-gray-800")
                    sns_grid.set_visibility(False)

            # --- RIGHT PANE: White-Background 3D CAD Thermal Viewer ---
            with main_splitter.after:
                with ui.column().classes("w-full pl-3 gap-2"):
                    with ui.row().classes("w-full items-center justify-between"):
                        ui.label("🔥 Live 3D Thermal Simulation (CAD)").classes("text-base font-bold text-white")
                        btn_refresh_3d = ui.button("🔄 Refresh 3D", color="primary").props("dense outline")

                    t_s0, t_b0, t_m0, t_a0 = engine.get_thermal_snapshot()
                    fig_3d_init, init_roles = build_3d_cad_figure(cad_state["cad_data"], t_s0, t_b0, t_m0, t_a0)
                    cad_state["trace_roles"] = init_roles
                    with ui.card().classes("w-full bg-white p-1 rounded-lg shadow-lg"):
                        plot_3d = ui.plotly(fig_3d_init).classes("w-full h-[680px]")

    # Trigger browser Plotly resize when user drags the splitter handle
    main_splitter.on_value_change(lambda _: ui.run_javascript("window.dispatchEvent(new Event('resize'));"))

    # ==========================================
    # E. EVENT HANDLERS & CAD REBUILD LOGIC
    # ==========================================
    def _update_cad_status_label():
        cd = cad_state["cad_data"]
        if cd is not None:
            if cd["raw_tris"] != cd["opt_tris"]:
                lbl_cad_status.set_text(f"✅ CAD Optimized: {cd['opt_tris']:,} tris (from {cd['raw_tris']:,})")
            else:
                lbl_cad_status.set_text(f"✅ CAD Loaded: {cd['opt_tris']:,} tris")
        else:
            lbl_cad_status.set_text("Using fallback cylinder preview (upload motor.stl & pla_mount.stl).")

    _update_cad_status_label()

    def rebuild_cad_mesh():
        """Rebuilds the 3D CAD geometry ONCE when files, units, decimation, or 6-DOF offsets change."""
        scale_map = {"mm": 1.0, "m": 1000.0, "cm": 10.0}
        cad_state["scale_to_mm"] = scale_map.get(sel_cad_units.value, 1.0)
        cad_state["optimize"] = bool(chk_opt_mesh.value)
        cad_state["motor_rot"] = [float(m_rx.value or 0), float(m_ry.value or 0), float(m_rz.value or 0)]
        cad_state["motor_off"] = [float(m_ox.value or 0), float(m_oy.value or 0), float(m_oz.value or 0)]
        cad_state["mount_rot"] = [float(p_rx.value or 0), float(p_ry.value or 0), float(p_rz.value or 0)]
        cad_state["mount_off"] = [float(p_ox.value or 0), float(p_oy.value or 0), float(p_oz.value or 0)]

        if cad_state["motor_bytes"] is None and cad_state["mount_bytes"] is None:
            cad_state["cad_data"] = None
        else:
            try:
                cad_state["cad_data"] = precompute_cad_thermal_fields(
                    cad_state["motor_bytes"], cad_state["motor_ext"],
                    cad_state["mount_bytes"], cad_state["mount_ext"],
                    scale_to_mm=cad_state["scale_to_mm"],
                    motor_rot=tuple(cad_state["motor_rot"]),
                    motor_offset=tuple(cad_state["motor_off"]),
                    mount_rot=tuple(cad_state["mount_rot"]),
                    mount_offset=tuple(cad_state["mount_off"]),
                    max_faces=DEFAULT_MAX_FACES_PER_PART if cad_state["optimize"] else 0,
                )
            except Exception as exc:
                ui.notify(f"CAD Load Error: {exc}", type="negative")
                cad_state["cad_data"] = None

        t_s, t_b, t_m, t_a = engine.get_thermal_snapshot()
        new_fig, new_roles = build_3d_cad_figure(cad_state["cad_data"], t_s, t_b, t_m, t_a)
        cad_state["trace_roles"] = new_roles
        _plotly_replace_figure(plot_3d, new_fig)
        _update_cad_status_label()

    async def on_upload_motor(e):
        name, data = await _read_upload_event(e)
        cad_state["motor_bytes"] = data
        cad_state["motor_ext"] = name.rsplit(".", 1)[-1].lower() if "." in name else "stl"
        rebuild_cad_mesh()
        ui.notify(f"Loaded motor CAD: {name}", type="positive")

    async def on_upload_mount(e):
        name, data = await _read_upload_event(e)
        cad_state["mount_bytes"] = data
        cad_state["mount_ext"] = name.rsplit(".", 1)[-1].lower() if "." in name else "stl"
        rebuild_cad_mesh()
        ui.notify(f"Loaded PLA mount CAD: {name}", type="positive")

    up_motor.on_upload(on_upload_motor)
    up_mount.on_upload(on_upload_mount)
    sel_cad_units.on_value_change(lambda _: rebuild_cad_mesh())
    chk_opt_mesh.on_value_change(lambda _: rebuild_cad_mesh())
    for ctrl in (m_rx, m_ry, m_rz, m_ox, m_oy, m_oz, p_rx, p_ry, p_rz, p_ox, p_oy, p_oz):
        ctrl.on_value_change(lambda _: rebuild_cad_mesh())

    def push_3d_thermal_restyle():
        """Pushes ONLY vertex temperature colors + title to the 3D CAD viewer (zero geometry resend)."""
        t_s, t_b, t_m, t_a = engine.get_thermal_snapshot()
        restyle_dict, indices, title_txt = compute_3d_restyle_payload(
            cad_state["cad_data"], cad_state["trace_roles"], t_s, t_b, t_m, t_a
        )
        _plotly_call(plot_3d, "restyle", restyle_dict, indices)
        _plotly_call(plot_3d, "relayout", {"title.text": title_txt})

    btn_refresh_3d.on_click(push_3d_thermal_restyle)

    def update_seaborn_plots(use_full: bool = True):
        records = engine.get_full_log_copy() if use_full else engine.get_snapshot(max_sweep_points=300)["sweep"]
        if len(records) > 2:
            df_sns = pd.DataFrame(records)
            img_sns_heat.set_source(render_seaborn_heatmap_uri(df_sns))
            img_sns_reg.set_source(render_seaborn_regplot_uri(df_sns))
            sns_grid.set_visibility(True)
            lbl_sns_hint.set_text(f"Rendered from {len(df_sns):,} telemetry samples.")
        else:
            sns_grid.set_visibility(False)
            lbl_sns_hint.set_text("Need >2 recorded samples to compute Seaborn correlation matrix & regression fit.")

    btn_compute_sns.on_click(lambda: update_seaborn_plots(use_full=not engine.is_running))

    # --- Control Callbacks ---
    def on_pwm_slider_change(e):
        pwm_val = int(e.value)
        lbl_pwm_readout.set_text(f"{pwm_val} µs")
        engine.set_target_pwm(pwm_val)

    slider_pwm.on_value_change(on_pwm_slider_change)
    inp_cal.on_value_change(lambda e: engine.set_cal_factor(float(e.value or 1.0)))
    inp_amb.on_value_change(lambda e: engine.set_ambient_temp(float(e.value or 25.0)))

    def on_connect_esp():
        try:
            engine.probe_serial(str(inp_com.value).strip(), int(sel_baud.value))
            lbl_esp_msg.set_text(f"✅ Connected to {inp_com.value}")
            ui.notify(f"ESP32 verified on {inp_com.value}", type="positive")
            refresh_live_tick(force=True)
        except Exception as exc:
            engine.is_connected = False
            lbl_esp_msg.set_text(f"❌ Connection Failed: {exc}")
            ui.notify(f"Connection Failed: {exc}", type="negative")

    btn_connect_esp.on_click(on_connect_esp)

    def on_verify_mqtt():
        try:
            test_mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "Test_Connection")
            test_mqtt.connect(str(inp_mqtt_ip.value).strip(), int(inp_mqtt_port.value), keepalive=2)
            test_mqtt.disconnect()
            lbl_mqtt_msg.set_text(f"✅ Broker active at {inp_mqtt_ip.value}:{int(inp_mqtt_port.value)}")
            ui.notify("MQTT Broker Verified!", type="positive")
        except Exception:
            lbl_mqtt_msg.set_text("❌ Connection Refused: Ensure Mosquitto is running.")
            ui.notify("MQTT Broker offline (local Python twin still works).", type="warning")

    btn_verify_mqtt.on_click(on_verify_mqtt)

    def on_start_link():
        if not engine.is_connected:
            ui.notify("Connect ESP32 first in the ⚙️ ESP32 Serial tab!", type="warning")
            return
        engine.start(
            str(inp_com.value).strip(),
            int(sel_baud.value),
            str(inp_mqtt_ip.value).strip(),
            int(inp_mqtt_port.value),
        )
        ui.notify("50 Hz Telemetry Link Started", type="positive")
        refresh_live_tick(force=True)

    btn_start.on_click(on_start_link)

    def on_stop_link():
        engine.stop()
        slider_pwm.enable()
        lbl_mission_badge.set_text("Idle")
        ui.notify("Telemetry Link Stopped", type="info")
        refresh_live_tick(force=True)
        push_3d_thermal_restyle()
        update_seaborn_plots(use_full=True)

    btn_stop.on_click(on_stop_link)

    def on_estop():
        slider_pwm.set_value(1000)
        lbl_pwm_readout.set_text("1000 µs")
        slider_pwm.enable()
        err = engine.emergency_stop()
        if err:
            ui.notify(f"E-Stop Comms Failure: {err}", type="negative")
        else:
            ui.notify("🚨 E-STOP TRIGGERED! Motor Disarmed (1000 µs).", type="negative", timeout=5000)
        refresh_live_tick(force=True)
        push_3d_thermal_restyle()

    btn_estop.on_click(on_estop)

    def on_start_mission():
        if not engine.is_running:
            ui.notify("Click ▶️ Start Link first!", type="warning")
            return
        engine.start_mission()
        slider_pwm.disable()
        lbl_mission_badge.set_text("🟢 Hover Cycle Active")
        ui.notify("Automated 22s Hover Cycle Started — Hands off controls!", type="positive")

    btn_mission.on_click(on_start_mission)

    def on_tare():
        if int(slider_pwm.value) > 1000 or engine.mission_active:
            ui.notify("❌ Motor must be OFF (1000 µs) to tare the scale!", type="negative")
            return
        engine.request_tare()
        ui.notify("Taring Scale... (Command queued to ESP32)", type="warning")

    btn_tare.on_click(on_tare)

    def on_reset_thermal():
        engine.reset_thermal(float(inp_amb.value or 25.0))
        push_3d_thermal_restyle()
        refresh_live_tick(force=True)
        ui.notify(f"Thermal nodes reset to {float(inp_amb.value or 25.0):.1f} °C", type="info")

    btn_reset_thermal.on_click(on_reset_thermal)

    def on_clear_data():
        engine.clear_data(float(inp_amb.value or 25.0))
        ui_state["has_cleared_empty_annotations"] = False
        empty_payloads = compute_2d_restyle_payloads([], [])
        for plot_el, key in ((plot_transient, "transient"), (plot_elec, "elec"), (plot_thrust, "thrust"), (plot_eff, "eff")):
            _plotly_call(plot_el, "restyle", empty_payloads[key], [0, 1])
            _plotly_call(plot_el, "relayout", {"annotations": [{
                "text": "Waiting for telemetry — click Start Link",
                "xref": "paper", "yref": "paper", "x": 0.5, "y": 0.5,
                "showarrow": False, "font": {"color": "#888888", "size": 13},
            }]})
        sns_grid.set_visibility(False)
        lbl_sns_hint.set_text("Recorded telemetry buffer cleared.")
        push_3d_thermal_restyle()
        refresh_live_tick(force=True)
        ui.notify("Cleared live buffer and full run log.", type="info")

    btn_clear_data.on_click(on_clear_data)

    def on_export_csv():
        full_copy = engine.get_full_log_copy()
        if not full_copy:
            ui.notify("No telemetry recorded yet to export.", type="warning")
            return
        csv_bytes = pd.DataFrame(full_copy).to_csv(index=False).encode("utf-8")
        fname = f"dep_full_telemetry_{int(time.time())}.csv"
        _download_csv_bytes(csv_bytes, fname)
        ui.notify(f"Exported {len(full_copy):,} rows to {fname}", type="positive")

    btn_export_csv.on_click(on_export_csv)

    # ==========================================
    # F. SINGLE COORDINATED LIVE TIMER (ZERO-FLICKER RESTYLE)
    # ==========================================
    def refresh_live_tick(force: bool = False):
        if not engine.is_running and not force:
            return

        max_pts = LIVE_SWEEP_MAX_POINTS if engine.is_running else 1200
        snap = engine.get_snapshot(max_sweep_points=max_pts)
        t_stator, t_bell, t_mount = snap["t_stator"], snap["t_bell"], snap["t_mount"]
        margin = PLA_CRITICAL_TEMP_C - t_mount

        # 1. Header Status Pill & Mission Lock Sync
        esp_badge = "🟢 ESP32 Ready" if snap["is_connected"] else "🔴 ESP32 Disconnected"
        link_badge = f"🟢 {snap['rx_hz']:.0f} Hz" if snap["is_running"] else "⏸️ Paused"
        lbl_header_status.set_text(
            f"{esp_badge} | {link_badge} | PWM: {snap['active_pwm']} µs | Logged: {snap['full_count']:,}"
        )

        if snap["mission_active"]:
            slider_pwm.disable()
            lbl_mission_badge.set_text("🟢 Hover Cycle Active")
        else:
            slider_pwm.enable()
            lbl_mission_badge.set_text("Idle")

        # Runtime notices / serial errors
        notice_parts = []
        if snap["last_error"]:
            notice_parts.append(f"❌ {snap['last_error']}")
        if snap["notice"]:
            notice_parts.append(snap["notice"])
        if notice_parts:
            lbl_runtime_notice.set_text("  |  ".join(notice_parts))
            lbl_runtime_notice.set_visibility(True)
        else:
            lbl_runtime_notice.set_visibility(False)

        # 2. Two-Stage PLA Thermal Safety Banner (48°C Caution / 55°C Critical)
        if t_mount >= PLA_CRITICAL_TEMP_C:
            alert_banner.classes(remove="bg-amber-900/90 border-amber-500 text-amber-100",
                                 add="bg-red-900/95 border border-red-500 text-white")
            lbl_alert_text.set_text(
                f"🚨 PLA MOUNT THERMAL ALERT ({t_mount:.1f} °C ≥ {PLA_CRITICAL_TEMP_C:.0f} °C): "
                "PLA mount approaching glass transition (60 °C)! Reduce throttle immediately or press EMERGENCY STOP."
            )
            alert_banner.set_visibility(True)
        elif t_mount >= PLA_CAUTION_TEMP_C:
            alert_banner.classes(remove="bg-red-900/95 border-red-500 text-white",
                                 add="bg-amber-900/90 border border-amber-500 text-amber-100")
            lbl_alert_text.set_text(
                f"⚠️ PLA Mount Warming Up ({t_mount:.1f} °C): Approaching {PLA_CRITICAL_TEMP_C:.0f} °C PLA safety limit."
            )
            alert_banner.set_visibility(True)
        else:
            alert_banner.set_visibility(False)

        # 3. Physical Hardware & Thermal KPIs (in-place text updates — zero flash!)
        if snap["live"]:
            latest = snap["live"][-1]
            lbl_thrust.set_text(f"{latest['thrust_g']:.1f} g")
            lbl_power.set_text(f"{latest['power_W']:.1f} W")
            lbl_voltage.set_text(f"{latest['voltage']:.2f} V")
            lbl_current.set_text(f"{latest['current_A']:.2f} A")
            lbl_eff.set_text(f"{latest['efficiency_g_W']:.2f} g/W")
            phys_thrust = latest["thrust_g"]
        else:
            lbl_thrust.set_text("0.0 g")
            lbl_power.set_text("0.0 W")
            lbl_voltage.set_text("0.00 V")
            lbl_current.set_text("0.00 A")
            lbl_eff.set_text("0.00 g/W")
            phys_thrust = 0.0

        lbl_t_stator.set_text(f"{t_stator:.1f} °C")
        lbl_t_bell.set_text(f"{t_bell:.1f} °C")
        lbl_t_mount.set_text(f"{t_mount:.1f} °C")
        lbl_t_margin.set_text(f"{margin:+.1f} °C to 55°C limit")
        lbl_t_margin.classes(
            remove="text-emerald-400 text-red-400 text-gray-400",
            add="text-emerald-400" if margin > 0 else "text-red-400",
        )

        # 4. Ansys ROM Tab Metrics (in-place update, zero hidden timer!)
        ans = snap["ansys"]
        virt_thrust = ans["rom_predicted_thrust"]
        dev = virt_thrust - phys_thrust if phys_thrust > 0 else 0.0
        lbl_rom_status.set_text(str(ans["rom_status"]))
        lbl_rom_temp.set_text(f"{ans['rom_temp_c']:.1f} °C")
        lbl_rom_thrust.set_text(f"{virt_thrust:.1f} g")
        lbl_rom_err.set_text(f"{dev:+.1f} g error" if virt_thrust > 0 else "Waiting for ROM predictions")
        lbl_rom_err.set_visibility(True)

        # 5. Buffer Stats in Data & Export Tab
        lbl_buf_stats.set_text(
            f"Live Window: {snap['live_count']} / {LIVE_TIME_WINDOW_SAMPLES} | "
            f"Full CSV Log: {snap['full_count']:,} samples ({snap['duration_s']:.1f} s)"
        )

        # 6. Zero-Flicker Plotly.restyle() for All 4 2D Charts
        live_recs = snap["live"] if snap["is_running"] else snap["sweep"]
        if live_recs:
            if not ui_state["has_cleared_empty_annotations"]:
                for p in (plot_transient, plot_elec, plot_thrust, plot_eff):
                    _plotly_call(p, "relayout", {"annotations": []})
                ui_state["has_cleared_empty_annotations"] = True

            payloads = compute_2d_restyle_payloads(live_recs, snap["sweep"])
            _plotly_call(plot_transient, "restyle", payloads["transient"], [0, 1])
            _plotly_call(plot_elec, "restyle", payloads["elec"], [0, 1])
            _plotly_call(plot_thrust, "restyle", payloads["thrust"], [0, 1])
            _plotly_call(plot_eff, "restyle", payloads["eff"], [0, 1])

            latest = snap["live"][-1] if snap["live"] else live_recs[-1]
            evtol_lift_kg = (latest["thrust_g"] * 8.0) / 1000.0
            evtol_power_kW = (latest["power_W"] * 8.0) / 1000.0
            m_txt = "🟢 HOVER CYCLE ACTIVE" if snap["mission_active"] else "🛸 8-Rotor eVTOL Extrapolation"
            lbl_evtol.set_text(
                f"{m_txt}  |  Projected Lift: {evtol_lift_kg:.2f} kg  |  "
                f"Projected Power: {evtol_power_kW:.2f} kW  |  {payloads['poly_str']}"
            )

        # 7. Rate-Limited 3D Thermal CAD Restyle (intensity only — never resends triangles!)
        cad_period = ui_state["cad_refresh_s"]
        now_t = time.time()
        if snap["is_running"] and cad_period > 0 and (now_t - ui_state["last_3d_update_t"] >= cad_period):
            push_3d_thermal_restyle()
            ui_state["last_3d_update_t"] = now_t

    # Single coordinated asyncio UI timer (default 4 FPS / 0.25 s, dynamically adjustable in 🔥 Thermal & Stats tab).
    # Driving all KPIs, 2D restyles, and rate-limited 3D restyles from ONE timer eliminates race conditions and flicker.
    live_timer = ui.timer(0.25, lambda: refresh_live_tick(force=False))

    def on_2d_rate_change(e):
        live_timer.interval = float(e.value)

    def on_3d_rate_change(e):
        ui_state["cad_refresh_s"] = float(e.value)

    sel_2d_fps.on_value_change(on_2d_rate_change)
    sel_3d_fps.on_value_change(on_3d_rate_change)

    # Initial sync if engine already holds data from an earlier run
    refresh_live_tick(force=True)


if __name__ in {"__main__", "__mp_main__"}:
    # native=True opens a standalone Windows desktop window via pywebview (auto-selects a free localhost port)
    # reload=False prevents Windows double-process spawns that lock ESP32 COM ports
    ui.run(
        title="DEP Digital Twin Analytics Engine",
        dark=True,
        native=True,
        window_size=(1600, 950),
        fullscreen=False,
        reload=False,
    )
