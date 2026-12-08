# ========================================================================
# DEP Digital Twin Analytics Engine - Tabbed Split-View Dashboard (Main_Code_4_CAD_Tabbed_v2.py)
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
# ========================================================================

# --- Library Imports ---
import streamlit as st                      # Core web dashboard framework
import paho.mqtt.client as mqtt             # MQTT protocol library for Ansys co-simulation
import serial                               # PySerial for USB communication with the ESP32
import pandas as pd                         # Data manipulation and CSV export
import json                                 # Parsing incoming telemetry and formatting outgoing commands
import time                                 # Timestamps for plotting and loop throttling
import io                                   # In-memory byte stream for uploaded STL files
import os                                   # Local file path checks for default CAD STL files
import struct                               # Binary STL header parsing (built-in fallback)
import numpy as np                          # Mathematical operations, LPTN physics, and polynomial regression
import collections                          # Provides the 'deque' for efficient data buffering
import plotly.graph_objects as go           # High-performance interactive 2D & 3D charting
from plotly.subplots import make_subplots   # Creating dual-axis Plotly charts
import seaborn as sns                       # Statistical data visualization (heatmaps, regression bands)
import matplotlib.pyplot as plt             # Matplotlib backend required for Seaborn rendering

# Optional trimesh import (handles STL/OBJ seamlessly; falls back to built-in NumPy STL loader)
try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False

# ==========================================
# 1. PAGE CONFIGURATION & CUSTOM CSS
# ==========================================
# Full-width layout with sidebar collapsed (all controls live in dedicated top tabs)
st.set_page_config(page_title="DEP Digital Twin", layout="wide", initial_sidebar_state="collapsed")

# Configure Seaborn and Matplotlib to match Streamlit's native dark mode aesthetic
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

# Custom CSS injected via HTML to style KPI boxes and tab headers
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
# 2. PHYSICS MODEL (LPTN), CAD LOADER & STATE MANAGEMENT
# ==========================================
# Safety thresholds for the 3D-printed PLA horizontal motor mount (PLA glass transition Tg ~ 60°C)
PLA_CAUTION_TEMP_C = 48.0
PLA_CRITICAL_TEMP_C = 55.0

# Characteristic thermal decay length along the PLA mount (mm); PLA has low thermal conductivity (~0.13 W/m·K)
PLA_THERMAL_DECAY_MM = 22.0

# Live rendering cap for full-sweep scatter/regression plots (keeps Plotly fast even on 10+ minute runs)
LIVE_SWEEP_MAX_POINTS = 350


class BLDCThermalModel:
    """
    Real-time 2-node Lumped-Parameter Thermal Network (LPTN) for an A2212 1000KV BLDC motor.
    Computes stator winding, spinning rotor bell, and PLA mount interface temperatures
    in microseconds per 50Hz telemetry packet without blocking the serial loop.
    """
    def __init__(self, t_amb=25.0):
        self.t_amb = float(t_amb)
        self.t_stator = float(t_amb)    # Inner copper stator windings (°C)
        self.t_bell = float(t_amb)      # Outer spinning rotor bell (°C)
        self.t_mount = float(t_amb)     # Bottom stator base / PLA motor mount interface (°C)

        # Physical thermal constants tuned for an A2212 1000KV outrunner
        # (Calibrate r_25 and convection factor against an IR thermometer after a 60s hover test)
        self.r_25 = 0.12                # Effective phase-to-phase winding resistance at 25°C (Ohms)
        self.alpha_cu = 0.00393         # Copper temperature coefficient of resistance (1/°C)
        self.c_stator = 14.0            # Stator thermal capacitance (J/K)
        self.c_bell = 10.5              # Rotor bell thermal capacitance (J/K)
        self.r_gap = 1.8                # Air-gap thermal resistance from stator to bell (K/W)
        self.r_mount = 8.5              # Conduction resistance from stator base to PLA mount (K/W)
        self.area_bell = 0.0023         # External convective surface area of Ø27.5x20mm bell (m²)

    def reset(self, t_amb=None):
        """Resets all thermal nodes back to ambient room temperature."""
        if t_amb is not None:
            self.t_amb = float(t_amb)
        self.t_stator = self.t_amb
        self.t_bell = self.t_amb
        self.t_mount = self.t_amb

    def step(self, current_a, power_w, thrust_g, dt):
        """Advances the coupled thermal ODEs forward by time step dt (seconds)."""
        if dt <= 0.0 or dt > 1.0:
            return

        # 1. Heat generation: temperature-dependent copper Joule loss (I²R) + ~5% core/iron loss
        r_eff = self.r_25 * (1.0 + self.alpha_cu * (self.t_stator - 25.0))
        p_loss = (max(current_a, 0.0) ** 2) * r_eff + 0.05 * max(power_w, 0.0)

        # 2. Forced convection cooling from 1045 propeller wash (induced velocity scales with sqrt(Thrust))
        h_conv = 12.0 + 4.5 * np.sqrt(max(thrust_g, 0.0))

        # 3. Heat flux balances across internal air gap, mount conduction, and external airflow
        q_stator_to_bell = (self.t_stator - self.t_bell) / self.r_gap
        q_stator_to_mount = (self.t_stator - self.t_amb) / self.r_mount
        q_conv_bell = h_conv * self.area_bell * (self.t_bell - self.t_amb)

        # 4. Forward Euler integration for stator and rotor bell temperatures
        self.t_stator += ((p_loss - q_stator_to_bell - q_stator_to_mount) / self.c_stator) * dt
        self.t_bell += ((q_stator_to_bell - q_conv_bell) / self.c_bell) * dt

        # Mount interface temperature reflects conductive heat soak from the stator base into the PLA face
        self.t_mount = self.t_amb + 0.45 * (self.t_stator - self.t_amb)


def _stride_dataframe(records, max_points):
    """
    Converts a list of telemetry dicts to a DataFrame, uniformly downsampling by stride
    if len(records) > max_points so live browser charts stay lag-free on long runs.
    """
    n = len(records)
    if n <= max_points:
        return pd.DataFrame(records)
    step = max(1, n // max_points)
    sampled = records[::step]
    if sampled[-1] is not records[-1]:
        sampled.append(records[-1])  # Always retain the latest sample
    return pd.DataFrame(sampled)


def _parse_stl_numpy(file_bytes):
    """
    Lightweight built-in binary & ASCII STL parser (used if trimesh is not installed).
    Returns deduplicated (vertices [N,3], faces [M,3]) arrays.
    """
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
    """
    Computes approximate minimum Euclidean distance from each point in query_pts
    to target_pts using chunked NumPy broadcasting (fast, zero SciPy dependency).
    """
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
    """
    Applies XYZ Euler rotation (degrees) and 3D translation (mm) to CAD mesh vertices.
    Runs before thermal distance precomputation so heat soak tracks the aligned contact face.
    """
    rx, ry, rz = np.radians(rot_deg)
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)

    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=np.float32)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=np.float32)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=np.float32)

    R = Rz @ Ry @ Rx
    return (verts @ R.T) + np.asarray(offset_mm, dtype=np.float32)


@st.cache_data(show_spinner=False)
def load_cad_mesh(file_bytes, file_ext="stl", scale_to_mm=1.0):
    """
    Loads a CAD mesh (.stl, .obj) once and caches vertices/faces in memory.
    Uses trimesh when installed, or falls back to the built-in NumPy STL parser.
    """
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
    Precomputes normalized spatial heat-transfer weights for the exact motor & PLA mount CAD assembly.
    Applies independent motor and mount rotations/offsets BEFORE distance computation so thermal
    contact gradients automatically follow the aligned assembly.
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

    # --- Precompute spatial gradients for the Motor Mesh ---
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
        u_axial = (proj - p_min) / max(p_max - p_min, 1e-3)  # 0.0 = mount base, 1.0 = shaft tip

        vec_from_center = motor_verts - m_center
        radial_vec = vec_from_center - np.outer(vec_from_center @ axis_dir, axis_dir)
        r_dist = np.linalg.norm(radial_vec, axis=1)
        r_norm = r_dist / max(float(r_dist.max()), 1e-3)

        result["motor"]["u_axial"] = u_axial.astype(np.float32)
        result["motor"]["r_norm"] = r_norm.astype(np.float32)

    # --- Precompute conductive heat-soak distance field for the PLA Mount Mesh ---
    if mount_verts is not None:
        if motor_verts is not None:
            d_mount_to_motor = _min_dist_to_cloud(mount_verts, motor_verts)
            d_eff = np.maximum(0.0, d_mount_to_motor - float(d_mount_to_motor.min()))
        else:
            z_max = float(mount_verts[:, 2].max())
            d_eff = np.maximum(0.0, z_max - mount_verts[:, 2])

        decay_weight = np.exp(-d_eff / PLA_THERMAL_DECAY_MM).astype(np.float32)
        result["mount"]["decay_weight"] = decay_weight

    return result


# Initialize persistent session_state defaults BEFORE any widgets or safety controls run
if 'data_buffer' not in st.session_state:
    # Fast rolling 200-sample (~4s @ 50Hz) window strictly for lag-free live time-series plots
    st.session_state.data_buffer = collections.deque(maxlen=200)
if 'full_log' not in st.session_state:
    # Unbounded O(1) append list recording EVERY 50Hz sample from the entire test run for full CSV export
    st.session_state.full_log = []
if 'start_millis' not in st.session_state:
    st.session_state.start_millis = None
if 'is_running' not in st.session_state:
    st.session_state.is_running = False
if 'is_connected' not in st.session_state:
    st.session_state.is_connected = False
if 'estop_triggered' not in st.session_state:
    st.session_state.estop_triggered = False
if 'mqtt_verified' not in st.session_state:
    st.session_state.mqtt_verified = False

if 'mission_active' not in st.session_state:
    st.session_state.mission_active = False
if 'mission_start_time' not in st.session_state:
    st.session_state.mission_start_time = 0
if 'last_sent_pwm' not in st.session_state:
    st.session_state.last_sent_pwm = None

# --- FIXED: Cached Serial Object prevents OS port lock crashes ---
if 'ser_obj' not in st.session_state:
    st.session_state.ser_obj = None

# Default control values shared across tabs and the pinned safety bar
if 'pwm_slider' not in st.session_state:
    st.session_state.pwm_slider = 1000
if 'cal_input' not in st.session_state:
    st.session_state.cal_input = 1.0
if 'ambient_temp_c' not in st.session_state:
    st.session_state.ambient_temp_c = 25.0
if 'thermal_model' not in st.session_state:
    st.session_state.thermal_model = BLDCThermalModel(t_amb=st.session_state.ambient_temp_c)
if 'last_thermal_time' not in st.session_state:
    st.session_state.last_thermal_time = None


# Thread-Safe Store for MQTT: Bridges paho-mqtt background thread to Streamlit main UI thread
@st.cache_resource
def get_ansys_data_store():
    return {"rom_temp_c": 0.0, "rom_predicted_thrust": 0.0, "rom_status": "Waiting..."}


# ==========================================
# 3. PINNED SAFETY BAR & INDIVIDUAL TABS
# ==========================================
# Safety-critical controls (E-STOP & Link Start/Stop) stay pinned above the tabs
# so they remain reachable in one click regardless of which tab is active.
bar_col1, bar_col2, bar_col3, bar_col4 = st.columns([1.4, 1.0, 1.0, 1.6])

with bar_col1:
    if st.button("🚨 EMERGENCY STOP", type="primary", use_container_width=True):
        st.session_state.pwm_slider = 1000
        st.session_state.is_running = False
        st.session_state.estop_triggered = True
        st.session_state.mission_active = False
        st.session_state.last_thermal_time = None
        try:
            if st.session_state.ser_obj is not None and st.session_state.ser_obj.is_open:
                cmd = {"pwm": 1000, "cal": st.session_state.cal_input, "tare": 0}
                st.session_state.ser_obj.write((json.dumps(cmd) + '\n').encode())
                st.session_state.ser_obj.flush()
                st.session_state.ser_obj.close()
                st.success("🚨 E-STOP TRIGGERED. Motor Disarmed (1000 PWM).")
        except Exception as e:
            st.error(f"E-Stop Comms Failure: {e}")

with bar_col2:
    if st.button("▶️ Start Link", use_container_width=True):
        if st.session_state.is_connected:
            st.session_state.is_running = True
            st.session_state.estop_triggered = False
            st.session_state.last_thermal_time = None
        else:
            st.error("⚠️ Connect ESP32 first (see ESP32 tab).")

with bar_col3:
    if st.button("⏹️ Stop Link", use_container_width=True):
        st.session_state.is_running = False
        st.session_state.mission_active = False
        st.session_state.last_thermal_time = None
        if st.session_state.ser_obj is not None and st.session_state.ser_obj.is_open:
            st.session_state.ser_obj.close()

with bar_col4:
    esp_badge = "🟢 ESP32 Ready" if st.session_state.is_connected else "🔴 ESP32 Disconnected"
    link_badge = "🟢 Streaming" if st.session_state.is_running else "⏸️ Paused"
    st.info(f"**Status:** {esp_badge} | {link_badge} | **PWM:** `{st.session_state.pwm_slider} µs`")

# Placeholder for runtime notices (e.g., MQTT warnings) without opening a sidebar
system_notice_slot = st.empty()

# --- Dedicated Individual Tabs for Every Setting Group + Ansys ROM Feedback ---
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

# --- TAB 1: Flight Controls & Automated Mission Profile ---
with tab_flight:
    fl_col1, fl_col2 = st.columns([2.2, 1.0])
    with fl_col1:
        target_pwm = st.slider(
            "Throttle Override (PWM µs)",
            min_value=1000,
            max_value=2000,
            step=10,
            key="pwm_slider",
            disabled=st.session_state.mission_active
        )
    with fl_col2:
        st.write("")  # Vertical alignment spacer
        if st.button("🤖 Run Hover Cycle Test", use_container_width=True):
            if st.session_state.is_running:
                st.session_state.mission_active = True
                st.session_state.mission_start_time = time.time()
                st.session_state.last_sent_pwm = None
            else:
                st.error("⚠️ Click 'Start Link' first!")
        if st.session_state.mission_active:
            st.success("✅ Mission Active: Hands off controls!")

# --- TAB 2: ESP32 Serial Settings ---
with tab_esp32:
    esp_c1, esp_c2, esp_c3 = st.columns([1.2, 1.2, 1.2])
    with esp_c1:
        serial_port = st.text_input("COM Port", value="COM6")
    with esp_c2:
        baud_rate = st.selectbox("Baud Rate", [115200, 9600, 57600], index=0)
    with esp_c3:
        st.write("")
        if st.button("🔌 Connect to ESP32", use_container_width=True):
            try:
                test_ser = serial.Serial()
                test_ser.port = serial_port
                test_ser.baudrate = baud_rate
                test_ser.timeout = 0.1
                test_ser.setDTR(False)  # Prevents ESP32 from rebooting upon connection
                test_ser.setRTS(False)
                test_ser.open()
                test_ser.close()
                st.session_state.is_connected = True
                st.success(f"✅ Successfully connected to {serial_port}")
            except Exception as e:
                st.session_state.is_connected = False
                st.error(f"❌ Connection Failed: {e}")

# --- TAB 3: MQTT Broker Connection ---
with tab_mqtt:
    mq_c1, mq_c2, mq_c3 = st.columns([1.4, 1.0, 1.2])
    with mq_c1:
        mqtt_broker_ip = st.text_input("Broker IP Address", value="127.0.0.1")
    with mq_c2:
        mqtt_broker_port = st.number_input("Broker Port", value=1883, step=1)
    with mq_c3:
        st.write("")
        if st.button("🔌 Verify MQTT Broker", use_container_width=True):
            try:
                test_mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "Test_Connection")
                test_mqtt.connect(mqtt_broker_ip, mqtt_broker_port, keepalive=2)
                test_mqtt.disconnect()
                st.session_state.mqtt_verified = True
                st.success(f"✅ Broker active at {mqtt_broker_ip}:{mqtt_broker_port}")
            except Exception:
                st.session_state.mqtt_verified = False
                st.error("❌ Connection Refused: Ensure Mosquitto is running.")

# --- TAB 4: Dedicated Ansys Twin Builder Feedback (ROM Predictions via MQTT) ---
with tab_ansys:
    st.markdown("<h4 class='ansys-header'>🔮 Ansys Twin Builder Feedback (ROM Predictions via MQTT)</h4>", unsafe_allow_html=True)
    ansys_col1, ansys_col2, ansys_col3 = st.columns(3)
    ansys_metric_status = ansys_col1.empty()
    ansys_metric_temp = ansys_col2.empty()
    ansys_metric_thrust = ansys_col3.empty()

# --- TAB 5: Load Cell Calibration ---
with tab_cal:
    cal_c1, cal_c2 = st.columns([1.4, 1.2])
    with cal_c1:
        cal_factor = st.number_input("HX711 Calibration Factor", step=1.0, format="%.2f", key="cal_input")
    with cal_c2:
        st.write("")
        tare_requested = st.button("⚖️ Zero / Tare Scale", use_container_width=True)
        if tare_requested:
            if target_pwm > 1000 or st.session_state.mission_active:
                st.error("❌ Motor must be OFF (1000 PWM) to tare the scale.")
                tare_requested = False
            else:
                st.warning("Taring Scale... (Please wait 2 seconds)")

# --- TAB 6: Exact CAD Assembly (.STL) & Independent Orientation Controls ---
with tab_cad:
    cad_top1, cad_top2, cad_top3 = st.columns([1.0, 1.4, 1.4])
    with cad_top1:
        cad_unit_choice = st.selectbox("CAD Export Units", ["Millimeters (mm)", "Meters (m)", "Centimeters (cm)"], index=0)
        cad_scale_to_mm = {"Millimeters (mm)": 1.0, "Meters (m)": 1000.0, "Centimeters (cm)": 10.0}[cad_unit_choice]
    with cad_top2:
        uploaded_motor_stl = st.file_uploader("Upload Motor CAD (motor.stl)", type=["stl", "obj"])
    with cad_top3:
        uploaded_mount_stl = st.file_uploader("Upload PLA Mount CAD (pla_mount.stl)", type=["stl", "obj"])

    # Independent Motor orientation & offset controls
    st.caption("🧭 **Motor CAD Orientation & Offset** (rotates & shifts `motor.stl`)")
    m_c1, m_c2, m_c3, m_c4, m_c5, m_c6 = st.columns(6)
    motor_rot_x = m_c1.number_input("Rot X (°)", value=90, step=15, key="motor_rot_x")
    motor_rot_y = m_c2.number_input("Rot Y (°)", value=0, step=15, key="motor_rot_y")
    motor_rot_z = m_c3.number_input("Rot Z (°)", value=0, step=15, key="motor_rot_z")
    motor_off_x = m_c4.number_input("Off X (mm)", value=0.0, step=1.0, key="motor_off_x")
    motor_off_y = m_c5.number_input("Off Y (mm)", value=0.0, step=1.0, key="motor_off_y")
    motor_off_z = m_c6.number_input("Off Z (mm)", value=0.0, step=1.0, key="motor_off_z")

    # Independent PLA Motor Mount orientation & offset controls
    st.caption("🧱 **PLA Motor Mount Orientation & Offset** (rotates & shifts `pla_mount.stl`)")
    p_c1, p_c2, p_c3, p_c4, p_c5, p_c6 = st.columns(6)
    mount_rot_x = p_c1.number_input("Rot X (°)", value=0, step=15, key="mount_rot_x")
    mount_rot_y = p_c2.number_input("Rot Y (°)", value=0, step=15, key="mount_rot_y")
    mount_rot_z = p_c3.number_input("Rot Z (°)", value=0, step=15, key="mount_rot_z")
    mount_off_x = p_c4.number_input("Off X (mm)", value=0.0, step=1.0, key="mount_off_x")
    mount_off_y = p_c5.number_input("Off Y (mm)", value=0.0, step=1.0, key="mount_off_y")
    mount_off_z = p_c6.number_input("Off Z (mm)", value=0.0, step=1.0, key="mount_off_z")

    # Auto-detect local 'motor.stl' and 'pla_mount.stl' in the project folder if not uploaded
    motor_bytes, motor_ext = None, "stl"
    mount_bytes, mount_ext = None, "stl"

    if uploaded_motor_stl is not None:
        motor_bytes = uploaded_motor_stl.getvalue()
        motor_ext = uploaded_motor_stl.name.rsplit(".", 1)[-1].lower()
    elif os.path.exists("motor.stl"):
        with open("motor.stl", "rb") as f:
            motor_bytes = f.read()

    if uploaded_mount_stl is not None:
        mount_bytes = uploaded_mount_stl.getvalue()
        mount_ext = uploaded_mount_stl.name.rsplit(".", 1)[-1].lower()
    elif os.path.exists("pla_mount.stl"):
        with open("pla_mount.stl", "rb") as f:
            mount_bytes = f.read()

    # Load & cache the exact CAD geometry + spatial heat-transfer weights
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

# --- TAB 7: 3D Thermal Twin & Seaborn Suite Controls ---
with tab_thermal:
    th_c1, th_c2, th_c3, th_c4 = st.columns([1.1, 1.3, 1.2, 1.1])
    with th_c1:
        ambient_temp = st.number_input(
            "Ambient Temp (°C)", min_value=10.0, max_value=45.0, step=0.5, key="ambient_temp_c"
        )
        st.session_state.thermal_model.t_amb = float(ambient_temp)
    with th_c2:
        st.write("")
        live_3d_thermal = st.checkbox("Render 3D Thermal Mesh Live (1 FPS)", value=True)
    with th_c3:
        st.write("")
        live_seaborn = st.checkbox("Render Seaborn Live (1 FPS)", value=False)
    with th_c4:
        st.write("")
        if st.button("❄️ Reset Thermal Model", use_container_width=True):
            st.session_state.thermal_model.reset(st.session_state.ambient_temp_c)
            st.session_state.last_thermal_time = None
            st.info(f"Thermal nodes reset to {st.session_state.ambient_temp_c:.1f} °C")

# --- TAB 8: Full-Run Data Management & CSV Export ---
with tab_data:
    dat_c1, dat_c2, dat_c3 = st.columns([1.1, 1.3, 1.8])
    with dat_c1:
        if st.button("🗑️ Clear Recorded Data", use_container_width=True):
            st.session_state.data_buffer.clear()
            st.session_state.full_log.clear()
            st.session_state.start_millis = None
            st.session_state.last_thermal_time = None
            st.session_state.thermal_model.reset(st.session_state.ambient_temp_c)
            st.success("Cleared live buffer and full run log.")
    with dat_c2:
        # Export the ENTIRE recorded test run (full_log), not just the 200-sample live window
        if len(st.session_state.full_log) > 0:
            export_df = pd.DataFrame(st.session_state.full_log)
            csv_bytes = export_df.to_csv(index=False).encode('utf-8')
            st.download_button(
                label=f"📥 Export Full Run CSV ({len(st.session_state.full_log):,} rows)",
                data=csv_bytes,
                file_name=f"dep_full_telemetry_{int(time.time())}.csv",
                mime="text/csv",
                use_container_width=True
            )
        else:
            st.button("📥 Export Full Run CSV", disabled=True, use_container_width=True)
    with dat_c3:
        run_duration_s = st.session_state.full_log[-1]['time_s'] if len(st.session_state.full_log) > 0 else 0.0
        st.info(
            f"**Live Chart Window:** `{len(st.session_state.data_buffer)} / 200` | "
            f"**Full CSV Log:** `{len(st.session_state.full_log):,} samples` (`{run_duration_s:.1f} s`)"
        )

st.markdown("---")

# ==========================================
# 4. UI LAYOUT PLACEHOLDERS (LEFT GRAPHS | RIGHT 3D THERMAL)
# ==========================================
# High-visibility PLA Mount Overheat Safety Banner (triggers automatically >= 48°C / 55°C)
pla_alert_slot = st.empty()

st.markdown("<h4 class='ansys-header'>🌐 Physical Hardware Telemetry</h4>", unsafe_allow_html=True)
kpi_col1, kpi_col2, kpi_col3, kpi_col4, kpi_col5 = st.columns(5)
metric_thrust = kpi_col1.empty()
metric_power = kpi_col2.empty()
metric_voltage = kpi_col3.empty()
metric_current = kpi_col4.empty()
metric_efficiency = kpi_col5.empty()

st.markdown("---")
st.markdown("<h4 class='thermal-header'>🔥 Python LPTN Thermal Twin & PLA Mount Safety Monitor</h4>", unsafe_allow_html=True)
therm_col1, therm_col2, therm_col3 = st.columns(3)
metric_stator_temp = therm_col1.empty()
metric_bell_temp = therm_col2.empty()
metric_mount_temp = therm_col3.empty()

evtol_banner = st.empty()

st.markdown("---")
# --- SPLIT DASHBOARD VIEW: All 2D & Seaborn Graphs on Left | Live 3D CAD Thermal Twin on Right ---
left_graphs_col, right_3d_col = st.columns([1.45, 1.0], gap="medium")

with left_graphs_col:
    st.subheader("📈 Live Telemetry & Aerodynamic Profiles")
    chart_col1, chart_col2 = st.columns(2)
    with chart_col1:
        transient_chart = st.empty()
        thrust_curve_chart = st.empty()
    with chart_col2:
        electrical_chart = st.empty()
        efficiency_curve_chart = st.empty()

    st.markdown("---")
    st.subheader("📊 Seaborn Statistical Telemetry Analysis")
    sns_col1, sns_col2 = st.columns(2)
    with sns_col1:
        sns_heatmap_slot = st.empty()
    with sns_col2:
        sns_regplot_slot = st.empty()

with right_3d_col:
    st.subheader("🔥 Live 3D Thermal Simulation (CAD)")
    motor_3d_slot = st.empty()

# ==========================================
# 5. CHART GENERATION & MQTT CALLBACKS
# ==========================================

# MQTT Callback triggered when successfully connected to the Mosquitto broker
def on_mqtt_connect(client, userdata, flags, reason_code, properties):
    client.subscribe("evtol/rotor1/predictions")
    get_ansys_data_store()["rom_status"] = "Connected"


# MQTT Callback triggered whenever Ansys Twin Builder sends a new ROM prediction
def on_mqtt_message(client, userdata, msg):
    try:
        payload = json.loads(msg.payload.decode())
        ansys_store = get_ansys_data_store()
        if "rom_temp_c" in payload:
            ansys_store["rom_temp_c"] = payload["rom_temp_c"]
        if "rom_thrust_g" in payload:
            ansys_store["rom_predicted_thrust"] = payload["rom_thrust_g"]
    except Exception:
        pass


# Generates a dual-axis line chart for physical Thrust and Power over time
def get_transient_fig(df):
    fig = make_subplots(specs=[[{"secondary_y": True}]])
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['thrust_g'], name='Thrust (g)', mode='lines',
                             line=dict(color='#00F0FF', width=2)), secondary_y=False)
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['power_W'], name='Power (W)', mode='lines',
                             line=dict(color='#FF0055', width=2)), secondary_y=True)
    fig.update_layout(title="Transient Response", template="plotly_dark", height=320, margin=dict(l=0, r=0, t=40, b=0))
    fig.update_yaxes(title_text="Thrust (g)", secondary_y=False)
    fig.update_yaxes(title_text="Power (W)", secondary_y=True)
    return fig


# Generates a dual-axis line chart for Current draw and SMPS Voltage over time
def get_electrical_fig(df):
    fig = make_subplots(specs=[[{"secondary_y": True}]])
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['current_A'], name='Current (A)', mode='lines',
                             line=dict(color='#FFB300', width=2)), secondary_y=False)
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['voltage'], name='Voltage (V)', mode='lines',
                             line=dict(color='#B300FF', width=2)), secondary_y=True)
    fig.update_layout(title="Electrical Health", template="plotly_dark", height=320, margin=dict(l=0, r=0, t=40, b=0))
    fig.update_yaxes(title_text="Current (A)", secondary_y=False)
    fig.update_yaxes(title_text="Voltage (V)", secondary_y=True)
    return fig


# Generates a scatter plot of PWM vs Thrust, and calculates a live 2nd-degree polynomial curve
def get_thrust_curve_fig(df):
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=df['pwm'], y=df['thrust_g'], mode='markers', name='Physical Thrust Data',
                             marker=dict(color='#00F0FF', size=5, opacity=0.5)))
    if len(df['pwm'].unique()) > 3:
        try:
            coeffs = np.polyfit(df['pwm'], df['thrust_g'], 2)
            poly_func = np.poly1d(coeffs)
            x_trend = np.linspace(df['pwm'].min(), df['pwm'].max(), 50)
            y_trend = poly_func(x_trend)
            fig.add_trace(go.Scatter(x=x_trend, y=y_trend, mode='lines', name='Physical Regression',
                                     line=dict(color='#FFFFFF', width=3, dash='solid')))
        except Exception:
            pass
    fig.update_layout(title="Aerodynamic Profile (Thrust Curve)", template="plotly_dark", height=320,
                      margin=dict(l=0, r=0, t=40, b=0), xaxis_title="PWM Signal (us)", yaxis_title="Thrust (g)")
    return fig


# Generates a scatter plot of system efficiency (grams of thrust per Watt)
def get_efficiency_curve_fig(df):
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=df['pwm'], y=df['efficiency_g_W'], mode='markers', name='Live Sensor Data',
                             marker=dict(color='#00FF44', size=5, opacity=0.5)))
    if len(df['pwm'].unique()) > 3:
        clean_df = df[df['power_W'] > 1.0]
        if len(clean_df['pwm'].unique()) > 3:
            try:
                coeffs = np.polyfit(clean_df['pwm'], clean_df['efficiency_g_W'], 2)
                poly_func = np.poly1d(coeffs)
                x_trend = np.linspace(clean_df['pwm'].min(), clean_df['pwm'].max(), 50)
                y_trend = poly_func(x_trend)
                fig.add_trace(go.Scatter(x=x_trend, y=y_trend, mode='lines', name='Regression Curve',
                                         line=dict(color='#FFFFFF', width=3, dash='solid')))
            except Exception:
                pass
    fig.update_layout(title="System Efficiency Profile", template="plotly_dark", height=320,
                      margin=dict(l=0, r=0, t=40, b=0), xaxis_title="PWM Signal (us)", yaxis_title="Efficiency (g/W)")
    return fig


# Generates an interactive 3D thermal Mesh3d plot from exact exported CAD (.stl) geometry
def get_cad_assembly_thermal_fig(cad_bundle, t_stator, t_bell, t_mount, t_amb=25.0):
    """
    Maps real-time LPTN temperatures onto the exact vertex coordinates of the uploaded
    A2212 motor and PLA mount STL assembly using Plotly go.Mesh3d with the Ansys-style Turbo palette.
    """
    fig = go.Figure()
    mesh_lighting = dict(ambient=0.55, diffuse=0.80, roughness=0.50, specular=0.25, fresnel=0.15)
    colorbar_cfg = dict(title="Temp (°C)", len=0.75)
    has_colorbar = False

    # --- 1. Exact Motor CAD Mesh ---
    if cad_bundle["motor"] is not None:
        m = cad_bundle["motor"]
        verts, faces = m["verts"], m["faces"]
        u = m["u_axial"]
        r = m["r_norm"]

        stator_peak = np.exp(-((u - 0.42) / 0.28) ** 2)
        inner_core_weight = (1.0 - 0.55 * r) * stator_peak
        flange_blend = np.exp(-(u / 0.14) ** 2)
        shaft_cool = np.clip((u - 0.72) / 0.28, 0.0, 1.0)

        motor_temps = (
            t_bell
            + (t_stator - t_bell) * inner_core_weight
            - (t_bell - t_mount) * 0.65 * flange_blend
            - (t_bell - t_amb) * 0.25 * shaft_cool
        )
        motor_temps = np.clip(motor_temps, t_amb, max(t_stator, t_amb))

        fig.add_trace(go.Mesh3d(
            x=verts[:, 0], y=verts[:, 1], z=verts[:, 2],
            i=faces[:, 0], j=faces[:, 1], k=faces[:, 2],
            intensity=motor_temps,
            colorscale="Turbo",
            cauto=False,
            cmin=t_amb,
            cmax=120.0,
            showscale=True,
            colorbar=colorbar_cfg,
            lighting=mesh_lighting,
            flatshading=False,
            name="A2212 BLDC Motor",
            hovertemplate="Motor CAD: %{intensity:.1f} °C<extra></extra>"
        ))
        has_colorbar = True

    # --- 2. Exact 3D-Printed PLA Mount CAD Mesh ---
    if cad_bundle["mount"] is not None:
        p = cad_bundle["mount"]
        verts, faces = p["verts"], p["faces"]
        mount_temps = t_amb + (t_mount - t_amb) * p["decay_weight"]

        fig.add_trace(go.Mesh3d(
            x=verts[:, 0], y=verts[:, 1], z=verts[:, 2],
            i=faces[:, 0], j=faces[:, 1], k=faces[:, 2],
            intensity=mount_temps,
            colorscale="Turbo",
            cauto=False,
            cmin=t_amb,
            cmax=120.0,
            showscale=not has_colorbar,
            colorbar=colorbar_cfg if not has_colorbar else None,
            lighting=mesh_lighting,
            flatshading=False,
            name="PLA Motor Mount",
            hovertemplate="PLA Mount CAD: %{intensity:.1f} °C<extra></extra>"
        ))

    fig.update_layout(
        title=(
            f"Stator: {t_stator:.1f}°C | "
            f"Bell: {t_bell:.1f}°C | PLA Mount: {t_mount:.1f}°C"
        ),
        template="plotly_dark",
        height=700,  # Tall height aligns cleanly alongside the 2x2 Plotly grid on the left
        margin=dict(l=0, r=0, t=40, b=0),
        uirevision="motor_3d",
        scene=dict(
            xaxis_title="X (mm)",
            yaxis_title="Y (mm)",
            zaxis_title="Z (mm)",
            aspectmode="data",
            bgcolor="#0E1117"
        )
    )
    return fig


# Fallback parametric preview if no .stl files have been uploaded yet
def get_fallback_3d_motor_fig(t_stator, t_bell, t_mount, t_amb=25.0):
    """Lightweight fallback preview shown until motor.stl and pla_mount.stl are loaded."""
    fig = go.Figure()
    theta = np.linspace(0, 2 * np.pi, 32)
    z_bell = np.linspace(6.0, 26.0, 16)
    T_grid, Z_bell = np.meshgrid(theta, z_bell)
    X_bell = 13.75 * np.cos(T_grid)
    Y_bell = 13.75 * np.sin(T_grid)
    temp_bell = t_bell + (t_stator - t_bell) * 0.25 * np.exp(-((Z_bell - 16.0) / 10.0) ** 2)

    fig.add_trace(go.Surface(
        x=X_bell, y=Y_bell, z=Z_bell, surfacecolor=temp_bell,
        colorscale="Turbo", cauto=False, cmin=t_amb, cmax=120.0,
        colorbar=dict(title="Temp (°C)", len=0.75),
        hovertemplate="Fallback Bell: %{surfacecolor:.1f} °C<extra></extra>"
    ))
    fig.update_layout(
        title=f"Fallback Preview (Upload STLs in CAD Tab) | Stator: {t_stator:.1f}°C",
        template="plotly_dark", height=660, margin=dict(l=0, r=0, t=40, b=0),
        uirevision="motor_3d",
        scene=dict(xaxis_title="X (mm)", yaxis_title="Y (mm)", zaxis_title="Z (mm)",
                   aspectmode="data", bgcolor="#0E1117")
    )
    return fig


# Generates a Seaborn Heatmap showing the correlation coefficients between all major parameters
def get_seaborn_heatmap(df):
    fig, ax = plt.subplots(figsize=(5.5, 4.0))
    cols = ['pwm', 'thrust_g', 'voltage', 'current_A', 'power_W', 'efficiency_g_W']
    corr = df[cols].corr().fillna(0)
    sns.heatmap(
        corr, annot=True, fmt=".2f", cmap="mako", vmin=-1, vmax=1,
        ax=ax, cbar_kws={'shrink': 0.8}, linewidths=0.5, linecolor="#222222"
    )
    ax.set_title("Multi-Variate Parameter Correlation Matrix", color="white", fontsize=10, pad=10)
    fig.tight_layout()
    return fig


# Generates a Seaborn Regplot which automatically calculates a 95% confidence band around the fit
def get_seaborn_regplot(df):
    fig, ax = plt.subplots(figsize=(5.5, 4.0))
    has_variance = len(df['pwm'].unique()) > 3
    sns.regplot(
        data=df, x='pwm', y='thrust_g',
        order=2 if has_variance else 1,
        fit_reg=has_variance,
        ax=ax,
        scatter_kws={'color': '#00F0FF', 'alpha': 0.6, 's': 25},
        line_kws={'color': '#FF0055', 'linewidth': 2}
    )
    ax.set_title("Order-2 Polynomial Fit & 95% Confidence Band", color="white", fontsize=10, pad=10)
    ax.set_xlabel("PWM Command (us)")
    ax.set_ylabel("Thrust (g)")
    fig.tight_layout()
    return fig


# Wrapper function to render the 3D Plotly thermal heatmap (Exact CAD if loaded, else fallback)
def render_thermal_3d_mesh(key_suffix):
    tm = st.session_state.thermal_model
    if cad_data is not None:
        fig_3d = get_cad_assembly_thermal_fig(cad_data, tm.t_stator, tm.t_bell, tm.t_mount, tm.t_amb)
    else:
        fig_3d = get_fallback_3d_motor_fig(tm.t_stator, tm.t_bell, tm.t_mount, tm.t_amb)

    motor_3d_slot.plotly_chart(
        fig_3d,
        use_container_width=True,
        key=f"motor_3d_{key_suffix}"
    )


# Wrapper function to render Seaborn plots and manage matplotlib memory cleanup
def render_seaborn_ui(df):
    if len(df) > 2:
        fig_corr = get_seaborn_heatmap(df)
        sns_heatmap_slot.pyplot(fig_corr, use_container_width=True)
        plt.close(fig_corr)

        fig_reg = get_seaborn_regplot(df)
        sns_regplot_slot.pyplot(fig_reg, use_container_width=True)
        plt.close(fig_reg)
    else:
        sns_heatmap_slot.info("Waiting for >2 telemetry samples to compute Seaborn correlation matrix...")


# Updates thermal KPI cards and enforces the 55°C PLA Motor Mount Safety Alert
def render_thermal_kpis_and_alert():
    tm = st.session_state.thermal_model
    margin_to_limit = PLA_CRITICAL_TEMP_C - tm.t_mount

    metric_stator_temp.metric("Stator Winding Temp", f"{tm.t_stator:.1f} °C")
    metric_bell_temp.metric("Rotor Bell Temp", f"{tm.t_bell:.1f} °C")
    metric_mount_temp.metric(
        "PLA Mount Interface Temp",
        f"{tm.t_mount:.1f} °C",
        f"{margin_to_limit:+.1f} °C to 55°C limit",
        delta_color="normal" if margin_to_limit > 0 else "inverse"
    )

    if tm.t_mount >= PLA_CRITICAL_TEMP_C:
        pla_alert_slot.error(
            f"🚨 **PLA MOUNT THERMAL ALERT ({tm.t_mount:.1f} °C ≥ {PLA_CRITICAL_TEMP_C:.0f} °C):** "
            "3D-printed PLA motor mount is approaching glass transition (60 °C) and risks structural softening! "
            "Reduce throttle immediately or press **EMERGENCY STOP**."
        )
    elif tm.t_mount >= PLA_CAUTION_TEMP_C:
        pla_alert_slot.warning(
            f"⚠️ **PLA Mount Warming Up ({tm.t_mount:.1f} °C):** "
            f"Approaching the {PLA_CRITICAL_TEMP_C:.0f} °C PLA safety threshold. Monitor sustained high-throttle runs closely."
        )
    else:
        pla_alert_slot.empty()


# Updates the dedicated Ansys ROM Feedback tab metrics (safe to call in both live & idle states)
def render_ansys_rom_metrics(phys_thrust=0.0):
    ansys_store = get_ansys_data_store()
    ansys_metric_status.metric("Co-Sim Status", ansys_store["rom_status"])
    ansys_metric_temp.metric("ROM Motor Temp", f"{ansys_store['rom_temp_c']:.1f} °C")

    virt_thrust = ansys_store['rom_predicted_thrust']
    dev = virt_thrust - phys_thrust if phys_thrust > 0 else 0
    ansys_metric_thrust.metric(
        "ROM Predicted Thrust",
        f"{virt_thrust:.1f} g",
        f"{dev:.1f} g error" if virt_thrust > 0 else None,
        delta_color="inverse"
    )


# Main function to push telemetry into Streamlit UI placeholders:
# - df_live (max 200 rows) drives fast rolling time-series charts
# - df_sweep (downsampled full_log) keeps ALL earlier throttle steps on regression curves
def render_dashboard_ui(df_live, key_suffix, df_sweep=None):
    latest = df_live.iloc[-1]
    df_curve = df_sweep if df_sweep is not None else df_live

    # Update Physical Hardware KPIs
    metric_thrust.metric("Thrust (g)", f"{latest['thrust_g']:.1f}")
    metric_power.metric("Power (W)", f"{latest['power_W']:.1f}")
    metric_voltage.metric("Voltage (V)", f"{latest['voltage']:.2f}")
    metric_current.metric("Current (A)", f"{latest['current_A']:.2f}")
    metric_efficiency.metric("Efficiency (g/W)", f"{latest['efficiency_g_W']:.2f}")

    # Update Python LPTN Thermal KPIs & 55°C PLA Mount Safety Banner at 5 FPS
    render_thermal_kpis_and_alert()

    # Update Ansys ROM Metrics inside the dedicated Ansys ROM Feedback tab
    render_ansys_rom_metrics(phys_thrust=latest['thrust_g'])

    # Extrapolate physical data from 1 test rotor to a theoretical 8-rotor airframe
    evtol_lift_kg = (latest['thrust_g'] * 8.0) / 1000.0
    evtol_power_kw = (latest['power_W'] * 8.0) / 1000.0

    poly_str = "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
    if len(df_curve['pwm'].unique()) > 3:
        try:
            c = np.polyfit(df_curve['pwm'], df_curve['thrust_g'], 2)
            poly_str = f"Fitted Twin Model: Thrust(g) = ({c[0]:.4e})·PWM² + ({c[1]:.3f})·PWM + ({c[2]:.1f})"
        except Exception:
            pass

    mission_status = "🟢 AUTONOMOUS HOVER CYCLE ACTIVE" if st.session_state.mission_active else "🛸 8-Rotor eVTOL Virtual Extrapolation"

    evtol_banner.info(
        f"**{mission_status}:** Projected Total Lift: **`{evtol_lift_kg:.2f} kg`** | "
        f"Projected Total Power: **`{evtol_power_kw:.2f} kW`** | `{poly_str}`"
    )

    # Push updated Plotly charts to the left column
    transient_chart.plotly_chart(get_transient_fig(df_live), use_container_width=True, key=f"transient_{key_suffix}")
    electrical_chart.plotly_chart(get_electrical_fig(df_live), use_container_width=True, key=f"elec_{key_suffix}")
    thrust_curve_chart.plotly_chart(get_thrust_curve_fig(df_curve), use_container_width=True, key=f"thrust_{key_suffix}")
    efficiency_curve_chart.plotly_chart(get_efficiency_curve_fig(df_curve), use_container_width=True, key=f"eff_{key_suffix}")


# ==========================================
# 6. MAIN TELEMETRY LOOP
# ==========================================
if st.session_state.is_running:
    mqtt_client = None
    mqtt_connected = False

    try:
        # 1. Initialize persistent Serial Connection
        if st.session_state.ser_obj is None or not st.session_state.ser_obj.is_open:
            st.session_state.ser_obj = serial.Serial()
            st.session_state.ser_obj.port = serial_port
            st.session_state.ser_obj.baudrate = baud_rate
            st.session_state.ser_obj.timeout = 0.05
            st.session_state.ser_obj.setDTR(False)
            st.session_state.ser_obj.setRTS(False)
            st.session_state.ser_obj.open()

        st.session_state.ser_obj.reset_input_buffer()

        if not st.session_state.mission_active:
            cmd_payload = {"pwm": target_pwm, "cal": st.session_state.cal_input, "tare": 1 if tare_requested else 0}
            st.session_state.ser_obj.write((json.dumps(cmd_payload) + '\n').encode())
            st.session_state.ser_obj.flush()
            st.session_state.last_sent_pwm = target_pwm

        # 2. Initialize MQTT Broker connection
        try:
            mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "DEP_Dashboard_Node")
            mqtt_client.on_connect = on_mqtt_connect
            mqtt_client.on_message = on_mqtt_message
            mqtt_client.connect(mqtt_broker_ip, mqtt_broker_port, keepalive=60)
            mqtt_client.loop_start()
            mqtt_connected = True
            system_notice_slot.empty()
        except Exception:
            get_ansys_data_store()["rom_status"] = "Offline"
            system_notice_slot.warning(f"⚠️ MQTT Broker not found at {mqtt_broker_ip}:{mqtt_broker_port} — running with local Python thermal twin.")

        last_ui_update = time.time()
        last_3d_update = 0.0
        last_sns_update = time.time()

        while st.session_state.is_running:
            try:
                # --- COMMAND UPLINK (Send controls TO the ESP32) ---
                if st.session_state.mission_active:
                    elapsed = time.time() - st.session_state.mission_start_time
                    new_pwm = 1000
                    if elapsed < 5.0:
                        new_pwm = 1200   # Spool up
                    elif elapsed < 8.0:
                        new_pwm = 1800   # Max Thrust (Climb)
                    elif elapsed < 18.0:
                        new_pwm = 1500   # Sustained Hover
                    elif elapsed < 22.0:
                        new_pwm = 1200   # Descent
                    else:
                        new_pwm = 1000   # Disarm
                        st.session_state.mission_active = False

                    if st.session_state.last_sent_pwm != new_pwm:
                        mission_cmd = {"pwm": new_pwm, "cal": st.session_state.cal_input, "tare": 0}
                        st.session_state.ser_obj.write((json.dumps(mission_cmd) + '\n').encode())
                        st.session_state.ser_obj.flush()
                        st.session_state.last_sent_pwm = new_pwm
                else:
                    if st.session_state.last_sent_pwm != target_pwm:
                        manual_cmd = {"pwm": target_pwm, "cal": st.session_state.cal_input, "tare": 0}
                        st.session_state.ser_obj.write((json.dumps(manual_cmd) + '\n').encode())
                        st.session_state.ser_obj.flush()
                        st.session_state.last_sent_pwm = target_pwm

                # --- TELEMETRY DOWNLINK (Read sensors FROM the ESP32) ---
                if st.session_state.ser_obj.in_waiting > 250:
                    st.session_state.ser_obj.reset_input_buffer()

                line = st.session_state.ser_obj.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    payload = json.loads(line)

                    if mqtt_connected:
                        mqtt_client.publish("evtol/rotor1/telemetry", json.dumps(payload))

                    now_s = payload['time'] / 1000.0
                    if st.session_state.last_thermal_time is not None:
                        dt = now_s - st.session_state.last_thermal_time
                        st.session_state.thermal_model.step(
                            payload['current_A'], payload['power_W'], payload['thrust_g'], dt
                        )
                    st.session_state.last_thermal_time = now_s

                    if st.session_state.start_millis is None:
                        st.session_state.start_millis = payload['time']

                    time_s = (payload['time'] - st.session_state.start_millis) / 1000.0
                    eff = payload['thrust_g'] / payload['power_W'] if payload['power_W'] > 0.5 else 0.0

                    tm = st.session_state.thermal_model
                    sample = {
                        'time_s': time_s,
                        'thrust_g': payload['thrust_g'],
                        'voltage': payload['voltage'],
                        'current_A': payload['current_A'],
                        'power_W': payload['power_W'],
                        'pwm': payload['pwm'],
                        'efficiency_g_W': eff,
                        'stator_temp_c': round(tm.t_stator, 2),
                        'bell_temp_c': round(tm.t_bell, 2),
                        'mount_temp_c': round(tm.t_mount, 2)
                    }
                    # Dual-Buffer Write: fast 200-sample live window + complete full-run CSV archive
                    st.session_state.data_buffer.append(sample)
                    st.session_state.full_log.append(sample)
                else:
                    time.sleep(0.002)

            except (json.JSONDecodeError, KeyError, ValueError):
                pass

            # --- RENDER UPDATES ---
            current_time = time.time()
            if current_time - last_ui_update > 0.2 and len(st.session_state.data_buffer) > 0:
                df_live = pd.DataFrame(list(st.session_state.data_buffer))
                df_sweep = _stride_dataframe(st.session_state.full_log, LIVE_SWEEP_MAX_POINTS)
                render_dashboard_ui(df_live, key_suffix=f"{current_time}", df_sweep=df_sweep)
                last_ui_update = current_time

                if live_3d_thermal and (current_time - last_3d_update > 1.0):
                    render_thermal_3d_mesh(key_suffix=f"{current_time}")
                    last_3d_update = current_time

                if live_seaborn and (current_time - last_sns_update > 1.0):
                    render_seaborn_ui(df_sweep)
                    last_sns_update = current_time

    except Exception as e:
        st.error(f"Serial Connection Failed: {e}")
        st.session_state.is_running = False
        st.session_state.is_connected = False
        st.session_state.mission_active = False

    finally:
        if mqtt_connected and mqtt_client is not None:
            mqtt_client.loop_stop()
            mqtt_client.disconnect()

# Paused State: Display the full recorded run across charts and Seaborn (strided only if >2000 pts)
elif len(st.session_state.full_log) > 0:
    df_paused_time = _stride_dataframe(st.session_state.full_log, 1500)
    df_paused_full = pd.DataFrame(st.session_state.full_log)
    render_dashboard_ui(df_paused_time, key_suffix="paused_state", df_sweep=df_paused_time)
    render_thermal_3d_mesh(key_suffix="paused_state")
    render_seaborn_ui(df_paused_full)

else:
    render_thermal_kpis_and_alert()
    render_ansys_rom_metrics(phys_thrust=0.0)
    transient_chart.info("📈 Transient Response — click **Start Link** to stream.")
    electrical_chart.info("⚡ Electrical Health — click **Start Link** to stream.")
    thrust_curve_chart.info("🌀 Thrust Curve — click **Start Link** to stream.")
    efficiency_curve_chart.info("🔋 Efficiency Profile — click **Start Link** to stream.")
    sns_heatmap_slot.info("📊 Seaborn Correlation Matrix — waiting for telemetry.")
    sns_regplot_slot.info("📉 Seaborn Polynomial Fit — waiting for telemetry.")
    render_thermal_3d_mesh(key_suffix="idle_state")
