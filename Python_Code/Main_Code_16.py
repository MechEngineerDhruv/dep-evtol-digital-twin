# ========================================================================
# DEP Digital Twin Analytics Engine - Tabbed Split-View Dashboard
# File: Main_Code_4_CAD_Tabbed_v2.py
#
# ARCHITECTURE OVERVIEW (ISO 23247 Cyber-Physical Digital Twin):
#   1. Physical Edge Layer (ESP32 @ 50 Hz): Streams thrust (HX711 load cell),
#      bus voltage/current/power (modified 32A INA219), and PWM over USB Serial.
#   2. Local Physics Layer (Python LPTN): Steps a 2-node thermal ODE solver on
#      every 50 Hz packet to estimate Stator, Rotor Bell, and PLA Mount temps
#      and enforce a 55°C PLA glass-transition (Tg ~ 60°C) safety alert.
#   3. Co-Simulation Layer (MQTT -> Ansys Twin Builder): Publishes live sensor
#      packets and receives Ansys ROM predictions in a thread-safe background loop.
#   4. Presentation Layer (Streamlit + Plotly + Seaborn): Decouples 50 Hz I/O
#      from UI rendering (5 Hz 2D plots/KPIs, 1 Hz 3D CAD mesh & Seaborn stats)
#      using a dual-buffer logger so full runs export to CSV without browser lag.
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
# ========================================================================

# --- Library Imports ---
import streamlit as st                      # Web dashboard framework & reactive UI state management
import paho.mqtt.client as mqtt             # Asynchronous MQTT client for Ansys Twin Builder co-simulation
import serial                               # PySerial for bidirectional USB-UART link with the ESP32
import pandas as pd                         # Tabular data structures for plotting & full-run CSV export
import json                                 # Serialization/deserialization of ESP32 & MQTT JSON packets
import time                                 # High-resolution timers for mission profiling & UI FPS throttling
import io                                   # In-memory byte streams for parsing browser-uploaded CAD files
import os                                   # Local filesystem checks for auto-loading motor.stl / pla_mount.stl
import struct                               # Low-level binary unpacking for the built-in STL parser fallback
import numpy as np                          # Vectorized math, LPTN thermal solver, 3D transforms, polyfit regression
import collections                          # Fixed-length deque for O(1) sliding-window live telemetry buffering
import plotly.graph_objects as go           # Interactive 2D charts and WebGL 3D CAD mesh visualization
from plotly.subplots import make_subplots   # Dual-Y-axis subplots (e.g., Thrust vs Power, Current vs Voltage)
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
# Use full-width wide mode and keep the native sidebar collapsed because all settings
# are organized into horizontal tabs at the top to maximize chart & 3D CAD real estate.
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

# Inject lightweight CSS to visually frame KPI metric cards and bold tab labels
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
# Thermal safety limits for the 3D-printed PLA horizontal cantilever motor mount.
# Standard PLA has a glass transition temperature (Tg) near 60°C, above which it softens
# under mechanical thrust loads. Alerts trigger early at 48°C (caution) and 55°C (critical).
PLA_CAUTION_TEMP_C = 48.0
PLA_CRITICAL_TEMP_C = 55.0

# Characteristic exponential conduction decay length along the PLA mount (mm).
# PLA has low thermal conductivity (~0.13 W/m·K), so heat concentrates near the motor flange.
PLA_THERMAL_DECAY_MM = 22.0

# Maximum points rendered on live full-sweep scatter/regression plots during streaming.
# Prevents WebGL/SVG slowdown during long runs while retaining all throttle steps via striding.
LIVE_SWEEP_MAX_POINTS = 350


class BLDCThermalModel:
    """
    Real-time 2-node Lumped-Parameter Thermal Network (LPTN) for an A2212 1000KV BLDC motor.

    Why LPTN instead of live 3D FEA?
    Full finite-element solvers cannot execute inside a 50 Hz (20 ms) real-time loop.
    This coupled ODE solver updates in microseconds per packet and maps its thermal state
    onto the exact 3D CAD mesh for live engineering visualization.

    Governing Equations:
      - Heat Generation:  P_loss = I^2 * R_25 * [1 + alpha * (T_s - 25)] + 0.05 * P_elec
      - Prop Convection:  h_conv = 12.0 + 4.5 * sqrt(Thrust_g)   (actuator-disk velocity scaling)
      - Stator Node ODE:  C_s * dT_s/dt = P_loss - (T_s - T_b)/R_gap - (T_s - T_amb)/R_mount
      - Bell Node ODE:    C_b * dT_b/dt = (T_s - T_b)/R_gap - h_conv * A_b * (T_b - T_amb)
    """
    def __init__(self, t_amb=25.0):
        self.t_amb = float(t_amb)
        self.t_stator = float(t_amb)    # Node 1: Inner copper stator windings (°C)
        self.t_bell = float(t_amb)      # Node 2: Outer spinning rotor bell (°C)
        self.t_mount = float(t_amb)     # Derived interface: Stator base / PLA mount contact face (°C)

        # Lumped thermal parameters estimated for an A2212 1000KV outrunner motor
        # (Can be fine-tuned empirically against an IR thermometer after a 60s hover test)
        self.r_25 = 0.12                # Effective winding resistance at 25°C (Ohms)
        self.alpha_cu = 0.00393         # Copper temperature coefficient of resistance (1/°C)
        self.c_stator = 14.0            # Stator copper/iron thermal capacitance (J/K)
        self.c_bell = 10.5              # Rotor bell + magnet thermal capacitance (J/K)
        self.r_gap = 1.8                # Air-gap thermal resistance from stator to bell (K/W)
        self.r_mount = 8.5              # Conductive resistance from stator base to PLA mount (K/W)
        self.area_bell = 0.0023         # External convective area of Ø27.5mm x 20mm rotor bell (m²)

    def reset(self, t_amb=None):
        """Resets all thermal nodes back to ambient room temperature between test runs."""
        if t_amb is not None:
            self.t_amb = float(t_amb)
        self.t_stator = self.t_amb
        self.t_bell = self.t_amb
        self.t_mount = self.t_amb

    def step(self, current_a, power_w, thrust_g, dt):
        """Advances the coupled thermal ODEs forward by exact hardware time step dt (seconds)."""
        # Guard against invalid timestamps or long pauses (>1s) that would destabilize Euler integration
        if dt <= 0.0 or dt > 1.0:
            return

        # 1. Heat generation: temperature-dependent copper Joule heating (I²R) + ~5% iron/core losses
        r_eff = self.r_25 * (1.0 + self.alpha_cu * (self.t_stator - 25.0))
        p_loss = (max(current_a, 0.0) ** 2) * r_eff + 0.05 * max(power_w, 0.0)

        # 2. Forced convection cooling: induced prop-wash velocity scales with sqrt(Thrust)
        h_conv = 12.0 + 4.5 * np.sqrt(max(thrust_g, 0.0))

        # 3. Conductive and convective heat transfer rates (Watts)
        q_stator_to_bell = (self.t_stator - self.t_bell) / self.r_gap
        q_stator_to_mount = (self.t_stator - self.t_amb) / self.r_mount
        q_conv_bell = h_conv * self.area_bell * (self.t_bell - self.t_amb)

        # 4. Forward Euler integration step (stable at dt ~ 0.02s for 50 Hz telemetry)
        self.t_stator += ((p_loss - q_stator_to_bell - q_stator_to_mount) / self.c_stator) * dt
        self.t_bell += ((q_stator_to_bell - q_conv_bell) / self.c_bell) * dt

        # Conductive interface temperature at the bolted PLA mount face
        self.t_mount = self.t_amb + 0.45 * (self.t_stator - self.t_amb)


def _stride_dataframe(records, max_points):
    """
    Uniformly downsamples a full-run list of telemetry dicts to <= max_points for live UI plotting.
    Always appends the newest sample so KPIs and regression curves reflect current hardware state.
    """
    n = len(records)
    if n <= max_points:
        return pd.DataFrame(records)
    step = max(1, n // max_points)
    sampled = records[::step]
    if sampled[-1] is not records[-1]:
        sampled.append(records[-1])  # Ensure the latest live measurement is never dropped
    return pd.DataFrame(sampled)


def _parse_stl_numpy(file_bytes):
    """
    Zero-dependency fallback parser supporting both Binary and ASCII .stl files.
    Deduplicates shared triangle vertices using np.unique() to produce indexed (verts, faces) arrays
    ready for Plotly go.Mesh3d.
    """
    # Detect Binary STL format: 80-byte header + 4-byte uint32 triangle count + 50 bytes per facet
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

    # Fallback: parse ASCII STL text line-by-line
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
    Computes approximate minimum 3D Euclidean distance from each vertex in query_pts to target_pts.
    Uses chunked NumPy broadcasting to stay memory-efficient without requiring SciPy/cKDTree.
    Used to automatically detect where the BLDC motor contacts the PLA mount face.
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
    Applies XYZ Euler rotation (degrees) followed by 3D translation (mm) to mesh vertices.
    Executed BEFORE thermal distance precomputation so the conductive heat-soak gradient
    automatically locks onto the newly aligned motor/mount contact interface.
    """
    rx, ry, rz = np.radians(rot_deg)
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)

    # Standard 3D rotation matrices around X, Y, and Z axes
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=np.float32)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=np.float32)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=np.float32)

    R = Rz @ Ry @ Rx
    return (verts @ R.T) + np.asarray(offset_mm, dtype=np.float32)


@st.cache_data(show_spinner=False)
def load_cad_mesh(file_bytes, file_ext="stl", scale_to_mm=1.0):
    """
    Parses a CAD mesh (.stl or .obj) once and caches its (vertices, faces) in Streamlit memory.
    Caching avoids re-parsing disk/uploaded binary meshes on every UI rerun.
    """
    if HAS_TRIMESH:
        loaded = trimesh.load(io.BytesIO(file_bytes), file_type=file_ext, force="mesh")
        # If an uploaded CAD file contains multiple sub-meshes (Scene), merge them into one mesh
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

    Performance Design:
    This runs ONLY ONCE whenever CAD files or orientation/offset inputs change (via @st.cache_data).
    During live 1 FPS rendering, updating vertex temperatures becomes a simple O(N) vectorized
    NumPy array addition, keeping the 50 Hz serial telemetry loop completely unobstructed.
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

    # --- Precompute normalized axial (u_axial) and radial (r_norm) coordinates for the Motor ---
    if motor_verts is not None:
        m_center = motor_verts.mean(axis=0)
        if mount_verts is not None:
            # Identify the motor-to-PLA contact face from the closest vertices between both meshes
            d_motor_to_mount = _min_dist_to_cloud(motor_verts, mount_verts)
            contact_mask = d_motor_to_mount <= (d_motor_to_mount.min() + 3.0)
            contact_pt = motor_verts[contact_mask].mean(axis=0)
            # Infer shaft axis vector pointing from the mounting flange through the motor center
            axis_vec = m_center - contact_pt
            norm = np.linalg.norm(axis_vec)
            axis_dir = axis_vec / norm if norm > 1e-3 else np.array([0.0, 0.0, 1.0], dtype=np.float32)
            proj = (motor_verts - contact_pt) @ axis_dir
        else:
            # If no mount STL is loaded, infer the motor's principal axis via SVD
            centered = motor_verts - m_center
            _, _, vt = np.linalg.svd(centered[:min(len(centered), 2000)], full_matrices=False)
            axis_dir = vt[0].astype(np.float32)
            proj = centered @ axis_dir

        p_min, p_max = float(proj.min()), float(proj.max())
        u_axial = (proj - p_min) / max(p_max - p_min, 1e-3)  # 0.0 = PLA mount base, 1.0 = shaft tip

        # Radial distance from the motor centerline (inner stator is hotter than outer spinning bell)
        vec_from_center = motor_verts - m_center
        radial_vec = vec_from_center - np.outer(vec_from_center @ axis_dir, axis_dir)
        r_dist = np.linalg.norm(radial_vec, axis=1)
        r_norm = r_dist / max(float(r_dist.max()), 1e-3)

        result["motor"]["u_axial"] = u_axial.astype(np.float32)
        result["motor"]["r_norm"] = r_norm.astype(np.float32)

    # --- Precompute conductive heat-soak decay field for the 3D-printed PLA Mount ---
    if mount_verts is not None:
        if motor_verts is not None:
            # Measure true 3D distance from every PLA vertex to the aligned motor surface
            d_mount_to_motor = _min_dist_to_cloud(mount_verts, motor_verts)
            # Subtract minimum clearance so bolt/flange contact sits cleanly at d_eff = 0 mm
            d_eff = np.maximum(0.0, d_mount_to_motor - float(d_mount_to_motor.min()))
        else:
            # Fallback if only the mount is loaded: treat maximum Z face as the heated motor face
            z_max = float(mount_verts[:, 2].max())
            d_eff = np.maximum(0.0, z_max - mount_verts[:, 2])

        # Exponential thermal conduction decay: 1.0 at motor flange -> 0.0 toward clamped stand base
        decay_weight = np.exp(-d_eff / PLA_THERMAL_DECAY_MM).astype(np.float32)
        result["mount"]["decay_weight"] = decay_weight

    return result


# ==========================================
# SESSION STATE INITIALIZATION
# ==========================================
# Streamlit re-executes this script top-to-bottom on every widget interaction (button click, slider drag).
# st.session_state persists hardware handles, telemetry buffers, and physics states across reruns.

if 'data_buffer' not in st.session_state:
    # Dual-Buffer Part 1: Fixed-size sliding window (200 samples ~ 4s at 50 Hz) for lag-free live charts
    st.session_state.data_buffer = collections.deque(maxlen=200)
if 'full_log' not in st.session_state:
    # Dual-Buffer Part 2: Unbounded O(1) archive storing EVERY 50 Hz sample for complete CSV export
    st.session_state.full_log = []
if 'start_millis' not in st.session_state:
    st.session_state.start_millis = None       # First ESP32 millis() timestamp, used to zero time axis to T=0s
if 'is_running' not in st.session_state:
    st.session_state.is_running = False        # Controls the live 50 Hz serial acquisition loop
if 'is_connected' not in st.session_state:
    st.session_state.is_connected = False      # True once the selected COM port has been verified
if 'estop_triggered' not in st.session_state:
    st.session_state.estop_triggered = False
if 'mqtt_verified' not in st.session_state:
    st.session_state.mqtt_verified = False

# Autonomous Hover Cycle state machine trackers
if 'mission_active' not in st.session_state:
    st.session_state.mission_active = False
if 'mission_start_time' not in st.session_state:
    st.session_state.mission_start_time = 0
if 'last_sent_pwm' not in st.session_state:
    st.session_state.last_sent_pwm = None      # Deduplicates commands so serial bus is only written on PWM changes

# --- CRITICAL FIX: Persistent Serial Handle ---
# Caching the PySerial object in session_state prevents closing/reopening the COM port whenever
# the throttle slider triggers a Streamlit rerun, eliminating Windows 'PermissionError 13' port locks.
if 'ser_obj' not in st.session_state:
    st.session_state.ser_obj = None

# Default control values shared across tabs and the pinned safety bar
if 'pwm_slider' not in st.session_state:
    st.session_state.pwm_slider = 1000         # 1000 µs = ESC disarmed / motor stopped
if 'cal_input' not in st.session_state:
    st.session_state.cal_input = 1.0           # Empirical HX711 load-cell scale factor
if 'ambient_temp_c' not in st.session_state:
    st.session_state.ambient_temp_c = 25.0     # Room temperature baseline (°C)
if 'thermal_model' not in st.session_state:
    st.session_state.thermal_model = BLDCThermalModel(t_amb=st.session_state.ambient_temp_c)
if 'last_thermal_time' not in st.session_state:
    st.session_state.last_thermal_time = None  # Previous packet timestamp (s) for exact dt integration


# --- CRITICAL FIX: Thread-Safe MQTT Data Bridge ---
# paho-mqtt processes incoming Ansys messages inside a background daemon thread.
# Streamlit forbids background threads from mutating st.session_state directly.
# @st.cache_resource creates a shared dictionary that safely bridges MQTT callbacks to the UI thread.
@st.cache_resource
def get_ansys_data_store():
    return {"rom_temp_c": 0.0, "rom_predicted_thrust": 0.0, "rom_status": "Waiting..."}


# ==========================================
# 3. PINNED SAFETY BAR & INDIVIDUAL TABS
# ==========================================
# Hardware safety controls (EMERGENCY STOP, Start/Stop Link) are permanently pinned above the tabs
# so the operator can disarm the BLDC motor in a single click regardless of which tab is open.
bar_col1, bar_col2, bar_col3, bar_col4 = st.columns([1.4, 1.0, 1.0, 1.6])

with bar_col1:
    if st.button("🚨 EMERGENCY STOP", type="primary", use_container_width=True):
        # Immediately force PWM to 1000 µs (ESC disarm), halt loops, and flush command over cached port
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
            st.session_state.last_thermal_time = None  # Reset dt tracker to avoid a thermal jump on resume
        else:
            st.error("⚠️ Connect ESP32 first (see ESP32 tab).")

with bar_col3:
    if st.button("⏹️ Stop Link", use_container_width=True):
        st.session_state.is_running = False
        st.session_state.mission_active = False
        st.session_state.last_thermal_time = None
        # Cleanly release the COM port back to the OS so Arduino IDE or other tools can access it
        if st.session_state.ser_obj is not None and st.session_state.ser_obj.is_open:
            st.session_state.ser_obj.close()

with bar_col4:
    esp_badge = "🟢 ESP32 Ready" if st.session_state.is_connected else "🔴 ESP32 Disconnected"
    link_badge = "🟢 Streaming" if st.session_state.is_running else "⏸️ Paused"
    st.info(f"**Status:** {esp_badge} | {link_badge} | **PWM:** `{st.session_state.pwm_slider} µs`")

# Inline placeholder for non-blocking runtime notices (e.g., offline MQTT broker warning)
system_notice_slot = st.empty()

# --- Dedicated Horizontal Tabs for All Configuration & Ansys Co-Simulation Panels ---
# Note: Streamlit keeps all widget states alive in memory even when another tab is selected.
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
        # Locked while an automated mission profile is active to prevent conflicting PWM commands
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
                st.session_state.last_sent_pwm = None  # Force immediate transmission of Phase 1 PWM
            else:
                st.error("⚠️ Click 'Start Link' first!")
        if st.session_state.mission_active:
            st.success("✅ Mission Active: Hands off controls!")

# --- TAB 2: ESP32 Serial Port Configuration ---
with tab_esp32:
    esp_c1, esp_c2, esp_c3 = st.columns([1.2, 1.2, 1.2])
    with esp_c1:
        serial_port = st.text_input("COM Port", value="COM6")
    with esp_c2:
        baud_rate = st.selectbox("Baud Rate", [115200, 9600, 57600], index=0)
    with esp_c3:
        st.write("")
        if st.button("🔌 Connect to ESP32", use_container_width=True):
            # Probe the COM port briefly without resetting the ESP32 (DTR=False, RTS=False)
            try:
                test_ser = serial.Serial()
                test_ser.port = serial_port
                test_ser.baudrate = baud_rate
                test_ser.timeout = 0.1
                test_ser.setDTR(False)  # Disables auto-reset circuit so ESC stays armed/stable
                test_ser.setRTS(False)
                test_ser.open()
                test_ser.close()
                st.session_state.is_connected = True
                st.success(f"✅ Successfully connected to {serial_port}")
            except Exception as e:
                st.session_state.is_connected = False
                st.error(f"❌ Connection Failed: {e}")

# --- TAB 3: MQTT Broker Settings (Mosquitto / Ansys Co-Simulation) ---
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

# --- TAB 4: Dedicated Ansys Twin Builder ROM Predictions ---
with tab_ansys:
    st.markdown("<h4 class='ansys-header'>🔮 Ansys Twin Builder Feedback (ROM Predictions via MQTT)</h4>", unsafe_allow_html=True)
    # Placeholders updated live at 5 Hz even while another tab is active
    ansys_col1, ansys_col2, ansys_col3 = st.columns(3)
    ansys_metric_status = ansys_col1.empty()
    ansys_metric_temp = ansys_col2.empty()
    ansys_metric_thrust = ansys_col3.empty()

# --- TAB 5: HX711 Load Cell Calibration & Safety-Locked Tare ---
with tab_cal:
    cal_c1, cal_c2 = st.columns([1.4, 1.2])
    with cal_c1:
        cal_factor = st.number_input("HX711 Calibration Factor", step=1.0, format="%.2f", key="cal_input")
    with cal_c2:
        st.write("")
        tare_requested = st.button("⚖️ Zero / Tare Scale", use_container_width=True)
        if tare_requested:
            # Hardware safety interlock: refuse to zero the load cell while the propeller is spinning
            if target_pwm > 1000 or st.session_state.mission_active:
                st.error("❌ Motor must be OFF (1000 PWM) to tare the scale.")
                tare_requested = False
            else:
                st.warning("Taring Scale... (Please wait 2 seconds)")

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

    # Independent 6-DOF alignment controls for motor.stl (handles independently exported CAD origins)
    st.caption("🧭 **Motor CAD Orientation & Offset** (rotates & shifts `motor.stl`)")
    m_c1, m_c2, m_c3, m_c4, m_c5, m_c6 = st.columns(6)
    motor_rot_x = m_c1.number_input("Rot X (°)", value=90, step=15, key="motor_rot_x")
    motor_rot_y = m_c2.number_input("Rot Y (°)", value=0, step=15, key="motor_rot_y")
    motor_rot_z = m_c3.number_input("Rot Z (°)", value=0, step=15, key="motor_rot_z")
    motor_off_x = m_c4.number_input("Off X (mm)", value=0.0, step=1.0, key="motor_off_x")
    motor_off_y = m_c5.number_input("Off Y (mm)", value=0.0, step=1.0, key="motor_off_y")
    motor_off_z = m_c6.number_input("Off Z (mm)", value=0.0, step=1.0, key="motor_off_z")

    # Independent 6-DOF alignment controls for pla_mount.stl
    st.caption("🧱 **PLA Motor Mount Orientation & Offset** (rotates & shifts `pla_mount.stl`)")
    p_c1, p_c2, p_c3, p_c4, p_c5, p_c6 = st.columns(6)
    mount_rot_x = p_c1.number_input("Rot X (°)", value=0, step=15, key="mount_rot_x")
    mount_rot_y = p_c2.number_input("Rot Y (°)", value=0, step=15, key="mount_rot_y")
    mount_rot_z = p_c3.number_input("Rot Z (°)", value=0, step=15, key="mount_rot_z")
    mount_off_x = p_c4.number_input("Off X (mm)", value=0.0, step=1.0, key="mount_off_x")
    mount_off_y = p_c5.number_input("Off Y (mm)", value=0.0, step=1.0, key="mount_off_y")
    mount_off_z = p_c6.number_input("Off Z (mm)", value=0.0, step=1.0, key="mount_off_z")

    # Auto-detect local 'motor.stl' and 'pla_mount.stl' in the working directory if not uploaded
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

    # Load, transform, and cache the CAD assembly + spatial heat-transfer weights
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

# --- TAB 7: 3D Thermal Twin & Statistical Rendering Controls ---
with tab_thermal:
    th_c1, th_c2, th_c3, th_c4 = st.columns([1.1, 1.3, 1.2, 1.1])
    with th_c1:
        ambient_temp = st.number_input(
            "Ambient Temp (°C)", min_value=10.0, max_value=45.0, step=0.5, key="ambient_temp_c"
        )
        st.session_state.thermal_model.t_amb = float(ambient_temp)
    with th_c2:
        st.write("")
        # 3D WebGL & Matplotlib plots are heavier than 2D Plotly traces; opt-in 1 FPS keeps streaming smooth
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

# --- TAB 8: Full-Run Data Management & Lossless CSV Export ---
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
        # Export the complete full_log archive (100% of 50 Hz samples), not just the 200-sample live window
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
# Using .empty() placeholders lets the live loop overwrite KPIs and charts in-place
# at 5 Hz / 1 Hz without re-rendering the entire page DOM (eliminates browser flicker).

# High-visibility PLA Mount Overheat Safety Banner (auto-triggers >= 48°C Caution / >= 55°C Critical)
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
# Split-Screen Analytics Layout:
#   Left (~59%): 2x2 interactive Plotly telemetry charts + 1x2 Seaborn statistical plots
#   Right (~41%): Tall white-canvas 3D CAD thermal digital twin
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

def on_mqtt_connect(client, userdata, flags, reason_code, properties):
    """MQTT callback: subscribes to Ansys Twin Builder's prediction topic upon broker handshake."""
    client.subscribe("evtol/rotor1/predictions")
    get_ansys_data_store()["rom_status"] = "Connected"


def on_mqtt_message(client, userdata, msg):
    """MQTT callback (background thread): parses incoming Ansys ROM JSON into the thread-safe store."""
    try:
        payload = json.loads(msg.payload.decode())
        ansys_store = get_ansys_data_store()
        if "rom_temp_c" in payload:
            ansys_store["rom_temp_c"] = payload["rom_temp_c"]
        if "rom_thrust_g" in payload:
            ansys_store["rom_predicted_thrust"] = payload["rom_thrust_g"]
    except Exception:
        pass


def get_transient_fig(df):
    """Dual-axis time-series chart tracking aerodynamic Thrust (g) vs electrical Power (W)."""
    fig = make_subplots(specs=[[{"secondary_y": True}]])
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['thrust_g'], name='Thrust (g)', mode='lines',
                             line=dict(color='#00F0FF', width=2)), secondary_y=False)
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['power_W'], name='Power (W)', mode='lines',
                             line=dict(color='#FF0055', width=2)), secondary_y=True)
    fig.update_layout(title="Transient Response", template="plotly_dark", height=320, margin=dict(l=0, r=0, t=40, b=0))
    fig.update_yaxes(title_text="Thrust (g)", secondary_y=False)
    fig.update_yaxes(title_text="Power (W)", secondary_y=True)
    return fig


def get_electrical_fig(df):
    """Dual-axis time-series chart monitoring Current draw (A) and 12V SMPS bus Voltage stability (V)."""
    fig = make_subplots(specs=[[{"secondary_y": True}]])
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['current_A'], name='Current (A)', mode='lines',
                             line=dict(color='#FFB300', width=2)), secondary_y=False)
    fig.add_trace(go.Scatter(x=df['time_s'], y=df['voltage'], name='Voltage (V)', mode='lines',
                             line=dict(color='#B300FF', width=2)), secondary_y=True)
    fig.update_layout(title="Electrical Health", template="plotly_dark", height=320, margin=dict(l=0, r=0, t=40, b=0))
    fig.update_yaxes(title_text="Current (A)", secondary_y=False)
    fig.update_yaxes(title_text="Voltage (V)", secondary_y=True)
    return fig


def get_thrust_curve_fig(df):
    """
    Plots PWM vs Thrust and fits a live 2nd-degree polynomial regression (np.polyfit).
    A quadratic model reflects aerodynamic propeller physics where Thrust scales with RPM^2.
    """
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=df['pwm'], y=df['thrust_g'], mode='markers', name='Physical Thrust Data',
                             marker=dict(color='#00F0FF', size=5, opacity=0.5)))
    # Require >3 distinct throttle setpoints before fitting a quadratic curve to avoid ill-conditioned matrices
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


def get_efficiency_curve_fig(df):
    """
    Plots propulsion efficiency (grams of thrust per Watt) vs PWM with a quadratic trendline.
    Filters out near-idle points (power_W <= 1.0 W) to suppress divide-by-zero sensor noise.
    """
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


def get_cad_assembly_thermal_fig(cad_bundle, t_stator, t_bell, t_mount, t_amb=25.0):
    """
    Maps real-time LPTN temperatures onto the exact vertex coordinates of the uploaded
    A2212 motor and PLA mount STL assembly using Plotly go.Mesh3d.
    Uses the Ansys-style 'Turbo' colormap locked from [t_amb, 120°C] (cauto=False) on a white canvas.
    """
    fig = go.Figure()
    mesh_lighting = dict(ambient=0.55, diffuse=0.80, roughness=0.50, specular=0.25, fresnel=0.15)
    colorbar_cfg = dict(title="Temp (°C)", len=0.75)
    has_colorbar = False

    # --- 1. Exact Motor CAD Mesh ---
    if cad_bundle["motor"] is not None:
        m = cad_bundle["motor"]
        verts, faces = m["verts"], m["faces"]
        u = m["u_axial"]    # Normalized axial coordinate: 0.0 (mount flange) -> 1.0 (shaft tip)
        r = m["r_norm"]     # Normalized radial coordinate: 0.0 (centerline) -> 1.0 (outer bell)

        # Synthesize physically motivated 3D surface gradient from the 2-node LPTN temperatures:
        # Peak heat sits over the inner stator mid-plane (u ~ 0.42), cooling toward flange and shaft tip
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
            cauto=False,        # Locks color scale bounds so ambient 25°C stays deep blue instead of auto-scaling red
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
        # Conductive heat soak from motor contact face (t_mount) decaying smoothly toward ambient along the PLA stand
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

    axis_style = dict(
        backgroundcolor="white",
        gridcolor="#D3D3D3",
        zerolinecolor="#A0A0A0",
        showbackground=True
    )

    fig.update_layout(
        title=(
            f"Stator: {t_stator:.1f}°C | "
            f"Bell: {t_bell:.1f}°C | PLA Mount: {t_mount:.1f}°C"
        ),
        template="plotly_white",
        paper_bgcolor="white",
        plot_bgcolor="white",
        font=dict(color="#111111"),
        height=700,  # Tall viewport aligns cleanly beside the 2x2 Plotly grid on the left
        margin=dict(l=0, r=0, t=40, b=0),
        uirevision="motor_3d",  # Preserves camera zoom/orbit across figure updates
        scene=dict(
            bgcolor="white",
            xaxis=dict(title="X (mm)", **axis_style),
            yaxis=dict(title="Y (mm)", **axis_style),
            zaxis=dict(title="Z (mm)", **axis_style),
            aspectmode="data"
        )
    )
    return fig


def get_fallback_3d_motor_fig(t_stator, t_bell, t_mount, t_amb=25.0):
    """Lightweight parametric cylinder preview displayed until motor.stl and pla_mount.stl are loaded."""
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

    axis_style = dict(
        backgroundcolor="white",
        gridcolor="#D3D3D3",
        zerolinecolor="#A0A0A0",
        showbackground=True
    )

    fig.update_layout(
        title=f"Fallback Preview (Upload STLs in CAD Tab) | Stator: {t_stator:.1f}°C",
        template="plotly_white",
        paper_bgcolor="white",
        plot_bgcolor="white",
        font=dict(color="#111111"),
        height=660,
        margin=dict(l=0, r=0, t=40, b=0),
        uirevision="motor_3d",
        scene=dict(
            bgcolor="white",
            xaxis=dict(title="X (mm)", **axis_style),
            yaxis=dict(title="Y (mm)", **axis_style),
            zaxis=dict(title="Z (mm)", **axis_style),
            aspectmode="data"
        )
    )
    return fig


def get_seaborn_heatmap(df):
    """Generates a 6x6 Pearson correlation matrix across electrical and aerodynamic parameters."""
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


def get_seaborn_regplot(df):
    """Generates a Seaborn Order-2 polynomial regression plot with a bootstrapped 95% confidence band."""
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


def render_thermal_3d_mesh(key_suffix):
    """Pushes the 3D CAD thermal map (or fallback cylinder) to the right-hand viewport."""
    tm = st.session_state.thermal_model
    if cad_data is not None:
        fig_3d = get_cad_assembly_thermal_fig(cad_data, tm.t_stator, tm.t_bell, tm.t_mount, tm.t_amb)
    else:
        fig_3d = get_fallback_3d_motor_fig(tm.t_stator, tm.t_bell, tm.t_mount, tm.t_amb)

    motor_3d_slot.plotly_chart(
        fig_3d,
        use_container_width=True,
        theme=None,  # Overrides Streamlit's dark wrapper so the Plotly white canvas renders cleanly
        key=f"motor_3d_{key_suffix}"
    )


def render_seaborn_ui(df):
    """Renders Matplotlib/Seaborn figures and explicitly closes them to prevent RAM leaks."""
    if len(df) > 2:
        fig_corr = get_seaborn_heatmap(df)
        sns_heatmap_slot.pyplot(fig_corr, use_container_width=True)
        plt.close(fig_corr)  # Free Matplotlib figure buffer immediately after rendering

        fig_reg = get_seaborn_regplot(df)
        sns_regplot_slot.pyplot(fig_reg, use_container_width=True)
        plt.close(fig_reg)
    else:
        sns_heatmap_slot.info("Waiting for >2 telemetry samples to compute Seaborn correlation matrix...")


def render_thermal_kpis_and_alert():
    """Updates LPTN temperature KPIs and enforces the two-stage PLA mount thermal safety alert."""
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

    # Trigger prominent top-of-page warning before the 3D-printed PLA cantilever mount reaches Tg (~60°C)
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


def render_ansys_rom_metrics(phys_thrust=0.0):
    """Updates the dedicated Ansys ROM Feedback tab and computes virtual-vs-physical thrust deviation."""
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


def render_dashboard_ui(df_live, key_suffix, df_sweep=None):
    """
    Updates all top KPIs, 8-rotor eVTOL scaling banner, and 2x2 Plotly charts in one batch:
      - df_live (<= 200 samples): feeds rolling time-series plots (Transient & Electrical Health)
      - df_sweep (strided full_log): preserves all prior throttle steps on regression curves
    """
    latest = df_live.iloc[-1]
    df_curve = df_sweep if df_sweep is not None else df_live

    # 1. Physical Hardware KPIs (from latest ESP32 packet)
    metric_thrust.metric("Thrust (g)", f"{latest['thrust_g']:.1f}")
    metric_power.metric("Power (W)", f"{latest['power_W']:.1f}")
    metric_voltage.metric("Voltage (V)", f"{latest['voltage']:.2f}")
    metric_current.metric("Current (A)", f"{latest['current_A']:.2f}")
    metric_efficiency.metric("Efficiency (g/W)", f"{latest['efficiency_g_W']:.2f}")

    # 2. Local Python LPTN Thermal KPIs & 55°C PLA Mount Alert (checked at 5 Hz)
    render_thermal_kpis_and_alert()

    # 3. Ansys Twin Builder ROM Feedback (inside dedicated tab)
    render_ansys_rom_metrics(phys_thrust=latest['thrust_g'])

    # 4. System-Level Digital Twin Scaling: Extrapolate 1 bench rotor -> 8-rotor eVTOL DEP airframe
    evtol_lift_kg = (latest['thrust_g'] * 8.0) / 1000.0
    evtol_power_kw = (latest['power_W'] * 8.0) / 1000.0

    # Format live empirical quadratic thrust equation for real-time display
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

    # 5. Render 2x2 Plotly charts in the left column (unique key_suffix avoids Streamlit duplicate-key errors)
    transient_chart.plotly_chart(get_transient_fig(df_live), use_container_width=True, key=f"transient_{key_suffix}")
    electrical_chart.plotly_chart(get_electrical_fig(df_live), use_container_width=True, key=f"elec_{key_suffix}")
    thrust_curve_chart.plotly_chart(get_thrust_curve_fig(df_curve), use_container_width=True, key=f"thrust_{key_suffix}")
    efficiency_curve_chart.plotly_chart(get_efficiency_curve_fig(df_curve), use_container_width=True, key=f"eff_{key_suffix}")


# ==========================================
# 6. MAIN 50 Hz CYBER-PHYSICAL TELEMETRY LOOP
# ==========================================
# Runs continuously while 'Start Link' is active:
#   - High-speed inner loop (~50 Hz): Serial command uplink, sensor downlink, MQTT publish, LPTN ODE step
#   - Throttled UI updates: 5 Hz for 2D Plotly/KPIs/Safety alerts; 1 Hz for 3D CAD WebGL & Seaborn
if st.session_state.is_running:
    mqtt_client = None
    mqtt_connected = False

    try:
        # 1. Open or reuse persistent Serial handle (survives Streamlit slider reruns)
        if st.session_state.ser_obj is None or not st.session_state.ser_obj.is_open:
            st.session_state.ser_obj = serial.Serial()
            st.session_state.ser_obj.port = serial_port
            st.session_state.ser_obj.baudrate = baud_rate
            st.session_state.ser_obj.timeout = 0.05
            st.session_state.ser_obj.setDTR(False)  # Prevent ESP32 reboot when opening link
            st.session_state.ser_obj.setRTS(False)
            st.session_state.ser_obj.open()

        # Discard any stale bytes queued in the OS UART buffer before streaming starts
        st.session_state.ser_obj.reset_input_buffer()

        # Push initial manual command immediately (also dispatches pending Tare requests)
        if not st.session_state.mission_active:
            cmd_payload = {"pwm": target_pwm, "cal": st.session_state.cal_input, "tare": 1 if tare_requested else 0}
            st.session_state.ser_obj.write((json.dumps(cmd_payload) + '\n').encode())
            st.session_state.ser_obj.flush()
            st.session_state.last_sent_pwm = target_pwm

        # 2. Connect asynchronous MQTT client (gracefully degrades to local Python twin if broker is offline)
        try:
            mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "DEP_Dashboard_Node")
            mqtt_client.on_connect = on_mqtt_connect
            mqtt_client.on_message = on_mqtt_message
            mqtt_client.connect(mqtt_broker_ip, mqtt_broker_port, keepalive=60)
            mqtt_client.loop_start()  # Spawns non-blocking background network thread
            mqtt_connected = True
            system_notice_slot.empty()
        except Exception:
            get_ansys_data_store()["rom_status"] = "Offline"
            system_notice_slot.warning(f"⚠️ MQTT Broker not found at {mqtt_broker_ip}:{mqtt_broker_port} — running with local Python thermal twin.")

        # Multi-rate UI refresh timers
        last_ui_update = time.time()
        last_3d_update = 0.0  # Render 3D CAD mesh on the very first telemetry batch
        last_sns_update = time.time()

        while st.session_state.is_running:
            try:
                # --- A. COMMAND UPLINK (Dashboard -> ESP32) ---
                if st.session_state.mission_active:
                    # 22-second Autonomous Hover Cycle state machine (Spool -> Climb -> Hover -> Descent -> Disarm)
                    elapsed = time.time() - st.session_state.mission_start_time
                    new_pwm = 1000
                    if elapsed < 5.0:
                        new_pwm = 1200   # Phase 1: Spool-up / idle stabilization (0–5 s)
                    elif elapsed < 8.0:
                        new_pwm = 1800   # Phase 2: Takeoff / peak climb thrust (5–8 s)
                    elif elapsed < 18.0:
                        new_pwm = 1500   # Phase 3: Sustained hover evaluation (8–18 s)
                    elif elapsed < 22.0:
                        new_pwm = 1200   # Phase 4: Controlled descent (18–22 s)
                    else:
                        new_pwm = 1000   # Phase 5: Touchdown & ESC disarm (>22 s)
                        st.session_state.mission_active = False

                    # Transmit JSON command only on state transitions to avoid flooding UART
                    if st.session_state.last_sent_pwm != new_pwm:
                        mission_cmd = {"pwm": new_pwm, "cal": st.session_state.cal_input, "tare": 0}
                        st.session_state.ser_obj.write((json.dumps(mission_cmd) + '\n').encode())
                        st.session_state.ser_obj.flush()
                        st.session_state.last_sent_pwm = new_pwm
                else:
                    # Push manual PWM slider changes to the ESP32 immediately
                    if st.session_state.last_sent_pwm != target_pwm:
                        manual_cmd = {"pwm": target_pwm, "cal": st.session_state.cal_input, "tare": 0}
                        st.session_state.ser_obj.write((json.dumps(manual_cmd) + '\n').encode())
                        st.session_state.ser_obj.flush()
                        st.session_state.last_sent_pwm = target_pwm

                # --- B. TELEMETRY DOWNLINK (ESP32 -> Dashboard) ---
                # Zero-lag safeguard: if unread UART backlog exceeds 250 bytes, flush old packets
                # so the displayed telemetry never falls behind physical reality.
                if st.session_state.ser_obj.in_waiting > 250:
                    st.session_state.ser_obj.reset_input_buffer()

                line = st.session_state.ser_obj.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    payload = json.loads(line)

                    # Forward raw physical telemetry to Ansys Twin Builder via MQTT
                    if mqtt_connected:
                        mqtt_client.publish("evtol/rotor1/telemetry", json.dumps(payload))

                    # Advance Python LPTN thermal ODE solver using exact ESP32 millisecond delta
                    now_s = payload['time'] / 1000.0
                    if st.session_state.last_thermal_time is not None:
                        dt = now_s - st.session_state.last_thermal_time
                        st.session_state.thermal_model.step(
                            payload['current_A'], payload['power_W'], payload['thrust_g'], dt
                        )
                    st.session_state.last_thermal_time = now_s

                    # Normalize elapsed test time to T = 0.0 s on first received packet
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
                    # Dual-Buffer Write: rolling 200-sample live window + complete full-run CSV archive
                    st.session_state.data_buffer.append(sample)
                    st.session_state.full_log.append(sample)
                else:
                    time.sleep(0.002)  # Short sleep prevents busy-wait CPU saturation between packets

            except (json.JSONDecodeError, KeyError, ValueError):
                pass  # Silently drop occasional partial/corrupted UART lines without halting acquisition

            # --- C. MULTI-RATE UI RENDERING ---
            current_time = time.time()
            # 5 Hz (every 0.2 s): KPIs, 55°C PLA thermal alert, and 2x2 Plotly charts
            if current_time - last_ui_update > 0.2 and len(st.session_state.data_buffer) > 0:
                df_live = pd.DataFrame(list(st.session_state.data_buffer))
                df_sweep = _stride_dataframe(st.session_state.full_log, LIVE_SWEEP_MAX_POINTS)
                render_dashboard_ui(df_live, key_suffix=f"{current_time}", df_sweep=df_sweep)
                last_ui_update = current_time

                # 1 Hz (every 1.0 s): 3D WebGL CAD thermal mesh
                if live_3d_thermal and (current_time - last_3d_update > 1.0):
                    render_thermal_3d_mesh(key_suffix=f"{current_time}")
                    last_3d_update = current_time

                # 1 Hz (every 1.0 s): Opt-in Matplotlib/Seaborn statistical plots
                if live_seaborn and (current_time - last_sns_update > 1.0):
                    render_seaborn_ui(df_sweep)
                    last_sns_update = current_time

    except Exception as e:
        st.error(f"Serial Connection Failed: {e}")
        st.session_state.is_running = False
        st.session_state.is_connected = False
        st.session_state.mission_active = False

    finally:
        # Always shut down MQTT background thread cleanly when exiting the streaming loop
        if mqtt_connected and mqtt_client is not None:
            mqtt_client.loop_stop()
            mqtt_client.disconnect()

# ==========================================
# 7. PAUSED & IDLE RENDERING STATES
# ==========================================
# Paused State: Keep the entire recorded run interactive on screen for inspection,
# uninterrupted 3D CAD orbit/zoom, and full-dataset Seaborn statistical validation.
elif len(st.session_state.full_log) > 0:
    df_paused_time = _stride_dataframe(st.session_state.full_log, 1500)
    df_paused_full = pd.DataFrame(st.session_state.full_log)
    render_dashboard_ui(df_paused_time, key_suffix="paused_state", df_sweep=df_paused_time)
    render_thermal_3d_mesh(key_suffix="paused_state")
    render_seaborn_ui(df_paused_full)

# Idle State (before first run): Render baseline ambient thermal KPIs, Ansys tab placeholders,
# empty graph cues, and the interactive white-background 3D CAD assembly preview.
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
