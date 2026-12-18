# ========================================================================
# PROJECT: ISO 23247 Hardware-in-the-Loop DEP eVTOL Digital Twin
# FILE:    Main_Code_21.py  (Full Cyber-Physical Suite — Evaluator Commented)
#
# PHYSICAL TEST BENCH HARDWARE STACK:
#   - Microcontroller: ESP32-WROOM-32 (115200–921600 baud JSON UART @ 50+ Hz)
#   - Propulsion:      A2212 1000KV BLDC Motor + 1045 Prop + 30A ESC + 12V SMPS
#   - Sensors:         HX711 5 kg Load Cell (thrust_g) + INA219 (voltage, current_A, power_W)
#   - Structure:       3D-Printed PLA Horizontal Cantilever Motor Mount (Tg ~ 60°C)
#
# EVALUATOR ARCHITECTURE GUIDE — KEY CAPABILITIES IN v20:
#   1. Selectable Multi-Motor Profile Engine (5 Built-In Presets + Custom Mode):
#      - Dynamically re-parameterizes the 2-node LPTN thermal solver (R25, C_s,
#        C_b, R_gap, R_mount, A_bell), 50 Hz simulator curves, fallback 3D bell
#        geometry, recommended safety cutouts, CSV tags, and HTML test reports.
#   2. Closed-Loop Safety & Watchdogs (Active Cyber-Physical Protection):
#      - Opt-in Auto-Protect loop inside TelemetryEngine: dynamically derates ESC
#        PWM starting at 52°C and triggers hardware E-STOP at 55°C (PLA Tg ~ 60°C).
#      - Real-time electrical & link cutouts: over-current ceiling (default 18 A),
#        12V SMPS brownout floor (default 10.5 V under load), and 1.5 s ESP32
#        USB-heartbeat loss watchdog — all logged to a timestamped Safety Event Log.
#   3. Offline Demo & Replay Mode (Hardware-Free Evaluator Validation):
#      - Built-in 50 Hz Synthetic BLDC Physics Simulator (responds live to PWM
#        slider, hover cycle, step sweeps, LPTN thermal rise, and auto-derating).
#      - 50 Hz CSV Playback Engine (1x / 2x / 5x) to replay prior test runs live.
#   4. Deeper Digital Twin & Propulsion Analytics:
#      - Physical vs. Virtual Residual Monitor: computes live thrust deviation
#        (g & %) against Ansys ROM (when online) or the fitted quadratic model,
#        flagging an Anomaly Drift badge whenever error exceeds threshold (5%).
#      - Custom Automated Step-Sweep Builder (Start/End/Step PWM + Hold s/step)
#        alongside the 22 s Autonomous Hover Cycle Test.
#      - Multi-Run A/B Propeller Benchmarking: overlays a saved baseline CSV as
#        a dashed reference curve on Thrust & Efficiency charts.
#      - Live Thrust Signal Filtering (Raw / Moving Average / Savitzky-Golay) +
#        live rolling Vibration KPI (±g standard deviation).
#   5. Lab Workflow & Reporting Upgrades:
#      - Full Auto-Persistence (rig_config.json + saved_cad/): automatically saves
#        uploaded Motor & PLA Mount CAD files (.stl/.obj) to disk and auto-saves
#        HX711 calibration factor, COM/MQTT settings, motor profile, watchdogs,
#        and all 12 CAD 6-DOF offsets whenever changed and on window close.
#      - Guided Load Cell Calibration Calculator (known reference mass -> new cal).
#      - One-Click Self-Contained Engineering Test Report (HTML / Printable PDF)
#        with summary KPI tables, quadratic fit, event log, and 200-DPI charts.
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
# --- MIGRATED (v18 NiceGUI): Ported full dashboard from Streamlit to event-driven
#     NiceGUI (FastAPI + Vue/Quasar WebSockets) with zero script reruns or dimming ---
# --- OPTIMIZED (v18 NiceGUI): Switched all 4 2D charts and 3D CAD viewer to in-place
#     Plotly.restyle() / Plotly.relayout() delta updates (3D sends intensity only) ---
# --- UPGRADED (v19 NiceGUI): Configured standalone Windows desktop window mode via
#     pywebview + Edge WebView2 (native=True, 1600x950, ALLOW_DOWNLOADS=True) ---
# --- FIXED (v19 NiceGUI): Replaced named "Turbo" string with explicit 15-stop Ansys/Google
#     TURBO_COLORSCALE hex array + locked cauto=False / cmax=120.0 in live restyle ---
# --- UPGRADED (v20 NiceGUI): Added Closed-Loop Auto-Protect (52°C Thermal Derate,
#     55°C Auto-E-Stop, Over-Current, Voltage Brownout & Heartbeat Watchdog) ---
# --- ADDED (v20 NiceGUI): Offline 50 Hz Synthetic Simulator & CSV Replay Mode ---
# --- ADDED (v20 NiceGUI): Physical vs. Virtual Residual Monitor & Drift Anomaly Flag ---
# --- ADDED (v20 NiceGUI): Custom PWM Step-Sweep Builder & Multi-Run Baseline Overlay ---
# --- ADDED (v20 NiceGUI): Live Thrust Filtering (Moving Avg / Savitzky-Golay) & Vibration KPI ---
# --- ADDED (v20 NiceGUI): Persistent rig_config.json Presets, Guided Cal Calculator &
#     One-Click Self-Contained HTML/Printable-PDF Engineering Test Report ---
# --- ADDED (v20.1 NiceGUI): Selectable Multi-Motor Profile Engine (5 Built-In BLDC
#     Presets + User-Defined Custom Motor) dynamically updating LPTN thermal parameters,
#     50 Hz simulator curves, 3D fallback bell geometry, rig presets, and HTML reports ---
# --- ADDED (v20.2 NiceGUI): Automatic Persistent Storage for Uploaded CAD Models
#     (saved_cad/saved_motor.* & saved_mount.*) + Auto-Save of HX711 Calibration
#     Factor, 6-DOF Offsets & All Rig Settings on Change and Clean Window Close ---
# ========================================================================

# --- Standard Library Imports ---
import base64                               # Base64 PNG encoding for Seaborn images & HTML report embedding
import collections                          # O(1) fixed-length deques for rolling telemetry & event logs
import datetime                             # Human-readable timestamps for reports and safety event logs
import html                                 # Safe HTML escaping for generated engineering test reports
import io                                   # In-memory byte streams for STL/CSV parsing & Matplotlib export
import json                                 # ESP32/MQTT packet serialization & rig_config.json presets
import os                                   # Local filesystem paths for auto-loading STLs & rig_config.json
import struct                               # Low-level binary unpacking for built-in STL parser fallback
import threading                            # Dedicated 50 Hz background acquisition/simulation OS thread
import time                                 # High-resolution monotonic & wall-clock timing

# --- Scientific, Hardware & UI Library Imports ---
import matplotlib
matplotlib.use("Agg")                       # Headless backend prevents Tcl/Tk thread crashes on Windows
import matplotlib.pyplot as plt             # High-DPI plotting backend for Seaborn & HTML Test Reports
import numpy as np                          # Vectorized math, LPTN ODEs, 3D transforms, decimation, polyfit
import paho.mqtt.client as mqtt             # Asynchronous MQTT client for Ansys Twin Builder co-simulation
import pandas as pd                         # Tabular telemetry buffers, CSV import/export, Seaborn stats
import seaborn as sns                       # Statistical plots (Pearson correlation heatmap & 95% CI fit)
import serial                               # PySerial for bidirectional USB-UART link with ESP32-WROOM-32
from nicegui import app, ui                 # Event-driven FastAPI + Vue/Quasar real-time UI framework

# Optional Savitzky-Golay filter from SciPy; gracefully falls back to NumPy polynomial smoothing if absent
try:
    from scipy.signal import savgol_filter
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

# Optional trimesh library: supports both .stl and .obj meshes cleanly.
# Falls back automatically to the built-in NumPy binary/ASCII STL parser if absent.
try:
    import trimesh
    HAS_TRIMESH = True
except ImportError:
    HAS_TRIMESH = False


# ==========================================
# 1. CONSTANTS, PRESET SCHEMA & COLOR MAPS
# ==========================================
# Thermal safety limits for the 3D-printed PLA horizontal cantilever motor mount (Tg ~ 60°C)
PLA_CAUTION_TEMP_C = 48.0                   # Stage 1 warning banner threshold (°C)
PLA_DERATE_TEMP_C = 52.0                    # Stage 2 active closed-loop PWM derating onset (°C)
PLA_CRITICAL_TEMP_C = 55.0                  # Stage 3 critical alert / Auto-E-Stop threshold (°C)

# Characteristic exponential conduction decay length along the PLA mount cantilever (mm)
PLA_THERMAL_DECAY_MM = 22.0

# Live plot point caps (full 50 Hz dataset is always archived losslessly in full_log)
LIVE_TIME_WINDOW_SAMPLES = 150              # ~3 seconds of rolling 50 Hz time-series data
LIVE_SWEEP_MAX_POINTS = 250                 # Preserves all prior throttle steps without SVG slowdown
DEFAULT_MAX_FACES_PER_PART = 3500           # Keeps 3D STL/OBJ geometry lightweight for smooth WebGL orbit

# Persistent rig configuration file & saved CAD asset cache folder stored alongside this script
APP_DIR = os.path.dirname(os.path.abspath(__file__))
RIG_CONFIG_PATH = os.path.join(APP_DIR, "rig_config.json")
SAVED_CAD_DIR = os.path.join(APP_DIR, "saved_cad")

# Built-In BLDC Motor Profile Database (datasheet-backed thermal, electrical, & aerodynamic parameters).
MOTOR_PRESETS = {
    "A2212_1000KV": {
        "label": "A2212 1000KV (1045 Prop, 3S/12V) — Default",
        "short_name": "A2212 1000KV",
        "kv": 1000,
        "recommended_prop": "1045",
        "r_25_ohm": 0.120,
        "c_stator_J_K": 14.0,
        "c_bell_J_K": 10.5,
        "r_gap_K_W": 1.8,
        "r_mount_K_W": 8.5,
        "area_bell_m2": 0.0023,
        "bell_radius_mm": 13.75,
        "bell_height_mm": 20.0,
        "default_max_current_A": 18.0,
        "nominal_voltage_V": 12.15,
        "min_voltage_V": 10.5,
        "sim_max_thrust_g": 860.0,
        "sim_max_current_A": 15.8,
    },
    "A2212_1400KV": {
        "label": "A2212 1400KV (8045 Prop, 3S/12V)",
        "short_name": "A2212 1400KV",
        "kv": 1400,
        "recommended_prop": "8045",
        "r_25_ohm": 0.085,
        "c_stator_J_K": 13.5,
        "c_bell_J_K": 10.5,
        "r_gap_K_W": 1.8,
        "r_mount_K_W": 8.5,
        "area_bell_m2": 0.0023,
        "bell_radius_mm": 13.75,
        "bell_height_mm": 20.0,
        "default_max_current_A": 20.0,
        "nominal_voltage_V": 12.15,
        "min_voltage_V": 10.5,
        "sim_max_thrust_g": 920.0,
        "sim_max_current_A": 17.5,
    },
    "EMAX_2207_2400KV": {
        "label": "2207 2400KV High-KV Outrunner (5045 Prop, 3S–4S)",
        "short_name": "2207 2400KV",
        "kv": 2400,
        "recommended_prop": "5045",
        "r_25_ohm": 0.055,
        "c_stator_J_K": 12.0,
        "c_bell_J_K": 9.0,
        "r_gap_K_W": 1.6,
        "r_mount_K_W": 7.5,
        "area_bell_m2": 0.0020,
        "bell_radius_mm": 13.8,
        "bell_height_mm": 18.0,
        "default_max_current_A": 28.0,
        "nominal_voltage_V": 14.8,
        "min_voltage_V": 12.0,
        "sim_max_thrust_g": 1150.0,
        "sim_max_current_A": 24.0,
    },
    "X2216_880KV": {
        "label": "2216 880KV Medium-Lift (1147 Prop, 3S–4S)",
        "short_name": "2216 880KV",
        "kv": 880,
        "recommended_prop": "1147",
        "r_25_ohm": 0.095,
        "c_stator_J_K": 18.5,
        "c_bell_J_K": 13.5,
        "r_gap_K_W": 1.6,
        "r_mount_K_W": 7.8,
        "area_bell_m2": 0.0029,
        "bell_radius_mm": 14.0,
        "bell_height_mm": 26.0,
        "default_max_current_A": 24.0,
        "nominal_voltage_V": 14.8,
        "min_voltage_V": 12.2,
        "sim_max_thrust_g": 1280.0,
        "sim_max_current_A": 20.5,
    },
    "MN5010_360KV": {
        "label": "5010 360KV High-Torque eVTOL Pancake (1555 Prop, 4S–6S)",
        "short_name": "5010 360KV",
        "kv": 360,
        "recommended_prop": "1555",
        "r_25_ohm": 0.075,
        "c_stator_J_K": 32.0,
        "c_bell_J_K": 26.0,
        "r_gap_K_W": 1.3,
        "r_mount_K_W": 6.5,
        "area_bell_m2": 0.0052,
        "bell_radius_mm": 25.0,
        "bell_height_mm": 18.0,
        "default_max_current_A": 22.0,
        "nominal_voltage_V": 16.0,
        "min_voltage_V": 13.2,
        "sim_max_thrust_g": 1640.0,
        "sim_max_current_A": 14.5,
    },
    "CUSTOM": {
        "label": "Custom Motor (Edit Parameters Below)",
        "short_name": "Custom Motor",
        "kv": 1000,
        "recommended_prop": "Custom",
        "r_25_ohm": 0.120,
        "c_stator_J_K": 14.0,
        "c_bell_J_K": 10.5,
        "r_gap_K_W": 1.8,
        "r_mount_K_W": 8.5,
        "area_bell_m2": 0.0023,
        "bell_radius_mm": 13.75,
        "bell_height_mm": 20.0,
        "default_max_current_A": 18.0,
        "nominal_voltage_V": 12.15,
        "min_voltage_V": 10.5,
        "sim_max_thrust_g": 900.0,
        "sim_max_current_A": 16.0,
    },
}

DEFAULT_RIG_CONFIG = {
    "serial_port": "COM6",
    "baud_rate": 115200,
    "mqtt_ip": "127.0.0.1",
    "mqtt_port": 1883,
    "cal_factor": 1.0,
    "ambient_temp_c": 25.0,
    "cad_units": "mm",
    "optimize_mesh": True,
    "motor_rot": [90.0, 0.0, 0.0],
    "motor_off": [0.0, 0.0, 0.0],
    "mount_rot": [0.0, 0.0, 0.0],
    "mount_off": [0.0, 0.0, 0.0],
    "auto_protect": True,
    "max_current_A": 18.0,
    "min_voltage_V": 10.5,
    "heartbeat_timeout_s": 1.5,
    "anomaly_threshold_pct": 5.0,
    "filter_mode": "Raw",
    "filter_window": 9,
    "motor_key": "A2212_1000KV",
    "custom_motor": dict(MOTOR_PRESETS["CUSTOM"]),
    "motor_cad_file": "",           # Relative path under saved_cad/ for auto-restoring uploaded motor STL/OBJ
    "motor_cad_name": "",           # Original uploaded motor CAD filename shown in UI
    "mount_cad_file": "",           # Relative path under saved_cad/ for auto-restoring uploaded mount STL/OBJ
    "mount_cad_name": "",           # Original uploaded PLA mount CAD filename shown in UI
}

# Explicit 15-stop Ansys/Google Turbo colorscale array.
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
# 2. PERSISTENT RIG PRESETS, FILTERING & CALIBRATION HELPERS
# ==========================================
def load_rig_config(path: str = RIG_CONFIG_PATH) -> dict:
    """Loads saved rig presets (COM, calibration, watchdogs, 6-DOF CAD offsets) with safe defaults."""
    cfg = json.loads(json.dumps(DEFAULT_RIG_CONFIG))
    if os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                saved = json.load(f)
            if isinstance(saved, dict):
                for k, default_v in DEFAULT_RIG_CONFIG.items():
                    if k in saved and saved[k] is not None:
                        cfg[k] = saved[k]
        except Exception:
            pass
    return cfg


def save_rig_config(cfg: dict, path: str = RIG_CONFIG_PATH) -> None:
    """Atomically persists current rig configuration to rig_config.json so settings survive restarts."""
    clean = {}
    for k, default_v in DEFAULT_RIG_CONFIG.items():
        clean[k] = cfg.get(k, default_v)
    parent_dir = os.path.dirname(os.path.abspath(path))
    os.makedirs(parent_dir, exist_ok=True)
    tmp_path = f"{path}.tmp"
    with open(tmp_path, "w", encoding="utf-8") as f:
        json.dump(clean, f, indent=2)
    os.replace(tmp_path, path)


def save_cad_asset(role: str, orig_name: str, file_bytes: bytes, cad_dir: str = SAVED_CAD_DIR) -> tuple:
    """
    Saves an uploaded Motor or PLA Mount CAD file (.stl / .obj) into saved_cad/ so the 3D thermal
    twin reloads the exact same CAD models automatically on the next launch.
    Returns (relative_path_str, normalized_ext).
    """
    if role not in ("motor", "mount"):
        raise ValueError(f"Unsupported CAD asset role: {role}")
    ext = orig_name.rsplit(".", 1)[-1].lower() if "." in orig_name else "stl"
    if ext not in ("stl", "obj"):
        ext = "stl"

    os.makedirs(cad_dir, exist_ok=True)
    # Remove any older cached extension for the same role (e.g., old .stl replaced by new .obj)
    for old_ext in ("stl", "obj"):
        old_path = os.path.join(cad_dir, f"saved_{role}.{old_ext}")
        if os.path.exists(old_path):
            try:
                os.remove(old_path)
            except OSError:
                pass

    dest_path = os.path.join(cad_dir, f"saved_{role}.{ext}")
    tmp_path = f"{dest_path}.tmp"
    with open(tmp_path, "wb") as f:
        f.write(file_bytes)
    os.replace(tmp_path, dest_path)

    base_dir = os.path.dirname(os.path.abspath(cad_dir))
    rel_path = os.path.relpath(dest_path, base_dir).replace("\\", "/")
    return rel_path, ext


def clear_saved_cad_assets(cad_dir: str = SAVED_CAD_DIR) -> None:
    """Deletes cached uploaded CAD files from saved_cad/ so the app reverts to fallback/local STLs."""
    if not os.path.isdir(cad_dir):
        return
    for role in ("motor", "mount"):
        for ext in ("stl", "obj"):
            p = os.path.join(cad_dir, f"saved_{role}.{ext}")
            if os.path.exists(p):
                try:
                    os.remove(p)
                except OSError:
                    pass


def resolve_motor_profile(motor_key: str, custom_overrides: dict = None) -> dict:
    """Returns a clean copy of the selected BLDC motor profile, merging custom parameters when key == 'CUSTOM'."""
    key = motor_key if motor_key in MOTOR_PRESETS else "A2212_1000KV"
    prof = dict(MOTOR_PRESETS[key])
    if key == "CUSTOM" and isinstance(custom_overrides, dict):
        for k, v in custom_overrides.items():
            if k in prof and v is not None:
                prof[k] = v
    return prof


def apply_thrust_filter(values: np.ndarray, mode: str = "Raw", window: int = 9) -> np.ndarray:
    """Applies optional digital low-pass smoothing (Moving Average or Savitzky-Golay) to thrust telemetry."""
    arr = np.asarray(values, dtype=np.float64)
    n = len(arr)
    if n < 3 or mode == "Raw":
        return arr

    w = max(3, int(window))
    if w % 2 == 0:
        w += 1
    if w > n:
        w = n if (n % 2 == 1) else max(3, n - 1)
    if w < 3:
        return arr

    finite_mask = np.isfinite(arr)
    if not np.all(finite_mask):
        if np.any(finite_mask):
            idx = np.arange(n)
            arr = np.interp(idx, idx[finite_mask], arr[finite_mask])
        else:
            return np.zeros_like(arr)

    if mode == "Moving Average":
        pad = w // 2
        padded = np.pad(arr, (pad, pad), mode="edge")
        kernel = np.ones(w, dtype=np.float64) / float(w)
        return np.convolve(padded, kernel, mode="valid")

    if mode == "Savitzky-Golay":
        polyorder = min(2, w - 1)
        if HAS_SCIPY:
            return savgol_filter(arr, window_length=w, polyorder=polyorder, mode="interp")
        pad = w // 2
        padded = np.pad(arr, (pad, pad), mode="edge")
        ramp = np.concatenate([np.arange(1, pad + 2), np.arange(pad, 0, -1)]).astype(np.float64)
        ramp /= ramp.sum()
        return np.convolve(padded, ramp, mode="valid")

    return arr


def compute_vibration_std_g(raw_thrust_g: np.ndarray, window: int = 25) -> float:
    """Estimates high-frequency mechanical vibration amplitude (±g std dev) after linear detrending."""
    arr = np.asarray(raw_thrust_g, dtype=np.float64)
    if len(arr) < 5:
        return 0.0
    seg = arr[-min(len(arr), max(5, int(window))):]
    seg = seg[np.isfinite(seg)]
    if len(seg) < 5:
        return 0.0
    x = np.arange(len(seg), dtype=np.float64)
    slope, intercept = np.polyfit(x, seg, 1)
    residual = seg - (slope * x + intercept)
    return float(np.std(residual))


def compute_guided_cal_factor(current_cal: float, measured_thrust_g: float, known_mass_g: float) -> float:
    """Computes exact polarity-corrected HX711 calibration scalar from a known reference weight."""
    if abs(known_mass_g) < 1e-3:
        raise ValueError("Reference mass must be greater than 0 g.")
    if abs(measured_thrust_g) < 0.5:
        raise ValueError("Measured thrust is too close to 0 g — place the calibration weight on the mount first.")
    base_cal = float(current_cal) if abs(float(current_cal)) > 1e-6 else 1.0
    return round(base_cal * (float(measured_thrust_g) / float(known_mass_g)), 4)


def parse_telemetry_csv_bytes(file_bytes: bytes) -> list:
    """Parses an uploaded DEP telemetry CSV for 50 Hz CSV Replay or Multi-Run A/B Baseline Overlay."""
    df = pd.read_csv(io.BytesIO(file_bytes))
    required = {"pwm", "thrust_g"}
    missing = required - set(df.columns)
    if missing:
        raise ValueError(f"CSV is missing required columns: {', '.join(sorted(missing))}")

    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=["pwm", "thrust_g"])
    if len(df) == 0:
        raise ValueError("CSV contains zero valid numeric rows.")

    records = []
    for idx, row in df.iterrows():
        pwm = int(float(row["pwm"]))
        thrust_g = float(row["thrust_g"])
        voltage = float(row["voltage"]) if "voltage" in df.columns and pd.notna(row["voltage"]) else 12.0
        current_A = float(row["current_A"]) if "current_A" in df.columns and pd.notna(row["current_A"]) else 0.0
        power_W = float(row["power_W"]) if "power_W" in df.columns and pd.notna(row["power_W"]) else (voltage * current_A)
        eff = (
            float(row["efficiency_g_W"])
            if "efficiency_g_W" in df.columns and pd.notna(row["efficiency_g_W"])
            else (thrust_g / power_W if power_W > 0.5 else 0.0)
        )
        time_s = float(row["time_s"]) if "time_s" in df.columns and pd.notna(row["time_s"]) else (len(records) * 0.02)
        records.append({
            "time_s": time_s,
            "thrust_g": thrust_g,
            "voltage": voltage,
            "current_A": current_A,
            "power_W": power_W,
            "pwm": pwm,
            "efficiency_g_W": eff,
        })
    return records


def build_baseline_curves(baseline_records: list) -> dict:
    """Aggregates a baseline CSV run into smooth binned Thrust(PWM) and Efficiency(PWM) curves."""
    if not baseline_records:
        return {"pwm_thr": [], "thr": [], "pwm_eff": [], "eff": []}

    df = pd.DataFrame(baseline_records)
    df["pwm_bin"] = (np.round(df["pwm"] / 10.0) * 10).astype(int)
    thr_grp = df.groupby("pwm_bin", as_index=False)["thrust_g"].mean().sort_values("pwm_bin")

    df_eff = df[df["power_W"] > 1.0]
    if len(df_eff) > 0:
        eff_grp = df_eff.groupby("pwm_bin", as_index=False)["efficiency_g_W"].mean().sort_values("pwm_bin")
        pwm_eff = eff_grp["pwm_bin"].astype(float).tolist()
        eff_vals = np.round(eff_grp["efficiency_g_W"].to_numpy(), 2).tolist()
    else:
        pwm_eff, eff_vals = [], []

    return {
        "pwm_thr": thr_grp["pwm_bin"].astype(float).tolist(),
        "thr": np.round(thr_grp["thrust_g"].to_numpy(), 1).tolist(),
        "pwm_eff": pwm_eff,
        "eff": eff_vals,
    }


# ==========================================
# 3. PHYSICS MODEL (LPTN) & 50 Hz BACKGROUND ENGINE
# ==========================================
class BLDCThermalModel:
    """Real-time 2-node Lumped-Parameter Thermal Network (LPTN) parameterized for any BLDC motor."""
    def __init__(self, t_amb_C: float = 25.0, motor_profile: dict = None):
        self.t_amb = float(t_amb_C)
        self.t_stator = float(t_amb_C)
        self.t_bell = float(t_amb_C)
        self.t_mount = float(t_amb_C)
        self.alpha_cu = 0.00393
        self.motor_name = "A2212 1000KV"
        self.apply_motor_profile(motor_profile or MOTOR_PRESETS["A2212_1000KV"])

    def apply_motor_profile(self, profile: dict):
        """Re-parameterizes all electrical and thermal ODE constants for the selected motor under test."""
        self.motor_name = str(profile.get("short_name", "BLDC Motor"))
        self.r_25 = max(0.005, float(profile.get("r_25_ohm", 0.12)))
        self.c_stator = max(1.0, float(profile.get("c_stator_J_K", 14.0)))
        self.c_bell = max(1.0, float(profile.get("c_bell_J_K", 10.5)))
        self.r_gap = max(0.1, float(profile.get("r_gap_K_W", 1.8)))
        self.r_mount = max(0.5, float(profile.get("r_mount_K_W", 8.5)))
        self.area_bell = max(0.0002, float(profile.get("area_bell_m2", 0.0023)))

    def reset(self, t_amb_C=None):
        if t_amb_C is not None:
            self.t_amb = float(t_amb_C)
        self.t_stator = self.t_amb
        self.t_bell = self.t_amb
        self.t_mount = self.t_amb

    def step(self, current_A: float, power_W: float, thrust_g: float, dt_s: float):
        if dt_s <= 0.0 or dt_s > 1.0:
            return

        r_eff_ohm = self.r_25 * (1.0 + self.alpha_cu * (self.t_stator - 25.0))
        p_loss_W = (max(current_A, 0.0) ** 2) * r_eff_ohm + 0.05 * max(power_W, 0.0)
        h_conv_W_m2K = 12.0 + 4.5 * np.sqrt(max(thrust_g, 0.0))

        q_stator_to_bell_W = (self.t_stator - self.t_bell) / self.r_gap
        q_stator_to_mount_W = (self.t_stator - self.t_amb) / self.r_mount
        q_conv_bell_W = h_conv_W_m2K * self.area_bell * (self.t_bell - self.t_amb)

        self.t_stator += ((p_loss_W - q_stator_to_bell_W - q_stator_to_mount_W) / self.c_stator) * dt_s
        self.t_bell += ((q_stator_to_bell_W - q_conv_bell_W) / self.c_bell) * dt_s
        self.t_mount = self.t_amb + 0.45 * (self.t_stator - self.t_amb)


class TelemetryEngine:
    """Thread-safe 50 Hz background cyber-physical acquisition, simulation, replay, & safety engine."""
    def __init__(self, t_amb_C: float = 25.0):
        self._data_lock = threading.Lock()
        self._serial_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None

        self.ser = None
        self.mqtt_client = None
        self.mqtt_connected = False

        self.source_mode = "hardware"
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
        self.mission_type = "none"
        self.mission_start_time = 0.0
        self.sweep_steps = []
        self.sweep_hold_s = 3.0
        self.mission_status_label = "Idle"

        self.auto_protect = True
        self.max_current_A = 18.0
        self.min_voltage_V = 10.5
        self.heartbeat_timeout_s = 1.5
        self.derating_active = False
        self.watchdog_alert = None
        self._last_rx_wall_time = None

        self.replay_records = []
        self.replay_filename = ""
        self.replay_speed = 1.0
        self.replay_loop = False
        self._replay_idx = 0

        self.data_buffer = collections.deque(maxlen=LIVE_TIME_WINDOW_SAMPLES)
        self.full_log = []
        self.event_log = collections.deque(maxlen=100)
        self.start_millis = None
        self.last_thermal_time = None
        self.motor_key = "A2212_1000KV"
        self.motor_profile = dict(MOTOR_PRESETS["A2212_1000KV"])
        self.thermal_model = BLDCThermalModel(t_amb_C=t_amb_C, motor_profile=self.motor_profile)

        self.ansys_data = {
            "rom_temp_c": 0.0,
            "rom_predicted_thrust": 0.0,
            "rom_status": "Waiting...",
        }

        self._recent_rx_times = collections.deque(maxlen=60)
        self.rx_hz = 0.0
        self.last_error = None
        self.notice = None
        self._rng = np.random.default_rng(42)

    def log_event(self, level: str, message: str):
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        with self._data_lock:
            self.event_log.appendleft({"time": ts, "level": level, "message": message})

    def probe_serial(self, port: str, baud: int):
        with self._serial_lock:
            test_ser = serial.Serial()
            test_ser.port = port
            test_ser.baudrate = int(baud)
            test_ser.timeout = 0.1
            test_ser.setDTR(False)
            test_ser.setRTS(False)
            test_ser.open()
            test_ser.close()
            self.serial_port = port
            self.baud_rate = int(baud)
            self.is_connected = True
            self.last_error = None
        self.log_event("INFO", f"Verified ESP32 serial link on {port} @ {baud} baud.")

    def set_source_mode(self, mode: str):
        with self._data_lock:
            self.source_mode = mode

    def set_target_pwm(self, pwm: int):
        with self._data_lock:
            self.target_pwm = int(np.clip(int(pwm), 1000, 2000))

    def set_cal_factor(self, cal: float):
        with self._data_lock:
            self.cal_factor = float(cal)

    def set_ambient_temp(self, t_amb_C: float):
        with self._data_lock:
            self.thermal_model.t_amb = float(t_amb_C)

    def set_motor_profile(self, motor_key: str, profile: dict, sync_limits: bool = False):
        prof = dict(profile)
        with self._data_lock:
            self.motor_key = str(motor_key)
            self.motor_profile = prof
            self.thermal_model.apply_motor_profile(prof)
            if sync_limits:
                self.max_current_A = max(1.0, float(prof.get("default_max_current_A", self.max_current_A)))
                self.min_voltage_V = max(0.0, float(prof.get("min_voltage_V", self.min_voltage_V)))
        self.log_event(
            "INFO",
            f"Motor Under Test set to '{prof.get('short_name', motor_key)}' "
            f"(KV={prof.get('kv', 1000)}, R25={prof.get('r_25_ohm', 0.12):.3f} Ω, "
            f"C_s={prof.get('c_stator_J_K', 14.0):.1f} J/K).",
        )

    def get_motor_profile(self) -> dict:
        with self._data_lock:
            return dict(self.motor_profile)

    def set_safety_limits(self, auto_protect: bool, max_current_A: float, min_voltage_V: float, heartbeat_timeout_s: float):
        with self._data_lock:
            self.auto_protect = bool(auto_protect)
            self.max_current_A = max(1.0, float(max_current_A))
            self.min_voltage_V = max(0.0, float(min_voltage_V))
            self.heartbeat_timeout_s = max(0.3, float(heartbeat_timeout_s))

    def load_replay_records(self, records: list, filename: str):
        with self._data_lock:
            self.replay_records = list(records)
            self.replay_filename = filename
            self._replay_idx = 0
        self.log_event("INFO", f"Loaded CSV replay file '{filename}' ({len(records):,} rows).")

    def set_replay_options(self, speed: float, loop: bool):
        with self._data_lock:
            self.replay_speed = max(0.25, float(speed))
            self.replay_loop = bool(loop)

    def reset_thermal(self, t_amb_C: float):
        with self._data_lock:
            self.thermal_model.reset(float(t_amb_C))
            self.last_thermal_time = None
            self.derating_active = False
        self.log_event("INFO", f"Thermal LPTN nodes reset to {float(t_amb_C):.1f}°C.")

    def request_tare(self):
        with self._data_lock:
            self._pending_tare = True
        self.log_event("INFO", "HX711 scale tare command queued.")

    def start_mission(self):
        with self._data_lock:
            if self.is_running:
                self.mission_active = True
                self.mission_type = "hover"
                self.mission_start_time = time.time()
                self.mission_status_label = "🟢 Hover Cycle Active"
                self._last_sent_pwm = None
        self.log_event("INFO", "Started 22s Autonomous Hover Cycle (1200->1800->1500->1200->1000 µs).")

    def start_custom_sweep(self, start_pwm: int, end_pwm: int, step_pwm: int, hold_s: float):
        s_pwm = int(np.clip(int(start_pwm), 1000, 2000))
        e_pwm = int(np.clip(int(end_pwm), 1000, 2000))
        step = max(10, abs(int(step_pwm)))
        hold = max(0.5, float(hold_s))

        if e_pwm >= s_pwm:
            steps = list(range(s_pwm, e_pwm + 1, step))
            if steps[-1] != e_pwm:
                steps.append(e_pwm)
        else:
            steps = list(range(s_pwm, e_pwm - 1, -step))
            if steps[-1] != e_pwm:
                steps.append(e_pwm)

        with self._data_lock:
            if self.is_running:
                self.sweep_steps = steps
                self.sweep_hold_s = hold
                self.mission_active = True
                self.mission_type = "sweep"
                self.mission_start_time = time.time()
                self.mission_status_label = f"🟢 Step Sweep ({len(steps)} steps)"
                self._last_sent_pwm = None
        self.log_event("INFO", f"Started Custom Step Sweep: {s_pwm}→{e_pwm} µs (Δ{step} µs, {hold:.1f}s/step, {len(steps)} steps).")

    def clear_data(self, t_amb_C: float):
        with self._data_lock:
            self.data_buffer.clear()
            self.full_log.clear()
            self.start_millis = None
            self.last_thermal_time = None
            self._recent_rx_times.clear()
            self.rx_hz = 0.0
            self.derating_active = False
            self.watchdog_alert = None
            self._replay_idx = 0
            self.thermal_model.reset(float(t_amb_C))
        self.log_event("INFO", "Cleared live telemetry window and full run log.")

    def start(self, port: str, baud: int, mqtt_ip: str, mqtt_port: int, source_mode: str = "hardware"):
        if self.is_running and self._thread is not None and self._thread.is_alive():
            return

        self.source_mode = source_mode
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
            self.derating_active = False
            self.watchdog_alert = None
            self._last_rx_wall_time = None
            self._replay_idx = 0

        self._stop_event.clear()
        self.is_running = True
        self._thread = threading.Thread(target=self._worker_loop, name="DEP_50Hz_Engine", daemon=True)
        self._thread.start()
        self.log_event("INFO", f"Started 50 Hz Telemetry Engine in '{source_mode.upper()}' mode.")

    def stop(self):
        was_running = self.is_running
        self.is_running = False
        self.mission_active = False
        self.mission_type = "none"
        self.mission_status_label = "Idle"
        self.derating_active = False
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.2)
        self._close_serial()
        self._disconnect_mqtt()
        if was_running:
            self.log_event("INFO", "Stopped Telemetry Engine link.")

    def emergency_stop(self, reason: str = "Manual Operator E-STOP"):
        with self._data_lock:
            self.target_pwm = 1000
            self.mission_active = False
            self.mission_type = "none"
            self.mission_status_label = "🚨 E-STOPPED"
            self.estop_triggered = True
            self.derating_active = False
            self.is_running = False
            self.watchdog_alert = reason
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

        if self._thread is not None and self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=0.8)
        self._close_serial()
        self._disconnect_mqtt()
        self.log_event("CRITICAL", f"E-STOP DISARM (1000 µs): {reason}")
        return err_msg

    def _trigger_internal_watchdog(self, reason: str):
        with self._data_lock:
            self.target_pwm = 1000
            self.mission_active = False
            self.mission_type = "none"
            self.mission_status_label = "🚨 Auto-Disarmed"
            self.estop_triggered = True
            self.derating_active = False
            self.watchdog_alert = reason
            self.is_running = False
        if self.source_mode == "hardware":
            try:
                self._send_serial_cmd(1000, self.cal_factor, 0)
            except Exception:
                pass
        self._stop_event.set()
        self.log_event("CRITICAL", f"AUTO-PROTECT TRIP: {reason}")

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

    def _send_serial_cmd(self, pwm: int, cal: float, tare: int):
        with self._serial_lock:
            if self.ser is not None and self.ser.is_open:
                cmd = {"pwm": int(pwm), "cal": float(cal), "tare": int(tare)}
                self.ser.write((json.dumps(cmd) + "\n").encode())
                self.ser.flush()

    def _compute_command_pwm(self) -> tuple:
        with self._data_lock:
            mission_on = self.mission_active
            m_type = self.mission_type
            m_t0 = self.mission_start_time
            sweep_steps = list(self.sweep_steps)
            sweep_hold = self.sweep_hold_s
            desired_pwm = self.target_pwm
            desired_cal = self.cal_factor
            tare_flag = 1 if self._pending_tare else 0
            self._pending_tare = False
            auto_prot = self.auto_protect
            t_mount = self.thermal_model.t_mount
            was_derating = self.derating_active

        if mission_on:
            elapsed_s = time.time() - m_t0
            if m_type == "hover":
                if elapsed_s < 5.0:
                    desired_pwm = 1200
                elif elapsed_s < 8.0:
                    desired_pwm = 1800
                elif elapsed_s < 18.0:
                    desired_pwm = 1500
                elif elapsed_s < 22.0:
                    desired_pwm = 1200
                else:
                    desired_pwm = 1000
                    with self._data_lock:
                        self.mission_active = False
                        self.mission_type = "none"
                        self.mission_status_label = "Idle"
                        self.target_pwm = 1000
                    self.log_event("INFO", "Autonomous 22s Hover Cycle completed cleanly.")
            elif m_type == "sweep" and sweep_steps:
                step_idx = int(elapsed_s // sweep_hold)
                if step_idx < len(sweep_steps):
                    desired_pwm = sweep_steps[step_idx]
                    with self._data_lock:
                        self.mission_status_label = f"🟢 Sweep {step_idx + 1}/{len(sweep_steps)} ({desired_pwm} µs)"
                else:
                    desired_pwm = 1000
                    with self._data_lock:
                        self.mission_active = False
                        self.mission_type = "none"
                        self.mission_status_label = "Idle"
                        self.target_pwm = 1000
                    self.log_event("INFO", "Custom Step Sweep completed — motor disarmed (1000 µs).")

        now_derating = False
        if auto_prot and t_mount >= PLA_DERATE_TEMP_C and desired_pwm > 1200:
            frac = float(np.clip((t_mount - PLA_DERATE_TEMP_C) / max(PLA_CRITICAL_TEMP_C - PLA_DERATE_TEMP_C, 0.5), 0.0, 1.0))
            max_safe_pwm = int(round(1600.0 - 400.0 * frac))
            if desired_pwm > max_safe_pwm:
                desired_pwm = max_safe_pwm
                now_derating = True

        if now_derating != was_derating:
            with self._data_lock:
                self.derating_active = now_derating
            if now_derating:
                self.log_event("WARN", f"Thermal Derating ACTIVE (PLA Mount {t_mount:.1f}°C >= {PLA_DERATE_TEMP_C:.0f}°C) — PWM capped to {desired_pwm} µs.")
            else:
                self.log_event("INFO", "Thermal Derating cleared — mount temperature stabilized.")

        return int(desired_pwm), float(desired_cal), int(tare_flag)

    def _ingest_sample(self, time_ms: float, thrust_g: float, voltage_V: float, current_A: float, power_W: float, pwm: int, raw_line: str = None):
        if raw_line and self.mqtt_connected and self.mqtt_client is not None:
            self.mqtt_client.publish("evtol/rotor1/telemetry", raw_line)

        now_wall = time.time()
        now_s = float(time_ms) / 1000.0
        eff_g_W = thrust_g / power_W if power_W > 0.5 else 0.0

        trip_reason = None
        with self._data_lock:
            self._last_rx_wall_time = now_wall
            if self.last_thermal_time is not None:
                dt_s = now_s - self.last_thermal_time
                self.thermal_model.step(current_A, power_W, thrust_g, dt_s)
            self.last_thermal_time = now_s

            if self.start_millis is None:
                self.start_millis = time_ms

            time_s = (time_ms - self.start_millis) / 1000.0
            tm = self.thermal_model
            sample = {
                "time_s": round(time_s, 3),
                "thrust_g": round(thrust_g, 2),
                "voltage": round(voltage_V, 3),
                "current_A": round(current_A, 3),
                "power_W": round(power_W, 2),
                "pwm": int(pwm),
                "efficiency_g_W": round(eff_g_W, 3),
                "stator_temp_c": round(tm.t_stator, 2),
                "bell_temp_c": round(tm.t_bell, 2),
                "mount_temp_c": round(tm.t_mount, 2),
                "motor_type": self.motor_profile.get("short_name", self.motor_key),
            }
            self.data_buffer.append(sample)
            self.full_log.append(sample)

            self._recent_rx_times.append(now_wall)
            if len(self._recent_rx_times) >= 5:
                span_s = self._recent_rx_times[-1] - self._recent_rx_times[0]
                if span_s > 0:
                    self.rx_hz = (len(self._recent_rx_times) - 1) / span_s

            if self.auto_protect and self.source_mode != "replay":
                if tm.t_mount >= PLA_CRITICAL_TEMP_C:
                    trip_reason = f"PLA Mount Critical Over-Temp ({tm.t_mount:.1f}°C >= {PLA_CRITICAL_TEMP_C:.0f}°C)"
                elif current_A > self.max_current_A:
                    trip_reason = f"Over-Current Cutout ({current_A:.2f} A > {self.max_current_A:.1f} A limit)"
                elif pwm > 1050 and 1.0 < voltage_V < self.min_voltage_V:
                    trip_reason = f"12V SMPS Brownout Cutout ({voltage_V:.2f} V < {self.min_voltage_V:.1f} V under load)"

        if trip_reason:
            self._trigger_internal_watchdog(trip_reason)

    def _worker_loop(self):
        if self.source_mode == "simulator":
            self._simulator_loop()
        elif self.source_mode == "replay":
            self._replay_loop()
        else:
            self._hardware_io_loop()

    def _simulator_loop(self):
        sim_t_ms = 0.0
        actual_pwm = 1000.0
        try:
            while not self._stop_event.is_set() and self.is_running:
                t_loop_start = time.perf_counter()
                desired_pwm, _, _ = self._compute_command_pwm()
                self._last_sent_pwm = desired_pwm

                with self._data_lock:
                    mp = dict(self.motor_profile)
                m_name = str(mp.get("short_name", "BLDC Motor"))
                max_thr_g = max(50.0, float(mp.get("sim_max_thrust_g", 860.0)))
                max_cur_A = max(1.0, float(mp.get("sim_max_current_A", 15.8)))
                nom_v_V = max(5.0, float(mp.get("nominal_voltage_V", 12.15)))
                self.notice = f"🧪 Running 50 Hz Synthetic Simulator — Motor: {m_name} ({mp.get('kv', 1000)} KV)."

                actual_pwm += (desired_pwm - actual_pwm) * 0.25
                u = max(0.0, (actual_pwm - 1000.0) / 1000.0)

                base_thrust_g = (0.95 * max_thr_g) * (u ** 2) + (0.05 * max_thr_g) * u if u > 0.01 else 0.0
                vib_sigma_g = 0.35 + (0.0055 * max_thr_g) * (u ** 1.6)
                thrust_g = max(0.0, base_thrust_g + float(self._rng.normal(0.0, vib_sigma_g)))

                current_A = (0.18 + max_cur_A * (u ** 2.15) + float(self._rng.normal(0.0, 0.06))) if u > 0.01 else 0.08
                current_A = max(0.0, current_A)
                voltage_V = nom_v_V - 0.045 * current_A + float(self._rng.normal(0.0, 0.015))
                power_W = voltage_V * current_A

                self._ingest_sample(sim_t_ms, thrust_g, voltage_V, current_A, power_W, int(round(actual_pwm)))
                sim_t_ms += 20.0

                elapsed = time.perf_counter() - t_loop_start
                time.sleep(max(0.001, 0.02 - elapsed))
        finally:
            self.is_running = False

    def _replay_loop(self):
        with self._data_lock:
            recs = list(self.replay_records)
            fname = self.replay_filename
        if not recs:
            self.last_error = "No CSV file loaded for replay. Upload a telemetry CSV in ⚙️ ESP32 & Demo first."
            self.is_running = False
            return

        self.notice = f"📼 Replaying '{fname}' ({len(recs):,} samples)."
        try:
            while not self._stop_event.is_set() and self.is_running:
                with self._data_lock:
                    idx = self._replay_idx
                    speed = self.replay_speed
                    loop_on = self.replay_loop

                if idx >= len(recs):
                    if loop_on:
                        with self._data_lock:
                            self._replay_idx = 0
                            self.start_millis = None
                            self.last_thermal_time = None
                        idx = 0
                    else:
                        self.log_event("INFO", f"CSV Replay finished ({len(recs):,} samples).")
                        break

                rec = recs[idx]
                self._last_sent_pwm = int(rec["pwm"])
                self._ingest_sample(
                    time_ms=float(rec["time_s"]) * 1000.0,
                    thrust_g=float(rec["thrust_g"]),
                    voltage_V=float(rec["voltage"]),
                    current_A=float(rec["current_A"]),
                    power_W=float(rec["power_W"]),
                    pwm=int(rec["pwm"]),
                )
                with self._data_lock:
                    self._replay_idx = idx + 1

                if idx + 1 < len(recs):
                    dt_raw = float(recs[idx + 1]["time_s"]) - float(rec["time_s"])
                    dt_wait = dt_raw if (0.002 <= dt_raw <= 0.5) else 0.02
                else:
                    dt_wait = 0.02
                time.sleep(max(0.002, dt_wait / speed))
        finally:
            self.is_running = False

    def _hardware_io_loop(self):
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
                    desired_pwm, desired_cal, tare_flag = self._compute_command_pwm()

                    if (
                        self._last_sent_pwm != desired_pwm
                        or self._last_sent_cal != desired_cal
                        or tare_flag == 1
                    ):
                        self._send_serial_cmd(desired_pwm, desired_cal, tare_flag)
                        self._last_sent_pwm = desired_pwm
                        self._last_sent_cal = desired_cal

                    raw_line = b""
                    with self._serial_lock:
                        if self.ser is not None and self.ser.is_open:
                            if self.ser.in_waiting > 2048:
                                self.ser.reset_input_buffer()
                            raw_line = self.ser.readline()

                    line = raw_line.decode("utf-8", errors="ignore").strip()
                    if line:
                        payload = json.loads(line)
                        self._ingest_sample(
                            time_ms=float(payload["time"]),
                            thrust_g=float(payload["thrust_g"]),
                            voltage_V=float(payload["voltage"]),
                            current_A=float(payload["current_A"]),
                            power_W=float(payload["power_W"]),
                            pwm=int(payload["pwm"]),
                            raw_line=line,
                        )
                    else:
                        with self._data_lock:
                            hb_active = self.auto_protect and (self._last_rx_wall_time is not None)
                            hb_age_s = (time.time() - self._last_rx_wall_time) if self._last_rx_wall_time else 0.0
                            hb_lim_s = self.heartbeat_timeout_s
                        if hb_active and hb_age_s > hb_lim_s:
                            self._trigger_internal_watchdog(
                                f"ESP32 Heartbeat Watchdog Lost ({hb_age_s:.1f}s > {hb_lim_s:.1f}s timeout)"
                            )
                            break
                        time.sleep(0.002)

                except (json.JSONDecodeError, KeyError, ValueError):
                    pass

        except Exception as e:
            self.last_error = f"Serial Connection Failed: {e}"
            self.is_running = False
            self.is_connected = False
            self.mission_active = False
            self.log_event("CRITICAL", f"Serial I/O Error: {e}")
        finally:
            self._close_serial()
            self._disconnect_mqtt()

    def get_snapshot(self, max_sweep_points: int = LIVE_SWEEP_MAX_POINTS) -> dict:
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
                "mission_status_label": self.mission_status_label,
                "rx_hz": self.rx_hz,
                "active_pwm": self._last_sent_pwm if self._last_sent_pwm is not None else self.target_pwm,
                "source_mode": self.source_mode,
                "motor_key": self.motor_key,
                "motor_name": self.motor_profile.get("short_name", self.motor_key),
                "is_running": self.is_running,
                "is_connected": self.is_connected,
                "auto_protect": self.auto_protect,
                "derating_active": self.derating_active,
                "watchdog_alert": self.watchdog_alert,
                "events": list(self.event_log)[:15],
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

    def get_event_log_copy(self):
        with self._data_lock:
            return list(self.event_log)


initial_rig_cfg = load_rig_config()
engine = TelemetryEngine(t_amb_C=float(initial_rig_cfg["ambient_temp_c"]))
engine.serial_port = str(initial_rig_cfg["serial_port"])
engine.baud_rate = int(initial_rig_cfg["baud_rate"])
engine.mqtt_ip = str(initial_rig_cfg["mqtt_ip"])
engine.mqtt_port = int(initial_rig_cfg["mqtt_port"])
engine.cal_factor = float(initial_rig_cfg["cal_factor"])
engine.set_safety_limits(
    auto_protect=bool(initial_rig_cfg["auto_protect"]),
    max_current_A=float(initial_rig_cfg["max_current_A"]),
    min_voltage_V=float(initial_rig_cfg["min_voltage_V"]),
    heartbeat_timeout_s=float(initial_rig_cfg["heartbeat_timeout_s"]),
)
_startup_motor_key = str(initial_rig_cfg.get("motor_key", "A2212_1000KV"))
_startup_motor_prof = resolve_motor_profile(_startup_motor_key, initial_rig_cfg.get("custom_motor"))
engine.set_motor_profile(_startup_motor_key, _startup_motor_prof, sync_limits=False)

# Shared latest-config buffer flushed to rig_config.json automatically when the window closes
_latest_rig_cfg = dict(initial_rig_cfg)


def _shutdown_cleanup():
    """Stops 50 Hz hardware/simulator thread and flushes latest rig settings to disk on app exit."""
    try:
        save_rig_config(_latest_rig_cfg)
    except Exception:
        pass
    engine.stop()


app.on_shutdown(_shutdown_cleanup)

# Native Windows Desktop Window Configuration (pywebview + Edge WebView2)
app.native.window_args["resizable"] = True
app.native.window_args["min_size"] = (1200, 720)
app.native.start_args["gui"] = "edgechromium"
app.native.start_args["debug"] = False
app.native.settings["ALLOW_DOWNLOADS"] = True


# ==========================================
# 4. CAD LOADER, AUTO-DECIMATION & THERMAL WEIGHTS
# ==========================================
def _parse_stl_numpy(file_bytes: bytes):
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
    if max_faces <= 0 or len(faces) <= max_faces:
        return verts, faces

    bbox_min = verts.min(axis=0)
    bbox_span = np.maximum(verts.max(axis=0) - bbox_min, 1e-3)
    diag = float(np.linalg.norm(bbox_span))

    best_v, best_f = verts, faces
    lo, hi = diag / 250.0, diag / 10.0
    for _ in range(10):
        cell = 0.5 * (lo + hi)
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


def _autodetect_local_stls(search_roots: list = None):
    """Fallback auto-detection of local motor/mount STL or OBJ files across CWD and script/repo folders."""
    roots = search_roots or [os.getcwd(), APP_DIR, os.path.dirname(APP_DIR)]
    m_bytes, m_ext, m_name = None, "stl", ""
    p_bytes, p_ext, p_name = None, "stl", ""

    motor_rel = ["motor.stl", "motor.obj", os.path.join("3D_Model", "motor.stl"), os.path.join("3D_Model", "motor.obj")]
    mount_rel = [
        "pla_mount.stl", "pla_mount.obj", "Motor Mount.stl", "Motor Mount.obj",
        os.path.join("3D_Model", "Motor Mount.stl"), os.path.join("3D_Model", "Motor Mount.obj"),
    ]

    for root in roots:
        if m_bytes is None:
            for rel in motor_rel:
                cand = os.path.join(root, rel)
                if os.path.isfile(cand):
                    with open(cand, "rb") as f:
                        m_bytes = f.read()
                    m_ext = cand.rsplit(".", 1)[-1].lower()
                    m_name = os.path.basename(cand)
                    break
        if p_bytes is None:
            for rel in mount_rel:
                cand = os.path.join(root, rel)
                if os.path.isfile(cand):
                    with open(cand, "rb") as f:
                        p_bytes = f.read()
                    p_ext = cand.rsplit(".", 1)[-1].lower()
                    p_name = os.path.basename(cand)
                    break
    return m_bytes, m_ext, m_name, p_bytes, p_ext, p_name


def load_persisted_cad_assets(cfg: dict, app_dir: str = APP_DIR, allow_autodetect: bool = True) -> dict:
    """
    Restores saved Motor & PLA Mount CAD files referenced in rig_config.json (under saved_cad/).
    Falls back to local STL/OBJ auto-detection for any slot without a saved uploaded CAD file.
    """
    out = {
        "motor_bytes": None, "motor_ext": "stl", "motor_file": "", "motor_name": "",
        "mount_bytes": None, "mount_ext": "stl", "mount_file": "", "mount_name": "",
    }

    for role in ("motor", "mount"):
        rel_path = str(cfg.get(f"{role}_cad_file", "") or "").strip()
        if rel_path:
            full_path = rel_path if os.path.isabs(rel_path) else os.path.join(app_dir, rel_path)
            if os.path.isfile(full_path):
                try:
                    with open(full_path, "rb") as f:
                        out[f"{role}_bytes"] = f.read()
                    out[f"{role}_ext"] = full_path.rsplit(".", 1)[-1].lower() if "." in full_path else "stl"
                    out[f"{role}_file"] = rel_path
                    out[f"{role}_name"] = str(cfg.get(f"{role}_cad_name", "") or os.path.basename(full_path))
                except OSError:
                    pass

    if allow_autodetect and (out["motor_bytes"] is None or out["mount_bytes"] is None):
        am_b, am_ext, am_n, ap_b, ap_ext, ap_n = _autodetect_local_stls([os.getcwd(), app_dir, os.path.dirname(app_dir)])
        if out["motor_bytes"] is None and am_b is not None:
            out["motor_bytes"], out["motor_ext"], out["motor_name"] = am_b, am_ext, am_n
        if out["mount_bytes"] is None and ap_b is not None:
            out["mount_bytes"], out["mount_ext"], out["mount_name"] = ap_b, ap_ext, ap_n

    return out


# ==========================================
# 5. ZERO-FLICKER PLOTLY FIGURES, RESTYLE & REPORTING ENGINE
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
                {"type": "scatter", "x": [], "y": [], "mode": "markers", "name": "Physical Thrust",
                 "marker": {"color": "#00F0FF", "size": 5, "opacity": 0.55}},
                {"type": "scatter", "x": [], "y": [], "mode": "lines", "name": "Quadratic Fit",
                 "line": {"color": "#FFFFFF", "width": 3}},
                {"type": "scatter", "x": [], "y": [], "mode": "lines", "name": "Baseline Overlay",
                 "line": {"color": "#FFB300", "width": 2, "dash": "dash"}},
            ],
            "layout": _dark_layout("Aerodynamic Profile (Thrust Curve)", "PWM Signal (us)", "Thrust (g)", "th"),
        },
        "eff": {
            "data": [
                {"type": "scatter", "x": [], "y": [], "mode": "markers", "name": "Live Efficiency",
                 "marker": {"color": "#00FF44", "size": 5, "opacity": 0.55}},
                {"type": "scatter", "x": [], "y": [], "mode": "lines", "name": "Quadratic Fit",
                 "line": {"color": "#FFFFFF", "width": 3}},
                {"type": "scatter", "x": [], "y": [], "mode": "lines", "name": "Baseline Overlay",
                 "line": {"color": "#FFB300", "width": 2, "dash": "dash"}},
            ],
            "layout": _dark_layout("System Efficiency Profile", "PWM Signal (us)", "Efficiency (g/W)", "ef"),
        },
    }


def compute_2d_restyle_payloads(
    live_records: list,
    sweep_records: list,
    filter_mode: str = "Raw",
    filter_window: int = 9,
    baseline_curves: dict = None,
) -> dict:
    base = baseline_curves or {"pwm_thr": [], "thr": [], "pwm_eff": [], "eff": []}

    if not live_records:
        return {
            "transient": {"x": [[], []], "y": [[], []]},
            "elec": {"x": [[], []], "y": [[], []]},
            "thrust": {"x": [[], [], base["pwm_thr"]], "y": [[], [], base["thr"]]},
            "eff": {"x": [[], [], base["pwm_eff"]], "y": [[], [], base["eff"]]},
            "poly_str": "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model...",
            "poly_coeffs": None,
            "vibration_std_g": 0.0,
            "latest_filtered_thrust_g": 0.0,
        }

    t_arr = np.round(np.fromiter((r["time_s"] for r in live_records), dtype=np.float32), 2).tolist()
    thr_raw = np.fromiter((r["thrust_g"] for r in live_records), dtype=np.float64)
    thr_filt = apply_thrust_filter(thr_raw, mode=filter_mode, window=filter_window)
    vib_std_g = compute_vibration_std_g(thr_raw, window=25)

    thr_l = np.round(thr_filt, 1).tolist()
    pwr_l = np.round(np.fromiter((r["power_W"] for r in live_records), dtype=np.float32), 1).tolist()
    cur_l = np.round(np.fromiter((r["current_A"] for r in live_records), dtype=np.float32), 2).tolist()
    vlt_l = np.round(np.fromiter((r["voltage"] for r in live_records), dtype=np.float32), 2).tolist()

    pwm_s = np.fromiter((r["pwm"] for r in sweep_records), dtype=np.float64)
    thr_s = np.fromiter((r["thrust_g"] for r in sweep_records), dtype=np.float64)
    pwr_s = np.fromiter((r["power_W"] for r in sweep_records), dtype=np.float64)
    eff_s = np.fromiter((r["efficiency_g_W"] for r in sweep_records), dtype=np.float64)

    poly_str = "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
    poly_coeffs = None
    x_tr_list, y_tr_list = [], []
    if len(np.unique(pwm_s)) > 3:
        try:
            c = np.polyfit(pwm_s, thr_s, 2)
            poly_coeffs = c
            x_tr = np.linspace(float(pwm_s.min()), float(pwm_s.max()), 40)
            y_tr = np.poly1d(c)(x_tr)
            x_tr_list = np.round(x_tr, 1).tolist()
            y_tr_list = np.round(y_tr, 1).tolist()
            poly_str = f"Fitted Twin Model: Thrust(g) = ({c[0]:.4e})·PWM² + ({c[1]:.3f})·PWM + ({c[2]:.1f})"
        except Exception:
            pass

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
        "thrust": {
            "x": [pwm_list, x_tr_list, base["pwm_thr"]],
            "y": [np.round(thr_s, 1).tolist(), y_tr_list, base["thr"]],
        },
        "eff": {
            "x": [pwm_list, x_ef_list, base["pwm_eff"]],
            "y": [np.round(eff_s, 2).tolist(), y_ef_list, base["eff"]],
        },
        "poly_str": poly_str,
        "poly_coeffs": poly_coeffs,
        "vibration_std_g": vib_std_g,
        "latest_filtered_thrust_g": float(thr_filt[-1]),
    }


def compute_twin_residual(
    phys_thrust_g: float,
    active_pwm: int,
    ansys_rom_thrust_g: float,
    poly_coeffs,
    anomaly_threshold_pct: float = 5.0,
) -> dict:
    ref_source = "None"
    virt_thrust_g = 0.0

    if ansys_rom_thrust_g > 0.5:
        ref_source = "Ansys ROM"
        virt_thrust_g = float(ansys_rom_thrust_g)
    elif poly_coeffs is not None and active_pwm > 1020:
        ref_source = "Poly Twin"
        virt_thrust_g = max(0.0, float(np.poly1d(poly_coeffs)(float(active_pwm))))

    if ref_source == "None" or virt_thrust_g < 1.0:
        return {
            "ref_source": "Waiting...",
            "virtual_thrust_g": 0.0,
            "residual_g": 0.0,
            "residual_pct": 0.0,
            "is_anomaly": False,
        }

    residual_g = float(phys_thrust_g) - virt_thrust_g
    denom = max(abs(virt_thrust_g), 25.0)
    residual_pct = (residual_g / denom) * 100.0
    is_anomaly = (phys_thrust_g > 25.0 or virt_thrust_g > 25.0) and (abs(residual_pct) > float(anomaly_threshold_pct))

    return {
        "ref_source": ref_source,
        "virtual_thrust_g": virt_thrust_g,
        "residual_g": residual_g,
        "residual_pct": residual_pct,
        "is_anomaly": is_anomaly,
    }


def _compute_cad_vertex_temps(cad_bundle: dict, t_stator: float, t_bell: float, t_mount: float, t_amb: float):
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


def build_3d_cad_figure(cad_bundle, t_stator: float, t_bell: float, t_mount: float, t_amb: float = 25.0, motor_profile: dict = None):
    axis_style = {
        "backgroundcolor": "white",
        "gridcolor": "#D3D3D3",
        "zerolinecolor": "#A0A0A0",
        "showbackground": True,
        "color": "#222222",
    }
    mp = motor_profile or MOTOR_PRESETS["A2212_1000KV"]
    m_label = str(mp.get("short_name", "BLDC Motor"))
    bell_r_mm = max(5.0, float(mp.get("bell_radius_mm", 13.75)))
    bell_h_mm = max(8.0, float(mp.get("bell_height_mm", 20.0)))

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
                "name": m_label,
                "hovertemplate": f"{m_label}: " + "%{intensity:.1f} °C<extra></extra>",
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

        title_txt = f"{m_label} | Stator: {t_stator:.1f}°C | Bell: {t_bell:.1f}°C | PLA Mount: {t_mount:.1f}°C"
        height_px = 620
    else:
        theta = np.linspace(0, 2 * np.pi, 28)
        z_bell = np.linspace(6.0, 6.0 + bell_h_mm, 14)
        z_mid = 6.0 + 0.5 * bell_h_mm
        T_grid, Z_bell = np.meshgrid(theta, z_bell)
        X_bell = np.round(bell_r_mm * np.cos(T_grid), 2)
        Y_bell = np.round(bell_r_mm * np.sin(T_grid), 2)
        temp_bell = np.round(t_bell + (t_stator - t_bell) * 0.25 * np.exp(-((Z_bell - z_mid) / (0.5 * bell_h_mm)) ** 2), 1)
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
            "hovertemplate": f"{m_label} Bell: " + "%{surfacecolor:.1f} °C<extra></extra>",
        })
        trace_roles.append("fallback")
        title_txt = f"Fallback Preview ({m_label}) | Stator: {t_stator:.1f}°C"
        height_px = 580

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


def compute_3d_restyle_payload(cad_bundle, trace_roles: list, t_stator: float, t_bell: float, t_mount: float, t_amb: float, motor_profile: dict = None):
    mp = motor_profile or MOTOR_PRESETS["A2212_1000KV"]
    m_label = str(mp.get("short_name", "BLDC Motor"))
    bell_h_mm = max(8.0, float(mp.get("bell_height_mm", 20.0)))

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
        title_txt = f"{m_label} | Stator: {t_stator:.1f}°C | Bell: {t_bell:.1f}°C | PLA Mount: {t_mount:.1f}°C"
        return {
            "intensity": intensities,
            "cauto": [False] * len(indices),
            "cmin": cmins,
            "cmax": [120.0] * len(indices),
        }, indices, title_txt

    theta = np.linspace(0, 2 * np.pi, 28)
    z_bell = np.linspace(6.0, 6.0 + bell_h_mm, 14)
    z_mid = 6.0 + 0.5 * bell_h_mm
    _, Z_bell = np.meshgrid(theta, z_bell)
    temp_bell = np.round(t_bell + (t_stator - t_bell) * 0.25 * np.exp(-((Z_bell - z_mid) / (0.5 * bell_h_mm)) ** 2), 1)
    title_txt = f"Fallback Preview ({m_label}) | Stator: {t_stator:.1f}°C"
    return {"surfacecolor": [temp_bell.tolist()], "cauto": [False], "cmin": [float(t_amb)], "cmax": [120.0]}, [0], title_txt


def _render_fig_to_data_uri(fig, dpi: int = 160) -> str:
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=dpi, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    encoded = base64.b64encode(buf.getvalue()).decode("ascii")
    return f"data:image/png;base64,{encoded}"


def render_seaborn_heatmap_uri(df: pd.DataFrame, dpi: int = 160) -> str:
    fig, ax = plt.subplots(figsize=(5.5, 4.0))
    cols = ["pwm", "thrust_g", "voltage", "current_A", "power_W", "efficiency_g_W"]
    corr = df[cols].corr().fillna(0)
    sns.heatmap(
        corr, annot=True, fmt=".2f", cmap="mako", vmin=-1, vmax=1,
        ax=ax, cbar_kws={"shrink": 0.8}, linewidths=0.5, linecolor="#222222",
    )
    ax.set_title("Multi-Variate Parameter Correlation Matrix", color="white", fontsize=10, pad=10)
    fig.tight_layout()
    return _render_fig_to_data_uri(fig, dpi=dpi)


def render_seaborn_regplot_uri(df: pd.DataFrame, dpi: int = 160) -> str:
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
    return _render_fig_to_data_uri(fig, dpi=dpi)


def generate_engineering_report_html(
    full_records: list,
    events: list,
    source_mode: str = "hardware",
    baseline_name: str = "",
    motor_profile: dict = None,
) -> bytes:
    df = pd.DataFrame(full_records)
    ts_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    duration_s = float(df["time_s"].iloc[-1] - df["time_s"].iloc[0]) if len(df) > 1 else 0.0
    peak_thrust_g = float(df["thrust_g"].max())
    peak_power_W = float(df["power_W"].max())
    peak_current_A = float(df["current_A"].max())
    min_voltage_V = float(df["voltage"].min())
    powered_df = df[df["power_W"] > 1.0]
    peak_eff = float(powered_df["efficiency_g_W"].max()) if len(powered_df) > 0 else 0.0
    max_stator_C = float(df["stator_temp_c"].max()) if "stator_temp_c" in df.columns else 0.0
    max_bell_C = float(df["bell_temp_c"].max()) if "bell_temp_c" in df.columns else 0.0
    max_mount_C = float(df["mount_temp_c"].max()) if "mount_temp_c" in df.columns else 0.0
    vib_g = compute_vibration_std_g(df["thrust_g"].to_numpy(), window=min(100, len(df)))

    poly_eq = "Insufficient throttle variance (<4 PWM levels) for quadratic regression."
    poly_fn = None
    if len(df["pwm"].unique()) > 3:
        try:
            c = np.polyfit(df["pwm"].to_numpy(), df["thrust_g"].to_numpy(), 2)
            poly_fn = np.poly1d(c)
            poly_eq = f"Thrust(g) = ({c[0]:.4e})·PWM² + ({c[1]:.3f})·PWM + ({c[2]:.1f})"
        except Exception:
            pass

    with plt.style.context("default"):
        fig, axes = plt.subplots(2, 2, figsize=(11.0, 7.2), facecolor="white")
        ax0 = axes[0, 0]
        ax0.plot(df["time_s"], df["thrust_g"], color="#0077B6", lw=1.6, label="Thrust (g)")
        ax0.set_xlabel("Time (s)")
        ax0.set_ylabel("Thrust (g)", color="#0077B6")
        ax0.grid(True, alpha=0.3)
        ax0_r = ax0.twinx()
        ax0_r.plot(df["time_s"], df["power_W"], color="#D62828", lw=1.4, alpha=0.85, label="Power (W)")
        ax0_r.set_ylabel("Power (W)", color="#D62828")
        ax0.set_title("Transient Thrust & Electrical Power")

        ax1 = axes[0, 1]
        ax1.plot(df["time_s"], df["current_A"], color="#E76F51", lw=1.6, label="Current (A)")
        ax1.set_xlabel("Time (s)")
        ax1.set_ylabel("Current (A)", color="#E76F51")
        ax1.grid(True, alpha=0.3)
        ax1_r = ax1.twinx()
        ax1_r.plot(df["time_s"], df["voltage"], color="#6A4C93", lw=1.4, label="Voltage (V)")
        ax1_r.set_ylabel("Voltage (V)", color="#6A4C93")
        ax1.set_title("Electrical Bus Health (Voltage & Current)")

        ax2 = axes[1, 0]
        ax2.scatter(df["pwm"], df["thrust_g"], s=10, alpha=0.45, color="#0096C7", label="Measured Data")
        if poly_fn is not None:
            x_fit = np.linspace(float(df["pwm"].min()), float(df["pwm"].max()), 80)
            ax2.plot(x_fit, poly_fn(x_fit), color="#1D3557", lw=2.2, label="Order-2 Polynomial Fit")
        ax2.set_xlabel("PWM Command (µs)")
        ax2.set_ylabel("Thrust (g)")
        ax2.set_title("Aerodynamic Thrust Curve")
        ax2.grid(True, alpha=0.3)
        ax2.legend(fontsize=8)

        ax3 = axes[1, 1]
        if "stator_temp_c" in df.columns:
            ax3.plot(df["time_s"], df["stator_temp_c"], color="#D62828", lw=1.7, label="Stator Winding (°C)")
            ax3.plot(df["time_s"], df["bell_temp_c"], color="#F77F00", lw=1.5, label="Rotor Bell (°C)")
            ax3.plot(df["time_s"], df["mount_temp_c"], color="#0077B6", lw=1.7, label="PLA Mount Interface (°C)")
        ax3.axhline(PLA_CRITICAL_TEMP_C, color="#9B2226", ls="--", lw=1.2, label="PLA Critical Limit (55°C)")
        ax3.set_xlabel("Time (s)")
        ax3.set_ylabel("Temperature (°C)")
        ax3.set_title("2-Node LPTN Thermal Twin History")
        ax3.grid(True, alpha=0.3)
        ax3.legend(fontsize=8)

        fig.tight_layout()
        summary_uri = _render_fig_to_data_uri(fig, dpi=200)

    heat_uri = render_seaborn_heatmap_uri(df, dpi=180)
    reg_uri = render_seaborn_regplot_uri(df, dpi=180)

    if events:
        event_rows = "\n".join(
            f"<tr><td>{html.escape(str(ev['time']))}</td>"
            f"<td><b>{html.escape(str(ev['level']))}</b></td>"
            f"<td>{html.escape(str(ev['message']))}</td></tr>"
            for ev in events
        )
    else:
        event_rows = "<tr><td colspan='3'>No safety or watchdog events recorded during this run.</td></tr>"

    mp = motor_profile or MOTOR_PRESETS["A2212_1000KV"]
    motor_summary_html = (
        f"<b>{html.escape(str(mp.get('short_name', 'BLDC Motor')))}</b> "
        f"({int(mp.get('kv', 1000))} KV, R₂₅={float(mp.get('r_25_ohm', 0.12)):.3f} Ω, "
        f"Cₛ={float(mp.get('c_stator_J_K', 14.0)):.1f} J/K, "
        f"C_b={float(mp.get('c_bell_J_K', 10.5)):.1f} J/K, "
        f"A_bell={float(mp.get('area_bell_m2', 0.0023))*1e4:.1f} cm²)"
    )
    pla_status = "PASS (Within Safe Limit)" if max_mount_C < PLA_CRITICAL_TEMP_C else "ALERT (Reached >=55°C Limit)"
    baseline_note = f" | Baseline Overlay: {html.escape(baseline_name)}" if baseline_name else ""

    report_html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>DEP eVTOL Digital Twin — Engineering Test Report</title>
<style>
  body {{ font-family: 'Segoe UI', Arial, sans-serif; color: #1b1f24; margin: 28px auto; max-width: 1080px; line-height: 1.45; }}
  h1 {{ margin-bottom: 4px; color: #0f2942; }}
  .meta {{ color: #555; font-size: 0.92rem; margin-bottom: 18px; border-bottom: 2px solid #0f2942; padding-bottom: 8px; }}
  .kpi-grid {{ display: grid; grid-template-columns: repeat(4, 1fr); gap: 10px; margin-bottom: 18px; }}
  .kpi {{ border: 1px solid #d0d7de; border-radius: 6px; padding: 10px 12px; background: #f8fafc; }}
  .kpi-label {{ font-size: 0.78rem; color: #57606a; text-transform: uppercase; }}
  .kpi-val {{ font-size: 1.25rem; font-weight: 700; color: #0f2942; margin-top: 2px; }}
  .eq-box {{ background: #eef6ff; border-left: 4px solid #0969da; padding: 10px 14px; font-family: Consolas, monospace; margin: 14px 0; }}
  img {{ max-width: 100%; border: 1px solid #d0d7de; border-radius: 6px; margin-top: 8px; }}
  .two-col {{ display: grid; grid-template-columns: 1fr 1fr; gap: 14px; margin-top: 10px; }}
  table {{ width: 100%; border-collapse: collapse; margin-top: 10px; font-size: 0.88rem; }}
  th, td {{ border: 1px solid #d0d7de; padding: 6px 10px; text-align: left; }}
  th {{ background: #f0f4f8; }}
  @media print {{ body {{ margin: 10mm; }} .no-print {{ display: none; }} }}
</style>
</head>
<body>
  <h1>DEP eVTOL Propulsion Digital Twin — Engineering Test Report</h1>
  <div class="meta">
    Generated: <b>{ts_str}</b> | Architecture: <b>ISO 23247 Hardware-in-the-Loop</b> |
    Source: <b>{html.escape(source_mode.upper())}</b> | Samples: <b>{len(df):,}</b> ({duration_s:.1f} s){baseline_note}<br>
    Motor Under Test: {motor_summary_html}
  </div>

  <div class="kpi-grid">
    <div class="kpi"><div class="kpi-label">Peak Single-Rotor Thrust</div><div class="kpi-val">{peak_thrust_g:.1f} g</div></div>
    <div class="kpi"><div class="kpi-label">8-Rotor Projected Lift</div><div class="kpi-val">{(peak_thrust_g * 8.0) / 1000.0:.2f} kg</div></div>
    <div class="kpi"><div class="kpi-label">Peak Electrical Power</div><div class="kpi-val">{peak_power_W:.1f} W</div></div>
    <div class="kpi"><div class="kpi-label">Peak Propulsive Efficiency</div><div class="kpi-val">{peak_eff:.2f} g/W</div></div>
    <div class="kpi"><div class="kpi-label">Peak Current / Min Bus V</div><div class="kpi-val">{peak_current_A:.2f} A / {min_voltage_V:.2f} V</div></div>
    <div class="kpi"><div class="kpi-label">Max Stator / Bell Temp</div><div class="kpi-val">{max_stator_C:.1f} / {max_bell_C:.1f} °C</div></div>
    <div class="kpi"><div class="kpi-label">Max PLA Mount Temp</div><div class="kpi-val">{max_mount_C:.1f} °C</div></div>
    <div class="kpi"><div class="kpi-label">Vibration (±1σ) / PLA Safety</div><div class="kpi-val">±{vib_g:.2f} g | {pla_status.split()[0]}</div></div>
  </div>

  <div class="eq-box">
    <b>Aerodynamic Digital Twin Polynomial Model:</b> {html.escape(poly_eq)}<br>
    <b>PLA Structural Thermal Evaluation (Tg ≈ 60°C):</b> {pla_status}
  </div>

  <h2>1. Propulsion, Electrical & Thermal Time-Series Summary</h2>
  <img src="{summary_uri}" alt="Telemetry Summary Plots">

  <h2>2. Statistical Correlation & 95% Confidence Regression</h2>
  <div class="two-col">
    <img src="{heat_uri}" alt="Pearson Correlation Matrix">
    <img src="{reg_uri}" alt="Order-2 Polynomial Fit with 95% CI">
  </div>

  <h2>3. Closed-Loop Safety & System Event Log</h2>
  <table>
    <thead><tr><th style="width:90px;">Time</th><th style="width:100px;">Severity</th><th>Event Description</th></tr></thead>
    <tbody>{event_rows}</tbody>
  </table>
</body>
</html>
"""
    return report_html.encode("utf-8")


# ==========================================
# 6. VERSION-SAFE NICEGUI HELPERS (2.x & 3.x COMPATIBLE)
# ==========================================
def _plotly_call(plot_el, method: str, *args):
    if hasattr(plot_el, "run_plot_method"):
        plot_el.run_plot_method(method, *args)
    else:
        js_args = ", ".join(json.dumps(a) for a in args)
        ui.run_javascript(
            f"(() => {{ const el = getHtmlElement({plot_el.id}); "
            f"if (el && window.Plotly) {{ Plotly.{method}(el, {js_args}); }} }})();"
        )


def _plotly_replace_figure(plot_el, new_fig: dict):
    if hasattr(plot_el, "update_figure"):
        plot_el.update_figure(new_fig)
    else:
        plot_el.figure.clear()
        plot_el.figure.update(new_fig)
        plot_el.update()


async def _read_upload_event(e):
    if hasattr(e, "file"):
        return e.file.name, await e.file.read()
    return e.name, e.content.read()


def _download_bytes(data: bytes, filename: str, media_type: str = "text/csv"):
    if hasattr(ui.download, "content"):
        ui.download.content(data, filename, media_type=media_type)
    else:
        ui.download(data, filename)


# ==========================================
# 7. MAIN NICEGUI DASHBOARD PAGE
# ==========================================
@ui.page("/")
def main_page():
    ui.dark_mode().enable()
    ui.add_head_html("""
        <style>
        body { background-color: #0E1117; color: #FFFFFF; }
        .kpi-card {
            background-color: #1A1D24;
            border: 1px solid #303642;
            border-radius: 8px;
            padding: 9px 12px;
        }
        .section-title-gold { color: #F2C94C; font-weight: 700; font-size: 1.02rem; }
        .section-title-heat { color: #FF5733; font-weight: 700; font-size: 1.02rem; }
        </style>
    """)

    cfg = load_rig_config()
    restored_cad = load_persisted_cad_assets(cfg)
    scale_map = {"mm": 1.0, "m": 1000.0, "cm": 10.0}
    cad_state = {
        "motor_bytes": restored_cad["motor_bytes"],
        "motor_ext": restored_cad["motor_ext"],
        "motor_file": restored_cad["motor_file"],
        "motor_name": restored_cad["motor_name"],
        "mount_bytes": restored_cad["mount_bytes"],
        "mount_ext": restored_cad["mount_ext"],
        "mount_file": restored_cad["mount_file"],
        "mount_name": restored_cad["mount_name"],
        "scale_to_mm": scale_map.get(cfg["cad_units"], 1.0),
        "optimize": bool(cfg["optimize_mesh"]),
        "motor_rot": list(cfg["motor_rot"]),
        "motor_off": list(cfg["motor_off"]),
        "mount_rot": list(cfg["mount_rot"]),
        "mount_off": list(cfg["mount_off"]),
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
                max_faces=DEFAULT_MAX_FACES_PER_PART if cad_state["optimize"] else 0,
            )
        except Exception:
            cad_state["cad_data"] = None

    ui_state = {
        "has_cleared_empty_annotations": False,
        "cad_refresh_s": 2.0,
        "last_3d_update_t": 0.0,
        "filter_mode": str(cfg["filter_mode"]),
        "filter_window": int(cfg["filter_window"]),
        "anomaly_threshold_pct": float(cfg["anomaly_threshold_pct"]),
        "baseline_curves": None,
        "baseline_name": "",
        "latest_raw_thrust_g": 0.0,
        "suppress_autosave": True,  # Enabled once initial widget bindings finish constructing
    }

    def make_kpi_card(title: str, initial_val: str, sub_text: str = ""):
        with ui.card().classes("kpi-card flex-1 min-w-[115px] shadow-md"):
            ui.label(title).classes("text-xs text-gray-400 uppercase tracking-wide")
            val_lbl = ui.label(initial_val).classes("text-xl font-bold text-white leading-tight mt-1")
            sub_lbl = ui.label(sub_text).classes("text-xs text-gray-400 mt-0.5")
            if not sub_text:
                sub_lbl.set_visibility(False)
        return val_lbl, sub_lbl

    # A. PINNED TOP SAFETY & CONTROL HEADER
    with ui.header(elevated=True).classes("bg-[#11141B] border-b border-gray-800 px-4 py-2 items-center justify-between gap-3"):
        with ui.row().classes("items-center gap-3"):
            ui.label("🚁 DEP Digital Twin v20").classes("text-lg font-bold text-white")
            lbl_header_status = ui.badge("🔴 ESP32 Disconnected | ⏸️ Paused | PWM: 1000 µs", color="grey-9").classes("text-xs px-3 py-1")
            lbl_motor_pill = ui.badge(f"⚡ {engine.get_motor_profile()['short_name']}", color="indigo-8").classes("text-xs px-2 py-1")
            lbl_protect_pill = ui.badge("🛡️ Auto-Protect ON", color="teal-8").classes("text-xs px-2 py-1")

        with ui.row().classes("items-center gap-2"):
            btn_estop = ui.button("🚨 EMERGENCY STOP", color="negative").classes("font-bold px-4")
            btn_start = ui.button("▶️ Start Link", color="positive")
            btn_stop = ui.button("⏹️ Stop Link", color="warning")

    # B. 8 HORIZONTAL SETTINGS, SAFETY & DEMO TABS
    with ui.column().classes("w-full px-3 pt-2 pb-4 gap-2"):
        with ui.tabs().classes("w-full bg-[#161A22] rounded-t-lg border border-gray-800") as tabs:
            t_flight = ui.tab("✈️ Flight & Sweep")
            t_esp32 = ui.tab("⚙️ ESP32 & Demo")
            t_mqtt = ui.tab("🌐 MQTT Broker")
            t_ansys = ui.tab("🔮 Twin Diagnostics")
            t_cal = ui.tab("⚖️ Load Cell Cal")
            t_cad = ui.tab("🧩 CAD & Presets")
            t_thermal = ui.tab("🔥 Thermal & Safety")
            t_data = ui.tab("💾 Data & Report")

        with ui.tab_panels(tabs, value=t_flight).classes("w-full bg-[#161A22] rounded-b-lg border-x border-b border-gray-800 p-3"):
            with ui.tab_panel(t_flight).classes("p-1"):
                init_m_key = str(cfg.get("motor_key", "A2212_1000KV"))
                init_m_prof = resolve_motor_profile(init_m_key, cfg.get("custom_motor"))
                motor_select_options = {k: v["label"] for k, v in MOTOR_PRESETS.items()}

                with ui.row().classes("w-full items-end gap-4 flex-wrap mb-1"):
                    sel_motor_type = ui.select(
                        motor_select_options,
                        value=init_m_key if init_m_key in motor_select_options else "A2212_1000KV",
                        label="⚡ Motor Under Test (LPTN Thermal + Simulator Profile)",
                    ).classes("w-96")
                    chk_sync_motor_limits = ui.checkbox("Sync Recommended Current/Voltage Cutouts", value=True)
                    lbl_motor_specs = ui.label("").classes("text-xs font-mono text-cyan-300 pb-2")

                with ui.row().classes("w-full items-end gap-2 flex-wrap bg-[#11151E] p-2 rounded border border-gray-800 mb-2") as custom_motor_row:
                    inp_cm_name = ui.input("Custom Motor Name", value=str(init_m_prof["short_name"])).classes("w-40")
                    inp_cm_kv = ui.number("KV (RPM/V)", value=float(init_m_prof["kv"]), min=100, max=6000, step=50, format="%.0f").classes("w-28")
                    inp_cm_r25 = ui.number("R₂₅ (Ω)", value=float(init_m_prof["r_25_ohm"]), min=0.01, max=2.0, step=0.005, format="%.3f").classes("w-28")
                    inp_cm_cs = ui.number("C_stator (J/K)", value=float(init_m_prof["c_stator_J_K"]), min=2.0, max=150.0, step=0.5).classes("w-28")
                    inp_cm_cb = ui.number("C_bell (J/K)", value=float(init_m_prof["c_bell_J_K"]), min=2.0, max=150.0, step=0.5).classes("w-28")
                    inp_cm_ab = ui.number("Bell Area (cm²)", value=round(float(init_m_prof["area_bell_m2"]) * 1e4, 1), min=5.0, max=200.0, step=1.0).classes("w-32")
                    inp_cm_rm = ui.number("R_mount (K/W)", value=float(init_m_prof["r_mount_K_W"]), min=1.0, max=30.0, step=0.5).classes("w-28")
                    inp_cm_thr = ui.number("Sim Peak Thrust (g)", value=float(init_m_prof["sim_max_thrust_g"]), min=100.0, max=5000.0, step=50.0, format="%.0f").classes("w-36")
                    inp_cm_cur = ui.number("Sim Peak Curr (A)", value=float(init_m_prof["sim_max_current_A"]), min=2.0, max=50.0, step=0.5).classes("w-32")
                    btn_apply_custom_motor = ui.button("✅ Apply Custom Motor", color="primary").props("dense")
                custom_motor_row.set_visibility(init_m_key == "CUSTOM")

                ui.separator().classes("my-2")
                with ui.row().classes("w-full items-center gap-6 flex-wrap"):
                    with ui.column().classes("flex-1 min-w-[260px] gap-1"):
                        with ui.row().classes("w-full justify-between items-center"):
                            ui.label("Throttle Override (PWM µs)").classes("text-sm text-gray-300 font-medium")
                            lbl_pwm_readout = ui.label(f"{engine.target_pwm} µs").classes("text-sm font-mono font-bold text-cyan-400")
                        slider_pwm = ui.slider(min=1000, max=2000, step=10, value=engine.target_pwm).classes("w-full")

                    with ui.row().classes("items-center gap-3"):
                        btn_mission = ui.button("🤖 Run 22s Hover Cycle", color="primary")
                        lbl_mission_badge = ui.badge("Idle", color="grey-8").classes("px-3 py-1")

                ui.separator().classes("my-2")
                ui.label("📊 Custom Automated PWM Step-Sweep Builder (Repeatable Propeller Matrix)").classes("text-xs text-gray-400 mb-1")
                with ui.row().classes("w-full items-end gap-3 flex-wrap"):
                    inp_sw_start = ui.number("Start PWM (µs)", value=1100, min=1000, max=2000, step=50, format="%.0f").classes("w-32")
                    inp_sw_end = ui.number("End PWM (µs)", value=1800, min=1000, max=2000, step=50, format="%.0f").classes("w-32")
                    inp_sw_step = ui.number("Step Size (µs)", value=100, min=10, max=500, step=10, format="%.0f").classes("w-32")
                    inp_sw_hold = ui.number("Hold / Step (s)", value=3.0, min=0.5, max=30.0, step=0.5).classes("w-32")
                    btn_run_sweep = ui.button("📊 Run Custom Step Sweep", color="secondary")

            with ui.tab_panel(t_esp32).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    sel_source = ui.select(
                        {
                            "hardware": "🔌 Physical ESP32 Hardware (USB-Serial)",
                            "simulator": "🧪 Synthetic 50 Hz Simulator (No Hardware)",
                            "replay": "📼 Offline CSV Replay (50 Hz Playback)",
                        },
                        value="hardware",
                        label="Telemetry Source Mode",
                    ).classes("w-80")
                    inp_com = ui.input("COM Port", value=engine.serial_port).classes("w-32")
                    sel_baud = ui.select([115200, 230400, 921600, 57600, 9600], value=engine.baud_rate, label="Baud Rate").classes("w-36")
                    btn_connect_esp = ui.button("🔌 Verify ESP32", color="primary")
                    lbl_esp_msg = ui.label("").classes("text-sm text-gray-300")

                with ui.row().classes("w-full items-center gap-4 mt-2 flex-wrap"):
                    up_replay_csv = ui.upload(
                        label="Upload Telemetry CSV for Offline Replay",
                        auto_upload=True, max_files=1,
                    ).props('accept=".csv" flat bordered').classes("w-80")
                    sel_replay_speed = ui.select({1.0: "1x Real-Time", 2.0: "2x Fast", 5.0: "5x Fast"}, value=1.0, label="Replay Speed").classes("w-36")
                    chk_replay_loop = ui.checkbox("Loop CSV Playback", value=False)
                    lbl_replay_status = ui.label("No replay CSV loaded.").classes("text-xs text-gray-400")

            with ui.tab_panel(t_mqtt).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_mqtt_ip = ui.input("Broker IP Address", value=engine.mqtt_ip).classes("w-48")
                    inp_mqtt_port = ui.number("Broker Port", value=engine.mqtt_port, step=1, format="%.0f").classes("w-32")
                    btn_verify_mqtt = ui.button("🔌 Verify MQTT Broker", color="primary")
                    lbl_mqtt_msg = ui.label("").classes("text-sm text-gray-300")

            with ui.tab_panel(t_ansys).classes("p-1"):
                with ui.row().classes("w-full items-center justify-between mb-2 flex-wrap"):
                    ui.label("🔮 ISO 23247 Physical vs. Virtual Twin Diagnostics (Ansys ROM & Polynomial Residual)").classes("section-title-gold")
                    inp_anom_pct = ui.number("Anomaly Drift Threshold (%)", value=ui_state["anomaly_threshold_pct"], min=1.0, max=50.0, step=0.5).classes("w-48")

                with ui.row().classes("w-full gap-3 flex-wrap"):
                    lbl_rom_status, _ = make_kpi_card("Ansys Co-Sim", "Waiting...")
                    lbl_rom_temp, _ = make_kpi_card("ROM Motor Temp", "0.0 °C")
                    lbl_rom_thrust, lbl_rom_err = make_kpi_card("Virtual Ref Thrust", "0.0 g", "Waiting for reference")
                    lbl_anom_card, lbl_anom_sub = make_kpi_card("Twin Health Status", "🟢 Nominal", "Within drift limit")

            with ui.tab_panel(t_cal).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_cal = ui.number("HX711 Calibration Factor", value=engine.cal_factor, step=1.0, format="%.4f").classes("w-52")
                    btn_tare = ui.button("⚖️ Zero / Tare Scale", color="secondary")
                    ui.label("Auto-saved to rig_config.json | Safety Lock: Motor must be OFF (1000 µs) to tare.").classes("text-xs text-gray-400")

                ui.separator().classes("my-2")
                ui.label("🧮 Guided Reference-Mass Calibration Calculator (Tare first, hang known weight, then click Compute)").classes("text-xs text-gray-400 mb-1")
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_known_mass = ui.number("Known Reference Weight (g)", value=500.0, min=1.0, max=5000.0, step=10.0).classes("w-48")
                    lbl_cal_live_read = ui.label("Current Live Reading: 0.0 g").classes("text-sm font-mono text-cyan-300 pb-2")
                    btn_guided_cal = ui.button("🧮 Compute & Apply New Cal Factor", color="primary")

            with ui.tab_panel(t_cad).classes("p-1"):
                with ui.row().classes("w-full items-center gap-3 flex-wrap"):
                    sel_cad_units = ui.select(
                        {"mm": "Millimeters (mm)", "m": "Meters (m)", "cm": "Centimeters (cm)"},
                        value=str(cfg["cad_units"]), label="CAD Export Units",
                    ).classes("w-44")
                    chk_opt_mesh = ui.checkbox("Auto-Optimize Mesh (≤3.5k tris/part)", value=bool(cfg["optimize_mesh"]))
                    btn_save_preset = ui.button("💾 Save Rig Preset", color="positive").props("dense")
                    btn_reload_preset = ui.button("🔄 Reload Preset", color="info").props("dense outline")
                    btn_clear_cad = ui.button("🗑️ Clear Saved CAD", color="warning").props("dense outline")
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

                ui.label("🧭 Motor CAD Orientation & Offset (motor.stl / .obj)").classes("text-xs text-gray-400 mt-2")
                with ui.row().classes("w-full gap-2 flex-wrap"):
                    m_rx = ui.number("Rot X (°)", value=float(cfg["motor_rot"][0]), step=15.0).classes("w-28")
                    m_ry = ui.number("Rot Y (°)", value=float(cfg["motor_rot"][1]), step=15.0).classes("w-28")
                    m_rz = ui.number("Rot Z (°)", value=float(cfg["motor_rot"][2]), step=15.0).classes("w-28")
                    m_ox = ui.number("Off X (mm)", value=float(cfg["motor_off"][0]), step=1.0).classes("w-28")
                    m_oy = ui.number("Off Y (mm)", value=float(cfg["motor_off"][1]), step=1.0).classes("w-28")
                    m_oz = ui.number("Off Z (mm)", value=float(cfg["motor_off"][2]), step=1.0).classes("w-28")

                ui.label("🧱 PLA Motor Mount Orientation & Offset (pla_mount.stl / .obj)").classes("text-xs text-gray-400 mt-2")
                with ui.row().classes("w-full gap-2 flex-wrap"):
                    p_rx = ui.number("Rot X (°)", value=float(cfg["mount_rot"][0]), step=15.0).classes("w-28")
                    p_ry = ui.number("Rot Y (°)", value=float(cfg["mount_rot"][1]), step=15.0).classes("w-28")
                    p_rz = ui.number("Rot Z (°)", value=float(cfg["mount_rot"][2]), step=15.0).classes("w-28")
                    p_ox = ui.number("Off X (mm)", value=float(cfg["mount_off"][0]), step=1.0).classes("w-28")
                    p_oy = ui.number("Off Y (mm)", value=float(cfg["mount_off"][1]), step=1.0).classes("w-28")
                    p_oz = ui.number("Off Z (mm)", value=float(cfg["mount_off"][2]), step=1.0).classes("w-28")

            with ui.tab_panel(t_thermal).classes("p-1"):
                with ui.row().classes("w-full items-end gap-4 flex-wrap"):
                    inp_amb = ui.number("Ambient Temp (°C)", value=engine.thermal_model.t_amb, min=10.0, max=45.0, step=0.5).classes("w-36")
                    sel_2d_fps = ui.select(
                        {0.2: "5 FPS (0.2s — Smooth)", 0.25: "4 FPS (0.25s)", 0.5: "2 FPS (0.5s)", 1.0: "1 FPS (1.0s)"},
                        value=0.25, label="2D Restyle Rate",
                    ).classes("w-48")
                    sel_3d_fps = ui.select(
                        {1.0: "Every 1.0s (Live)", 2.0: "Every 2.0s (Balanced)", 3.0: "Every 3.0s", 0.0: "Pause Only"},
                        value=2.0, label="3D Thermal Restyle",
                    ).classes("w-48")
                    sel_filter_mode = ui.select(
                        ["Raw", "Moving Average", "Savitzky-Golay"],
                        value=ui_state["filter_mode"], label="Thrust Signal Filter",
                    ).classes("w-44")
                    inp_filter_win = ui.number("Filter Window", value=ui_state["filter_window"], min=3, max=31, step=2, format="%.0f").classes("w-28")
                    btn_reset_thermal = ui.button("❄️ Reset Thermal", color="info")

                ui.separator().classes("my-2")
                ui.label("🛡️ Closed-Loop Cyber-Physical Watchdogs (52°C Thermal Derate | 55°C Auto E-Stop | Electrical & Heartbeat Cutouts)").classes("text-xs text-gray-400 mb-1")
                with ui.row().classes("w-full items-center gap-4 flex-wrap"):
                    chk_auto_protect = ui.checkbox("Enable Closed-Loop Auto-Protect", value=bool(cfg["auto_protect"]))
                    inp_max_curr = ui.number("Max Current Cutout (A)", value=float(cfg["max_current_A"]), min=2.0, max=32.0, step=0.5).classes("w-44")
                    inp_min_volt = ui.number("Min Voltage Brownout (V)", value=float(cfg["min_voltage_V"]), min=5.0, max=15.0, step=0.1).classes("w-44")
                    inp_hb_sec = ui.number("USB Heartbeat Timeout (s)", value=float(cfg["heartbeat_timeout_s"]), min=0.5, max=10.0, step=0.5).classes("w-44")

            with ui.tab_panel(t_data).classes("p-1"):
                with ui.row().classes("w-full items-center gap-3 flex-wrap"):
                    btn_clear_data = ui.button("🗑️ Clear Recorded Data", color="negative")
                    btn_export_csv = ui.button("📥 Export Full Run CSV", color="positive")
                    btn_export_report = ui.button("📄 Export Engineering Report (HTML/PDF)", color="primary")
                    lbl_buf_stats = ui.label(f"Live Window: 0 / {LIVE_TIME_WINDOW_SAMPLES} | Full CSV Log: 0 samples (0.0 s)").classes("text-sm text-cyan-300")

                ui.separator().classes("my-2")
                with ui.row().classes("w-full items-center gap-4 flex-wrap"):
                    up_baseline_csv = ui.upload(
                        label="Upload Baseline CSV for A/B Propeller Overlay",
                        auto_upload=True, max_files=1,
                    ).props('accept=".csv" flat bordered').classes("w-80")
                    btn_clear_baseline = ui.button("❌ Clear Baseline Overlay", color="warning").props("outline dense")
                    lbl_baseline_status = ui.label("No baseline overlay loaded.").classes("text-xs text-amber-300")

        # C. SAFETY ALERT, WATCHDOG & DIAGNOSTICS STRIP
        alert_banner = ui.row().classes("w-full rounded-lg px-4 py-2 items-center font-semibold text-sm")
        alert_banner.set_visibility(False)
        with alert_banner:
            lbl_alert_text = ui.label("")

        lbl_runtime_notice = ui.label("").classes("text-xs text-amber-400")
        lbl_runtime_notice.set_visibility(False)

        # D. DRAGGABLE SPLIT-SCREEN WORKSPACE
        with ui.splitter(value=58).classes("w-full min-h-[760px]") as main_splitter:
            with main_splitter.before:
                with ui.column().classes("w-full pr-3 gap-3"):
                    ui.label("🌐 Physical Hardware Telemetry").classes("section-title-gold")
                    with ui.row().classes("w-full gap-2 flex-wrap"):
                        lbl_thrust, _ = make_kpi_card("Thrust", "0.0 g")
                        lbl_vib, _ = make_kpi_card("Vibration (±1σ)", "±0.00 g")
                        lbl_power, _ = make_kpi_card("Power", "0.0 W")
                        lbl_voltage, _ = make_kpi_card("Voltage", "0.00 V")
                        lbl_current, _ = make_kpi_card("Current", "0.00 A")
                        lbl_eff, _ = make_kpi_card("Efficiency", "0.00 g/W")

                    ui.label("🔥 Python LPTN Thermal Twin, PLA Safety & Virtual Residual Monitor").classes("section-title-heat")
                    with ui.row().classes("w-full gap-2 flex-wrap"):
                        lbl_t_stator, _ = make_kpi_card("Stator Winding", f"{engine.thermal_model.t_stator:.1f} °C")
                        lbl_t_bell, _ = make_kpi_card("Rotor Bell", f"{engine.thermal_model.t_bell:.1f} °C")
                        lbl_t_mount, lbl_t_margin = make_kpi_card(
                            "PLA Mount Face",
                            f"{engine.thermal_model.t_mount:.1f} °C",
                            f"+{PLA_CRITICAL_TEMP_C - engine.thermal_model.t_mount:.1f} °C to 55°C limit",
                        )
                        lbl_res_val, lbl_res_sub = make_kpi_card("Twin Residual", "0.0 g", "Ref: Waiting...")

                    with ui.card().classes("w-full bg-[#132238] border border-cyan-900 py-2 px-3"):
                        lbl_evtol = ui.label(
                            "🛸 8-Rotor eVTOL Extrapolation: Projected Lift: 0.00 kg | Power: 0.00 kW | "
                            "Sweep across >3 throttle steps to generate real-time 2nd-degree polynomial model..."
                        ).classes("text-xs text-cyan-200 font-mono")

                    init_2d = build_initial_2d_figures()
                    with ui.element("div").classes("w-full grid grid-cols-1 xl:grid-cols-2 gap-3"):
                        plot_transient = ui.plotly(init_2d["transient"]).classes("w-full h-[300px]")
                        plot_elec = ui.plotly(init_2d["elec"]).classes("w-full h-[300px]")
                        plot_thrust = ui.plotly(init_2d["thrust"]).classes("w-full h-[300px]")
                        plot_eff = ui.plotly(init_2d["eff"]).classes("w-full h-[300px]")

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

            with main_splitter.after:
                with ui.column().classes("w-full pl-3 gap-2"):
                    with ui.row().classes("w-full items-center justify-between"):
                        ui.label("🔥 Live 3D Thermal Simulation (CAD)").classes("text-base font-bold text-white")
                        btn_refresh_3d = ui.button("🔄 Refresh 3D", color="primary").props("dense outline")

                    t_s0, t_b0, t_m0, t_a0 = engine.get_thermal_snapshot()
                    fig_3d_init, init_roles = build_3d_cad_figure(
                        cad_state["cad_data"], t_s0, t_b0, t_m0, t_a0, motor_profile=engine.get_motor_profile()
                    )
                    cad_state["trace_roles"] = init_roles
                    with ui.card().classes("w-full bg-white p-1 rounded-lg shadow-lg"):
                        plot_3d = ui.plotly(fig_3d_init).classes("w-full h-[620px]")

                    with ui.card().classes("w-full bg-[#161A22] border border-gray-800 p-2 rounded-lg"):
                        ui.label("🛡️ Safety, Watchdog & System Event Log").classes("text-xs font-bold text-amber-400 uppercase mb-1")
                        lbl_event_console = ui.label("System ready. Load rig presets or select a telemetry source.").classes(
                            "text-xs font-mono text-gray-300 whitespace-pre-line max-h-[120px] overflow-y-auto"
                        )

    main_splitter.on_value_change(lambda _: ui.run_javascript("window.dispatchEvent(new Event('resize'));"))

    # E. EVENT HANDLERS, PRESETS & CAD REBUILD LOGIC
    def _update_cad_status_label():
        cd = cad_state["cad_data"]
        names = []
        if cad_state.get("motor_name"):
            names.append(f"Motor: {cad_state['motor_name']}")
        if cad_state.get("mount_name"):
            names.append(f"Mount: {cad_state['mount_name']}")
        name_suffix = f"  [{', '.join(names)}]" if names else ""
        if cd is not None:
            if cd["raw_tris"] != cd["opt_tris"]:
                lbl_cad_status.set_text(f"✅ CAD Optimized: {cd['opt_tris']:,} tris (from {cd['raw_tris']:,}){name_suffix}")
            else:
                lbl_cad_status.set_text(f"✅ CAD Loaded: {cd['opt_tris']:,} tris{name_suffix}")
        else:
            lbl_cad_status.set_text("Using fallback cylinder preview (upload motor & mount STL/OBJ — auto-saved to disk).")

    _update_cad_status_label()

    def collect_current_rig_config() -> dict:
        return {
            "serial_port": str(inp_com.value or "COM6").strip(),
            "baud_rate": int(sel_baud.value or 115200),
            "mqtt_ip": str(inp_mqtt_ip.value or "127.0.0.1").strip(),
            "mqtt_port": int(inp_mqtt_port.value or 1883),
            "cal_factor": float(inp_cal.value or 1.0),
            "ambient_temp_c": float(inp_amb.value or 25.0),
            "cad_units": str(sel_cad_units.value or "mm"),
            "optimize_mesh": bool(chk_opt_mesh.value),
            "motor_rot": [float(m_rx.value or 0), float(m_ry.value or 0), float(m_rz.value or 0)],
            "motor_off": [float(m_ox.value or 0), float(m_oy.value or 0), float(m_oz.value or 0)],
            "mount_rot": [float(p_rx.value or 0), float(p_ry.value or 0), float(p_rz.value or 0)],
            "mount_off": [float(p_ox.value or 0), float(p_oy.value or 0), float(p_oz.value or 0)],
            "auto_protect": bool(chk_auto_protect.value),
            "max_current_A": float(inp_max_curr.value or 18.0),
            "min_voltage_V": float(inp_min_volt.value or 10.5),
            "heartbeat_timeout_s": float(inp_hb_sec.value or 1.5),
            "anomaly_threshold_pct": float(inp_anom_pct.value or 5.0),
            "filter_mode": str(sel_filter_mode.value or "Raw"),
            "filter_window": int(inp_filter_win.value or 9),
            "motor_key": str(sel_motor_type.value or "A2212_1000KV"),
            "custom_motor": _read_custom_motor_inputs(),
            "motor_cad_file": str(cad_state.get("motor_file", "") or ""),
            "motor_cad_name": str(cad_state.get("motor_name", "") or ""),
            "mount_cad_file": str(cad_state.get("mount_file", "") or ""),
            "mount_cad_name": str(cad_state.get("mount_name", "") or ""),
        }

    def auto_save_rig_state(silent: bool = True):
        """Automatically persists calibration factor, CAD links, 6-DOF offsets, and settings to rig_config.json."""
        if ui_state.get("suppress_autosave", False):
            return
        try:
            snapshot_cfg = collect_current_rig_config()
            _latest_rig_cfg.clear()
            _latest_rig_cfg.update(snapshot_cfg)
            save_rig_config(snapshot_cfg)
        except Exception as exc:
            if not silent:
                ui.notify(f"Auto-Save Warning: {exc}", type="warning")

    def on_save_preset():
        try:
            snapshot_cfg = collect_current_rig_config()
            _latest_rig_cfg.clear()
            _latest_rig_cfg.update(snapshot_cfg)
            save_rig_config(snapshot_cfg)
            engine.log_event("INFO", "Saved rig presets (COM, cal, motor, CAD paths, 6-DOF offsets) to rig_config.json.")
            ui.notify("Saved rig presets & CAD settings to rig_config.json!", type="positive")
            refresh_live_tick(force=True)
        except Exception as exc:
            ui.notify(f"Failed to save preset: {exc}", type="negative")

    def on_reload_preset():
        ui_state["suppress_autosave"] = True
        try:
            loaded = load_rig_config()
            reloaded_cad = load_persisted_cad_assets(loaded)
            cad_state["motor_bytes"] = reloaded_cad["motor_bytes"]
            cad_state["motor_ext"] = reloaded_cad["motor_ext"]
            cad_state["motor_file"] = reloaded_cad["motor_file"]
            cad_state["motor_name"] = reloaded_cad["motor_name"]
            cad_state["mount_bytes"] = reloaded_cad["mount_bytes"]
            cad_state["mount_ext"] = reloaded_cad["mount_ext"]
            cad_state["mount_file"] = reloaded_cad["mount_file"]
            cad_state["mount_name"] = reloaded_cad["mount_name"]
            inp_com.set_value(loaded["serial_port"])
            sel_baud.set_value(int(loaded["baud_rate"]))
            inp_mqtt_ip.set_value(loaded["mqtt_ip"])
            inp_mqtt_port.set_value(int(loaded["mqtt_port"]))
            inp_cal.set_value(float(loaded["cal_factor"]))
            inp_amb.set_value(float(loaded["ambient_temp_c"]))
            sel_cad_units.set_value(str(loaded["cad_units"]))
            chk_opt_mesh.set_value(bool(loaded["optimize_mesh"]))
            m_rx.set_value(float(loaded["motor_rot"][0]))
            m_ry.set_value(float(loaded["motor_rot"][1]))
            m_rz.set_value(float(loaded["motor_rot"][2]))
            m_ox.set_value(float(loaded["motor_off"][0]))
            m_oy.set_value(float(loaded["motor_off"][1]))
            m_oz.set_value(float(loaded["motor_off"][2]))
            p_rx.set_value(float(loaded["mount_rot"][0]))
            p_ry.set_value(float(loaded["mount_rot"][1]))
            p_rz.set_value(float(loaded["mount_rot"][2]))
            p_ox.set_value(float(loaded["mount_off"][0]))
            p_oy.set_value(float(loaded["mount_off"][1]))
            p_oz.set_value(float(loaded["mount_off"][2]))
            chk_auto_protect.set_value(bool(loaded["auto_protect"]))
            inp_max_curr.set_value(float(loaded["max_current_A"]))
            inp_min_volt.set_value(float(loaded["min_voltage_V"]))
            inp_hb_sec.set_value(float(loaded["heartbeat_timeout_s"]))
            inp_anom_pct.set_value(float(loaded["anomaly_threshold_pct"]))
            sel_filter_mode.set_value(str(loaded["filter_mode"]))
            inp_filter_win.set_value(int(loaded["filter_window"]))
            loaded_m_key = str(loaded.get("motor_key", "A2212_1000KV"))
            loaded_cm = resolve_motor_profile("CUSTOM", loaded.get("custom_motor"))
            inp_cm_name.set_value(str(loaded_cm["short_name"]))
            inp_cm_kv.set_value(float(loaded_cm["kv"]))
            inp_cm_r25.set_value(float(loaded_cm["r_25_ohm"]))
            inp_cm_cs.set_value(float(loaded_cm["c_stator_J_K"]))
            inp_cm_cb.set_value(float(loaded_cm["c_bell_J_K"]))
            inp_cm_ab.set_value(round(float(loaded_cm["area_bell_m2"]) * 1e4, 1))
            inp_cm_rm.set_value(float(loaded_cm["r_mount_K_W"]))
            inp_cm_thr.set_value(float(loaded_cm["sim_max_thrust_g"]))
            inp_cm_cur.set_value(float(loaded_cm["sim_max_current_A"]))
            sel_motor_type.set_value(loaded_m_key if loaded_m_key in MOTOR_PRESETS else "A2212_1000KV")
            apply_selected_motor(sync_limits_override=False)
            rebuild_cad_mesh()
            sync_safety_settings()
            ui.notify("Reloaded rig presets from rig_config.json!", type="info")
        finally:
            ui_state["suppress_autosave"] = False

    btn_save_preset.on_click(on_save_preset)
    btn_reload_preset.on_click(on_reload_preset)

    def rebuild_cad_mesh():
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
        new_fig, new_roles = build_3d_cad_figure(
            cad_state["cad_data"], t_s, t_b, t_m, t_a, motor_profile=engine.get_motor_profile()
        )
        cad_state["trace_roles"] = new_roles
        _plotly_replace_figure(plot_3d, new_fig)
        _update_cad_status_label()
        auto_save_rig_state()

    async def on_upload_motor(e):
        name, data = await _read_upload_event(e)
        rel_path, ext = save_cad_asset("motor", name, data)
        cad_state["motor_bytes"] = data
        cad_state["motor_ext"] = ext
        cad_state["motor_file"] = rel_path
        cad_state["motor_name"] = name
        rebuild_cad_mesh()
        engine.log_event("INFO", f"Saved motor CAD '{name}' to {rel_path} for auto-reload.")
        ui.notify(f"Loaded & saved motor CAD: {name}", type="positive")

    async def on_upload_mount(e):
        name, data = await _read_upload_event(e)
        rel_path, ext = save_cad_asset("mount", name, data)
        cad_state["mount_bytes"] = data
        cad_state["mount_ext"] = ext
        cad_state["mount_file"] = rel_path
        cad_state["mount_name"] = name
        rebuild_cad_mesh()
        engine.log_event("INFO", f"Saved PLA mount CAD '{name}' to {rel_path} for auto-reload.")
        ui.notify(f"Loaded & saved PLA mount CAD: {name}", type="positive")

    def on_clear_saved_cad():
        clear_saved_cad_assets()
        cad_state["motor_bytes"] = None
        cad_state["motor_ext"] = "stl"
        cad_state["motor_file"] = ""
        cad_state["motor_name"] = ""
        cad_state["mount_bytes"] = None
        cad_state["mount_ext"] = "stl"
        cad_state["mount_file"] = ""
        cad_state["mount_name"] = ""
        rebuild_cad_mesh()
        engine.log_event("INFO", "Cleared saved CAD models from saved_cad/ and reverted to fallback preview.")
        ui.notify("Cleared saved CAD models.", type="info")

    btn_clear_cad.on_click(on_clear_saved_cad)

    up_motor.on_upload(on_upload_motor)
    up_mount.on_upload(on_upload_mount)
    sel_cad_units.on_value_change(lambda _: rebuild_cad_mesh())
    chk_opt_mesh.on_value_change(lambda _: rebuild_cad_mesh())
    for ctrl in (m_rx, m_ry, m_rz, m_ox, m_oy, m_oz, p_rx, p_ry, p_rz, p_ox, p_oy, p_oz):
        ctrl.on_value_change(lambda _: rebuild_cad_mesh())

    async def on_upload_replay_csv(e):
        try:
            name, data = await _read_upload_event(e)
            recs = parse_telemetry_csv_bytes(data)
            engine.load_replay_records(recs, name)
            lbl_replay_status.set_text(f"✅ Ready to replay '{name}' ({len(recs):,} samples)")
            sel_source.set_value("replay")
            ui.notify(f"Loaded replay CSV: {name} ({len(recs):,} rows)", type="positive")
        except Exception as exc:
            lbl_replay_status.set_text(f"❌ Replay CSV Error: {exc}")
            ui.notify(f"Replay CSV Error: {exc}", type="negative")

    up_replay_csv.on_upload(on_upload_replay_csv)
    sel_replay_speed.on_value_change(lambda _: engine.set_replay_options(float(sel_replay_speed.value or 1.0), bool(chk_replay_loop.value)))
    chk_replay_loop.on_value_change(lambda _: engine.set_replay_options(float(sel_replay_speed.value or 1.0), bool(chk_replay_loop.value)))

    async def on_upload_baseline_csv(e):
        try:
            name, data = await _read_upload_event(e)
            recs = parse_telemetry_csv_bytes(data)
            ui_state["baseline_curves"] = build_baseline_curves(recs)
            ui_state["baseline_name"] = name
            lbl_baseline_status.set_text(f"✅ Baseline Active: {name} ({len(recs):,} samples)")
            engine.log_event("INFO", f"Loaded A/B baseline overlay '{name}'.")
            refresh_live_tick(force=True)
            ui.notify(f"Baseline overlay loaded: {name}", type="positive")
        except Exception as exc:
            ui.notify(f"Baseline CSV Error: {exc}", type="negative")

    def on_clear_baseline():
        ui_state["baseline_curves"] = None
        ui_state["baseline_name"] = ""
        lbl_baseline_status.set_text("No baseline overlay loaded.")
        refresh_live_tick(force=True)
        ui.notify("Cleared baseline overlay.", type="info")

    up_baseline_csv.on_upload(on_upload_baseline_csv)
    btn_clear_baseline.on_click(on_clear_baseline)

    def push_3d_thermal_restyle():
        t_s, t_b, t_m, t_a = engine.get_thermal_snapshot()
        restyle_dict, indices, title_txt = compute_3d_restyle_payload(
            cad_state["cad_data"], cad_state["trace_roles"], t_s, t_b, t_m, t_a,
            motor_profile=engine.get_motor_profile(),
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

    def _read_custom_motor_inputs() -> dict:
        base = dict(MOTOR_PRESETS["CUSTOM"])
        base["short_name"] = str(inp_cm_name.value or "Custom Motor").strip() or "Custom Motor"
        base["kv"] = int(float(inp_cm_kv.value or 1000))
        base["r_25_ohm"] = max(0.005, float(inp_cm_r25.value or 0.12))
        base["c_stator_J_K"] = max(1.0, float(inp_cm_cs.value or 14.0))
        base["c_bell_J_K"] = max(1.0, float(inp_cm_cb.value or 10.5))
        base["area_bell_m2"] = max(0.0002, float(inp_cm_ab.value or 23.0) / 1e4)
        base["r_mount_K_W"] = max(0.5, float(inp_cm_rm.value or 8.5))
        base["sim_max_thrust_g"] = max(50.0, float(inp_cm_thr.value or 900.0))
        base["sim_max_current_A"] = max(1.0, float(inp_cm_cur.value or 16.0))
        base["default_max_current_A"] = float(inp_max_curr.value or 18.0)
        base["min_voltage_V"] = float(inp_min_volt.value or 10.5)
        return base

    def _update_motor_spec_banner(prof: dict):
        lbl_motor_pill.set_text(f"⚡ {prof['short_name']}")
        lbl_motor_specs.set_text(
            f"KV: {int(prof['kv'])} | Prop: {prof['recommended_prop']} | "
            f"R₂₅: {float(prof['r_25_ohm']):.3f} Ω | Cₛ: {float(prof['c_stator_J_K']):.1f} J/K | "
            f"A_bell: {float(prof['area_bell_m2']) * 1e4:.1f} cm² | Rec Max I: {float(prof['default_max_current_A']):.0f} A"
        )

    def apply_selected_motor(_=None, sync_limits_override=None):
        m_key = str(sel_motor_type.value or "A2212_1000KV")
        is_custom = (m_key == "CUSTOM")
        custom_motor_row.set_visibility(is_custom)

        if is_custom:
            prof = _read_custom_motor_inputs()
            do_sync = False
        else:
            prof = resolve_motor_profile(m_key)
            do_sync = bool(chk_sync_motor_limits.value) if sync_limits_override is None else bool(sync_limits_override)

        engine.set_motor_profile(m_key, prof, sync_limits=do_sync)
        if do_sync:
            inp_max_curr.set_value(float(prof["default_max_current_A"]))
            inp_min_volt.set_value(float(prof["min_voltage_V"]))

        _update_motor_spec_banner(prof)
        t_s, t_b, t_m, t_a = engine.get_thermal_snapshot()
        new_fig, new_roles = build_3d_cad_figure(cad_state["cad_data"], t_s, t_b, t_m, t_a, motor_profile=prof)
        cad_state["trace_roles"] = new_roles
        _plotly_replace_figure(plot_3d, new_fig)
        auto_save_rig_state()
        refresh_live_tick(force=True)
        ui.notify(f"Active Motor: {prof['short_name']} (R₂₅={prof['r_25_ohm']:.3f} Ω)", type="info")

    sel_motor_type.on_value_change(apply_selected_motor)
    btn_apply_custom_motor.on_click(lambda: apply_selected_motor(sync_limits_override=False))
    _update_motor_spec_banner(engine.get_motor_profile())

    def sync_safety_settings(_=None):
        engine.set_safety_limits(
            auto_protect=bool(chk_auto_protect.value),
            max_current_A=float(inp_max_curr.value or 18.0),
            min_voltage_V=float(inp_min_volt.value or 10.5),
            heartbeat_timeout_s=float(inp_hb_sec.value or 1.5),
        )
        ui_state["anomaly_threshold_pct"] = float(inp_anom_pct.value or 5.0)
        ui_state["filter_mode"] = str(sel_filter_mode.value or "Raw")
        ui_state["filter_window"] = int(inp_filter_win.value or 9)
        if chk_auto_protect.value:
            lbl_protect_pill.set_text("🛡️ Auto-Protect ON")
            lbl_protect_pill.props("color=teal-8")
        else:
            lbl_protect_pill.set_text("⚠️ Auto-Protect OFF")
            lbl_protect_pill.props("color=orange-9")
        auto_save_rig_state()

    for s_ctrl in (chk_auto_protect, inp_max_curr, inp_min_volt, inp_hb_sec, inp_anom_pct, sel_filter_mode, inp_filter_win):
        s_ctrl.on_value_change(sync_safety_settings)
    sync_safety_settings()

    def on_pwm_slider_change(e):
        pwm_val = int(e.value)
        lbl_pwm_readout.set_text(f"{pwm_val} µs")
        engine.set_target_pwm(pwm_val)

    def on_cal_factor_change(e):
        val = float(e.value or 1.0)
        engine.set_cal_factor(val)
        auto_save_rig_state()

    def on_ambient_change(e):
        engine.set_ambient_temp(float(e.value or 25.0))
        auto_save_rig_state()

    slider_pwm.on_value_change(on_pwm_slider_change)
    inp_cal.on_value_change(on_cal_factor_change)
    inp_amb.on_value_change(on_ambient_change)
    sel_source.on_value_change(lambda e: engine.set_source_mode(str(e.value)))
    for conn_ctrl in (inp_com, sel_baud, inp_mqtt_ip, inp_mqtt_port):
        conn_ctrl.on_value_change(lambda _: auto_save_rig_state())

    def on_guided_cal():
        try:
            new_cal = compute_guided_cal_factor(
                current_cal=float(inp_cal.value or 1.0),
                measured_thrust_g=float(ui_state["latest_raw_thrust_g"]),
                known_mass_g=float(inp_known_mass.value or 0.0),
            )
            inp_cal.set_value(new_cal)
            engine.set_cal_factor(new_cal)
            auto_save_rig_state()
            engine.log_event("INFO", f"Guided calibration saved HX711 factor {new_cal:.4f} to rig_config.json (ref={float(inp_known_mass.value):.1f} g).")
            ui.notify(f"✅ Saved Calibration Factor: {new_cal:.4f}", type="positive")
        except Exception as exc:
            ui.notify(f"Calibration Error: {exc}", type="warning")

    btn_guided_cal.on_click(on_guided_cal)

    def on_connect_esp():
        try:
            engine.probe_serial(str(inp_com.value).strip(), int(sel_baud.value))
            lbl_esp_msg.set_text(f"✅ Connected to {inp_com.value} @ {int(sel_baud.value)}")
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
        mode = str(sel_source.value or "hardware")
        if mode == "hardware" and not engine.is_connected:
            ui.notify("Verify ESP32 first in ⚙️ ESP32 & Demo (or switch Source to Synthetic Simulator)!", type="warning")
            return
        if mode == "replay" and not engine.replay_records:
            ui.notify("Upload a telemetry CSV in ⚙️ ESP32 & Demo first!", type="warning")
            return
        engine.start(
            str(inp_com.value).strip(),
            int(sel_baud.value),
            str(inp_mqtt_ip.value).strip(),
            int(inp_mqtt_port.value),
            source_mode=mode,
        )
        ui.notify(f"50 Hz Link Started ({mode.upper()})", type="positive")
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
        err = engine.emergency_stop("Manual Operator E-STOP")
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
        if engine.source_mode == "replay":
            ui.notify("Missions are disabled during CSV Replay mode.", type="warning")
            return
        engine.start_mission()
        slider_pwm.disable()
        lbl_mission_badge.set_text("🟢 Hover Cycle Active")
        ui.notify("Automated 22s Hover Cycle Started — Hands off controls!", type="positive")

    btn_mission.on_click(on_start_mission)

    def on_start_sweep():
        if not engine.is_running:
            ui.notify("Click ▶️ Start Link first!", type="warning")
            return
        if engine.source_mode == "replay":
            ui.notify("Step Sweeps are disabled during CSV Replay mode.", type="warning")
            return
        engine.start_custom_sweep(
            int(inp_sw_start.value or 1100),
            int(inp_sw_end.value or 1800),
            int(inp_sw_step.value or 100),
            float(inp_sw_hold.value or 3.0),
        )
        slider_pwm.disable()
        ui.notify("Custom PWM Step Sweep Started!", type="positive")

    btn_run_sweep.on_click(on_start_sweep)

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
        empty_payloads = compute_2d_restyle_payloads([], [], baseline_curves=ui_state["baseline_curves"])
        _plotly_call(plot_transient, "restyle", empty_payloads["transient"], [0, 1])
        _plotly_call(plot_elec, "restyle", empty_payloads["elec"], [0, 1])
        _plotly_call(plot_thrust, "restyle", empty_payloads["thrust"], [0, 1, 2])
        _plotly_call(plot_eff, "restyle", empty_payloads["eff"], [0, 1, 2])
        for plot_el in (plot_transient, plot_elec, plot_thrust, plot_eff):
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
        _download_bytes(csv_bytes, fname, media_type="text/csv")
        ui.notify(f"Exported {len(full_copy):,} rows to {fname}", type="positive")

    btn_export_csv.on_click(on_export_csv)

    def on_export_report():
        full_copy = engine.get_full_log_copy()
        if len(full_copy) < 3:
            ui.notify("Record at least 3 telemetry samples before generating a report.", type="warning")
            return
        try:
            report_bytes = generate_engineering_report_html(
                full_records=full_copy,
                events=engine.get_event_log_copy(),
                source_mode=engine.source_mode,
                baseline_name=ui_state["baseline_name"],
                motor_profile=engine.get_motor_profile(),
            )
            fname = f"DEP_Test_Report_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.html"
            _download_bytes(report_bytes, fname, media_type="text/html")
            engine.log_event("INFO", f"Exported Engineering Test Report '{fname}' ({len(full_copy):,} samples).")
            ui.notify(f"Exported {fname} (open in browser & press Ctrl+P to save as PDF)", type="positive", timeout=5000)
        except Exception as exc:
            ui.notify(f"Report Generation Error: {exc}", type="negative")

    btn_export_report.on_click(on_export_report)

    # F. SINGLE COORDINATED LIVE TIMER (ZERO-FLICKER RESTYLE)
    def refresh_live_tick(force: bool = False):
        if not engine.is_running and not force:
            return

        max_pts = LIVE_SWEEP_MAX_POINTS if engine.is_running else 1200
        snap = engine.get_snapshot(max_sweep_points=max_pts)
        t_stator, t_bell, t_mount = snap["t_stator"], snap["t_bell"], snap["t_mount"]
        margin = PLA_CRITICAL_TEMP_C - t_mount

        mode_tag = {"hardware": "HW", "simulator": "SIM", "replay": "CSV"}.get(snap["source_mode"], "HW")
        if snap["source_mode"] == "hardware":
            conn_badge = "🟢 ESP32 Ready" if snap["is_connected"] else "🔴 ESP32 Disconnected"
        elif snap["source_mode"] == "simulator":
            conn_badge = "🧪 Simulator"
        else:
            conn_badge = "📼 CSV Replay"
        link_badge = f"🟢 {snap['rx_hz']:.0f} Hz" if snap["is_running"] else "⏸️ Paused"
        lbl_header_status.set_text(
            f"{conn_badge} ({mode_tag}) | {link_badge} | PWM: {snap['active_pwm']} µs | Logged: {snap['full_count']:,}"
        )

        if snap["mission_active"]:
            slider_pwm.disable()
            lbl_mission_badge.set_text(snap["mission_status_label"])
        else:
            slider_pwm.enable()
            lbl_mission_badge.set_text(snap["mission_status_label"])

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

        if snap["watchdog_alert"]:
            alert_banner.classes(remove="bg-amber-900/90 border-amber-500 text-amber-100",
                                 add="bg-red-900/95 border border-red-500 text-white")
            lbl_alert_text.set_text(f"🚨 SAFETY / WATCHDOG DISARMED MOTOR (1000 µs): {snap['watchdog_alert']}")
            alert_banner.set_visibility(True)
        elif t_mount >= PLA_CRITICAL_TEMP_C:
            alert_banner.classes(remove="bg-amber-900/90 border-amber-500 text-amber-100",
                                 add="bg-red-900/95 border border-red-500 text-white")
            lbl_alert_text.set_text(
                f"🚨 PLA MOUNT THERMAL ALERT ({t_mount:.1f} °C ≥ {PLA_CRITICAL_TEMP_C:.0f} °C): "
                "PLA mount approaching glass transition (60 °C)! Reduce throttle immediately or press EMERGENCY STOP."
            )
            alert_banner.set_visibility(True)
        elif snap["derating_active"]:
            alert_banner.classes(remove="bg-red-900/95 border-red-500 text-white",
                                 add="bg-amber-900/90 border border-amber-500 text-amber-100")
            lbl_alert_text.set_text(
                f"🛡️ ACTIVE THERMAL DERATING ({t_mount:.1f} °C ≥ {PLA_DERATE_TEMP_C:.0f} °C): "
                f"Auto-Protect capped ESC command to {snap['active_pwm']} µs to protect PLA mount."
            )
            alert_banner.set_visibility(True)
        elif t_mount >= PLA_CAUTION_TEMP_C:
            alert_banner.classes(remove="bg-red-900/95 border-red-500 text-white",
                                 add="bg-amber-900/90 border border-amber-500 text-amber-100")
            lbl_alert_text.set_text(
                f"⚠️ PLA Mount Warming Up ({t_mount:.1f} °C): Approaching {PLA_DERATE_TEMP_C:.0f} °C derate / {PLA_CRITICAL_TEMP_C:.0f} °C limit."
            )
            alert_banner.set_visibility(True)
        else:
            alert_banner.set_visibility(False)

        live_recs = snap["live"] if snap["is_running"] else snap["sweep"]
        payloads = compute_2d_restyle_payloads(
            live_recs,
            snap["sweep"],
            filter_mode=ui_state["filter_mode"],
            filter_window=ui_state["filter_window"],
            baseline_curves=ui_state["baseline_curves"],
        )

        if snap["live"]:
            latest = snap["live"][-1]
            ui_state["latest_raw_thrust_g"] = float(latest["thrust_g"])
            display_thrust = payloads["latest_filtered_thrust_g"] if ui_state["filter_mode"] != "Raw" else latest["thrust_g"]
            lbl_thrust.set_text(f"{display_thrust:.1f} g")
            lbl_vib.set_text(f"±{payloads['vibration_std_g']:.2f} g")
            lbl_power.set_text(f"{latest['power_W']:.1f} W")
            lbl_voltage.set_text(f"{latest['voltage']:.2f} V")
            lbl_current.set_text(f"{latest['current_A']:.2f} A")
            lbl_eff.set_text(f"{latest['efficiency_g_W']:.2f} g/W")
            lbl_cal_live_read.set_text(f"Current Live Reading: {latest['thrust_g']:.2f} g")
            phys_thrust = display_thrust
        else:
            ui_state["latest_raw_thrust_g"] = 0.0
            lbl_thrust.set_text("0.0 g")
            lbl_vib.set_text("±0.00 g")
            lbl_power.set_text("0.0 W")
            lbl_voltage.set_text("0.00 V")
            lbl_current.set_text("0.00 A")
            lbl_eff.set_text("0.00 g/W")
            lbl_cal_live_read.set_text("Current Live Reading: 0.00 g")
            phys_thrust = 0.0

        lbl_t_stator.set_text(f"{t_stator:.1f} °C")
        lbl_t_bell.set_text(f"{t_bell:.1f} °C")
        lbl_t_mount.set_text(f"{t_mount:.1f} °C")
        lbl_t_margin.set_text(f"{margin:+.1f} °C to 55°C limit")
        lbl_t_margin.classes(
            remove="text-emerald-400 text-red-400 text-gray-400",
            add="text-emerald-400" if margin > 0 else "text-red-400",
        )

        ans = snap["ansys"]
        res = compute_twin_residual(
            phys_thrust_g=phys_thrust,
            active_pwm=snap["active_pwm"],
            ansys_rom_thrust_g=ans["rom_predicted_thrust"],
            poly_coeffs=payloads["poly_coeffs"],
            anomaly_threshold_pct=ui_state["anomaly_threshold_pct"],
        )
        lbl_rom_status.set_text(str(ans["rom_status"]))
        lbl_rom_temp.set_text(f"{ans['rom_temp_c']:.1f} °C")
        lbl_rom_thrust.set_text(f"{res['virtual_thrust_g']:.1f} g")
        lbl_rom_err.set_text(f"{res['residual_g']:+.1f} g ({res['residual_pct']:+.1f}%) vs {res['ref_source']}")
        lbl_rom_err.set_visibility(True)

        lbl_res_val.set_text(f"{res['residual_g']:+.1f} g")
        lbl_res_sub.set_text(f"{res['residual_pct']:+.1f}% ({res['ref_source']})")
        lbl_res_sub.set_visibility(True)

        if res["is_anomaly"]:
            lbl_anom_card.set_text("🔴 Drift Detected")
            lbl_anom_sub.set_text(f"|{res['residual_pct']:.1f}%| > {ui_state['anomaly_threshold_pct']:.1f}% threshold")
            lbl_res_sub.classes(remove="text-emerald-400 text-gray-400", add="text-red-400")
        else:
            lbl_anom_card.set_text("🟢 Nominal")
            lbl_anom_sub.set_text(f"Within ±{ui_state['anomaly_threshold_pct']:.1f}% limit")
            lbl_res_sub.classes(remove="text-red-400 text-gray-400", add="text-emerald-400")

        lbl_buf_stats.set_text(
            f"Live Window: {snap['live_count']} / {LIVE_TIME_WINDOW_SAMPLES} | "
            f"Full CSV Log: {snap['full_count']:,} samples ({snap['duration_s']:.1f} s)"
        )
        if snap["events"]:
            event_lines = [f"[{ev['time']}] [{ev['level']}] {ev['message']}" for ev in snap["events"][:8]]
            lbl_event_console.set_text("\n".join(event_lines))

        if live_recs:
            if not ui_state["has_cleared_empty_annotations"]:
                for p in (plot_transient, plot_elec, plot_thrust, plot_eff):
                    _plotly_call(p, "relayout", {"annotations": []})
                ui_state["has_cleared_empty_annotations"] = True

            _plotly_call(plot_transient, "restyle", payloads["transient"], [0, 1])
            _plotly_call(plot_elec, "restyle", payloads["elec"], [0, 1])
            _plotly_call(plot_thrust, "restyle", payloads["thrust"], [0, 1, 2])
            _plotly_call(plot_eff, "restyle", payloads["eff"], [0, 1, 2])

            latest = snap["live"][-1] if snap["live"] else live_recs[-1]
            evtol_lift_kg = (phys_thrust * 8.0) / 1000.0
            evtol_power_kW = (latest["power_W"] * 8.0) / 1000.0
            m_txt = snap["mission_status_label"] if snap["mission_active"] else "🛸 8-Rotor eVTOL Extrapolation"
            lbl_evtol.set_text(
                f"{m_txt}  |  Projected Lift: {evtol_lift_kg:.2f} kg  |  "
                f"Projected Power: {evtol_power_kW:.2f} kW  |  {payloads['poly_str']}"
            )
        elif ui_state["baseline_curves"] is not None:
            _plotly_call(plot_thrust, "restyle", payloads["thrust"], [0, 1, 2])
            _plotly_call(plot_eff, "restyle", payloads["eff"], [0, 1, 2])

        cad_period = ui_state["cad_refresh_s"]
        now_t = time.time()
        if snap["is_running"] and cad_period > 0 and (now_t - ui_state["last_3d_update_t"] >= cad_period):
            push_3d_thermal_restyle()
            ui_state["last_3d_update_t"] = now_t

    live_timer = ui.timer(0.25, lambda: refresh_live_tick(force=False))

    def on_2d_rate_change(e):
        live_timer.interval = float(e.value)

    def on_3d_rate_change(e):
        ui_state["cad_refresh_s"] = float(e.value)

    sel_2d_fps.on_value_change(on_2d_rate_change)
    sel_3d_fps.on_value_change(on_3d_rate_change)

    # All widgets initialized — enable automatic persistence for all subsequent user edits
    ui_state["suppress_autosave"] = False
    _latest_rig_cfg.clear()
    _latest_rig_cfg.update(collect_current_rig_config())
    refresh_live_tick(force=True)


if __name__ in {"__main__", "__mp_main__"}:
    ui.run(
        title="DEP Digital Twin Analytics Engine v20",
        dark=True,
        native=True,
        window_size=(1600, 950),
        fullscreen=False,
        reload=False,
    )