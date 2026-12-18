# 🚁 Digital Twin Framework for Real-Time Rotor Thrust, Power & 3D Thermal Monitoring in DEP Systems

![Complete Physical DEP Hardware Test Bench](Real_Project_Hardware.jpg)

A real-time, bidirectional **Cyber-Physical Digital Twin** designed to evaluate Distributed Electric Propulsion (DEP) units for Electric Vertical Takeoff and Landing (eVTOL) aircraft. Built upon the **ISO 23247 reference architecture**, this framework links a 100% 3D-printed horizontal cantilever thrust stand to a multi-threaded Python analytics engine, an exact-CAD 3D thermal solver, closed-loop safety watchdogs, and Ansys Twin Builder over MQTT.

---

## ⚡ Key Engineering Highlights

- **Standalone Zero-Flicker Desktop App (`Python_Code/Main_Code_21.py` — Latest):** Wraps an event-driven **NiceGUI** (FastAPI + Vue/Quasar WebSocket) dashboard inside a native Windows `pywebview` (Edge WebView2) 1600×950 window with zero browser chrome and native CSV/HTML downloads. Eliminates script reruns and opacity flashing by updating KPIs in-place and driving all 2D charts and the 3D CAD viewer strictly via `Plotly.restyle()` / `Plotly.relayout()` deltas (3D CAD sends STL/OBJ triangles **once** on load and streams **only** per-vertex temperatures live).
- **Full Auto-Persistence Across Restarts (`rig_config.json` + `saved_cad/`):** Automatically caches uploaded Motor and PLA Mount `.stl`/`.obj` CAD files into `saved_cad/` and auto-saves your HX711 calibration factor, COM/MQTT settings, active motor profile, safety watchdog limits, and all 12 CAD 6-DOF offsets to `rig_config.json` whenever changed and on window close—reloading your exact test rig state on next launch.
- **Selectable Multi-Motor Profile Engine (`MOTOR_PRESETS` + Custom Mode):** Switch live between 5 datasheet-backed BLDC motor profiles (**A2212 1000KV**, **A2212 1400KV**, **2207 2400KV**, **2216 880KV**, **5010 360KV Pancake**) or enter a **Custom Motor**. Switching motors automatically re-parameterizes the 2-node LPTN thermal solver ($R_{25}$, $C_{\text{stator}}$, $C_{\text{bell}}$, $R_{\text{gap}}$, $R_{\text{mount}}$, $A_{\text{bell}}$), updates the 50 Hz simulator curves, syncs recommended current/voltage cutouts, scales the fallback 3D bell, and tags all CSV logs and HTML test reports.
- **Closed-Loop Cyber-Physical Safety & Watchdogs (`Auto-Protect`):** Upgrades passive thermal alerts into active hardware protection inside the 50 Hz background thread:
  - **Proportional Thermal Derating ($52\,^\circ\text{C} \le T_{\text{mount}} < 55\,^\circ\text{C}$):** Smoothly caps ESC PWM downward from `1600 µs` to `1200 µs` to shed $I^2 R$ heat.
  - **Thermal Auto-E-Stop ($T_{\text{mount}} \ge 55\,^\circ\text{C}$):** Immediately flushes a `1000 µs` ESC disarm packet before the 3D-printed PLA mount reaches glass transition ($T_g \approx 60\,^\circ\text{C}$).
  - **Electrical & Heartbeat Cutouts:** Auto-disarms on over-current (default `18 A`), 12V SMPS brownout under load (default `< 10.5 V`), or USB serial heartbeat loss (`> 1.5 s`), logging every event to a live timestamped **Safety Event Console**.
- **Offline Demo & Replay Mode (Hardware-Free Evaluator Validation):** Includes a built-in **50 Hz Synthetic BLDC Physics Simulator** (responding live to throttle sliders, hover cycles, step sweeps, thermal derating, and E-Stop) plus a **50 Hz CSV Playback Engine** (`1×`, `2×`, `5×` + loop) to replay archived runs without powering the 12V SMPS.
- **Exact-CAD 3D Thermal Digital Twin (`Mesh3d` + Explicit Turbo):** Steps a real-time 2-node **Lumped-Parameter Thermal Network (LPTN)** on every 50 Hz packet and maps live gradients onto auto-detected or uploaded `.stl`/`.obj` CAD geometry using an explicit 15-stop Ansys/Google **Turbo** colorscale on a white canvas, with automatic NumPy voxel mesh decimation ($\le 3,500$ triangles/part for WebGL stability) and independent 6-DOF motor/mount alignment controls.
- **Deeper Propulsion Analytics & Benchmarking:**
  - **Physical vs. Virtual Residual Monitor:** Tracks live thrust deviation (`g` & `%`) against Ansys ROM predictions or the fitted quadratic model and flags **`🔴 Drift Detected`** above a configurable threshold (default `5%`).
  - **Custom Automated PWM Step-Sweep Builder:** Configure Start PWM, End PWM, Step Size, and Hold Duration alongside the 22-second Autonomous Hover Cycle.
  - **Multi-Run A/B Propeller Baseline Overlay:** Load any saved CSV as a dashed amber reference curve on the Thrust and Efficiency charts.
  - **Live Signal Filtering & Vibration KPI:** Toggle between **Raw**, **Moving Average**, and **Savitzky-Golay** thrust filtering while monitoring detrended mechanical vibration (**$\pm 1\sigma$ g**).
- **Lab Workflow & One-Click Reporting:**
  - **Guided Load Cell Calibration Calculator:** Enter a known reference mass (e.g., `500 g`) after taring to automatically compute, apply, and save the polarity-corrected HX711 factor.
  - **One-Click Engineering Test Report (HTML / Printable PDF):** Exports a self-contained report with executive KPIs, 8-rotor lift projections, fitted quadratic equation, 200-DPI Matplotlib/Seaborn charts, and the full safety event log.
- **Custom 32A Hardware Modification (`R100` → `R010`):** Replaces the factory $0.1\,\Omega$ shunt resistor on the CJMCU-219 (INA219) with a **$0.01\,\Omega$ 3W SMD2512 sense resistor**, cutting shunt heat dissipation by $10\times$ ($22.5\,\text{W} \rightarrow 2.25\,\text{W}$ at $15\,\text{A}$) and raising the current ceiling from $3.2\,\text{A}$ to $32\,\text{A}$.

---

## 📁 Repository Structure

```text
dep-evtol-digital-twin/
├── 3D_Model/                                    # Fusion 360 (.f3d/.f3z), STEP, SolidWorks & STL CAD files
│   ├── Full Assembly.f3z / Full Assembly.step
│   ├── BLDC Motor A2212.f3d / .step
│   ├── Motor Mount.f3d / Motor Mount.stl        # Horizontal PLA motor mount (auto-detected by 3D thermal twin)
│   └── Bottom Stand.f3z / Bottom Stand.stl
├── Arduino_Code/
│   ├── DTI_Main_Code_ESP32_New/                 # Latest ESP32 Core v3.x.x edge firmware (50 Hz JSON + R010 10x scaling)
│   ├── Load_Cell_Calibration/                   # Standalone HX711 calibration utility sketch
│   └── ...                                      # Legacy ESP32 / ESP8266 reference sketches
├── Drawings/                                    # Engineering drawings (PDF/PNG) & load cell mechanical diagrams
├── Python_Code/
│   ├── Main_Code_21.py                          # Latest: Full Cyber-Physical Suite (Auto-Persist CAD/Cal + Multi-Motor + Watchdogs + Sim/Replay)
│   └── Older Versions/                          # Main_Code_1.py ... Main_Code_18.py & Main_Code_18_NiceGUI.py
├── Schematics/                                  # Main Schematic DTI (PDF/PNG), ESP32 pinouts & load cell wiring
├── Full-Assembly-Rendering.jpg
├── Main_Schematic_2026-10-10.jpg
├── Real_Project_Hardware.jpg
├── test-stand.jpg
├── requirements.txt                             # Full Python dependency manifest (NiceGUI, pywebview, SciPy, Streamlit)
└── README.md
```

---

## 🛠️ Hardware Architecture & Bill of Materials

| Subsystem | Component / Specification |
| :--- | :--- |
| **Microcontroller** | ESP32-WROOM-32 38-Pin Dual-Core Development Board |
| **Propulsion** | A2212 1000KV BLDC Outrunner Motor + 30A ESC + 1045 Propeller *(or any selected preset/custom motor)* |
| **Power Supply** | 12V 25A (300W) Industrial SMPS (AC Earth Grounded) + 12AWG Silicone Leads |
| **Hardware Safety** | 20A 12V Heavy-Duty Illuminated Toggle Switch (with safety cover) |
| **Thrust Sensing** | 5kg Straight-Bar Aluminum Load Cell (`80x12.7x12.7mm`) + HX711 24-Bit ADC |
| **Power Sensing** | CJMCU-219 (INA219) I2C Sensor (Modified with `0.01Ω` 3W SMD2512 Shunt) |
| **Structure** | Custom FDM 3D-Printed PLA Bottom Stand (`60x60mm` base) & Cantilever Motor Mount |

### Pinout & Wiring Configuration

![Schematic](Main_Schematic_2026-10-10.jpg)

```text
[AC Mains Wall Power]
   ├── Live (L), Neutral (N), & Earth (E) ──► [12V 25A SMPS Input] (Earth required for safety & EMI filtering)

[12V 25A SMPS Output]
   ├── V+ (12AWG) ──► [20A Toggle Switch Pin 1] ──► [Switch Pin 2] ──► [INA219 VIN+] ──► [INA219 VIN-] ──► [30A ESC V+]
   └── V- (12AWG) ────────────────┬────────────────────────────────────────────────────────────────────────► [30A ESC V-]
                                  └──► [20A Toggle Switch Pin 3] (LED Ground)                                   │
[ESP32-WROOM-32 (38-Pin)]                                                                                       ├─► BLDC 1, 2, 3
   ├── 3V3 (Pin 1)  ────► [HX711 VCC] & [INA219 VCC]                                                            │
   ├── GND (Pin 14) ────► [HX711 GND] & [INA219 GND] & [30A ESC -ve (Pin 6)] ◄──────────────────────────────────┘
   ├── G18 (Pin 28) ────► [30A ESC SIGNAL (Pin 4)]  (Note: ESC +ve 5V BEC is DISCONNECTED)
   ├── G4  (Pin 32) ────► [HX711 DT  (Pin 2)]
   ├── G5  (Pin 29) ────► [HX711 SCK (Pin 3)]
   ├── G21 (Pin 25) ────► [INA219 SDA (Pin 3)]
   └── G22 (Pin 22) ────► [INA219 SCL (Pin 4)]
```

---

# 🛠️ Complete Build, Wiring & Execution Guide

## Phase 1: Current Sensor Hardware Modification (`R100` → `R010`)

Before wiring the power rail, modify the stock **INA219** module to handle the 12A–15A+ peak current of the A2212 BLDC motor without thermal burnout:

1. **Locate the Factory Shunt:** Identify the surface-mount `R100` ($0.1\,\Omega$) shunt resistor across `VIN+` and `VIN-` on the CJMCU-219 board.
2. **Desolder `R100`:** Apply flux and remove the factory shunt using a hot-air station or wide chisel-tip soldering iron, then clean the pads with solder wick.
3. **Solder `R010`:** Install a **$0.01\,\Omega$ (`R010`) 3W SMD2512 sense resistor** with solid thermal fillets. This lowers shunt power dissipation by $10\times$ ($P = I^2 R$) and expands the measurable current range to **32A**.
4. **Verify Continuity:** Check across `VIN+` and `VIN-` with a multimeter and confirm no adjacent I2C pins (`SDA`, `SCL`, `VCC`, `GND`) are bridged.

---

## Phase 2: 3D-Printed Mechanical Cantilever Assembly

<p align="center">
  <img src="Full-Assembly-Rendering.jpg" width="270" alt="DEP Digital Twin CAD Rendering">
  <img src="test-stand.jpg" width="270" alt="3D-Printed Cantilever Thrust Stand">
</p>

All structural parts are 3D-printed in **PLA** (50%+ infill recommended) to damp motor vibration and apply thrust perpendicular to the 5kg straight-bar load cell. STL and Fusion 360 source files are located in `3D_Model/`.

1. **Anchor the Bottom Stand:** Clamp `3D_Model/Bottom Stand.stl` securely to the edge of a sturdy workbench using heavy-duty C-clamps.
2. **Mount the Load Cell (Fixed End):** Insert the lower end of the `80mm` load cell vertically into the Bottom Stand pocket and fasten with two **M4×25 bolts** and **M4 hex nuts**.
3. **Attach the Horizontal Motor Mount (Floating End):** Slip `3D_Model/Motor Mount.stl` over the floating upper end of the load cell and fasten with two **M5×30 bolts** and **M5 hex nuts**.
4. **Mount the BLDC Motor:** Bolt the **A2212 1000KV motor** horizontally onto the circular face of the PLA Motor Mount using the Ø3 mm mounting holes.

> [!IMPORTANT]
> **Do NOT attach the 1045 propeller yet.** Complete all electrical wiring, EMI verification, and ESC arming checks with an unloaded shaft first.

---

## Phase 3: High-Current, Safety Switch & EMI-Resistant Logic Wiring

1. **AC Mains Power (SMPS Input):** Connect Live (L), Neutral (N), and **Earth (E)** to the 12V 25A SMPS. Earth grounding is required for electrical safety and PWM switching-noise suppression.
2. **High-Current Power Path (12AWG) & Safety Switch:**
   - Route SMPS `V+` through the **20A Illuminated Toggle Switch** (`Pin 1` → `Pin 2`), then to `INA219 VIN+` → `INA219 VIN-` → `30A ESC V+`.
   - Connect the switch's third offset LED ground pin (`Pin 3`) to SMPS `V-`.
   - Route SMPS `V-` directly to `30A ESC V-`.
3. **3.3V Logic Power & Common Ground:**
   - Power `HX711 VCC` and `INA219 VCC` strictly from the ESP32 `3V3` rail.
   - Tie `ESP32 GND`, `HX711 GND`, `INA219 GND`, and `ESC -ve` to a single common ground reference.

> [!CAUTION]
> **Isolate the ESC 5V BEC (`+ve`):** Leave the `+5V` BEC wire on the 30A ESC completely disconnected. The ESP32 uses **3.3V logic**; feeding 5V into the sensors or GPIO pins will permanently damage the board.

> [!TIP]
> **EMI Isolation for the Load Cell:** Keep the four analog load cell wires (`E+`, `E-`, `A+`, `A-`) at least **5–10 cm away** from the 12V power leads and ESC motor phase wires. Mount the HX711 close to the load cell, twist the `A+/A-` and `E+/E-` wire pairs tightly, and cross power cables at 90° if a crossover is unavoidable.

---

## Phase 4: Flashing the ESP32 Edge Firmware

1. **Clone the Repository:**
   ```bash
   git clone https://github.com/MechEngineerDhruv/dep-evtol-digital-twin.git
   cd dep-evtol-digital-twin
   ```
2. **Open Latest Firmware:** Open `Arduino_Code/DTI_Main_Code_ESP32_New/DTI_Main_Code_ESP32_New.ino` in the Arduino IDE.
3. **Select Board & Core:** Install **esp32** by Espressif Systems (**v3.x.x**, required for the `ledcAttach(ESC_PIN, 50, 16)` API) and select **ESP32 Dev Module**.
4. **Install Required Arduino Libraries:** `Adafruit INA219`, `HX711_ADC`, and `ArduinoJson` (v6.x).
5. **Upload & Free Port:** Flash the ESP32 (hold **BOOT** if `Connecting...` stalls), then close the Arduino Serial Monitor completely so the `COM` port is free for Python.

---

## Phase 5: Python Digital Twin Setup (NiceGUI Desktop, Simulator, 3D CAD & MQTT)

1. **Create & Activate a Virtual Environment (Recommended):**
   ```bash
   python -m venv venv
   # Windows PowerShell:
   venv\Scripts\activate
   # macOS / Linux:
   source venv/bin/activate
   ```
2. **Install Dependencies:**
   ```bash
   pip install --upgrade -r requirements.txt
   ```
   *(If upgrading an existing environment from NumPy 1.x to 2.x and you see `AttributeError: _ARRAY_API not found`, run `pip install --upgrade pyarrow numpy scipy pandas seaborn` inside `venv`.)*
3. **Optional — Start MQTT Broker for Ansys Co-Simulation:** Start **Eclipse Mosquitto** locally (port `1883`). For multi-PC Ansys Twin Builder co-simulation over LAN/Tailscale, configure `mosquitto.conf` with `listener 1883 0.0.0.0` and `allow_anonymous true`. The dashboard automatically degrades to local Python thermal mode if Mosquitto is offline.
4. **Launch the Real-Time Dashboard:**
   - **Latest Full Cyber-Physical Desktop Suite (Recommended — Auto-Persist CAD/Cal + Multi-Motor + Watchdogs):**
     ```bash
     python Python_Code/Main_Code_21.py
     ```
   - **Hardware-Free Evaluator Demo:** Inside `Main_Code_21.py`, open **⚙️ ESP32 & Demo**, switch **Telemetry Source Mode** to **🧪 Synthetic 50 Hz Simulator** (or upload a CSV for **📼 Offline CSV Replay**), and click **▶️ Start Link**.
   *(On Windows without activating `venv`, prefix commands with `venv\Scripts\python.exe`.)*

---

## Phase 6: Calibration, CAD Alignment & Live Testing Protocol

### Step 1: Dry Run & EMI Check (No Propeller)
1. Confirm the 1045 propeller is **removed**, plug in the ESP32 USB, and power the 12V SMPS.
2. Flip the **20A Toggle Switch ON** and wait 3 seconds for the ESC 3-beep initialization chime (`1000 µs` arming signal).
3. Open **✈️ Flight & Sweep** and select your **⚡ Motor Under Test** (default: `A2212 1000KV`).
4. Open **⚙️ ESP32 & Demo**, enter your `COM` port (`115200` baud), and click **🔌 Verify ESP32**.
5. Click **▶️ Start Link** in the pinned top bar and verify the status badge climbs to **`🟢 ~50 Hz`** with steady `~12.0 V` and `0.00 A`.
6. Slowly raise **Throttle Override (PWM)** up to `1800 µs` with no propeller attached—verify motor spin and confirm thrust stays within **±1–2 g** of zero (verifying EMI isolation), then return to `1000 µs`.

### Step 2: Guided Load Cell Calibration & Exact CAD Setup
1. With the motor stopped (`1000 µs`), open **⚖️ Load Cell Cal**, click **⚖️ Zero / Tare Scale**, hang a known reference weight (e.g., `500 g`), enter its mass, and click **🧮 Compute & Apply New Cal Factor**. The new factor is automatically saved to `rig_config.json`.
2. Open **🧩 CAD & Presets** and upload your motor `.stl`/`.obj` and `3D_Model/Motor Mount.stl`. Uploaded CAD files are automatically cached in `saved_cad/` and all 12 **Rot X/Y/Z** and **Off X/Y/Z** alignment values auto-save to `rig_config.json` so they reload automatically next time.

### Step 3: Propeller Installation (Tractor Configuration)
1. Flip the **20A Toggle Switch OFF** and click **⏹️ Stop Link**.
2. Mount the **1045 propeller** with printed markings facing **outward** (away from the vertical stand) so prop-wash blows backward over the PLA mount. *(Swap any two motor phase leads if airflow reverses.)*

### Step 4: Live Sweeps, Watchdogs & One-Click Engineering Reports
> [!WARNING]
> Confirm the `60×60 mm` PLA base is C-clamped tightly to the workbench and stand clear of the propeller rotational plane before energizing the SMPS.

1. Flip the 20A switch ON and click **▶️ Start Link**.
2. **Manual Sweeps / Hover Cycle / Custom Step Sweep:** Step the PWM slider, click **🤖 Run 22s Hover Cycle**, or run a repeatable **📊 Custom Step Sweep** in **✈️ Flight & Sweep** to profile thrust, vibration ($\pm 1\sigma\,\text{g}$), electrical health, 2nd-degree aerodynamic fits, virtual twin residuals, 8-rotor eVTOL projections, and live 3D CAD motor/mount temperatures simultaneously.
3. **Closed-Loop Thermal & Electrical Protection:** Keep **🛡️ Auto-Protect ON** in **🔥 Thermal & Safety** for automatic `52 °C` PWM derating and `55 °C` / over-current / brownout auto-disarm. If excessive vibration occurs, slap the physical **20A Toggle Switch OFF** or click the pinned red **🚨 EMERGENCY STOP** button.
4. **Full-Run Analysis, CSV & Engineering Report Export:** Click **⏹️ Stop Link** to render the complete recorded dataset in the Seaborn correlation heatmap & 95% confidence-band regression plots, then open **💾 Data & Report** to download the full lossless 50 Hz CSV log or export a **📄 One-Click Engineering Test Report (HTML/PDF)**.
