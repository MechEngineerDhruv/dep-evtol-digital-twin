# 🚁 Digital Twin Framework for Real-Time Rotor Thrust, Power & 3D Thermal Monitoring in DEP Systems

### Physical Hardware Test Bench
![Physical DEP Hardware Test Bench](Real_Project_Hardware.jpg)

A real-time, bidirectional **Cyber-Physical Digital Twin** designed to evaluate Distributed Electric Propulsion (DEP) units for Electric Vertical Takeoff and Landing (eVTOL) aircraft. Built upon the **ISO 23247 reference architecture**, this framework links a 100% 3D-printed horizontal cantilever thrust stand to a multi-threaded Python analytics engine, an exact-CAD 3D thermal solver, and Ansys Twin Builder over MQTT.

---

## ⚡ Key Engineering Highlights

- **Standalone Zero-Flicker Desktop App (`Python_Code/Main_Code_19_NiceGUI.py` — Recommended):** Wraps an event-driven **NiceGUI** (FastAPI + Vue/Quasar WebSocket) dashboard inside a native Windows `pywebview` (Edge WebView2) 1600×950 window with zero browser chrome and native CSV downloads. Eliminates script reruns and opacity flashing by updating KPIs in-place and driving all 2D charts and the 3D CAD viewer strictly via `Plotly.restyle()` / `Plotly.relayout()` deltas (3D CAD sends STL triangles **once** on load and streams **only** per-vertex temperatures live).
- **Zero-Lag 50 Hz Background I/O Architecture (`TelemetryEngine`):** Decouples USB Serial uplink/downlink, MQTT publishing, and thermal physics into a persistent background OS thread across all v18/v19 builds (`Main_Code_19_NiceGUI.py`, `Main_Code_18_NiceGUI.py`, and the collision-free 2-fragment Streamlit build `Main_Code_18.py`). Slider drags, tab switches, or CSV exports never drop hardware packets.
- **Exact-CAD 3D Thermal Digital Twin & 55 °C PLA Safety Monitor:** Steps a real-time 2-node **Lumped-Parameter Thermal Network (LPTN)** on every 50 Hz ESP32 packet to compute stator winding, rotor bell, and PLA mount temperatures. Maps live gradients onto auto-detected or uploaded `.stl`/`.obj` CAD geometry (`Mesh3d`) using an explicit 15-stop Ansys/Google **Turbo** colorscale on a white canvas, with automatic NumPy voxel mesh decimation ($\le 3,500$ triangles/part for WebGL stability), independent 6-DOF motor/mount alignment controls, and two-stage thermal warnings (**48 °C Caution / 55 °C Critical**) to protect the PLA mount below its glass transition temperature ($T_g \approx 60\,^\circ\text{C}$).
- **8-Tab Settings Bar + Draggable Split-Screen UI + Pinned Safety Controls:** Features a permanently pinned **🚨 EMERGENCY STOP / Start / Stop** header and 8 dedicated horizontal tabs (*Flight & Mission*, *ESP32 Serial*, *MQTT Broker*, *Ansys ROM Feedback*, *Load Cell Calibration*, *CAD Assembly*, *Thermal & Stats*, *Data & Export*) above a side-by-side workspace (Left: 2×2 Plotly + Seaborn | Right: Live 3D CAD Thermal Viewer).
- **Dual-Buffer Lossless Telemetry Logging:** Drives fast live time-series charts from a rolling 150-sample (~3 s) window while simultaneously archiving 100% of 50 Hz samples (including LPTN temperatures) to an unbounded full-run log with instant CSV export and strided full-sweep regression curves.
- **Ansys Twin Builder Co-Simulation via MQTT:** Streams live ESP32 telemetry to Mosquitto (`evtol/rotor1/telemetry`) and ingests Ansys Reduced Order Model (ROM) predictions (`evtol/rotor1/predictions`) asynchronously into the dedicated **🔮 Ansys ROM Feedback** tab.
- **Custom 32A Hardware Modification (`R100` → `R010`):** Replaces the factory 0.1 Ω shunt resistor on the CJMCU-219 (INA219) with a **0.01 Ω 3W SMD2512 sense resistor**, cutting shunt heat dissipation by 10× (22.5 W → 2.25 W at 15 A) and raising the current ceiling from 3.2 A to 32 A.
- **Automated Mission Profiling & 8-Rotor eVTOL Extrapolation:** Executes a 22-second hands-free hover cycle (Spool-up → Peak Climb → Sustained Hover → Descent → Disarm) while fitting live 2nd-degree polynomial thrust/efficiency curves and extrapolating single-rotor lift and power to an 8-rotor eVTOL airframe.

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
│   ├── Main_Code_19_NiceGUI.py                  # Latest: Standalone Windows desktop app (pywebview) + explicit Turbo 3D
│   ├── Main_Code_18_NiceGUI.py                  # NiceGUI browser edition (zero-flicker Plotly.restyle WebSockets)
│   ├── Main_Code_18.py                          # Collision-free Streamlit edition (2 fragments + STL auto-decimation)
│   ├── Main_Code_17.py                          # Previous multi-fragment Streamlit release
│   └── Main_Code_1.py ... Main_Code_16.py       # Iterative development milestones
├── Schematics/                                  # Main Schematic DTI (PDF/PNG), ESP32 pinouts & load cell wiring
├── Full-Assembly-Rendering.jpg
├── Main_Schematic_2026-10-10.jpg
├── test-stand.jpg
├── requirements.txt                             # Full Python dependency manifest (NiceGUI, pywebview, Streamlit)
└── README.md
```

---

## 🛠️ Hardware Architecture & Bill of Materials

| Subsystem | Component / Specification |
| :--- | :--- |
| **Microcontroller** | ESP32-WROOM-32 38-Pin Dual-Core Development Board |
| **Propulsion** | A2212 1000KV BLDC Outrunner Motor + 30A ESC + 1045 Propeller |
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

1. **Locate the Factory Shunt:** Identify the surface-mount `R100` (0.1 Ω) shunt resistor across `VIN+` and `VIN-` on the CJMCU-219 board.
2. **Desolder `R100`:** Apply flux and remove the factory shunt using a hot-air station or wide chisel-tip soldering iron, then clean the pads with solder wick.
3. **Solder `R010`:** Install a **0.01 Ω (`R010`) 3W SMD2512 sense resistor** with solid thermal fillets. This lowers shunt power dissipation by 10× ($P = I^2 R$) and expands the measurable current range to **32A**.
4. **Verify Continuity:** Check across `VIN+` and `VIN-` with a multimeter and confirm no adjacent I2C pins (`SDA`, `SCL`, `VCC`, `GND`) are bridged.

---

## Phase 2: 3D-Printed Mechanical Cantilever Assembly

<div style="display: flex; align-items: flex-start; gap: 10px;">
  <img src="Full-Assembly-Rendering.jpg" width="400" alt="DEP Digital Twin Test Rig">
  <img src="test-stand.jpg" width="400" alt="Physical DEP Thrust Stand">
</div>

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

## Phase 5: Python Digital Twin Setup (NiceGUI Desktop, Streamlit, 3D CAD & MQTT)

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
   - **Standalone Windows Desktop App (Recommended — NiceGUI + pywebview + Turbo 3D):**
     ```bash
     python Python_Code/Main_Code_19_NiceGUI.py
     ```
   - **NiceGUI Browser Edition (port `8080`):**
     ```bash
     python Python_Code/Main_Code_18_NiceGUI.py
     ```
   - **Streamlit Web Edition (Collision-Free Fallback):**
     ```bash
     streamlit run Python_Code/Main_Code_18.py
     ```
   *(On Windows without activating `venv`, prefix commands with `venv\Scripts\python.exe` or `venv\Scripts\streamlit.exe`.)*

---

## Phase 6: Calibration, CAD Alignment & Live Testing Protocol

### Step 1: Dry Run & EMI Check (No Propeller)
1. Confirm the 1045 propeller is **removed**, plug in the ESP32 USB, and power the 12V SMPS.
2. Flip the **20A Toggle Switch ON** and wait 3 seconds for the ESC 3-beep initialization chime (`1000 µs` arming signal).
3. Open the **⚙️ ESP32 Serial** tab, enter your `COM` port (`115200` baud), and click **🔌 Connect to ESP32**.
4. Click **▶️ Start Link** in the pinned top bar and verify the status badge climbs to **`🟢 ~50 Hz`** with steady `~12.0 V` and `0.00 A`.
5. Slowly raise **Throttle Override (PWM)** in **✈️ Flight & Mission** up to `1800 µs` with no propeller attached—verify motor spin and confirm thrust stays within **±1–2 g** of zero (verifying EMI isolation), then return to `1000 µs`.

### Step 2: Load Cell Calibration & Exact CAD Setup
1. With the motor stopped (`1000 µs`), open **⚖️ Load Cell Calibration**, click **⚖️ Zero / Tare Scale**, and enter your empirical HX711 calibration factor (negate the sign if forward tractor pull registers negatively).
2. Open **🧩 CAD Assembly (.STL)** and upload your motor `.stl` and `3D_Model/Motor Mount.stl` (or place `motor.stl` and `pla_mount.stl` in the working directory for auto-detection). Use the independent **Rot X/Y/Z** and **Off X/Y/Z** controls to seat the motor flush against the circular PLA flange—the conductive heat-soak gradient automatically locks onto the aligned contact face.

### Step 3: Propeller Installation (Tractor Configuration)
1. Flip the **20A Toggle Switch OFF** and click **⏹️ Stop Link**.
2. Mount the **1045 propeller** with printed markings facing **outward** (away from the vertical stand) so prop-wash blows backward over the PLA mount. *(Swap any two motor phase leads if airflow reverses.)*

### Step 4: Live Sweeps, Autonomous Hover Mission & Full-Run Export
> [!WARNING]
> Confirm the `60×60 mm` PLA base is C-clamped tightly to the workbench and stand clear of the propeller rotational plane before energizing the SMPS.

1. Flip the 20A switch ON and click **▶️ Start Link**.
2. **Manual Sweeps / Autonomous Hover:** Step the PWM slider or click **🤖 Run Hover Cycle Test** in **✈️ Flight & Mission** to profile real-time thrust, electrical health, 2nd-degree aerodynamic regression curves, 8-rotor eVTOL projections, and live 3D CAD motor/mount temperatures simultaneously.
3. **Thermal & Emergency Protection:** Monitor the top PLA thermal alert banner (**48 °C Caution / 55 °C Critical**). If excessive vibration or overheating occurs, slap the physical **20A Toggle Switch OFF** or click the pinned red **🚨 EMERGENCY STOP** button to immediately flush a `1000 µs` disarm packet.
4. **Full-Run Analysis & CSV Export:** Click **⏹️ Stop Link** to render the complete recorded dataset in the Seaborn correlation heatmap & 95% confidence-band regression plots, then open **💾 Data & Export** to download the full lossless 50 Hz CSV log.