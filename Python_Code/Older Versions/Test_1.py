import streamlit as st
import serial
import pandas as pd
import json
import time

# --- Setup Serial Connection ---
# Change 'COM3' to your specific port
SERIAL_PORT = 'COM3'
BAUD_RATE = 115200

st.set_page_config(page_title="Rotor Thrust and Current Digital Twin", layout="wide")
st.title("Rotor Thrust and Current Digital Twin")

# --- Initialize Session State ---
if 'data' not in st.session_state:
    st.session_state.data = pd.DataFrame(columns=['time', 'thrust_g', 'voltage', 'current_A', 'power_W', 'pwm'])

# --- Sidebar Controls (Virtual -> Physical Downlink) ---
st.sidebar.header("Control Panel")
target_pwm = st.sidebar.slider("Throttle (PWM)", min_value=1000, max_value=2000, value=1000, step=10)

try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    # Send PWM command to ESP32
    ser.write(f"{target_pwm}\n".encode())
except Exception as e:
    st.sidebar.error(f"Serial Error: {e}")
    ser = None

# --- Dashboard Layout ---
col1, col2, col3 = st.columns(3)
metric_thrust = col1.empty()
metric_power = col2.empty()
metric_efficiency = col3.empty()

chart_placeholder = st.empty()

# --- Main Data Loop ---
if st.button("Start Telemetry Stream") and ser:
    while True:
        try:
            line = ser.readline().decode('utf-8').strip()
            if line:
                payload = json.loads(line)
                new_row = pd.DataFrame([payload])

                # Append data and keep last 100 points
                st.session_state.data = pd.concat([st.session_state.data, new_row], ignore_index=True)
                if len(st.session_state.data) > 100:
                    st.session_state.data = st.session_state.data.iloc[1:]

                df = st.session_state.data

                # Update Metrics
                current_thrust = df['thrust_g'].iloc[-1]
                current_power = df['power_W'].iloc[-1]
                efficiency = (current_thrust / current_power) if current_power > 0 else 0

                metric_thrust.metric("Live Thrust (g)", f"{current_thrust:.1f}")
                metric_power.metric("Live Power (W)", f"{current_power:.1f}")
                metric_efficiency.metric("Efficiency (g/W)", f"{efficiency:.2f}")

                # Update Chart (Power vs Thrust)
                chart_placeholder.line_chart(df[['power_W', 'thrust_g']])

            time.sleep(0.05)  # Prevent UI freezing

        except json.JSONDecodeError:
            pass  # Ignore corrupted serial lines
        except Exception as e:
            st.error(f"Stream interrupted: {e}")
            break