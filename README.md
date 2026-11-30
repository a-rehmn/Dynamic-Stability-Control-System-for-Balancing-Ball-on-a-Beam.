# Dynamic Stability Control System for Balancing Ball on a Beam

An IoT-enabled **Ball-and-Beam PID control system** built on an **ESP32** microcontroller. The system continuously measures the position of a rolling ball along a beam via an ultrasonic sensor, computes a filtered discrete PID control action with integral anti-windup clamping, and actuates a servo linkage to stabilize the ball at a target setpoint tuned remotely in real time through the **Blynk IoT** mobile app.

## Hardware Demonstration

[![Dynamic Stability Control System Demo](https://img.youtube.com/vi/3PJTPI-8h3k/hqdefault.jpg)](https://www.youtube.com/watch?v=3PJTPI-8h3k)

> Click the preview thumbnail above to watch the physical prototype stabilizing the ball on the beam ([Watch on YouTube](https://www.youtube.com/watch?v=3PJTPI-8h3k)).

## System Overview

1. **Ultrasonic Position Sensing & Signal Conditioning (`measure_1`):**
   - **HC-SR04 Ultrasonic Sensor:** Measures ball distance along the beam track (`0–43 cm`) using acoustic pulse echo timing (`58.2 µs/cm` conversion) and physical offset calibration (`distanza - 1.5 + 0.5`).
   - **Exponential Moving Average (EMA) Filtering:** Applies a first-order low-pass filter (`α = 0.53`) to both measured position (`y`) and target setpoint transitions (`setpoint`) to suppress ultrasonic acoustic reflections and step-change spikes.

2. **Discrete PID Controller & Anti-Windup Logic (`loop`):**
   - **Fixed Sampling Interval:** Executes a discrete control loop with sampling period `T = 0.09 s` (`90 ms`) and `1 cm` (`0.01 m`) error quantization to reject sensor micro-noise.
   - **Filtered Derivative Action:** Applies low-pass filtering (`α_D = 0.56`) to the derivative term `(Kd / T) * (y - y_prec)` to prevent high-frequency amplification.
   - **Clamped Integral Anti-Windup:** Bounds beam tilt commands to `[-66°, +66°]` (`[-1.151, +1.151] rad`) and halts integral accumulation whenever the control signal saturates.

3. **Servo Actuation & Deadband Stabilization (`move_servo`):**
   - **Mechanical Calibration & Mapping:** Maps angular control effort `U` onto servo PWM degrees `[24°, 156°]` with non-linear linkage offset compensation (`u - map(u, 30, 150, 14, 3)`).
   - **Equilibrium Deadband:** Suppresses continuous servo chatter around the horizontal balance point (`83°–95°`) whenever position error stays within `±2 cm` (`0.02 m`).

4. **Blynk IoT Remote Telemetry & Live Gain Tuning:**
   - Connects over Wi-Fi to **Blynk Cloud**, allowing real-time adjustment of $K_p$, $K_i$, $K_d$, and the target setpoint (`cm`) from a mobile dashboard while streaming device uptime telemetry.

## Hardware & Wiring Pinout

| Component | ESP32 Pin | Function & Notes |
| :--- | :--- | :--- |
| **HC-SR04 Ultrasonic (`TRIG`)** | `GPIO 32` | Triggers `10 µs` ultrasonic burst |
| **HC-SR04 Ultrasonic (`ECHO`)** | `GPIO 33` | Measures echo pulse duration (`pulseIn`) |
| **Servo Motor (`PWM Signal`)** | `GPIO 12` | Actuates beam angle (`90°` neutral equilibrium) |
| **Microcontroller** | `DOIT ESP32 DEVKIT V1` | Powered via USB; use dedicated 5V rail for high-torque servo |

## Blynk IoT Virtual Pin Mapping

| Virtual Pin | Direction | Parameter | Description |
| :--- | :--- | :--- | :--- |
| `V2` | ESP32 → App | Uptime (`s`) | Publishes `millis() / 1000` every `1000 ms` via `BlynkTimer` |
| `V3` | ESP32 → App | Status Widget | Updates quickstart web link button properties on connect |
| `V4` | App → ESP32 | $K_p$ | Proportional gain slider |
| `V5` | App → ESP32 | Setpoint (`cm`) | Target ball position from sensor (converted to meters) |
| `V6` | App → ESP32 | $K_d$ | Derivative gain slider |
| `V7` | App → ESP32 | $K_i$ | Integral gain slider |

## Repository Structure

```text
Dynamic-Stability-Control-System-for-Balancing-Ball-on-a-Beam/
├── firmware/
│   └── ball_and_beam_pid/
│       ├── ball_and_beam_pid.ino   # Main ESP32 discrete PID & Blynk firmware
│       └── secrets.example.h       # Template for Wi-Fi & Blynk credentials
├── .gitignore
└── README.md
```

## Setup & Configuration

### 1. Required Arduino Libraries
Open the Arduino IDE (or PlatformIO) and install:
* **Blynk** by Volodymyr Shymanskyy (`v1.4.0+`)
* **ESP32Servo** by Kevin Harrington

### 2. Configure Credentials
1. Navigate to `firmware/ball_and_beam_pid/`.
2. Copy `secrets.example.h` to `secrets.h`:
   ```bash
   cp firmware/ball_and_beam_pid/secrets.example.h firmware/ball_and_beam_pid/secrets.h
   ```
3. Open `secrets.h` and enter your Wi-Fi SSID/password along with your Blynk Template ID, Template Name, and Auth Token (`secrets.h` is ignored by `.gitignore`).

### 3. Flash & Tune
1. Open `firmware/ball_and_beam_pid/ball_and_beam_pid.ino` in the Arduino IDE.
2. Select **DOIT ESP32 DEVKIT V1** (or your ESP32 board) and upload the sketch.
3. Open the Serial Monitor at **`115200` baud** to monitor live `Kp`, `Kd`, `Ki`, `Setpoint`, and `Distance` telemetry while tuning gains in the Blynk app.
