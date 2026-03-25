# 🚁 Embedded Cage Drone — Real-Time Flight Control (ArduPilot)

## 📌 Overview

This project implements a **real-time embedded flight control system** inside the ArduPilot firmware using Software-In-The-Loop (SITL).
The work focuses on **low-latency control, sensor fusion, and deterministic execution** at the flight-controller level.

Unlike high-level simulations, the controller is integrated directly into the **autopilot scheduler**, replicating real embedded flight systems.

---

## ⚙️ System Architecture

**Control Pipeline:**

```
IMU (Gyro + Accelerometer)
        ↓
EKF-based State Estimation
        ↓
Controller (PID / Adaptive PID / LQR)
        ↓
Motor Output (Roll Torque)
```

* Runs inside ArduPilot **FAST_TASK scheduler (~400 Hz)**
* Uses **microsecond-level timing (AP_HAL)**
* Maintains **real-time deterministic execution**

---

## 🧠 Embedded Algorithms Implemented

### 1. EKF-based State Estimation

* Fuses gyro and accelerometer data
* Reduces drift while preserving responsiveness

Mathematical model:

```
roll = roll + (gyro - bias) * dt
roll_acc = atan2(ay, az)
roll = (1 - α) * roll + α * roll_acc
```

---

### 2. PID Controller (Baseline)

```
u(t) = Kp·e + Ki∫e dt + Kd·de/dt
```

---

### 3. Adaptive PID

* Gain scheduling based on error magnitude

```
Kp = Kp0 (1 + λ|e|)
Kd = Kd0 (1 + γ|e|)
```

---

### 4. LQR Controller (Final)

State vector:

```
x = [roll, roll_rate]
```

Control law:

```
u = -(k1 * roll + k2 * roll_rate)
```

Derived from cost minimization:

```
J = ∫ (xᵀQx + uᵀRu) dt
```

---

## 🔧 Firmware Integration

* Added custom module inside:

```
ArduCopter/custom_control.cpp
```

* Integrated into scheduler:

```
FAST_TASK(run_custom_controller)
```

* No modification to core flight control logic (safe integration)

---

## 📁 Repository Structure

```
embedded-cage-drone/
│
├── custom_firmware/     # All embedded control code
├── REPORT/              # Final project report
├── scripts/             # Build + analysis scripts
├── results/             # Logs, screenshots, outputs
└── README.md
```

---

## 🚀 How to Run

### 1. Clone ArduPilot

```
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot
```

### 2. Replace firmware files

Copy files from:

```
custom_firmware/
```

into:

```
ardupilot/ArduCopter/
```

---

### 3. Build

```
./waf copter
```

---

### 4. Run SITL

```
sim_vehicle.py -v ArduCopter --console --map
```

---

## 🌪️ Disturbance Testing

Run inside MAVProxy:

```
param set SIM_WIND_SPD 5
param set SIM_WIND_TURB 2
param set SIM_WIND_DIR 90
```

---

## 📊 Results

| Condition     | Observation              |
| ------------- | ------------------------ |
| No Wind       | Stable control           |
| Moderate Wind | Increased control effort |
| Strong Wind   | Bounded response         |

---

## ⏱️ Real-Time Performance

* Loop Frequency ≈ **400 Hz**
* dt ≈ **0.0025 s**
* Low jitter under CPU pinning + RT scheduling

---

## 🔍 Key Contributions

* Embedded controller inside real autopilot firmware
* EKF-based sensor fusion (low-latency)
* LQR implementation in embedded C++
* Real-time scheduling + CPU affinity tuning
* MAVLink telemetry with rate limiting
* Disturbance-based robustness validation

---

## ⚠️ Note

This project is built on top of **ArduPilot (open-source)**:
https://github.com/ArduPilot/ardupilot

Only custom embedded modules are included in this repository.

---

## 👨‍💻 Authors

* Naman Gautam
* Team ES67
* IIIT Vadodara

---

## 📎 Report

Full technical report available in:

```
REPORT/
```

---

## ⭐ Highlights

* Real embedded systems work (not just simulation)
* Firmware-level integration
* Control theory + systems implementation
* Suitable for:

  * Embedded Systems
  * Robotics
  * Autonomous Systems
  * UAV Control

```
```
