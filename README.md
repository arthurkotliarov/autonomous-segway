# Autonomous Self-Balancing Robot

**Bachelor's Thesis — EPFL Automatic Control Laboratory | Grade: 6/6**

A fully autonomous two-wheel self-balancing robot designed and built from scratch, integrating mechanical design, embedded electronics, cascaded control, and autonomous path planning.

<p align="center">
  <img src="media/robot.jpg" width="500" alt="Autonomous Segway Robot"/>
</p>

---

## Demo

<p align="center">
  <img src="media/demo.gif" width="500" alt="Robot balancing demo"/>
</p>

---

## Overview

The robot achieves autonomous balancing and navigation through a layered control architecture:

1. **Pitch stabilisation** — PID controller maintaining upright balance using IMU feedback
2. **Speed control** — PI controller regulating forward velocity via encoder odometry
3. **Yaw control** — PI controller for heading correction and turning
4. **Path planning** — sequential waypoint execution with autonomous position and heading tracking

---

## Hardware

| Component | Details |
|---|---|
| Microcontroller | ESP32 |
| IMU | Adafruit BNO08x (quaternion output) |
| Motors | DC motors with 29:1 gearbox (GP16A) |
| Encoders | Quadrature encoders, 32 PPR |
| Frame | Custom 3D printed + laser cut chassis |
| Communication | WiFi — ESP32 AsyncWebServer |

---

## Control Architecture

```
                    ┌─────────────────────────────────────┐
                    │           PATH PLANNING              │
                    │   Waypoint sequencing (pos + yaw)   │
                    └────────────┬────────────────┬────────┘
                                 │                │
                          pos_ref│          yaw_ref│
                                 ▼                ▼
┌──────────┐   spd_ref   ┌─────────────┐   ┌───────────┐
│ P Speed  │◄────────────│  P Position │   │ PI Yaw    │
│ Ref Ctrl │             │  Controller │   │ Controller│
└────┬─────┘             └─────────────┘   └─────┬─────┘
     │ pitch_ref + D_fwd                         │ yaw_cmd
     ▼                                           │
┌──────────┐  x_cmd    ┌──────────────────────────▼──────┐
│ PID Pitch│──────────►│         Travel(x, yaw)          │
│ Stabilise│           │   Differential motor mixing      │
└──────────┘           └─────────────────────────────────┘
     ▲
     │ pitch (from IMU quaternion → Euler)
     │ pos, spd (from encoder odometry)
```

**Key features:**
- Dual PID gains (stable vs. moving mode) for smoother transitions
- Leaky integrators on all integral terms to prevent wind-up
- Feed-forward derivative term on position reference for start/stop smoothness
- Anti-reset windup (ARW) saturation on pitch command

---

## Web Interface

A real-time web interface is served directly from the ESP32, accessible over WiFi:
- Live telemetry: pitch, yaw, position, speed, control signals
- In-browser PID tuning (all gains adjustable without reflashing)
- Manual control: forward, backward, left turn, right turn, reset
- Pre-programmed path execution (5 paths)

---

## Repository Structure

```
autonomous-segway/
├── src/
│   └── minisegway.ino      # Main Arduino/ESP32 source code
├── report/
│   └── bachelor_thesis.pdf # Full thesis report
├── cad/
│   └── ...                 # CAD files (3D printed parts)
└── media/
    └── robot.jpg
```

---

## Getting Started

1. Clone the repo
2. Open `src/minisegway.ino` in Arduino IDE
3. Set your WiFi credentials in the source file
4. Flash to an ESP32
5. Connect to the ESP32's IP address in your browser

---

## Results

- Robust autonomous balancing achieved on flat surfaces
- Successful waypoint tracking across 5 pre-programmed paths
- Real-time PID tuning via browser interface validated during testing
- Grade: **6/6** (maximum)

---

*EPFL Automatic Control Laboratory — Bachelor's Thesis, 2025*
