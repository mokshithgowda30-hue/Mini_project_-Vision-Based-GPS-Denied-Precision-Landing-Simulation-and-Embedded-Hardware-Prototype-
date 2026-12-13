# Vision-Based GPS-Denied Precision Landing: Simulation and Embedded Hardware Prototype

A dual-layer autonomous UAV precision landing framework combining a **PX4 + Gazebo + OpenCV + MAVSDK** simulation pipeline with a low-cost **ESP32-CAM, ESP32-WROOM-32, and HC-SR04** embedded hardware prototype mounted on a custom 3D-printed 5-inch PETG quadcopter frame.

**Institution:** Bangalore Institute of Technology (BIT), Bengaluru — Department of Robotics and Artificial Intelligence Engineering  
**Guide:** Dr. Chandrashekar A  
**Team Members:**
* Jeevan Gowda C (`1BI24RI023`)
* Kulsum Meccai (`1BI24RI033`)
* Mokshith Gowda M (`1BI24RI035`)
* Zainab Zubeda (`1BI24RI057`)

---

## 1. Overview & Problem Statement
Conventional GPS-based navigation suffers from severe signal degradation and positioning inaccuracies in indoor and GPS-denied environments such as warehouses, charging docks, and enclosed delivery zones. Developing and tuning precision landing algorithms directly on physical quadcopters carries high crash risk and hardware cost.

This project validates vision-guided landing using a **dual-layer architecture**:
1. **Simulation Layer (PX4 SITL + Gazebo + OpenCV + MAVSDK):** Closed-loop visual servoing and autonomous landing on an AprilTag (`DICT_APRILTAG_36h11`, ID `0`) using a simulated `x500` quadcopter equipped with a downward-facing monocular camera (`x500_mono_cam_down`).
2. **Embedded Hardware Layer (ESP32-CAM + ESP32-WROOM-32 + HC-SR04):** A physical landing-validator module mounted on a 3D-printed PETG frame that streams live downward video for AprilTag alignment classification (`CENTERED`, `OFFSET`, `LOST`), measures ground clearance via ultrasonic ranging, and provides real-time LED and buzzer alerts.

---

## 2. System Architecture

### A. Simulation Pipeline
```text
Gazebo World (landing_world.sdf) ─► Downward Camera (gz.transport13) ─► OpenCV AprilTag Detector
        ▲                                                                        │
        │                                                                        ▼
PX4 SITL Flight Controller ◄──── MAVSDK Offboard Velocity Control ◄──── solvePnP & Pixel Offset

---

## 3. Hardware prototype
ESP32-CAM (Live Video Stream) ──► Host OpenCV Detector ──► Alignment Status (CENTERED / OFFSET / LOST)
                                                                       │
HC-SR04 Ultrasonic Sensor ──────► ESP32-WROOM-32 (GPIO) ◄──────────────┘
                                        │
                                        ▼
                            Red/Green LEDs + Buzzer Alerts
