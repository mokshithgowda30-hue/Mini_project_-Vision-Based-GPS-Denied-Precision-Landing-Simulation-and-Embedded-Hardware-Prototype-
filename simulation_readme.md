# Autonomous Drone Precision Landing (PX4 + Gazebo + OpenCV + MAVSDK)

## Overview
Simulates an `x500` quadrotor with a downward-facing camera (`x500_mono_cam_down`) over an AprilTag (`DICT_APRILTAG_36h11`, ID `0`) in Gazebo (`landing_world.sdf`), controlled via PX4 SITL and MAVSDK in offboard mode.

## Flight Sequence
1. Connects to PX4 SITL (`udpin://0.0.0.0:14540`) and starts offboard velocity control.
2. Climbs ~4 m (`AUTO_CLIMB`) while detecting AprilTag ID `0` and computing pixel/pose error (`err_x`, `err_y`, `z_m`).
3. Switches to `AUTO_LAND`, aligns horizontal velocity toward the tag center, descends, triggers `drone.action.land()`, disables camera processing, and exits cleanly.

## Run
```bash
source ~/drone_vision/bin/activate
python3 evaluate_detection.py
### 1. Start PX4 and Gazebo
```bash
~/start_simulation.sh
