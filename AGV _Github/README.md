# SAR AGV — Search & Rescue Mobile Manipulator

Python supervisory GUI and ESP32-S3 firmware for a teleoperated 7-DOF mobile manipulator.

The GUI talks to the robot over Wi-Fi (WebSocket) and has four tabs:

1. **Camera** — live stream with ArUco detection and target coordinates
2. **Teleoperation** — joint sliders, Xbox gamepad, or Cartesian target with IK
3. **Kinematics** — FK, analytical IK, Newton-Raphson and Levenberg-Marquardt monitor
4. **Path tracing** — draw and run arm trajectories


## GUI files

All these files must be in the same folder to run the GUI.

| File | Purpose |
| --- | --- |
| `gui_agv.py` | Main program — opens the window with the 4 tabs |
| `agv_link.py` | WebSocket link to the ESP32-S3 (runs in a background thread) |
| `vision_module.py` | Module 1 — camera stream and ArUco detection |
| `gamepad_view.py` | Module 2 — Xbox gamepad reading and display |
| `modulo3_ctk.py` | Module 3 — kinematics and IK solver monitor |
| `modulo4_ctk.py` | Module 4 — arm path tracing, with CSV export |
| `Cinematica_SAR.py` | Forward and analytical inverse kinematics (`fk`, `ik`) |
| `ik_numerica.py` | Numerical IK and joint limits |
| `Trayectorias.py` | Trajectory planning and contouring error |
| `Servos.py` | Joint angle ↔ servo angle conversion and servo limits |

## Requirements

- Python 3.10+
- Arduino IDE with the esp32 board package 3.x
- Logitech BRIO 100 camera and an Xbox-compatible gamepad

## Setup

```bash
git clone https://github.com/<user>/sar-agv.git
cd sar-agv
pip install -r requirements.txt
```

Use `opencv-contrib-python` (not `opencv-python`); it includes the ArUco module.

**Firmware:** open the sketch in `firmware/`, set your Wi-Fi name and password, select *ESP32S3 Dev Module* and upload. The Serial Monitor shows the robot's IP address.

## Run

1. Turn on the robot and connect the camera and gamepad to the PC.
2. Set the robot's IP in the GUI.
3. Start the GUI:

```bash
python gui/gui_agv.py
```

Hold the gamepad dead-man trigger to move the robot. Keep someone at the E-Stop during every test.
