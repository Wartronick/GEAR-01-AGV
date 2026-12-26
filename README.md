# GEAR-01 — Guided Edge Autonomous Robot (Hybrid CV + YOLOv8 AGV)

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/MCU-ESP8266%20NodeMCU-orange.svg)](#hardware--pinout)
[![Vision](https://img.shields.io/badge/Vision-OpenCV%20%2B%20YOLOv8n-green.svg)](#distributed-perception-stack)
[![HMI](https://img.shields.io/badge/HMI-Node--RED%20%2B%20MQTT-red.svg)](#supervisory-hmi--mqtt-topics)

**Hybrid Perception and Control Architecture for AGVs: Integrating Computer Vision and Deep Learning via Distributed Processing**

> Developed at the **Applied Robotics Laboratory (LARA)** — Graduate Program in Electrical and Computer Engineering (**CPGEI**), **Federal University of Technology – Paraná (UTFPR)**, Curitiba, Brazil.
>
> **Authors:** MSc. Alexandre Domingues, André Luiz Buiar, and Prof. Dr. André Eugenio Lazzaretti

<p align="center">
  <img src="media/gear01_final_build.jpg" alt="GEAR-01 physical prototype on the T.C.P. port terminal map" width="88%">
</p>

---

## Overview

**GEAR-01** (*Guided Edge Autonomous Robot*) is a low-cost, 3D-printed differential-drive Automated Guided Vehicle (AGV) engineered around a **three-layer distributed edge architecture** that decouples time-critical reactive navigation from heavyweight Deep Learning semantic perception:

1. **Physical Actuation & Embedded Hardware (ESP8266 NodeMCU):** Real-time PWM differential motor control (`L298N`), PID line-following with dual IR sensors (`FC-51`), autonomous intersection mission routing (`F/S/L/R` sequences), ultrasonic collision avoidance (`< 15 cm`), 2S 18650 battery ADC telemetry, 3W star status LED HMI (`BD140` driver), native **ArduinoOTA**, and an isolated **5.8 GHz analog FPV video link** (zero bandwidth contention on the 2.4 GHz control Wi-Fi).
2. **Communication & Supervisory HMI (MQTT + Node-RED):** Publish-subscribe telemetry and command routing with live PID tuning (`Kp`, `Ki`, `Kd`, speed, motor balance trim), operating-mode switching (Manual, Xbox/USB Gamepad, Line Follower, Mission, OpenCV), and embedded FPV OSD display.
3. **Edge Visual Processing Node (Ubuntu + Python):** Captures the digitized 5.8 GHz FPV stream via USB (`EasyCap`) and runs two decoupled pipelines:
   - **Classical Computer Vision (OpenCV, 30 FPS):** ROI thresholding, morphological filtering, and spatial image moments ($C_x = M_{10}/M_{00}$) for deterministic trajectory tracking with real-time OSD.
   - **Semantic Perception (YOLOv8 Nano, 12–15 FPS):** Asynchronous chromatic obstacle and operational-zone recognition on a Port Cargo Terminal (**T.C.P.**) testbed map without introducing jitter into the control loop.

---

## Experimental Performance

Validated on the **Port Cargo Terminal (T.C.P.)** arena at LARA / UTFPR:

| Parameter | Measured Value | Unit |
| :--- | :---: | :---: |
| Classical CV Frame Rate (OpenCV) | `30` | FPS |
| Deep Learning Frame Rate (YOLOv8n) | `12 – 15` | FPS |
| YOLOv8n Inference Time | `68 ± 5` | ms |
| Average MQTT Control Latency | `18` | ms |
| Average Trajectory Error (RMS) | `4.2` | mm |
| Semantic Detection Accuracy | `> 92` (`conf > 0.85`) | % |
| Telemetry Update Period (Node-RED) | `200` | ms |
| Max Validated Real-Time Speed | `0.4` | m/s |

---

## System Architecture & Gallery

```text
+-----------------------------------+       5.8 GHz Analog FPV       +----------------------------------------+
|  GEAR-01 AGV (ESP8266 NodeMCU)    | =============================> |  5.8 GHz VRX + USB EasyCap Capture     |
|  - L298N Differential DC Drive    |                                |  Ubuntu Edge Station (Python 3)        |
|  - HC-SR04 Ultrasonic (<15cm Stop)|       2.4 GHz Wi-Fi / MQTT     |  - OpenCV Moments Cx (30 FPS + OSD)    |
|  - 2x FC-51 IR Line Sensors       | <============================> |  - YOLOv8 Nano Semantic Scan (12-15FPS)|
|  - 3W Star LED + BD140 HMI        |        Mosquitto Broker        |  - HSV Chromatic Command Node          |
|  - 2S 18650 (7.4V) + ADC Divider  | <============================> |  Node-RED Supervisory Dashboard (HMI)  |
+-----------------------------------+      Telemetry & Commands      +----------------------------------------+
```

| SolidWorks CAD Assembly | Live 5.8 GHz FPV Ground Link |
| :---: | :---: |
| ![CAD Isometric](media/gear01_cad_iso.jpg) | ![FPV Monitor](media/gear01_fpv_live_monitor.jpg) |

| Node-RED Supervisory Dashboard | OpenCV Calibration & Binary Mask |
| :---: | :---: |
| ![Node-RED Dashboard](media/nodered_dashboard.jpg) | ![OpenCV Calibration](media/opencv_calibration_tool.png) |

| LARA AI Live OSD + Controls | T.C.P. Port Terminal Validation Arena |
| :---: | :---: |
| ![Live OSD](media/opencv_osd_live.png) | ![TCP Arena](media/gear01_tcp_arena_overview.jpg) |

---

## Repository Structure

```text
GEAR-01-AGV/
├── firmware/
│   └── GEAR01_ESP8266/
│       └── GEAR01_ESP8266.ino      # ESP8266 Arduino firmware (MQTT, PID, FSLR missions, OTA, safety)
├── vision/
│   ├── vision_navigation_node.py   # OpenCV centroid line-tracking + OSD + MQTT
│   ├── vision_calibration_tool.py  # Interactive trackbar calibration (THRESHOLD, DEADZONE, OFFSET)
│   ├── color_command_node.py       # HSV chromatic signaling detector + MQTT
│   ├── yolo_perception_node.py     # YOLOv8 Nano semantic detection + MQTT
│   └── requirements.txt            # Python dependencies
├── node-red/
│   └── flows.json                  # Complete Node-RED dashboard & MQTT flow (incl. Xbox gamepad driver)
├── cad/
│   ├── stl/                        # 16 ready-to-print STL files (chassis, mounts, 18650 & VRX cases)
│   └── solidworks/                 # Full native SolidWorks assemblies & parts (.SLDASM / .SLDPRT)
├── docs/
│   ├── GEAR01_Paper_EN.pdf         # IEEE-format technical paper (English)
│   └── GEAR01_Paper_PT.pdf         # IEEE-format technical paper (Portuguese)
└── media/                          # Curated prototype photos, CAD renders, OSD & dashboard captures
```

---

## Hardware & Pinout

### Bill of Materials (Core)
- **MCU:** ESP8266 NodeMCU (Wi-Fi 2.4 GHz + ArduinoOTA)
- **Motor Driver & Traction:** L298N Dual H-Bridge + 2× DC gearmotors with differential wheels
- **Obstacle & Line Sensing:** 1× HC-SR04 frontal ultrasonic sensor + 2× FC-51 infrared line sensors
- **Power Supply:** 2× 18650 Li-ion cells in series (7.4 V nominal, 1800 mAh) + resistor voltage divider on `A0`
- **Embedded Visual HMI:** 1× 3W Star LED driven by a `BD140` transistor + `2.2 Ω / 3W` current-limiting resistor
- **Dedicated Video Link:** Analog FPV camera + 5.8 GHz VTX → 5.8 GHz VRX + USB EasyCap capture dongle
- **Chassis & Mounts:** Custom 3D-printed FDM parts designed in SolidWorks (`cad/stl/` and `cad/solidworks/`)

### ESP8266 NodeMCU Pin Mapping

| Function | ESP8266 Pin | Notes |
| :--- | :---: | :--- |
| Right Motor IN1 / IN2 | `D0` / `D1` | L298N PWM differential output |
| Left Motor IN1 / IN2 | `D2` / `D3` | L298N PWM differential output |
| Ultrasonic `TRIG` / `ECHO` | `D4` / `D7` | HC-SR04 safety stop at `< 15 cm` |
| Left / Right IR Sensors | `D5` / `D6` | `INPUT_PULLUP` (FC-51 digital output) |
| Status LED (3W Star) | `D8` | PWM via `BD140` transistor stage |
| Battery Voltage Monitor | `A0` | Voltage divider scaled by `3.3 * 2.52` |

---

## Supervisory HMI & MQTT Topics

### Subscribed Topics (Commands → AGV)

| Topic | Payload Example | Description |
| :--- | :--- | :--- |
| `agv/control/move` | `forward`, `backward`, `left`, `right`, `stop` | Discrete navigation commands (Manual / OpenCV) |
| `agv/control/mode` | `line` or `manual` | Switches between Free Line Follower and Manual/CV |
| `agv/control/mission` | `FRLFS` | Autonomous intersection maneuver sequence (`F`/`R`/`L`/`S`) |
| `agv/control/speed` | `0` – `1023` | Global PWM motor speed limit (default `140`) |
| `agv/control/led` | `0` – `1023` | Maximum status LED brightness (default `200`) |
| `agv/wheels/left`, `agv/wheels/right` | `-1023` – `1023` | Direct arcade/gamepad wheel PWM (Xbox controller) |
| `agv/pid/kp`, `ki`, `kd` | float (e.g. `1.8`, `0.0`, `0.5`) | Live PID gain tuning without reboot |
| `agv/pid/balance` | float (e.g. `0.8`) | Left/Right motor balance trim |

### Published Topics (Telemetry ← AGV & Vision)

| Topic | Payload | Rate / Trigger |
| :--- | :--- | :--- |
| `agv/sensor/ultrasonic` | Distance in `cm` (`999` on timeout) | Every `200 ms` |
| `agv/sensor/ir_left`, `ir_right` | `0` or `1` | Every `200 ms` |
| `agv/status/battery` | Battery pack voltage (`V`) | Every `200 ms` |
| `agv/debug/node` | Status & parameter confirmation string | On event |
| `agv/mission/status` | `target_detected:<class>` | On YOLOv8 detection |

---

## Quick Start

### 1. Flash the ESP8266 Firmware
1. Open [`firmware/GEAR01_ESP8266/GEAR01_ESP8266.ino`](firmware/GEAR01_ESP8266/GEAR01_ESP8266.ino) in Arduino IDE (with the ESP8266 board package and `PubSubClient` library installed).
2. Configure your Wi-Fi credentials and MQTT broker IP at the top of the sketch:
   ```cpp
   const char* ssid = "YOUR_WIFI_SSID";
   const char* password = "YOUR_WIFI_PASSWORD";
   const char* mqtt_server = "YOUR_MQTT_BROKER_IP";
   ```
3. Flash via USB once; subsequent updates can be uploaded wirelessly via **ArduinoOTA**.

### 2. Import the Node-RED Supervisory Dashboard
1. Install Node-RED with `node-red-dashboard` and run an MQTT broker (e.g., Mosquitto on port `1883`).
2. Import [`node-red/flows.json`](node-red/flows.json) into Node-RED and point the MQTT broker node to your broker IP.

### 3. Run the Edge Vision & Deep Learning Nodes
```bash
cd vision
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Step 1: Calibrate thresholding & alignment on the FPV EasyCap input
python3 vision_calibration_tool.py

# Step 2: Run reactive OpenCV line-tracking with OSD + MQTT
python3 vision_navigation_node.py

# Step 3 (parallel terminal): Run asynchronous YOLOv8 Nano semantic detection
# (yolov8n.pt is downloaded automatically by Ultralytics on first run)
python3 yolo_perception_node.py
```

---

## Technical Paper & Citation

Full technical papers are included in [`docs/GEAR01_Paper_EN.pdf`](docs/GEAR01_Paper_EN.pdf) (English) and [`docs/GEAR01_Paper_PT.pdf`](docs/GEAR01_Paper_PT.pdf) (Portuguese).

```bibtex
@techreport{domingues2026gear01,
  title       = {Hybrid Perception and Control Architecture for AGVs: Integrating Computer Vision and Deep Learning via Distributed Processing},
  author      = {Domingues, Alexandre and Buiar, Andr{\'e} Luiz and Lazzaretti, Andr{\'e} Eugenio},
  institution = {Graduate Program in Electrical and Computer Engineering (CPGEI), Federal University of Technology -- Paran{\'a} (UTFPR)},
  address     = {Curitiba, Brazil},
  year        = {2026}
}
```

---

## Author & Contact

- **Author:** MSc. Alexandre Domingues (`Wartronick`) — Ph.D. Researcher at CPGEI/UTFPR & R&D Engineer
- **Co-authors:** André Luiz Buiar, Prof. Dr. André Eugenio Lazzaretti (CPGEI / UTFPR)
- **Portfolio:** [wartronick.duckdns.org](https://wartronick.duckdns.org)
- **GitHub:** [@Wartronick](https://github.com/Wartronick)
- **Email:** `alexandre.mecatronica@hotmail.com`

## License

This project is released under the [MIT License](LICENSE).
