# ESP32 Q-Learning Autonomous 2WD Robot

[![Platform: ESP32](https://img.shields.io/badge/Platform-ESP32-E7352C?style=flat-square&logo=espressif&logoColor=white)](https://github.com/ALWINTR/ESP32-QLearning-2WD-Robot)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue?style=flat-square)](LICENSE)

An on-device **Reinforcement Learning (Q-Learning)** autonomous differential-drive robot built on **ESP32**. Continuously learns collision-free navigation directly on microcontroller hardware, persists its trained Q-table to NVS Flash, and streams live decision telemetry over Wi-Fi.

## Architecture & Control Loop

- **On-Device Bellman Q-Learning**: Updates an 8-state x 4-action Q-table (`ALPHA = 0.20`, `GAMMA = 0.80`, decaying `EPSILON`) over 120 ms control cycles using forward ultrasonic feedback (`FORWARD`, `TURN_LEFT`, `TURN_RIGHT`, `REVERSE`).
- **Non-Volatile Memory (`Preferences`)**: Persists learned Q-table weights and epsilon decay state to ESP32 NVS Flash every 30 seconds or via CLI command.
- **Hardware PWM Actuation**: Dual-channel LEDC PWM motor drive (`1 kHz`, 8-bit) driving L298N / TB6612 H-bridge channels.
- **Live Telemetry Web UI & Serial CLI**: SoftAP dashboard (`http://192.168.4.1`, SSID `ESP32-AI-ROBOT`) plus 115200-baud interactive commands (`brain`, `status`, `train`, `save`, `reset`, `test_motors`).

## Hardware Pinout (ESP32 DevKit V1)

| Peripheral | Signal | ESP32 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| L298N / TB6612 | `ENA` (Left PWM) | `GPIO 25` | LEDC Channel 0 |
| L298N / TB6612 | `IN1` / `IN2` | `GPIO 18` / `19` | Left motor direction |
| L298N / TB6612 | `IN3` / `IN4` | `GPIO 16` / `17` | Right motor direction |
| L298N / TB6612 | `ENB` (Right PWM) | `GPIO 26` | LEDC Channel 1 |
| HC-SR04 | `TRIG` / `ECHO` | `GPIO 5` / `34` | 1k/2k divider on Echo |

## Quick Start

```bash
pio run -t upload
pio device monitor -b 115200
```

See [WIRING_AND_SETUP.md](WIRING_AND_SETUP.md) for wiring and dashboard walkthrough.
