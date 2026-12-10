# ESP32 Autonomous 2-Wheeled AI Robot Guide

## 1. Physical Wiring

### Power Architecture
- **Battery**: 2x 18650 Li-ion cells in series (7.4V nominal).
- **LM2596 Buck Converter**:
  - `IN+` & `IN-` connected to 7.4V Battery.
  - Adjusted potentiometer until `OUT+` reads **5.0V**.
  - `OUT+` feeds ESP32 `VIN` and sensor `VCC`.
  - Common `GND` across ESP32, L298N, LM2596, and battery.

### Pinout Table
| Peripheral | Pin Name | ESP32 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **L298N Motor Driver** | `ENA` | `GPIO 25` | Left Motor Speed (PWM) |
| | `IN1` | `GPIO 18` | Left Motor Forward |
| | `IN2` | `GPIO 19` | Left Motor Reverse |
| | `IN3` | `GPIO 16` | Right Motor Forward |
| | `IN4` | `GPIO 17` | Right Motor Reverse |
| | `ENB` | `GPIO 26` | Right Motor Speed (PWM) |
| **HC-SR04 Ultrasonic** | `Trig` | `GPIO 5` | Trigger Pulse |
| | `Echo` | `GPIO 34` | Via 1k/2k Resistor Divider (5V -> 3.3V) |

---

## 2. Flash to ESP32 Hardware

Plug your ESP32 into your PC via USB and run:
```powershell
cd ESP32-QLearning-2WD-Robot
pio run -t upload
```

---

## 3. Interactive Serial CLI (115200 Baud)

Open the Serial Monitor and type:
- `status` - Shows current distance, state, chosen action, and reward.
- `brain` - Displays the real-time learned Q-Table matrix.
- `test_motors` - Tests left and right motor wiring for 1 second each.
- `save` - Forces saving the learned brain to NVS flash memory.
- `reset` - Erases the brain to start fresh learning.
- `train` - Toggles training exploration ON or OFF.

---

## 4. Mobile Mission Control Dashboard

Connect your phone to the robot's Wi-Fi:
- **SSID**: `ESP32-AI-ROBOT`
- **Password**: `12345678`
- **URL**: `http://192.168.4.1`

Watch the live distance, active decision, and episode counter update in real time.