# Arduino Physics Controller

An embedded systems project demonstrating real-world physical modeling, sensor integration, and real-time control loops using Arduino.

## 🎯 Project Overview

This project integrates an MPU6050 IMU (accelerometer + gyroscope) and HC-SR04 ultrasonic distance sensor to:

- Estimate orientation (roll/pitch) using sensor fusion
- Measure distance and detect collision proximity
- Run a fixed-frequency control loop (50 Hz)
- Stream real-time telemetry data for analysis

This project establishes a real-world sensor baseline intended to be mirrored in a simulated robotics environment (e.g., Isaac Sim) for validating perception and control logic.

### System Architecture

```
   IMU + Ultrasonic
          ↓
    Sensor Fusion
          ↓
Control Loop (50 Hz)
          ↓
Telemetry Stream → Simulation / Analysis
```

## 🔌 Hardware Requirements

### Components

- **Arduino Uno or Nano** (ATmega328P)
- **MPU6050** - 6-axis IMU (accelerometer + gyroscope)
- **HC-SR04** - Ultrasonic distance sensor
- Breadboard and jumper wires
- USB cable for programming and power

### Wiring Diagram

#### MPU6050 Connections

```
MPU6050    →    Arduino
VCC        →    5V
GND        →    GND
SCL        →    A5 (SCL)
SDA        →    A4 (SDA)
```

#### HC-SR04 Connections

```
HC-SR04    →    Arduino
VCC        →    5V
GND        →    GND
TRIG       →    D9
ECHO       →    D10
```

## 📦 Software Dependencies

### Arduino IDE

- Version 1.8.x or 2.x
- Download: https://www.arduino.cc/en/software

### Required Libraries

- **Wire.h** - I2C communication (built-in with Arduino IDE)

No external libraries required! The MPU6050 is accessed directly via I2C for educational clarity.

## 🚀 Getting Started

### 1. Hardware Setup

1. Connect MPU6050 to Arduino using I2C (SDA/SCL pins)
2. Connect HC-SR04 to digital pins 9 and 10
3. Ensure all components share common ground
4. Power Arduino via USB

### 2. Upload Code

1. Open `arduino_physics_controller.ino` in Arduino IDE
2. Select **Tools → Board → Arduino Uno** (or Nano)
3. Select **Tools → Port** → Choose your Arduino's port
4. Click **Upload** (→ button)

### 3. View Telemetry

1. Open **Tools → Serial Monitor**
2. Set baud rate to **115200**
3. You should see CSV-formatted data streaming:
   ```
   timestamp_ms,roll_deg,pitch_deg,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z,distance_cm,collision_flag
   1234,2.45,-1.23,0.123,0.456,9.801,0.12,0.34,0.01,45.3,0
   1254,2.48,-1.20,0.125,0.458,9.798,0.13,0.35,0.02,44.8,0
   ...
   ```

## 📊 Data Output Format

### CSV Columns

| Column           | Unit | Description                                 |
| ---------------- | ---- | ------------------------------------------- |
| `timestamp_ms`   | ms   | Milliseconds since Arduino startup          |
| `roll_deg`       | °    | Roll angle (rotation around X-axis)         |
| `pitch_deg`      | °    | Pitch angle (rotation around Y-axis)        |
| `accel_x`        | m/s² | X-axis acceleration                         |
| `accel_y`        | m/s² | Y-axis acceleration                         |
| `accel_z`        | m/s² | Z-axis acceleration (includes gravity)      |
| `gyro_x`         | °/s  | X-axis angular velocity                     |
| `gyro_y`         | °/s  | Y-axis angular velocity                     |
| `gyro_z`         | °/s  | Z-axis angular velocity                     |
| `distance_cm`    | cm   | Distance to nearest object (2-400 cm range) |
| `collision_flag` | 0/1  | 1 if distance < 20 cm, 0 otherwise          |

## 🧪 Testing & Calibration

### IMU Testing

1. **Place Arduino flat on table** - Roll and pitch should be near 0°
2. **Tilt along X-axis** - Roll should change, pitch stays near 0°
3. **Tilt along Y-axis** - Pitch should change, roll stays near 0°
4. **Check gravity** - When flat, `accel_z` should be ~9.8 m/s²

### Distance Sensor Testing

1. **Place hand in front of sensor** at various distances
2. Move hand closer/farther - `distance_cm` should update
3. **Move within 20 cm** - `collision_flag` should become 1
4. **Valid range**: 2-400 cm (outside range returns 0)

### Troubleshooting

- **No IMU data / zeros**: Check I2C wiring (SDA/SCL), ensure MPU6050 is powered
- **Erratic IMU readings**: Ensure stable 5V power, check for loose connections
- **No distance readings**: Verify trigger/echo pins, ensure HC-SR04 has clear line of sight
- **Slow serial output**: Confirm 115200 baud rate in Serial Monitor

## 🧠 Technical Concepts

### Complementary Filter

Fuses accelerometer and gyroscope data to estimate orientation:

```
angle = α × (angle + gyro × Δt) + (1 - α) × accel_angle
```

- **α = 0.96**: 96% trust in gyroscope (smooth), 4% in accelerometer (drift correction)
- High-pass filter on gyro removes drift
- Low-pass filter on accel removes noise

### Control Loop Timing

- Fixed frequency: **50 Hz** (20 ms period)
- Uses `millis()` for non-blocking timing (not `delay()`)
- Ensures predictable sensor sampling rate
- Critical for integration (gyro → angle) and filtering

### Collision Detection

- Simple threshold: flags objects within 20 cm
- Could be enhanced with:
  - Velocity-based time-to-collision (TTC)
  - Rate of closure (distance derivative)
  - Hysteresis to prevent flickering

## 📈 Data Analysis

### Logging Data (Python Example)

```python
import serial
import csv

ser = serial.Serial('/dev/cu.usbserial-XXXX', 115200)  # Update port
with open('telemetry.csv', 'w', newline='') as f:
    writer = csv.writer(f)
    for _ in range(1000):  # Log 1000 samples (~20 seconds at 50 Hz)
        line = ser.readline().decode('utf-8').strip()
        writer.writerow(line.split(','))
```

### Plotting Data (Python)

```python
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('telemetry.csv')
plt.figure(figsize=(12, 6))
plt.subplot(2, 1, 1)
plt.plot(df['timestamp_ms'], df['roll_deg'], label='Roll')
plt.plot(df['timestamp_ms'], df['pitch_deg'], label='Pitch')
plt.legend()
plt.subplot(2, 1, 2)
plt.plot(df['timestamp_ms'], df['distance_cm'], label='Distance')
plt.axhline(y=20, color='r', linestyle='--', label='Collision Threshold')
plt.legend()
plt.show()
```

## 🔧 Configuration Options

Edit these constants in `arduino_physics_controller.ino`:

| Constant              | Default    | Description                         |
| --------------------- | ---------- | ----------------------------------- |
| `CONTROL_FREQ`        | 50 Hz      | Control loop frequency              |
| `COLLISION_THRESHOLD` | 20.0 cm    | Distance trigger for collision flag |
| `ALPHA`               | 0.96       | Complementary filter coefficient    |
| `ACCEL_SCALE`         | 9.81/16384 | Accelerometer scaling (±2g range)   |
| `GYRO_SCALE`          | 1/131      | Gyroscope scaling (±250°/s range)   |

## 🚀 Future Enhancements

### Software

- [ ] Gyroscope calibration routine (bias removal at startup)
- [ ] Moving average filter for ultrasonic sensor
- [ ] Kalman filter for optimal sensor fusion
- [ ] Velocity estimation (integrate acceleration)
- [ ] Temperature compensation for IMU drift

### Hardware

- [ ] Add magnetometer (e.g., HMC5883L) for yaw estimation
- [ ] Add second ultrasonic sensor for wider field of view
- [ ] SD card logging for offline analysis
- [ ] OLED display for real-time visualization
- [ ] Add motors for closed-loop control demonstration

## 🎓 Learning Objectives

This project demonstrates:

1. **Sensor Integration** - I2C communication, pulse-based distance measurement
2. **Physical Modeling** - Gravity vector estimation, coordinate transformations
3. **Signal Processing** - Sensor fusion, complementary filtering, noise handling
4. **Real-Time Systems** - Fixed-frequency control loops, timing constraints
5. **Data Acquisition** - Telemetry streaming, CSV formatting

## 🔗 Related Technologies

Concepts from this project transfer to:

- **Robotics Simulators**: NVIDIA Isaac Sim, Gazebo, Webots
- **Control Systems**: MATLAB/Simulink, PID controllers
- **Game Engines**: Unity, Unreal (physics simulation)
- **Drones/UAVs**: Attitude estimation, sensor fusion
- **Industrial Automation**: PLCs, motion control

## 📚 References

- [MPU6050 Datasheet](https://invensense.tdk.com/products/motion-tracking/6-axis/mpu-6050/)
- [HC-SR04 Datasheet](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf)
- [Arduino I2C Library](https://www.arduino.cc/en/reference/wire)
- [Complementary Filter Explained](https://sites.google.com/site/myimuestimationexperience/filters/complementary-filter)

## 📄 License

This is an educational project. Feel free to use, modify, and learn from it.

## 🤝 Contributing

Suggestions for improvements:

- Open an issue for bugs or feature requests
- Test on different Arduino boards (Mega, Nano 33)
- Add support for alternative sensors (BNO055, LSM6DS3)

---

**Built to bridge embedded systems with robotics simulation** 🤖
