/*
 * Arduino Physics Controller
 *
 * Demonstrates embedded systems integration with physical modeling:
 * - MPU6050 IMU (accelerometer + gyroscope)
 * - HC-SR04 ultrasonic distance sensor
 * - Complementary filter for orientation estimation
 * - Fixed-frequency control loop
 * - Real-time telemetry output
 *
 * Hardware:
 * - Arduino Uno/Nano
 * - MPU6050: SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND
 * - HC-SR04: TRIG -> D9, ECHO -> D10, VCC -> 5V, GND -> GND
 *
 * Serial Output Format (CSV):
 * timestamp_ms, roll_deg, pitch_deg, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, distance_cm, collision_flag
 */

#include <Wire.h>

// ============================================================================
// CONFIGURATION
// ============================================================================

// MPU6050 I2C address
#define MPU6050_ADDR 0x68

// HC-SR04 pins
#define TRIG_PIN 9
#define ECHO_PIN 10

// Control loop frequency (Hz)
#define CONTROL_FREQ 50
#define LOOP_PERIOD_MS (1000 / CONTROL_FREQ)

// Collision detection threshold (cm)
#define COLLISION_THRESHOLD 20.0

// Complementary filter coefficient (0.0 to 1.0)
// Higher = trust gyro more (responsive but drifts)
// Lower = trust accel more (stable but noisy)
#define ALPHA 0.96

// MPU6050 register addresses
#define PWR_MGMT_1 0x6B
#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H 0x43

// Sensor scaling factors
// Accelerometer: ±2g range -> 16384 LSB/g
#define ACCEL_SCALE (9.81 / 16384.0) // Convert to m/s²
// Gyroscope: ±250°/s range -> 131 LSB/(°/s)
#define GYRO_SCALE (1.0 / 131.0) // Convert to °/s

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

// Orientation estimates (degrees)
float roll = 0.0;
float pitch = 0.0;

// Raw sensor data
int16_t ax_raw, ay_raw, az_raw;
int16_t gx_raw, gy_raw, gz_raw;

// Processed sensor data
float ax, ay, az; // Acceleration in m/s²
float gx, gy, gz; // Angular velocity in °/s

// Distance measurement
float distance_cm = 0.0;
bool collision_flag = false;

// Timing variables
unsigned long last_loop_time = 0;
float dt = 0.0; // Time delta in seconds

// ============================================================================
// SETUP
// ============================================================================

void setup()
{
  // Initialize serial communication
  Serial.begin(115200);
  while (!Serial)
  {
    ;
  } // Wait for serial port to connect

  // Initialize I2C communication
  Wire.begin();
  Wire.setClock(400000); // Set I2C to fast mode (400kHz)

  // Initialize MPU6050
  initIMU();

  // Initialize ultrasonic sensor
  initDistanceSensor();

  // Print CSV header
  Serial.println("timestamp_ms,roll_deg,pitch_deg,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z,distance_cm,collision_flag");

  // Initialize timing
  last_loop_time = millis();

  delay(100); // Allow sensors to stabilize
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop()
{
  unsigned long current_time = millis();

  // Fixed-frequency control loop
  // Only execute if enough time has passed since last iteration
  if (current_time - last_loop_time >= LOOP_PERIOD_MS)
  {
    // Calculate time delta for integration
    dt = (current_time - last_loop_time) / 1000.0; // Convert to seconds
    last_loop_time = current_time;

    // Execute control loop
    updateControlLoop(current_time);
  }
}

// ============================================================================
// CONTROL LOOP
// ============================================================================

/*
 * Main control loop executed at fixed frequency
 *
 * Physics modeling pipeline:
 * 1. Read raw sensor data
 * 2. Convert to physical units
 * 3. Estimate orientation using sensor fusion
 * 4. Check for collision proximity
 * 5. Output telemetry
 */
void updateControlLoop(unsigned long timestamp)
{
  // Read IMU data
  readIMU();

  // Compute orientation using complementary filter
  computeOrientation();

  // Read distance sensor
  readDistance();

  // Check collision proximity
  checkCollision();

  // Output telemetry
  outputTelemetry(timestamp);
}

// ============================================================================
// IMU INITIALIZATION
// ============================================================================

void initIMU()
{
  // Wake up MPU6050 (it starts in sleep mode)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(PWR_MGMT_1);
  Wire.write(0x00); // Clear sleep bit
  Wire.endTransmission(true);

  delay(100); // Allow sensor to stabilize

  // Configure accelerometer (±2g range)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C); // ACCEL_CONFIG register
  Wire.write(0x00); // ±2g range
  Wire.endTransmission(true);

  // Configure gyroscope (±250°/s range)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B); // GYRO_CONFIG register
  Wire.write(0x00); // ±250°/s range
  Wire.endTransmission(true);

  delay(50);
}

// ============================================================================
// IMU DATA READING
// ============================================================================

/*
 * Read raw accelerometer and gyroscope data from MPU6050
 *
 * MPU6050 stores data as 16-bit signed integers in big-endian format
 * Accelerometer measures linear acceleration (including gravity)
 * Gyroscope measures angular velocity (rotation rate)
 */
void readIMU()
{
  // Request 14 bytes starting from ACCEL_XOUT_H
  // 6 bytes accel (X,Y,Z) + 2 bytes temp + 6 bytes gyro (X,Y,Z)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);

  // Read accelerometer data (high byte first, then low byte)
  ax_raw = (Wire.read() << 8) | Wire.read();
  ay_raw = (Wire.read() << 8) | Wire.read();
  az_raw = (Wire.read() << 8) | Wire.read();

  // Skip temperature data (2 bytes)
  Wire.read();
  Wire.read();

  // Read gyroscope data
  gx_raw = (Wire.read() << 8) | Wire.read();
  gy_raw = (Wire.read() << 8) | Wire.read();
  gz_raw = (Wire.read() << 8) | Wire.read();

  // Convert raw values to physical units
  ax = ax_raw * ACCEL_SCALE; // m/s²
  ay = ay_raw * ACCEL_SCALE;
  az = az_raw * ACCEL_SCALE;

  gx = gx_raw * GYRO_SCALE; // °/s
  gy = gy_raw * GYRO_SCALE;
  gz = gz_raw * GYRO_SCALE;
}

// ============================================================================
// ORIENTATION COMPUTATION
// ============================================================================

/*
 * Estimate roll and pitch using complementary filter
 *
 * Physics Principles:
 *
 * 1. ACCELEROMETER-BASED ESTIMATION:
 *    When stationary, accelerometer measures gravity vector (9.81 m/s² downward)
 *    Roll = rotation around X-axis = atan2(ay, az)
 *    Pitch = rotation around Y-axis = atan2(-ax, sqrt(ay² + az²))
 *
 *    Pros: No drift, absolute reference to gravity
 *    Cons: Noisy, affected by linear acceleration
 *
 * 2. GYROSCOPE-BASED ESTIMATION:
 *    Gyroscope measures angular velocity (rotation rate)
 *    Integrate over time: angle(t) = angle(t-1) + gyro * dt
 *
 *    Pros: Smooth, fast response
 *    Cons: Drift over time (integration error accumulation)
 *
 * 3. COMPLEMENTARY FILTER:
 *    Combines both sensors to get best of both worlds
 *    angle = α × (angle + gyro × dt) + (1 - α) × accel_angle
 *
 *    α = 0.96 means: 96% trust in gyro (smooth, responsive)
 *                    4% trust in accel (corrects drift)
 *
 *    This acts as a high-pass filter on gyro (removes drift)
 *    and low-pass filter on accel (removes noise)
 */
void computeOrientation()
{
  // Calculate roll and pitch from accelerometer
  // These represent the angle of the gravity vector
  float accel_roll = atan2(ay, az) * 180.0 / PI;
  float accel_pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;

  // Integrate gyroscope data
  // Gyro gives rotation rate, multiply by time to get angle change
  float gyro_roll_rate = gx;  // Roll rate from X-axis gyro
  float gyro_pitch_rate = gy; // Pitch rate from Y-axis gyro

  // Complementary filter fusion
  // High-pass filter on gyro (keeps it for short term, prevents drift long term)
  // Low-pass filter on accel (smooths noise, provides long-term reference)
  roll = ALPHA * (roll + gyro_roll_rate * dt) + (1.0 - ALPHA) * accel_roll;
  pitch = ALPHA * (pitch + gyro_pitch_rate * dt) + (1.0 - ALPHA) * accel_pitch;

  // Note: Yaw (rotation around Z-axis) cannot be reliably estimated without magnetometer
  // because gravity provides no reference for horizontal orientation
}

// ============================================================================
// DISTANCE SENSOR INITIALIZATION
// ============================================================================

void initDistanceSensor()
{
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Ensure trigger is low
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
}

// ============================================================================
// DISTANCE MEASUREMENT
// ============================================================================

/*
 * Measure distance using HC-SR04 ultrasonic sensor
 *
 * Physics Principle:
 * - Send 10μs ultrasonic pulse
 * - Measure time for echo to return
 * - Distance = (time × speed_of_sound) / 2
 * - Speed of sound in air ≈ 343 m/s = 0.0343 cm/μs
 * - Division by 2 because sound travels to object and back
 *
 * Formula: distance_cm = (duration_μs × 0.0343) / 2 = duration_μs / 58.2
 */
void readDistance()
{
  // Send trigger pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure echo pulse duration
  // pulseIn returns duration in microseconds
  // Timeout after 30ms (corresponds to ~5m max range)
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  // Convert to distance
  if (duration > 0)
  {
    // Speed of sound: 343 m/s = 0.0343 cm/μs
    // Distance = (duration × 0.0343) / 2 = duration / 58.2
    distance_cm = duration / 58.2;

    // Sanity check: HC-SR04 range is 2-400 cm
    if (distance_cm < 2.0 || distance_cm > 400.0)
    {
      distance_cm = 0.0; // Invalid reading
    }
  }
  else
  {
    distance_cm = 0.0; // Timeout or no echo
  }
}

// ============================================================================
// COLLISION DETECTION
// ============================================================================

/*
 * Check if object is within collision threshold
 *
 * Real-world consideration:
 * - For moving systems, would implement:
 *   - Velocity-based time-to-collision (TTC)
 *   - Multi-sensor fusion
 *   - Hysteresis to prevent flickering
 *
 * Current implementation:
 * - Simple threshold comparison
 * - Could be extended with rate of closure (distance derivative)
 */
void checkCollision()
{
  if (distance_cm > 0.0 && distance_cm < COLLISION_THRESHOLD)
  {
    collision_flag = true;
  }
  else
  {
    collision_flag = false;
  }
}

// ============================================================================
// TELEMETRY OUTPUT
// ============================================================================

/*
 * Stream sensor data and computed values over Serial
 *
 * CSV format for easy logging and external analysis
 * Compatible with plotting tools (Python matplotlib, Processing, etc.)
 */
void outputTelemetry(unsigned long timestamp)
{
  Serial.print(timestamp);
  Serial.print(",");
  Serial.print(roll, 2);
  Serial.print(",");
  Serial.print(pitch, 2);
  Serial.print(",");
  Serial.print(ax, 3);
  Serial.print(",");
  Serial.print(ay, 3);
  Serial.print(",");
  Serial.print(az, 3);
  Serial.print(",");
  Serial.print(gx, 2);
  Serial.print(",");
  Serial.print(gy, 2);
  Serial.print(",");
  Serial.print(gz, 2);
  Serial.print(",");
  Serial.print(distance_cm, 1);
  Serial.print(",");
  Serial.println(collision_flag ? 1 : 0);
}

/*
 * ============================================================================
 * SYSTEM DESIGN NOTES
 * ============================================================================
 *
 * REAL-TIME CONSTRAINTS:
 * - Fixed-frequency loop ensures predictable sensor sampling
 * - Uses millis() for non-blocking timing (not delay())
 * - Loop frequency (50 Hz) balances responsiveness and processing overhead
 * - Higher frequencies (100+ Hz) provide better control but may saturate serial
 *
 * SENSOR NOISE HANDLING:
 * - Accelerometer: Sensitive to vibration and linear acceleration
 *   - Complementary filter provides low-pass filtering
 *   - Could add moving average for additional smoothing
 *
 * - Gyroscope: Subject to bias drift and temperature effects
 *   - Complementary filter corrects drift using accel reference
 *   - Could implement gyro calibration routine at startup
 *
 * - Ultrasonic: Affected by surface angle, material, temperature
 *   - Returns 0 on timeout or out-of-range
 *   - Could add median filtering to reject outliers
 *
 * GRAVITY VECTOR ESTIMATION:
 * - When stationary: accel measures pure gravity (0, 0, 9.81) in body frame
 * - When moving: accel = gravity + linear_acceleration
 * - Roll/pitch estimation assumes slow movements (quasi-static)
 * - For high dynamics, would need to separate gravity from motion
 *
 * COORDINATE SYSTEMS:
 * - MPU6050 body frame: X-forward, Y-left, Z-up (right-handed)
 * - Roll: rotation around X (tilting left/right)
 * - Pitch: rotation around Y (tilting forward/back)
 * - Yaw: rotation around Z (compass heading) - requires magnetometer
 *
 * POTENTIAL ENHANCEMENTS:
 * 1. Add gyro calibration (measure bias at startup when stationary)
 * 2. Implement moving average filter for distance measurements
 * 3. Add second ultrasonic sensor for wider field of view
 * 4. Compute velocity by integrating acceleration (double integration for position)
 * 5. Add temperature compensation for sensor drift
 * 6. Implement Kalman filter for optimal sensor fusion
 * 7. Add data logging to SD card for offline analysis
 * 8. Compute time-to-collision using distance rate of change
 *
 * BRIDGE TO SIMULATION:
 * This code demonstrates concepts transferable to robotics simulators:
 * - Sensor modeling (noise, latency, range limits)
 * - State estimation (orientation from noisy sensors)
 * - Control loop timing (real-time constraints)
 * - Physics-based reasoning (gravity, kinematics)
 *
 * Similar principles apply in:
 * - NVIDIA Isaac Sim (sensor simulation, robot control)
 * - Gazebo (ROS integration, IMU plugins)
 * - MATLAB/Simulink (control system design)
 * - Unity/Unreal (game physics, drone simulation)
 */
