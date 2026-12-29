CONTINUUM ARMBOT/built_for_hardware hackathon 

Multi-Mode Tendon-Driven Continuum Robotic Arm

---

OBJECTIVE

The Continuum ArmBot is a 2-DoF soft continuum robotic arm designed using an antagonistic tendon-driven mechanism. Unlike conventional robotic arms that use rigid joints, this system uses a flexible central spring backbone and four wire tendons to achieve continuous bending motion.

The system is controlled through an ESP32-based embedded architecture supporting local IMU control, wireless smartphone control and Bluetooth-based pose sequencing.

CORE ADVANTAGES

- No conventional rigid joints or exposed joint mechanisms.
- Continuous bending compliance.
- Passive restoring force through the central spring backbone.
- Multiple control modes.
- Low-cost hardware and simple mechanical construction.

---

1. SYSTEM ARCHITECTURE AND HARDWARE

The robotic arm uses an ESP32 NodeMCU as its primary controller. Four MG995 metal-gear servo motors are connected through a PCA9685 PWM driver to actuate the tendons.

The central elastic spring provides structural support and allows the arm to return towards its neutral position.

The four tendons are positioned at 90-degree intervals around the central backbone. Two opposing tendon pairs enable bending in different directions while maintaining balanced tension.

Components:

"Continuum ArmBot Components" (https://raw.githubusercontent.com/TR33SS/pr/main/image.png)

"Four-tendon mechanical arrangement" (https://raw.githubusercontent.com/TR33SS/pr/main/IMG-20261222-WA0002.jpg)

Four-tendon arrangement and mechanical construction of the Continuum ArmBot.

---

2. KINEMATIC MODELING

The robotic arm uses a constant-curvature approximation to calculate tendon displacement based on the desired bending direction and magnitude.

The tendon length variation is calculated using:

[
\Delta L_i = -d \times \phi \times \cos(\theta-\alpha_i)
]

Where:

- (\Delta L_i) = Change in tendon length.
- (d) = Tendon offset from the central axis (0.034 m).
- (\phi) = Total bending magnitude.
- (\theta) = Direction of bending.
- (\alpha_i) = Angular position of tendon (i).

Each servo winds a pulley of radius 0.018 m. The calculated tendon displacement is converted into servo rotation relative to a 90-degree centre position.

The available servo travel limits the maximum bending angle to approximately 47.6 degrees.

---

3. FIRMWARE AND OPERATING MODES

The embedded firmware is developed in C++ using the Arduino framework for the ESP32. It supports three operating modes.

MODE 1: Local IMU Control

The MPU6050 sensor measures orientation through its accelerometer and gyroscope. A complementary filter with (\alpha = 0.98) combines the sensor readings to provide stable tilt measurements.

The robotic arm bends according to the detected sensor orientation.

MODE 2: Smartphone-Based Wi-Fi Control

An Android smartphone acts as the wireless control interface. A Python script running in Termux accesses the phone's rotation-vector sensor and extracts quaternion orientation values.

These values are transmitted through UDP communication over the local Wi-Fi network.

"Smartphone orientation control" (https://raw.githubusercontent.com/TR33SS/pr/main/IMG-20261222-WA0003.jpg)

Smartphone application used for orientation and coordinate acquisition.

MODE 3: Bluetooth Pose Sequencing

The ESP32 appears as "ESP32_Servo" over Bluetooth. Pre-programmed movements can be triggered using commands such as:

- "hello"
- "thanks"
- "center"

All operating modes share a common motion-smoothing pipeline consisting of deadband filtering, low-pass filtering and slew-rate limiting. Servo output operates at 50 Hz.

ESP32 FIRMWARE SOURCE CODE

"View ESP32 Firmware" (https://github.com/TR33SS/pr/blob/main/ino)

---

4. ANDROID TERMUX COMMUNICATION BRIDGE

An Android smartphone running Termux acts as the communication bridge for smartphone-based robotic control.

A Python script accesses the smartphone's hardware-fused rotation-vector sensor through Termux:API. It extracts quaternion components "(x, y, z, w)" and transmits the orientation data through UDP packets.

The bridge provides the orientation input used by the Blender digital twin and the wireless control architecture.

TERMUX PYTHON BRIDGE – SOURCE CODE

"View Termux Communication Bridge" (https://github.com/TR33SS/pr/blob/main/termux_bridge)

---

5. BLENDER DIGITAL TWIN

A digital twin of the Continuum ArmBot was developed using Blender 5.2.3 LTS through a Python script.

The virtual model consists of a supporting table, five domed robotic segments, four tendon strings and four servo assemblies with pulleys.

The simulation uses the same tendon-based kinematic model as the physical robotic arm. Smartphone orientation data is received over UDP communication, allowing the virtual arm to reproduce the corresponding bending movements.

The digital twin helps in:

- Checking bending directions and coordinate-axis conventions.
- Testing kinematics before hardware operation.
- Observing virtual robotic movement using smartphone input.
- Comparing simulated and physical movement.

"Blender Continuum ArmBot digital twin" (https://raw.githubusercontent.com/TR33SS/pr/main/IMG-20261222-WA0004.jpg)

Blender 5.2.3 digital twin model of the Continuum ArmBot.

BLENDER PYTHON IMPLEMENTATION – SOURCE CODE

"View Blender Python Implementation" (https://github.com/TR33SS/pr/blob/main/BLE)

---

6. SIMULATION AND HARDWARE TESTING

The project was validated through virtual simulation and physical hardware testing.

Blender Simulation

The digital twin was used to verify the bending direction, test the kinematic calculations and observe the robotic arm's response to smartphone orientation input.

Hardware Testing

Wokwi was used for preliminary firmware testing before working with the physical hardware. Bench testing was performed to tune the filtering and motion-control parameters.

OBSERVED RESULTS

- Response latency under 50 ms over local Wi-Fi.
- Smooth and stable robotic movement.
- Successful operation through multiple control modes.
- Passive return towards the neutral position using the spring backbone.

---

7. PROJECT DEMONSTRATION

The following video demonstrates the Continuum ArmBot, its mechanical construction, control architecture and different operating modes.

YOUTUBE DEMONSTRATION VIDEO

""Continuum ArmBot Demonstration" (https://img.youtube.com/vi/jpHveCQqewg/hqdefault.jpg)" (https://www.youtube.com/watch?v=jpHveCQqewg)

"Watch the Continuum ArmBot Demonstration on YouTube" (https://www.youtube.com/watch?v=jpHveCQqewg)

---

8. CONCLUSION

The Continuum ArmBot demonstrates the design and development of a low-cost, tendon-driven soft robotic arm with multiple control interfaces.

By integrating ESP32 embedded control, smartphone-based orientation sensing, wireless communication and Blender digital-twin simulation, the project provides a flexible platform for exploring compliant robotic manipulation.

The combination of physical prototyping and virtual simulation enables the testing and validation of the robotic arm's kinematic behaviour and control architecture.

---

TEAM

MARVEL UVCE PROJECT

- Dharmesh
- Harsha
- Jnanesh
- Suhas

---

<p align="center">
  <strong>THANK YOU!</strong>
</p>
