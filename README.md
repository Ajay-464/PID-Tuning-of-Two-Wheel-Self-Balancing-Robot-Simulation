# Two-Wheeled Self-Balancing Robot Using PID Controller

**M.E. Mechatronics Engineering Project | Department of Production Technology**  
**Madras Institute of Technology (MIT Campus), Anna University, Chennai**  
**October 2026**

**Authors:** Ajay S (Reg. No. 2026608027)

---

## 1. Project Overview

A two-wheeled self-balancing robot is a practical application of the **inverted pendulum system**, an inherently unstable mechanical system that requires continuous feedback control to maintain its upright position.

This project focuses on the design, development, mathematical modelling, PID controller implementation, and experimental validation of a low-cost autonomous two-wheeled self-balancing robot.

The system uses an ESP8266 NodeMCU microcontroller, an MPU6050 six-axis Inertial Measurement Unit (IMU), and an L298N dual H-bridge motor driver to control two DC geared motors.

The MPU6050 continuously measures the robot's inclination. The ESP8266 processes the sensor readings and calculates corrective motor commands using a PID control algorithm.

### Key Features

- Two-wheeled inverted pendulum configuration.
- MPU6050-based orientation sensing and sensor fusion.
- ESP8266 NodeMCU-based embedded control.
- Experimentally tuned PID controller.
- Real-time motor direction and speed control using PWM.
- Automatic sensor calibration and low-pass filtering.
- Safety cut-off for excessive inclination and sensor communication failure.

### Final PID Parameters

| Parameter | Value |
|:---|---:|
| Proportional Gain (Kp) | 25 |
| Integral Gain (Ki) | 0 |
| Derivative Gain (Kd) | 1 |
| Control Loop Frequency | 100 Hz |
| PWM Frequency | 1 kHz |
| PWM Resolution | 8-bit (0–255) |
| Minimum PWM | 55 |
| Safety Cut-off Angle | ±60° |

### Project Demonstration

<img src="https://github.com/user-attachments/assets/75c7df7d-56d6-4137-b589-d232720a7263" width="100%" alt="Two-Wheeled Self-Balancing Robot Project"/>

---

## 2. Mechanical Design and Hardware Specifications

### 2.1 Mechanical Architecture

The robot consists of a compact, rigid, two-deck steel chassis. The lower deck accommodates the battery pack and motor arrangement, while the upper deck houses the microcontroller, IMU sensor, and motor driver.

Two DC geared motors are mounted coaxially on opposite sides of the chassis to provide independent wheel actuation.

<img src="https://github.com/user-attachments/assets/c293fba6-5d65-4131-a2c5-73e27cde062e" width="85%" alt="Mechanical chassis design"/>

<img src="https://github.com/user-attachments/assets/c5fc6e75-962e-434f-8294-2706c99234e8" width="85%" alt="Self-balancing robot mechanical assembly"/>

<img src="https://github.com/user-attachments/assets/658c7244-3d4a-4efd-8516-cf41992a5d4d" width="65%" alt="Robot hardware components"/>

### 2.2 Mechanical Specifications

| Parameter | Specification |
|:---|:---|
| Robot Configuration | Two-Wheeled Self-Balancing Robot |
| Chassis Material | Steel |
| Chassis Design | Two-Deck Configuration |
| Overall Dimensions (H × W × L) | 155 × 95 × 150 mm |
| Total Robot Mass | 0.670 kg |
| Wheel Diameter | 65 mm |
| Wheel Mass | 34 g per wheel |
| Centre of Mass Height | 27.23 mm above wheel axle |
| Body Moment of Inertia | 0.00260 kg·m² |
| Gravitational Torque Constant | 1.0200 N·m/rad |

### 2.3 Electrical Architecture and Pin Mapping

The ESP8266 NodeMCU communicates with the MPU6050 through the I²C protocol. The L298N motor driver receives PWM signals for speed control and digital signals for motor direction control.

<img src="https://github.com/user-attachments/assets/02335b48-f7fd-46ce-a7f3-512ec3ef842a" width="100%" alt="Electrical architecture and hardware connections"/>

**Pin Configuration**

| Module | Module Pin | NodeMCU Pin | Function |
|:---|:---|:---|:---|
| MPU6050 | VCC | 3V3 | Power Supply |
| MPU6050 | GND | GND | Common Ground |
| MPU6050 | SDA | D2 (GPIO4) | I²C Data |
| MPU6050 | SCL | D1 (GPIO5) | I²C Clock |
| L298N | ENA | D5 (GPIO14) | Motor A PWM |
| L298N | ENB | D6 (GPIO12) | Motor B PWM |
| L298N | IN1–IN4 | Digital GPIOs | Motor Direction |

**Power Supply Configuration**

- Three 3.7 V, 2200 mAh Li-ion cells are used for the motor supply.
- The ESP8266 NodeMCU is powered through USB (5 V).
- All modules share a common ground reference.
- ENA and ENB jumpers are removed to enable PWM speed control.

*Note: The exact IN1–IN4 GPIO assignments should be verified against the final firmware. Avoid unsuitable boot-configuration pin states during startup.*

---

## 3. Mathematical Modelling and System Dynamics

The robot is modelled as an inverted pendulum mounted on a moving wheel assembly. The mathematical model is used to understand the system's instability and develop the required feedback controller.

### 3.1 Physical Model and Assumptions

The modelling process considers the following assumptions:

- The robot moves in a single vertical plane.
- Pure rolling without slipping is assumed.
- Small-angle operation is considered around the upright equilibrium position.
- The approximations sin(θ) ≈ θ and cos(θ) ≈ 1 are applied.
- Motor inductance, gearbox backlash, and nonlinear friction effects are neglected in the initial linear model.

<img src="https://github.com/user-attachments/assets/8b8c1933-1372-4fe6-9c13-98fe99240cfa" width="100%" alt="Inverted pendulum mathematical model"/>

<img src="https://github.com/user-attachments/assets/05b4dafb-77da-49de-9465-f5dabfe5d971" width="100%" alt="System dynamics and mathematical modelling"/>

### 3.2 Nonlinear Equations of Motion

Applying Newtonian mechanics to the horizontal force balance and rotational moment balance gives the following nonlinear equations.

**Horizontal Force Equation**

```math
(M+m)\ddot{x}+b\dot{x}+ml\ddot{\theta}\cos\theta-ml\dot{\theta}^{2}\sin\theta=F
```

**Rotational Motion Equation**

```math
(I+ml^2)\ddot{\theta}+mgl\sin\theta=-ml\ddot{x}\cos\theta
```

### 3.3 Linearised Equations

Using the small-angle approximations:

- sin(θ) ≈ θ
- cos(θ) ≈ 1
- θ̇² ≈ 0

The linearised equations become:

```math
(M+m)\ddot{x}+b\dot{x}+ml\ddot{\theta}=F
```

```math
(I+ml^2)\ddot{\theta}-mgl\theta=-ml\ddot{x}
```

### 3.4 Transfer Function Derivation

Defining:

```math
A=M+m,\qquad B=I+ml^2
```

The open-loop transfer function relating horizontal ground force to pitch angle is:

```math
\frac{\Theta(s)}{F(s)}=
\frac{-mls^2}
{(As^2+bs)(Bs^2-mgl)-m^2l^2s^4}
```

Using the calculated model parameters:

```math
\frac{\Theta(s)}{F(s)}=
\frac{-0.10385s^2}
{(1.435s^2+bs)(0.01870s^2-1.0197)-0.010785s^4}
```

### 3.5 Motor and Actuator Dynamics

The DC gear motors convert electrical energy into mechanical torque.

**Motor Voltage Equation**

```math
V_a=L_a\frac{di}{dt}+R_ai+K_e\omega
```

**Motor Torque Equation**

```math
\tau_m=K_ti
```

**Wheel Ground Force**

```math
F_w=\frac{G\eta\tau_m}{r_w}
```

Where:

- G = Gearbox ratio
- η = Transmission efficiency
- rw = Wheel radius
- Kt = Motor torque constant
- Ke = Back EMF constant

---

## 4. Sensor Calibration and Signal Conditioning

The MPU6050 combines a three-axis accelerometer and a three-axis gyroscope to measure the robot's orientation and angular movement.

The Digital Motion Processor (DMP) is used to calculate orientation through sensor fusion.

### 4.1 Angle Conversion

The DMP provides pitch measurements in radians. These measurements are converted into degrees before being used by the PID controller.

```math
\theta_{deg}=\theta_{rad}\times\frac{180}{\pi}
```

### 4.2 Start-Up Calibration

A calibration routine averages 500 stationary sensor readings during system startup.

The calculated average offset is subtracted from subsequent measurements to establish the upright reference position.

This helps eliminate the approximately 0.9° initial sensor bias.

### 4.3 Low-Pass Filtering

A first-order low-pass filter is applied to reduce high-frequency sensor noise while maintaining a suitable control response.

```math
\theta_f(k)=(1-\alpha)\theta_f(k-1)+\alpha\theta(k)
```

| Filter Coefficient | Behaviour |
|:---|:---|
| α = 0.10 | Faster response with moderate filtering |
| α = 0.05 | Stronger noise reduction with increased delay |

---

## 5. PID Controller Design and Tuning

### 5.1 PID Control Principle

The PID controller continuously calculates the difference between the desired upright position and the measured pitch angle.

The feedback error is:

```math
e(t)=\theta_{ref}-\theta(t)
```

The continuous-time PID control equation is:

```math
u(t)=K_pe(t)+K_i\int_0^t e(\tau)d\tau+K_d\frac{de(t)}{dt}
```

The controller generates a corrective output that determines the direction and speed of the DC motors.

### 5.2 Discrete PID Implementation

The controller operates at a fixed interval of 10 ms, corresponding to a 100 Hz control frequency.

```math
u(k)=K_pe(k)+K_i\sum_{j=0}^{k}e(j)\Delta t+
K_d\frac{e(k)-e(k-1)}{\Delta t}
```

The controller output is limited to the PWM range of -255 to +255.

### 5.3 Experimental PID Tuning

The PID gains were adjusted through physical testing using a sequential tuning approach.

1. The integral and derivative gains were initially set to zero.
2. The proportional gain was increased to obtain a restoring response.
3. The derivative gain was increased to reduce oscillations and overshoot.
4. The integral gain was maintained at zero because persistent steady-state correction was not required during the reported tests.

**PID Tuning Results**

| Tuning Stage | Kp | Ki | Kd | Observed Behaviour |
|:---|---:|---:|---:|:---|
| Initial Test | 18 | 0 | 0.8 | Baseline restoring response |
| Final Tuned Values | 25 | 0 | 1 | Stable and responsive balancing |

**Final PID Gains**

```text
Kp = 25
Ki = 0
Kd = 1
```

The reported gains are experimentally tuned values expressed in the implementation's PWM-per-degree convention.

### 5.4 PID Response and Tuning Analysis

The following figures illustrate the controller response, experimental tuning, and PID performance analysis.

<img src="https://github.com/user-attachments/assets/b840f98f-e883-4c86-8563-1930e7445f0c" width="100%" alt="PID controller response analysis"/>

<img src="https://github.com/user-attachments/assets/1ff67186-ed00-4a2c-b214-14f52576d620" width="100%" alt="PID tuning performance graph"/>

<img src="https://github.com/user-attachments/assets/9a94cf21-d126-4cf0-a631-e726dc7e594a" width="100%" alt="Experimental PID controller analysis"/>

<img src="https://github.com/user-attachments/assets/cd249f72-48fb-4763-b52b-b6a315415a45" width="100%" alt="Final PID tuning results"/>

### 5.5 Stability Analysis – Routh-Hurwitz Criterion

Neglecting friction and considering wheel acceleration as the control input, the simplified pitch dynamics are:

```math
\ddot{\theta}=\frac{g}{l_{eff}}\theta-\frac{1}{l_{eff}}u
```

Where:

```math
l_{eff}=\frac{I+ml^2}{ml}
```

Without feedback control, the system is open-loop unstable due to the positive real pole.

Applying PD feedback gives the closed-loop characteristic equation:

```math
s^2+\frac{K_d'}{l_{eff}}s+
\frac{K_p'-g}{l_{eff}}=0
```

According to the Routh-Hurwitz stability criterion, the required conditions are:

```math
K_p'>g,\qquad K_d'>0
```

These conditions establish the theoretical stability requirements for the simplified model. The physical PID gains must be interpreted according to the actual control-input scaling.

---

## 6. Actuation and PWM Motor Control

The L298N dual H-bridge motor driver controls the direction and speed of both DC gear motors.

The controller generates a signed PWM output. The sign determines motor direction, while the magnitude determines the applied PWM duty cycle.

### 6.1 PWM Configuration

| Parameter | Value |
|:---|---:|
| PWM Frequency | 1 kHz |
| PWM Resolution | 8-bit |
| PWM Range | 0–255 |
| Control Loop Frequency | 100 Hz |
| Minimum PWM | 55 |

The PWM duty cycle is calculated as:

```math
D=\frac{PWM}{255}\times100\%
```

### 6.2 PWM Switching and Control Timing

The system uses three independent timing rates:

| Timing Parameter | Frequency |
|:---|---:|
| PWM Switching Frequency | 1 kHz |
| PID Control Loop | 100 Hz |
| Sensor Sampling | MPU6050 DMP FIFO update rate |

<img src="https://github.com/user-attachments/assets/775cd96a-bd2c-4ded-bb07-b084c0eae239" width="100%" alt="PWM control timing and motor actuation"/>

<img src="https://github.com/user-attachments/assets/47ba0ea1-90b1-418b-ae1f-73607cc61f71" width="100%" alt="Motor PWM signal and control analysis"/>

### 6.3 Dead-Zone Compensation

Due to static friction, the DC motors may not rotate when the PWM command is too low.

A minimum PWM threshold of 55 is introduced to overcome the motor dead zone.

| Tilt Error | PWM Command | Duty Cycle |
|---:|---:|---:|
| 1° | 55 | 21.6% |
| 2° | 55 | 21.6% |
| 3° | 75 | 29.4% |
| 5° | 125 | 49.0% |
| 8° | 200 | 78.4% |
| 10° | 250 | 98.0% |
| ≥11° | 255 | 100% |

*Illustrative proportional-only values using Kp = 25, with minimum and maximum PWM limits applied.*

---

## 7. Embedded Firmware Architecture and Safety

The ESP8266 NodeMCU executes sensor acquisition, PID calculation, and motor control operations.

Earlier firmware iterations used PID_v1 and LMotorController libraries. The final implementation uses direct PWM and digital direction control to simplify motor actuation and reduce software overhead.

### 7.1 Firmware Workflow

<img src="https://github.com/user-attachments/assets/6b687346-8d8a-4359-9d6f-b169699d4acc" width="100%" alt="Embedded firmware architecture and workflow"/>

**Main Firmware Operations**

1. Initialise the ESP8266 and I²C communication.
2. Initialise the MPU6050 and DMP.
3. Perform 500-sample sensor calibration.
4. Read the pitch angle from the sensor.
5. Convert the angle from radians to degrees.
6. Apply low-pass filtering.
7. Check the safety conditions.
8. Calculate the PID controller output.
9. Limit the output to the PWM range.
10. Control motor direction and speed.
11. Repeat the process at 100 Hz.

### 7.2 Safety Cut-Off

A latched safety mechanism stops both motors when:

- The pitch angle exceeds ±60°.
- Sensor communication fails or a timeout occurs.

The fault remains latched until a reset is performed, preventing unintended motor operation after a critical error.

### 7.3 Monitoring and Data Logging

Real-time pitch monitoring and data logging are performed through the Arduino Serial Monitor and Serial Plotter at 115200 baud.

---

## 8. Bill of Materials and Cost Analysis

| Component | Specification | Quantity | Cost (INR) |
|:---|:---|---:|---:|
| Microcontroller | ESP8266 NodeMCU | 1 | ₹489 |
| IMU Sensor | MPU6050 | 1 | ₹199 |
| Motor Driver | L298N Dual H-Bridge | 1 | ₹198 |
| DC Gear Motors | BO Motor, 1:48 Gear Ratio | 2 | ₹88 |
| Battery | 3.7 V, 2200 mAh Li-ion Cells | 3 | ₹507 |
| Mechanical and Wiring | Steel Chassis, Wheels and Jumpers | — | ₹650 |
| **Total Project Cost** | | | **₹2,131** |

---

## 9. Experimental Validation and Engineering Challenges

### 9.1 Challenges Addressed

| Engineering Challenge | Improvement Implemented |
|:---|:---|
| Missing library dependencies | Replaced external motor and PID libraries with direct control routines. |
| Sensor angle mismatch | Corrected radian-to-degree conversion. |
| Initial sensor bias | Introduced 500-sample startup calibration. |
| Sensor noise | Implemented first-order low-pass filtering. |
| High software-PWM overhead | Reduced PWM frequency from 10 kHz to 1 kHz. |
| Unexpected motor cut-offs | Improved safety-latch checks and motor polarity configuration. |
| Motor dead zone | Introduced minimum PWM compensation. |
| Boot-pin conflicts | Reviewed GPIO configuration and startup conditions. |

### 9.2 Current Limitations

- The current PID implementation focuses on maintaining upright balance rather than precise position holding.
- Wheel encoders are not included for displacement and velocity feedback.
- The L298N introduces voltage losses during motor operation.
- Wireless monitoring and real-time PID gain adjustment are not yet implemented.

### 9.3 Future Scope

- Implement Linear Quadratic Regulator (LQR) and full state-feedback control.
- Integrate wheel encoders for velocity and position estimation.
- Replace L298N with a more efficient MOSFET-based motor driver such as TB6612FNG.
- Develop Wi-Fi-based remote monitoring and PID tuning.
- Compare DMP-based orientation estimation with a custom Kalman filter.
- Improve autonomous navigation and motion control.

---

## 10. Repository Contents

The repository contains the firmware, project documentation, hardware information, and experimental resources.

| File Extension | Description |
|:---|:---|
| `.ino` | Arduino / ESP8266 firmware |
| `.h` | Supporting header files |
| `.cpp` | Supporting source files |
| `.pdf` | Project documentation and reports |
| `.png`, `.jpg` | Project photographs and diagrams |
| `.mp4` | Experimental demonstration videos |

*The actual repository contents depend on the files uploaded.*

---

## 11. References

1. Jeff Rowberg – I2Cdev and MPU6050 Libraries, GitHub Repository.
2. Brett Beauregard – Arduino PID Library, GitHub Repository.
3. Arduino ESP8266 Core Documentation – `analogWrite()` and `analogWriteFreq()`.
4. InvenSense – MPU-6000 and MPU-6050 Product Specification.
5. STMicroelectronics – L298 Dual Full-Bridge Driver Datasheet.
6. K. Ogata – *Modern Control Engineering*, Pearson.
7. N. S. Nise – *Control Systems Engineering*, Wiley.
8. R. C. Dorf and R. H. Bishop – *Modern Control Systems*, Pearson.
9. MathWorks – MATLAB, Control System Toolbox and Simulink Documentation.

---

## 12. Project Team

**Ajay S**  
Register Number: 2026608027

**Programme:** M.E. Mechatronics Engineering  
**Department:** Production Technology  
**Institution:** Madras Institute of Technology, Anna University, Chennai.

---

*This project was developed as part of the M.E. Mechatronics Engineering academic project work. The repository is intended for educational, technical reference, and further development purposes.*
