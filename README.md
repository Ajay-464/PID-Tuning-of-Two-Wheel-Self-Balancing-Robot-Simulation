<img width="1195" height="613" alt="Screenshot 2026-10-29 093543" src="https://github.com/user-attachments/assets/75c7df7d-56d6-4137-b589-d232720a7263" />Two-Wheeled Self-Balancing Robot Using PID Controller

M.E. Mechatronics Project Report | Department of Production Technology

MIT Campus, Anna University, Chennai — October 2026

Authors: Ajay S (Reg. No. 2026608027) & Gokulavasan R (Reg. No. 2026608029)

Table of Contents

Abstract & System Overview

Mechanical Architecture & Hardware Specifications

Mathematical Modelling & System Dynamics

Sensor Calibration & Signal Conditioning

PID Controller Design, Tuning & Stability Analysis

Actuation, PWM Control & Motor Drive

Embedded Firmware Architecture & Safety Cut-Off

Bill of Materials & Cost Analysis

Experimental Validation, Challenges & Future Scope

References

1. Abstract & System Overview

A two-wheeled self-balancing robot is a classic embodiment of the inverted pendulum on a moving cart—an inherently open-loop unstable mechatronic system. Left unactuated, any infinitesimal perturbation in the pitch angle ($\theta$) generates a destabilizing gravitational torque, causing the chassis to topple. To maintain an upright equilibrium, the system must continuously measure its angular inclination and drive its wheels underneath its falling centre of mass.

This repository documents the complete design, mathematical modelling, firmware architecture, and experimental validation of a low-cost, autonomous two-wheeled self-balancing robot built around an ESP8266 NodeMCU microcontroller, an MPU6050 6-axis Inertial Measurement Unit (IMU), and an L298N dual H-bridge motor driver actuating two DC gear motors.

Key Performance Highlights

Orientation Sensing: On-chip Digital Motion Processor (DMP) sensor fusion yielding pitch angle ($\theta$) converted from radians to degrees, zero-referenced via 500-sample start-up calibration, and smoothed with a first-order low-pass filter ($\alpha \in [0.05, 0.10]$).

Control Strategy: Discrete Proportional–Integral–Derivative (PID) controller executing deterministically at $100\text{ Hz}$ ($\Delta t = 10\text{ ms}$).

Final Tuned Gains (Latest Code): $K_p = 25$, $K_i = 0$, $K_d = 1$ (experimentally tuned).

Actuation: Direct 8-bit software PWM ($0$ to $255$) at $1\text{ kHz}$ with dead-zone compensation ($\text{PWM}_{\min} = 55$).

Safety Mechanism: Latched fault cut-off automatically halting motor actuation when $\vert{}\theta\vert{} > 60^\circ$ or upon sensor communication timeout.

2. Mechanical Architecture & Hardware Specifications

2.1 Mechanical Chassis & Physical Parameters

The robot employs a compact, rigid two-deck steel chassis designed to mount the heavy lithium-ion battery pack on the lower deck and the microcontroller, IMU, and motor driver on the upper deck. Two DC gear motors are mounted coaxially on opposite sides of the lower deck.

Mechanical Parameter

Measured / Design Value

Chassis Material

Steel (2-deck configuration)

Overall Dimensions ($H \times W \times L$)

$155 \times 95 \times 150\text{ mm}$

Total Robot Mass

$0.670\text{ kg}$

Wheel Diameter ($2r_w$)

$65\text{ mm}$ (Mass: $34\text{ g}$ per wheel)

Height of Centre of Mass ($l$)

$27.23\text{ mm}$ above wheel axle

Body Moment of Inertia ($I$)

$0.00260\text{ kg}\cdot\text{m}^2$ $\left(I \approx \frac{1}{12}m(h^2 + d^2)\right)$

Gravitational Torque Constant ($\tau_g/\theta$)

$1.0200\text{ N}\cdot\text{m/rad}$

<img width="893" height="757" alt="Screenshot 2026-09-23 223242" src="https://github.com/user-attachments/assets/c293fba6-5d65-4131-a2c5-73e27cde062e" />
<img width="1172" height="840" alt="Screenshot 2026-10-29 095633" src="https://github.com/user-attachments/assets/c5fc6e75-962e-434f-8294-2706c99234e8" />
<img width="590" height="760" alt="Screenshot 2026-10-29 093522" src="https://github.com/user-attachments/assets/658c7244-3d4a-4efd-8516-cf41992a5d4d" />


2.2 Electrical Architecture & Pin Mapping

Because the ESP8266 NodeMCU operates on $3.3\text{ V}$ logic and lacks dedicated hardware PWM channels, PWM is generated in software via analogWrite(). The L298N ENA and ENB jumpers are removed to allow independent speed control of the left and right wheels. All grounds (NodeMCU, MPU6050, L298N, and battery pack) share a common ground ($0\text{ V}$).

Peripheral Module

Module Pin

NodeMCU Pin (GPIO)

Functional Description

MPU6050 (IMU)

VCC

3V3

$3.3\text{ V}$ regulated logic supply

MPU6050 (IMU)

GND

GND

Common ground reference

MPU6050 (IMU)

SDA

D2 (GPIO4)

$\text{I}^2\text{C}$ serial data line

MPU6050 (IMU)

SCL

D1 (GPIO5)

$\text{I}^2\text{C}$ serial clock line

L298N Driver

ENA

D5 (GPIO14)

PWM speed control — Channel A

L298N Driver

ENB

D6 (GPIO12)

PWM speed control — Channel B

L298N Driver

IN1–IN4

Digital GPIOs*

Direction control (avoid boot pins D3/D4 if possible)

Right Motor

OUT1, OUT2

—

Switched battery voltage (pulsed DC)

Left Motor

OUT3, OUT4

—

Switched battery voltage (pulsed DC)

Power Supply: Three $3.7\text{ V}$, $2200\text{ mAh}$ Li-ion cells power the L298N motor supply terminal. The ESP8266 NodeMCU is powered via USB ($5\text{ V}$ regulated internally to $3.3\text{ V}$).

<img width="1600" height="975" alt="image" src="https://github.com/user-attachments/assets/02335b48-f7fd-46ce-a7f3-512ec3ef842a" />

Note: Confirm exact IN1–IN4 pin definitions in the final .ino sketch, ensuring boot-configuration pins (GPIO0/D3, GPIO2/D4) are not pulled to invalid states during reset.

3. Mathematical Modelling & System Dynamics

3.1 Physical Model & Assumptions

The robot is modelled as a rigid inverted pendulum (body mass $m$, length to centre of mass $l$, inertia $I$) mounted on a wheeled cart (mass $M$, viscous friction coefficient $b$). Key assumptions include:

Pure rolling without slipping in a single vertical plane (pitch $\theta$ and horizontal displacement $x$).

Small-angle operation around the upright equilibrium ($\theta = 0$), allowing $\sin\theta \approx \theta$, $\cos\theta \approx 1$, and $\dot{\theta}^2 \approx 0$.

Motor electrical inductance, gearbox backlash, and dead-zone nonlinearities are neglected in the first-order linear plant model.

<img width="1600" height="844" alt="image" src="https://github.com/user-attachments/assets/8b8c1933-1372-4fe6-9c13-98fe99240cfa" />
<img width="1225" height="762" alt="image" src="https://github.com/user-attachments/assets/05b4dafb-77da-49de-9465-f5dabfe5d971" />

3.2 Nonlinear & Linearised Equations of Motion

Applying Newtonian mechanics to the cart horizontal force balance and the pendulum rotational moment balance about the axle yields the coupled nonlinear equations:

$$(M + m)\ddot{x} + b\dot{x} + ml\ddot{\theta}\cos\theta - ml\dot{\theta}^2\sin\theta = F$$

$$(I + ml^2)\ddot{\theta} + mgl\sin\theta = -ml\ddot{x}\cos\theta$$

Linearising around the upright unstable equilibrium ($\theta = 0$):

$$(M + m)\ddot{x} + b\dot{x} + ml\ddot{\theta} = F$$

$$(I + ml^2)\ddot{\theta} - mgl\theta = -ml\ddot{x}$$

3.3 Transfer Function Derivation

Defining $A = M + m$ and $B = I + ml^2$, taking the Laplace transform with zero initial conditions, and eliminating $X(s)$ yields the open-loop transfer function from horizontal ground force $F(s)$ (N) to pitch angle $\Theta(s)$ (rad):

$$\frac{\Theta(s)}{F(s)} = \frac{-mls^2}{(As^2 + bs)(Bs^2 - mgl) - m^2l^2s^4}$$

Substituting the calculated inertial parameters from the prototype report:

$$\frac{\Theta(s)}{F(s)} = \frac{-0.10385\,s^2}{(1.435\,s^2 + bs)(0.01870\,s^2 - 1.0197) - 0.010785\,s^4}$$

3.4 Motor & Actuator Dynamics

The DC gear motors (TT Yellow BO Motor, $1:48$ gear ratio, $K_t \approx 0.011\text{ N}\cdot\text{m/A}$, stall current $800\text{–}1000\text{ mA}$) link the average applied voltage $V_{\text{avg}} \approx D \cdot V_{\text{supply}} - V_{\text{drop}}$ (where $V_{\text{drop}} \approx 2\text{ V}$ across the L298N) to ground force:

$$V_a = L_a \frac{di}{dt} + R_a i + K_e \omega, \qquad \tau_m = K_t i, \qquad F_w = \frac{G \eta \tau_m}{r_w}$$

4. Sensor Calibration & Signal Conditioning

The MPU6050 combines a 3-axis MEMS accelerometer and a 3-axis MEMS gyroscope with 16-bit ADC resolution. Using Jeff Rowberg’s I2Cdev and MPU6050_6Axis_MotionApps20 libraries, the on-chip Digital Motion Processor (DMP) computes orientation quaternions and extracts yaw, pitch, and roll via dmpGetYawPitchRoll(). Only the pitch angle ($\theta$) is used for balancing, as yaw drifts without a magnetometer.

4.1 Unit Conversion & Start-Up Calibration

Radian-to-Degree Conversion: Raw DMP pitch readings are output in radians (e.g., an initial stationary reading of $1.270\text{ rad}$ corresponds to $72.77^\circ$). All angles are converted using $\theta_{\deg} = \theta_{\text{rad}} \times \frac{180}{\pi}$.

Offset Removal: Generic library offsets (Xg: 220, Yg: 76, Zg: -85, Za: 1788) were replaced by an automated start-up calibration routine that averages 500 stationary readings at boot and subtracts the mean offset (removing a constant bias of approximately $0.9^\circ$).

4.2 Low-Pass Filtering

Stationary sensor fluctuations were measured at approximately $0.010\text{ rad}$ ($0.573^\circ$). To attenuate high-frequency noise without introducing excessive phase lag into the balancing loop, a discrete first-order low-pass filter is applied:

$$\theta_f(k) = (1 - \alpha)\theta_f(k - 1) + \alpha\theta(k)$$

$\alpha = 0.10$ (Initial setting): Reduces minor fluctuations with minimal phase delay.

$\alpha = 0.05$ (Stronger filter): Produces a smoother trace but increases lag, which reduces phase margin.

5. PID Controller Design, Tuning & Stability Analysis

5.1 Control Law & Discrete Implementation

The feedback error is defined as $e(t) = \theta_{\text{ref}} - \theta(t)$, where $\theta_{\text{ref}}$ is the calibrated upright angle. The continuous-time PID control law is:

$$u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}$$

Executed deterministically every $\Delta t = 0.01\text{ s}$ ($100\text{ Hz}$) via micros() timing, the discrete algorithm is:

$$u(k) = K_p e(k) + K_i \sum_{j=0}^{k} e(j)\Delta t + K_d \frac{e(k) - e(k-1)}{\Delta t}$$

To prevent integral windup and actuator overflow, the output $u(k)$ is saturated to $[-255, +255]$ PWM counts, and the derivative term is computed from the filtered angle to avoid amplifying sensor noise.

<img width="1600" height="877" alt="image" src="https://github.com/user-attachments/assets/b840f98f-e883-4c86-8563-1930e7445f0c" />
<img width="1600" height="865" alt="image" src="https://github.com/user-attachments/assets/1ff67186-ed00-4a2c-b214-14f52576d620" />
<img width="1600" height="873" alt="image" src="https://github.com/user-attachments/assets/9a94cf21-d126-4cf0-a631-e726dc7e594a" />


5.2 Experimentally Tuned PID Gains

The controller gains were tuned directly on the physical prototype using a sequential method: (1) set $K_i = K_d = 0$ and increase $K_p$ until the wheels resist falling; (2) increase $K_d$ to damp overshoot and oscillation; (3) keep $K_i = 0$ since no persistent steady-state lean required integral correction.

Tuning Stage

$K_p$

$K_i$

$K_d$

Observed Prototype Behaviour

Initial Test Code

18

0

0.8

Baseline starting values; weaker restoring response.

Latest Final Code

25

0

1

Stable, responsive self-balancing achieved.

<img width="1600" height="885" alt="image" src="https://github.com/user-attachments/assets/cd249f72-48fb-4763-b52b-b6a315415a45" />


Engineering Note: The reported gains ($K_p = 25, K_i = 0, K_d = 1$) are expressed in PWM counts per degree (experimentally tuned) rather than physical acceleration units ($\text{m/s}^2\text{/rad}$).

5.3 Simplified Stability Analysis (Routh–Hurwitz Criterion)

Neglecting friction and treating wheel acceleration $u = \ddot{x}$ as the control input, the linearised pitch equation simplifies to:

$$\ddot{\theta} = \frac{g}{l_{\text{eff}}}\theta - \frac{1}{l_{\text{eff}}}u, \qquad l_{\text{eff}} = \frac{I + ml^2}{ml}$$

Without control ($u = 0$), the characteristic equation gives poles at $s = \pm\sqrt{g / l_{\text{eff}}}$. The positive real pole confirms open-loop instability. Applying PD feedback $u = K_p'\theta + K_d'\dot{\theta}$ produces the closed-loop characteristic equation:

$$s^2 + \underbrace{\left(\frac{K_d'}{l_{\text{eff}}}\right)}_{a_1}s + \underbrace{\left(\frac{K_p' - g}{l_{\text{eff}}}\right)}_{a_0} = 0$$

Constructing the Routh array:

Row

Column 1

Column 2

$s^2$

$1$

$a_0$

$s^1$

$a_1$

$0$

$s^0$

$a_0$

—

For no sign changes in the first column (all poles strictly in the left half-plane), the system requires $a_1 > 0$ and $a_0 > 0$, yielding the fundamental stability conditions:

$$K_p' > g \quad (9.81\text{ m/s}^2) \qquad \text{and} \qquad K_d' > 0$$

6. Actuation, PWM Control & Motor Drive

It is critical to distinguish between three independent timing rates in the system:

PWM Switching Frequency ($f_{\text{PWM}}$): $1\text{ kHz}$ ($T_{\text{PWM}} = 1\text{ ms}$) in the latest code (reduced from $10\text{ kHz}$ to conserve ESP8266 software-PWM CPU overhead).

Control-Loop Frequency ($f_c$): $100\text{ Hz}$ ($\Delta t = 10\text{ ms}$). Exactly 10 PWM cycles occur within each PID control interval.

Sensor Sampling Rate: Governed internally by the MPU6050 DMP FIFO update rate.

<img width="1600" height="899" alt="image" src="https://github.com/user-attachments/assets/775cd96a-bd2c-4ded-bb07-c084c0eae239" />
<img width="1600" height="863" alt="image" src="https://github.com/user-attachments/assets/47ba0ea1-90b1-418b-ae1f-73607cc61f71" />


6.1 Duty Cycle & Dead-Zone Compensation

The 8-bit PWM command maps to duty cycle $D = \frac{\text{PWM}}{255} \times 100\%$. Because DC gear motors exhibit static friction (dead zone), small commands are raised to a minimum active drive threshold of $\text{PWM}_{\min} = 55$ ($21.6\%$ duty cycle).

With $K_p = 25$ (neglecting derivative action for illustration):

Minimum PWM threshold ($55$) is reached at an error of $55 / 25 = \mathbf{2.2^\circ}$.

Full saturation ($255$) is reached at an error of $255 / 25 = \mathbf{10.2^\circ}$.

Tilt Error ($^\circ$)

$25 \times \text{Error}$

Output PWM (after limits)

Duty Cycle ($D$)

High Time @ $1\text{ kHz}$

$1.0^\circ$

$25$

$55$ (min clamp)

$21.6\%$

$216\ \mu\text{s}$

$2.0^\circ$

$50$

$55$ (min clamp)

$21.6\%$

$216\ \mu\text{s}$

$3.0^\circ$

$75$

$75$

$29.4\%$

$294\ \mu\text{s}$

$5.0^\circ$

$125$

$125$

$49.0\%$

$490\ \mu\text{s}$

$8.0^\circ$

$200$

$200$

$78.4\%$

$784\ \mu\text{s}$

$10.0^\circ$

$250$

$250$

$98.0\%$

$980\ \mu\text{s}$

$\ge 11.0^\circ$

$\ge 275$

$255$ (max clamp)

$100.0\%$

$1000\ \mu\text{s}$

7. Embedded Firmware Architecture & Safety Cut-Off

Earlier iterations used PID_v1.h and LMotorController.h; the final firmware replaces the motor library with direct PWM and direction control for deterministic timing and per-motor direction multipliers.

setup():
  Init I2C (SDA=D2, SCL=D1), MPU6050 & DMP
  Set analogWriteFreq(1000 Hz) and 8-bit PWM range (0–255)
  calibrate(): Average 500 stationary readings -> store upright offset

loop() [every 10,000 us / 100 Hz]:
  Read DMP FIFO packet -> compute pitch (rad -> deg)
  Subtract offset & apply low-pass filter
  IF |pitch| > 60° OR sensor_timeout:
      Stop both motors & LATCH safety fault (requires reset)
  ELSE:
      e = setpoint - pitch
      u = Kp*e + Ki*sum(e)*dt - Kd*rate
      u = clamp(u, -255, +255)
      Set IN1–IN4 direction from sign(u) * motor_multiplier
      pwm = max(|u|, MIN_PWM=55) [with optional ramp limiting]
      analogWrite(ENA, pwm); analogWrite(ENB, pwm)

<img width="1600" height="874" alt="image" src="https://github.com/user-attachments/assets/6b687346-8d8a-4359-9d6f-b169699d4acc" />


Data logging and real-time pitch inspection are performed over Serial at $115200\text{ bps}$ using the Arduino Serial Plotter.

8. Bill of Materials & Cost Analysis

Component

Model / Specification

Qty

Cost (INR)

Microcontroller

ESP8266 NodeMCU ($3.3\text{ V}$ logic, Wi-Fi)

1

Rs. 489

Inertial Sensor

MPU6050 (3-axis Accel + Gyro, $\text{I}^2\text{C}$, DMP)

1

Rs. 199

Motor Driver

L298N Dual H-Bridge Module

1

Rs. 198

DC Gear Motors

BO Motor ($3\text{–}12\text{ V}$, $1:48$ gear ratio, $60\text{–}500\text{ RPM}$)

2

Rs. 88

Battery Pack

Li-ion Cells ($3.7\text{ V}$, $2200\text{ mAh}$)

3

Rs. 507

Mechanical & Wiring

2-deck steel chassis, $65\text{ mm}$ BO-65Y wheels, jumpers

—

Rs. 650

Total Project Cost





Rs. 2,131

9. Experimental Validation, Challenges & Future Scope

9.1 Key Engineering Challenges Resolved

Missing Library Dependencies: Replaced LMotorController and PID_v1 with lightweight direct PWM/direction control routines to reduce overhead and improve ESP8266 compatibility.

Unit Mismatch & Bias Drift: Identified that raw DMP output was in radians (causing $72.8^\circ$ misreads), converted to degrees, and eliminated the $0.9^\circ$ static offset via 500-sample start-up averaging.

Software PWM CPU Load: Lowered PWM frequency from $10\text{ kHz}$ to $1\text{ kHz}$ to prevent ESP8266 watchdog resets and preserve deterministic $100\text{ Hz}$ PID loop execution.

Unexpected Motor Cut-Offs: Resolved by checking safety-latch triggers, correcting motor polarity multipliers, and accounting for NodeMCU boot-pin conflicts on D3/D4.

9.2 Current Limitations & Future Work

Control Architecture: Upgrade from PID (which balances in place without position hold) to Linear Quadratic Regulator (LQR) or full state-feedback control using wheel encoders for velocity and displacement feedback.

Hardware Efficiency: Replace the bipolar L298N driver ($\approx 2\text{ V}$ drop) with a MOSFET-based driver such as the TB6612FNG to improve efficiency and reduce battery sag sensitivity.

Wireless Telemetry: Leverage the ESP8266's onboard Wi-Fi for real-time PID gain tuning and remote steering.

State Estimation: Compare DMP output against a custom discrete Kalman filter implementation.

10. References

J. Rowberg, i2cdevlib: I2Cdev and MPU6050 libraries, GitHub Repository.

B. Beauregard, Arduino PID Library, GitHub Repository.

Arduino ESP8266 Core Documentation: analogWrite() and analogWriteFreq().

InvenSense, MPU-6000 and MPU-6050 Product Specification.

STMicroelectronics, L298 Dual Full-Bridge Driver Datasheet.

K. Ogata, Modern Control Engineering, Pearson.

N. S. Nise, Control Systems Engineering, Wiley.

R. C. Dorf and R. H. Bishop, Modern Control Systems, Pearson.

MathWorks, MATLAB, Control System Toolbox and Simulink Documentation.
