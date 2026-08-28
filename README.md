Đúng rồi. Với code bạn đưa, mình có thể làm README **đúng theo project thực tế hơn**, thay vì README chung chung. Code này thực chất dùng **ESP32/Arduino-style controller + MPU6050 DMP + PID_v1 + L298N**, với 2 motor và có thêm PID xoay `rot`.

Có một điểm cần lưu ý: code hiện tại dùng các chân `11, 10, 9, 3, 5, 6` và `attachInterrupt(0,...)`, đây là kiểu chân của **Arduino Uno/Nano**, **không phải pin mapping thông thường của ESP32**. Nếu bạn thực sự chạy code này trên ESP32 thì cần sửa phần GPIO và interrupt.

Dưới đây là README bám sát code bạn gửi:

# Self-Balancing Robot — MPU6050 + PID

A two-wheel self-balancing robot based on an **MPU6050 IMU**, **PID control**, and two DC geared motors.

The controller continuously reads the robot's orientation from the MPU6050 DMP, calculates the pitch angle, and uses a PID controller to drive the two motors in order to keep the robot upright.

## Project Overview

The robot consists of:

* MPU6050 IMU
* Microcontroller
* L298N motor driver
* Two DC geared motors
* Two wheels
* Battery
* PID controller

The main objective of this project is **stable two-wheel self-balancing**.

```text
                  MPU6050
                     │
                     │ I2C
                     ▼
              ┌──────────────┐
              │ Microcontroller│
              │              │
              │ MPU6050 DMP  │
              │      ↓       │
              │ Angle        │
              │ Estimation   │
              │      ↓       │
              │ PID Control  │
              └──────┬───────┘
                     │
                PWM + Direction
                     │
                     ▼
               ┌───────────┐
               │   L298N   │
               └─────┬─────┘
                     │
              ┌──────┴──────┐
              ▼             ▼
          Left Motor    Right Motor
              │             │
              └──────┬──────┘
                     ▼
                  Wheels
```

# Hardware

| Component       | Quantity |
| --------------- | -------: |
| MPU6050         |        1 |
| Microcontroller |        1 |
| L298N           |        1 |
| DC geared motor |        2 |
| Wheels          |        2 |
| Battery         |        1 |
| Robot chassis   |        1 |

## Sensor

The MPU6050 provides:

* 3-axis accelerometer
* 3-axis gyroscope
* DMP (Digital Motion Processor)

The project uses the MPU6050 DMP to obtain orientation data.

## Motor Driver

The example code uses an **L298N** motor driver.

The driver controls:

* Left motor direction
* Right motor direction
* Left motor PWM
* Right motor PWM

# Libraries

The project uses the following libraries:

```cpp
#include "I2Cdev.h"
#include <Wire.h>
#include <PID_v1.h>
#include "MPU6050_6Axis_MotionApps20.h"
```

The main libraries are:

* `I2Cdev`
* `Wire`
* `PID_v1`
* `MPU6050_6Axis_MotionApps20`

# MPU6050

The MPU6050 communicates with the microcontroller using I2C.

Example I2C connection:

| MPU6050 | Controller |
| ------- | ---------- |
| VCC     | 3.3V       |
| GND     | GND        |
| SDA     | I2C SDA    |
| SCL     | I2C SCL    |

The code configures I2C at:

```cpp
Wire.setClock(400000);
```

which corresponds to **400 kHz I2C**.

# Motor Connections

The example code defines:

```cpp
#define IN1 11
#define IN2 10
#define IN3 9
#define IN4 3

#define ENA 5
#define ENB 6
```

The pins are used as follows:

```text
IN1 / IN2 → Motor 1 direction
ENA       → Motor 1 PWM

IN3 / IN4 → Motor 2 direction
ENB       → Motor 2 PWM
```

The exact GPIO numbers should be changed according to the microcontroller being used.

> **Important:** The pin numbers in this example follow an Arduino-style pin layout. If using an ESP32, use ESP32-compatible GPIOs and configure the PWM using the ESP32 PWM/LEDC system.

# MPU6050 DMP

The MPU6050 DMP is initialized during startup:

```cpp
mpu.initialize();
mpu.dmpInitialize();
mpu.setDMPEnabled(true);
```

The DMP interrupt is used to notify the controller when new orientation data is available.

```cpp
attachInterrupt(0, dmpDataReady, RISING);
```

The DMP packet is then read from the FIFO buffer.

```cpp
mpu.getFIFOBytes(fifoBuffer, packetSize);
```

The quaternion and gravity vector are calculated:

```cpp
mpu.dmpGetQuaternion(&q, fifoBuffer);
mpu.dmpGetGravity(&gravity, &q);
mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
```

# Angle Calculation

The pitch angle is extracted from the DMP output:

```cpp
input = ypr[1] * 180 / M_PI + 180;
```

Therefore, the PID input represents the robot's pitch angle in degrees with an offset of approximately 180°.

The balance setpoint is:

```cpp
originalSetpoint = 176;
setpoint = originalSetpoint;
```

The actual upright angle depends on:

* MPU6050 mounting position
* Robot chassis
* Center of gravity
* Motor and wheel position
* Sensor calibration

Therefore, the value `176` should be calibrated for each robot.

# PID Balance Controller

The main balancing PID is:

```cpp
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);
```

The current tuning values in the example are:

```cpp
#define Kp  10
#define Kd  0.6
#define Ki  160
```

The PID output is limited to:

```cpp
pid.SetOutputLimits(-255, 255);
```

This matches the typical 8-bit PWM range.

The PID sample time is:

```cpp
pid.SetSampleTime(10);
```

Therefore, the balance PID is configured for a **10 ms sample interval**.

# Rotation PID

The code also contains a second PID controller:

```cpp
PID rot(&yinput, &youtput, &ysetpoint, RKp, RKi, RKd, DIRECT);
```

Its parameters are:

```cpp
#define RKp 50
#define RKd 4
#define RKi 300
```

The rotation PID output is limited to:

```cpp
rot.SetOutputLimits(-20, 20);
```

The yaw input is calculated from:

```cpp
yinput = ypr[0] * 180 / M_PI;
```

However, in the current code the rotation PID output is not actually added to the left/right motor commands because the motor function is called as:

```cpp
motor(output, output);
```

Therefore, the current implementation primarily performs **straight self-balancing** rather than active turning control.

# Motor Control

The motor control function receives two values:

```cpp
motor(left, right);
```

Before controlling the motors, a minimum motor compensation is applied.

For positive commands:

```cpp
left = left + 40;
right = right + 40;
```

For negative commands:

```cpp
left = left - 40;
right = right - 40;
```

This compensates for the fact that DC motors may not start moving at very low PWM values.

The final values are constrained:

```cpp
left = constrain(left, -255, 255);
right = constrain(right, -255, 255);
```

## Forward Motor Direction

```cpp
if (left >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, left);
}
```

## Reverse Motor Direction

```cpp
else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -left);
}
```

The same principle is used for the right motor.

# Balance Control Loop

The main control sequence is:

```text
MPU6050
   ↓
DMP
   ↓
Quaternion
   ↓
Yaw / Pitch / Roll
   ↓
Pitch angle
   ↓
PID
   ↓
PWM
   ↓
L298N
   ↓
Two DC motors
   ↓
Robot movement
   ↓
New MPU6050 measurement
   ↓
Repeat
```

The balancing PID is continuously calculated:

```cpp
pid.Compute();
```

and the resulting motor command is sent to both motors:

```cpp
motor(output, output);
```

This causes both wheels to move together to correct the robot's forward/backward tilt.

# MPU6050 Calibration

The code contains these calibration values:

```cpp
mpu.setXGyroOffset(220);
mpu.setYGyroOffset(76);
mpu.setZGyroOffset(-85);
mpu.setZAccelOffset(1688);
```

These values are specific to the sensor used during calibration.

They should **not automatically be copied to another MPU6050**.

For best results, calibrate the MPU6050 while it is:

* Completely stationary
* Mounted firmly
* Not being touched
* On the actual robot

# PID Tuning

The current values are:

```text
Kp = 10
Ki = 160
Kd = 0.6
```

These values are only a starting point.

PID tuning depends on the mechanical characteristics of the robot.

Important factors include:

* Robot weight
* Motor torque
* Wheel diameter
* Gear ratio
* Battery voltage
* Center of gravity
* MPU6050 position
* Motor driver
* Mechanical friction

## Recommended Tuning Order

Tune the controller in this order:

```text
1. Set Ki = 0
2. Adjust Kp
3. Adjust Kd
4. Add Ki gradually
```

### Kp

Increasing Kp generally makes the robot react more strongly to tilt.

Too low:

```text
Robot reacts slowly
Robot falls easily
```

Too high:

```text
Robot oscillates strongly
```

### Kd

Kd helps reduce oscillation.

Too low:

```text
Robot shakes / oscillates
```

Too high:

```text
Robot becomes slow or noisy
```

### Ki

Ki helps compensate for persistent error.

Too much Ki can cause:

```text
Overshoot
Slow oscillation
Integral windup
Unstable behavior
```

# Testing Procedure

Before placing the robot on the floor:

### Step 1 — Test MPU6050

Verify that the sensor provides stable pitch values.

### Step 2 — Test Motor Direction

Lift the robot so that the wheels are off the ground.

Verify both motors rotate correctly.

### Step 3 — Test Balance Response

Tilt the robot slightly forward.

The wheels should move forward to correct the tilt.

Tilt the robot backward.

The wheels should move backward.

If the correction direction is reversed, change the motor direction logic.

### Step 4 — Start PID Tuning

Start with low gains and gradually increase them.

### Step 5 — Floor Test

Place the robot on a flat surface and test the balance controller.

Keep the robot close to your hand during initial testing.

# Power Supply

A suitable battery is required because the motors can draw considerably more current than the microcontroller.

Recommended power structure:

```text
              Battery
                 │
          ┌──────┴──────┐
          │             │
          ▼             ▼
     Motor Driver    Regulator
          │             │
          ▼             ▼
       Motors       Controller
```

The motor supply should not be taken directly from the microcontroller.

The controller and motor driver should share a common ground:

```text
Controller GND
      │
      ├──────── Motor Driver GND
      │
      └──────── MPU6050 GND
```

# Troubleshooting

## Robot Falls Immediately

Check:

* MPU6050 orientation
* PID direction
* Setpoint
* Motor direction
* Sensor calibration
* PID gains

## Robot Oscillates

Try:

* Reducing Kp
* Increasing Kd
* Checking MPU6050 mounting
* Checking mechanical vibration

## Motors Do Not Start

Check:

* Battery voltage
* Motor-driver supply
* ENA / ENB
* Motor connections
* Minimum PWM compensation
* Common GND

## Robot Balances but Slowly Drifts

Possible causes:

* Incorrect setpoint
* Motor mismatch
* Unequal wheel friction
* MPU6050 offset
* Mechanical imbalance

Adjust the setpoint and PID parameters carefully.

# Project Scope

This project focuses on **self-balancing only**.

It does not require:

* Line following
* Ultrasonic obstacle detection
* Bluetooth control
* Wi-Fi control
* Remote control
* Autonomous navigation

The primary control objective is:

```text
        Maintain
           ↓
      Upright Angle
           ↓
       PID Control
           ↓
      Two DC Motors
```

# Current Control Configuration

Based on the current source code:

```text
Sensor:
MPU6050 + DMP

Controller:
PID_v1

Balance PID:
Kp = 10
Ki = 160
Kd = 0.6

Rotation PID:
Kp = 50
Ki = 300
Kd = 4

Balance output:
-255 ... +255

Rotation output:
-20 ... +20

PID sample time:
10 ms

Motor driver:
L298N

Motor count:
2

Control mode:
Two-wheel self-balancing
```

# Future Improvements

Possible improvements include:

* Replace L298N with a more efficient MOSFET motor driver
* Add wheel encoders
* Add motor-speed feedback
* Improve angle filtering
* Implement anti-windup for the integral term
* Automatically calibrate MPU6050
* Add left/right motor compensation
* Implement active yaw/turn control
* Move the project completely to ESP32-compatible GPIO/PWM code
* Improve battery and power management

# Author

Two-wheel self-balancing robot project using:

**MPU6050 + PID + 2 DC Motors**

The project is designed as a practical robotics/control-system project for learning:

* Embedded systems
* IMU sensors
* PID control
* DC motor control
* Robotics
* Real-time feedback systems
