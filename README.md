# Maze Runner

Autonomous maze-solving robot built on an STM32F401CEU6 (Blackpill). The robot
navigates an unknown, simply connected maze from an arbitrary starting pose using
only onboard sensing — no map, no remote control.

Project report and presentation for M.Eng. Mechatronics, Hochschule
Ravensburg-Weingarten. Supervisor: Prof. Dr.-Ing. Raphael Ruf.

## Hardware

| Part | Purpose |
|---|---|
| STM32F401CEU6 (Blackpill) | Controller, 16 MHz HSI, Cortex-M4F |
| TB6612FNG | Dual H-bridge motor driver |
| 2 × DC gear motor + 20-slot encoder | Differential drive, 1.021 cm/pulse |
| 3 × HC-SR04 | Ultrasonic ranging — front, left, right |
| 3 × IR proximity | Near-wall detection inside the ultrasonic blind zone |
| MPU-6050 | Z-axis gyroscope for closed-loop turning |

Circular acrylic deck, 16 cm diameter, 12.5 cm track width.

## How it works

**Navigation** — right-hand rule. The robot always takes the rightmost available
branch, which is guaranteed to reach the exit of any maze whose walls form a single
connected boundary. No map is built; nothing is remembered between steps.

**Driving straight** — two nested control loops. An inner PI loop equalises the
wheel pulse counts every 1 ms to cancel motor asymmetry. An outer loop compares the
left and right ultrasonic readings every 10 ms to hold the robot on the corridor
centreline, with a 2 cm deadband so sensor jitter is not amplified into steering.

**Turning** — closed on the gyroscope rather than on wheel odometry, because the
wheels slip during a pivot. Commanded speed falls in proportion to the angle
remaining, drive is cut 17° early to allow for rotational inertia, and the motor
terminals are then shorted to brake.

**Close-range sensing** — an ultrasonic timeout is ambiguous: it means either
"nothing in range" or "a wall inside the blind zone". The IR detector on the same
axis resolves it. Without this the robot reads a near wall as an opening and turns
into it.

**Safety** — a watchdog compares commanded duty against encoder activity and cuts
the motors if no pulses arrive within 500 ms. A front-range threshold forces braking
independently of the navigation state.

## Layout

```
Core/Inc, Core/Src   application sources (main.c, mpu6050.c)
Core/Startup         startup assembly
Drivers/             STM32 HAL and CMSIS
maze_runner.ioc      STM32CubeMX configuration
```

`Debug/` and `Release/` are build output and are not tracked.

## Building

Open the folder as a project in STM32CubeIDE (File → Open Projects from File
System), then Project → Build. Flash with an ST-Link.

## Pin assignment

| Pin | Function |
|---|---|
| PA0 / PA1 / PA2 | IR detectors — right / centre / left |
| PA4 / PA5 | Encoders — left / right (EXTI, rising edge) |
| PA6 / PA7 | TIM3 CH1 / CH2 — motor PWM, 1 kHz |
| PA9 / PA10 | USART1 TX / RX, 115200 baud |
| PB0, PB1 | Right motor direction (AIN2, AIN1) |
| PB2, PB10 | Left motor direction (BIN1, BIN2) |
| PB12 | TB6612FNG standby |
| PB3 / PB4 | Ultrasonic right — trigger / echo |
| PB5 / PB6 | Ultrasonic left — trigger / echo |
| PB7 / PB8 | Ultrasonic front — trigger / echo |
| PC13 | Status LED |
| PC14 / PC15 | Bit-banged I²C to MPU-6050 (SDA / SCL, open-drain) |
