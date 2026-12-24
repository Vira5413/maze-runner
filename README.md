<h1 align="center">Maze Runner</h1>

<p align="center">
  <b>A robot that finds its own way out of a maze.</b><br>
  No map. No remote. No RTOS. One STM32 and six sensors.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/MCU-STM32F401CEU6-03234B?style=flat-square" alt="STM32F401CEU6">
  <img src="https://img.shields.io/badge/core-Cortex--M4F%20%40%2016%20MHz-555?style=flat-square" alt="Cortex-M4F at 16 MHz">
  <img src="https://img.shields.io/badge/firmware-bare--metal%20C-00599C?style=flat-square" alt="bare-metal C">
  <img src="https://img.shields.io/badge/RTOS-none-6e6e6e?style=flat-square" alt="no RTOS">
</p>

<p align="center">
  <img src="assets/maze-run.gif" width="430" alt="The robot driving itself through a cardboard maze">
</p>

<p align="center"><i>Switch on, put it down anywhere in the maze, walk away.</i></p>

---

## What it does

Flip the single power switch and the robot starts. It has no idea what the maze
looks like and never builds a map — it works entirely from what its sensors can
see right now, one corridor at a time, until every direction opens up and it
knows it is out.

Getting that to work reliably on cheap hardware turned out to be the whole
project. Three problems in particular were worth the trouble, and they are
written up [further down](#three-problems-worth-the-trouble).

<p align="center">
  <img src="assets/maze-turn.gif" width="380" alt="The robot taking a corner">
  &nbsp;&nbsp;
  <img src="assets/robot-in-maze.jpg" width="380" alt="The robot between two maze walls">
</p>

---

## How it finds the way

The strategy is the **right-hand rule**: always take the rightmost branch
available. Imagine walking through a maze with your right hand on the wall and
never lifting it — you will reach the exit of any maze whose walls form one
connected boundary. No memory required, which is exactly why it suits a robot
with 96 KB of RAM and nothing to lose.

```mermaid
flowchart TD
    A(["Start of a corridor"]) --> B["Read front / left / right<br/>ultrasonic distances"]
    B --> C{"All three<br/>over 25 cm?"}
    C -->|yes| D(["MAZE SOLVED"])
    C -->|no| E["Drive forward,<br/>holding the corridor centre"]
    E --> F{"Right side<br/>opened up?"}
    F -->|yes| G["Turn right 90°"]
    F -->|"no, wall ahead"| H{"Left side<br/>open?"}
    H -->|yes| I["Turn left 90°"]
    H -->|no| J["Dead end:<br/>turn 180°"]
    G --> K["Nudge forward<br/>to clear the corner"]
    I --> K
    J --> K
    K --> B
```

The forward sensor is mounted ahead of the wheel axis, so it sees an opening
before the robot's pivot point reaches it. Turning immediately would clip the
corner, so every turn is preceded by a short fixed nudge that walks the pivot
into the junction.

---

## How it drives straight

Equal PWM does not give equal speed — the gearboxes differ in friction, and
left alone the robot curves into a wall within a metre. Two feedback loops run
at different rates to deal with it.

```mermaid
flowchart LR
    subgraph outer["OUTER LOOP — every 10 ms"]
        direction LR
        O1["left minus right<br/>ultrasonic distance"] --> O2["P + D controller<br/>Kp 11, Kd 2"] --> O3["duty bias"]
    end
    subgraph inner["INNER LOOP — every 1 ms"]
        direction LR
        I1["left minus right<br/>encoder pulses"] --> I2["PI controller<br/>Kp 30, Ki 30"] --> I3["anti-windup<br/>limit 300"] --> I4["PWM 1 kHz<br/>0 to 999"]
    end
    O3 --> I1
    I4 --> M["TB6612FNG<br/>and motors"]
    M --> E["encoders"]
    E -. feedback .-> I1
    M --> U["ultrasonics"]
    U -. feedback .-> O1
```

The inner loop cancels motor asymmetry. The outer loop keeps the robot on the
corridor centreline. Separating them by an order of magnitude in rate means
each can be tuned without disturbing the other.

Turning is a different problem again. Wheel odometry is useless during a pivot
because the wheels slip, so rotation is closed on the **gyroscope** instead:
the MPU-6050's Z-axis rate is integrated every 2 ms against the measured
elapsed time, not an assumed interval. Commanded speed falls in proportion to
the angle remaining, with a floor at the gearbox stall torque.

---

## Three problems worth the trouble

### The gyroscope was lying during fast turns

Turn accuracy depended on how fast the robot turned — slow turns landed near
the target, fast ones overshot badly. The cause was range saturation: at the
MPU-6050's default ±250 °/s the peak rate during a pivot exceeds full scale,
the sensor clips, and the integral of a clipped signal *under-reports* the
rotation. Under-reporting means the loop keeps going, so the robot turns
further. Widening to ±500 °/s removed the rate dependence entirely.

### An ultrasonic timeout means two opposite things

Below about 3 cm the echo returns while the transducer is still ringing, so the
module reports exactly what it reports when nothing is in range at all. The
firmware was reading that as *"the wall ended, turn right"* — while pressed
against the very wall it was following.

The fix is a second sensing mode. Each ultrasonic has an infrared detector on
the same axis, with its threshold set to fire at a range that overlaps the
ultrasonic's valid window. On a timeout the firmware asks the IR which case it
is:

```c
/* on either timeout path */
return IRSaysClose(trigPin) ? US_TOO_CLOSE_CM : US_FAR_CM;
```

This was the single largest reliability gain in the project, and it is about
fifteen lines. The failure it removes is not noise — it is an *inversion*, a
confidently wrong answer, and no amount of downstream filtering recovers from
one of those.

### The robot kept rolling after the motors stopped

Cutting drive at exactly 90° produced a consistent ~17° overshoot from
rotational inertia. Rather than guess, the overshoot was *measured*: the
gyroscope keeps integrating through the braking interval, so the firmware can
report how far the robot travelled after the motors were cut. The turn now ends
17° early and both motor terminals are shorted together, which turns the motor
into a brake via its own back-EMF.

---

## What is on board

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/robot-isometric.gif">
    <img src="assets/robot-isometric-light.gif" width="620" alt="Isometric cutaway of the robot: the two decks, drive wheels, sensors and control board, with each range sensor pinging in turn">
  </picture>
</p>

<p align="center"><i>Each sensor pings in turn — front, right, left — which is the order the firmware polls them in.</i></p>

| Part | Count | Job |
|---|:--:|---|
| STM32F401CEU6 "Blackpill" | 1 | Everything. 16 MHz HSI, PLL bypassed |
| HC-SR04 ultrasonic | 3 | Ranging — front, left, right |
| IR proximity | 3 | Near-wall detection inside the ultrasonic blind zone |
| MPU-6050 | 1 | Z-axis gyroscope for closed-loop turning |
| TB6612FNG | 1 | Dual H-bridge motor driver |
| DC gear motor + 20-slot encoder | 2 | Differential drive, 1.021 cm per pulse |
| Toggle switch | 1 | Connects the battery to everything; the robot runs from power-on |

Circular two-deck chassis: a fibreboard lower deck carrying motors, battery and
switch, and a clear acrylic upper deck carrying the electronics. 16 cm across,
12.5 cm track width, 6.5 cm wheels. The round plan is deliberate — the swept
area during a pivot is a circle of constant radius, so no corner of the chassis
can catch a wall mid-turn.

<details>
<summary><b>Full pin assignment</b></summary>

<br>

| Pin | Mode | Function |
|---|---|---|
| PA0 / PA1 / PA2 | Input, pull-up | IR detectors — right / centre / left (active low) |
| PA4 / PA5 | EXTI, rising edge | Encoders — left / right |
| PA6 / PA7 | TIM3 CH1 / CH2 | Motor PWM, 1 kHz, 1000 steps |
| PA9 / PA10 | USART1 | Telemetry, 115200 8N1 |
| PB0 / PB1 | Output | Right motor direction (AIN2 / AIN1) |
| PB2 / PB10 | Output | Left motor direction (BIN1 / BIN2) |
| PB3 / PB4 | Output / Input | Ultrasonic **right** — trigger / echo |
| PB5 / PB6 | Output / Input | Ultrasonic **left** — trigger / echo |
| PB7 / PB8 | Output / Input | Ultrasonic **front** — trigger / echo |
| PB12 | Output | TB6612FNG standby |
| PC13 | Output | Status LED |
| PC14 / PC15 | Output, open-drain | Bit-banged I²C to the MPU-6050 (SDA / SCL) |

Open-drain on PC14/PC15 is not optional — I²C needs the slave to be able to
pull a line low while the master releases it, and a push-pull driver fights the
device during the acknowledge bit.

</details>

<details>
<summary><b>Tuned constants, and what they mean</b></summary>

<br>

| Constant | Value | Meaning |
|---|---|---|
| `WALL_DETECT_CM` | 20 | Above this reading, that side counts as open |
| `STOP_DISTANCE_CM` | 8 | Front wall halt threshold — kept clear of the blind zone |
| `APPROACH_DISTANCE_CM` | 25 | Centring is suspended inside this range |
| `US_TOO_CLOSE_CM` | 1 | Returned when the IR confirms a wall the ultrasonic cannot see |
| `US_FAR_CM` | 999 | Returned when both sensors agree nothing is there |
| Turn cut-off | 17° | Measured rotational overshoot, compensated in advance |
| Turn speed | 340–500 | Lower bound is the gearbox stall torque |
| Gyro range | ±500 °/s | 65.5 LSB/°/s, with a 200-sample bias calibration at boot |

</details>

---

## Building it

Open the folder in **STM32CubeIDE** (`File → Open Projects from File System…`),
then `Project → Build`. Flash over SWD with an ST-Link. `maze_runner.ioc` holds
the CubeMX configuration if you want to regenerate the HAL initialisation.

Telemetry comes out of USART1 at 115200 — one line per navigation step with the
three distances and the decision taken, which is how every wrong turn in
testing got traced back to the specific reading that caused it.

```
STEP R:9 F:42 L:11
Right Detected
turn_sum: 73.04 | turn_sum_extra: 89.81
```

---

## Where it stops

Honest limits of what is in this repository today:

- **Simply connected mazes only.** The right-hand rule is complete for mazes
  whose walls form one connected boundary. A closed interior loop can trap it.
- **No mapping.** The robot solves the maze the same way every time, dead ends
  included. A second run is no faster than the first.
- **Ultrasonic at an angle.** Range readings degrade badly on a wall that is
  far from perpendicular — the pulse reflects away rather than back.
- **Blocking sensor reads.** A timed-out reading stalls the control loop for a
  few milliseconds while the robot keeps moving.

The most promising fix for the last two is to remount the side sensors at 45°.
A perpendicular sensor is almost blind to small heading errors; one at 45°
responds to them directly, and two of them read equal when — and only when —
the robot is square to a wall ahead. That would give an absolute heading
reference and stop turn errors accumulating between cells.

---

<p align="center"><sub>
Built on an STM32F401 Blackpill with STM32CubeIDE and the STM32 HAL.<br>
Maze walls: cardboard, newspaper and a lot of hot glue.
</sub></p>
