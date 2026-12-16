# TME 441 - Milestone 4 Robot

Arduino code for an autonomous mobile robot that sweeps a 150 cm square arena, detects HuskyLens April tags, collects tagged blocks, drops them off at an arena edge, and returns to the starting position.

## Features

- Encoder-based odometry and PID motor control
- Timed or encoder-controlled forward, reverse, and turning motion
- X-Y waypoint navigation within a 150 cm by 150 cm arena
- HuskyLens April-tag recognition and camera-based range and heading estimates
- Ultrasonic range-based final approach
- Stepper-motor jaw control and servo-motor lift control
- Automated two-lane-plus-crossing sweep for block collection
- Tracking to prevent collecting an already removed tag

## Repository Contents

| File | Purpose |
| --- | --- |
| `tme441-milestone-4.ino` | Program setup, main collection loop, lift servo, and stepper control |
| `motor_control.h` | Motor pins, encoder configuration, PID control, and odometry |
| `driving.ino` | Distance driving, turning, waypoint navigation, and ultrasonic approach |
| `navigation.ino` | Camera-based alignment and approach to a requested April tag |
| `camera.ino` | HuskyLens communication and range/heading calculations |
| `blocks.ino` | Tag tracking, block collection, drop-off, and return-to-home behavior |
| `liftgrab.ino` | Stepper/servo helpers and ultrasonic measurement helpers |

## Required Hardware

- Arduino Mega-compatible board with `Serial3` available
- Differential-drive robot with:
  - One DC motor per side
  - One encoder per wheel
- Two H-Bridge motor direction pins and one PWM pin per motor
- 28BYJ-48 or compatible 2048-step stepper motor
- Servo motor for the lift mechanism
- Limit switch for stepper homing
- Ultrasonic range sensor
- HuskyLens camera
- 12 V or otherwise appropriate motor power supply

## Libraries

Install these Arduino libraries before compiling:

- `Encoder`
- `Servo`
- `Stepper`
- HuskyLens Arduino library, providing `HUSKYLENS.h`

## Wiring

The pin assignments are defined in `motor_control.h`, `liftgrab.ino`, and `tme441-milestone-4.ino`.

### Motors and Encoders

| Device | Pins |
| --- | --- |
| Right motor direction | `11`, `12` |
| Right motor PWM | `10` |
| Right encoder | `18`, `19` |
| Left motor direction | `7`, `8` |
| Left motor PWM | `9` |
| Left encoder | `2`, `3` |

The left and right motor directions must be verified physically. Reversing a direction or encoder polarity may prevent PID control and odometry from working correctly.

### Stepper, Servo, and Sensors

| Device | Pins |
| --- | --- |
| Stepper motor | `22`, `26`, `24`, `28` |
| Servo motor signal | `52` |
| Ultrasonic trigger | `47` |
| Ultrasonic echo | `45` |
| HuskyLens | Arduino `Serial3` |

The HuskyLens uses a 9600 baud serial connection. The Arduino serial monitor uses 115200 baud.

> Do not connect a HuskyLens or motor supply incorrectly. Verify voltage levels and ground sharing according to the HuskyLens and motor-controller datasheets.

## Calibration

Calibration values are spread across the motor and camera files.

- `TRACK_WIDTH_CM` in `motor_control.h`: center-to-center distance between the drive wheels
- `WHEEL_DIAMETER_CM` in `motor_control.h`: drive-wheel diameter
- `MOTOR_CPR`, `GEAR_RATIO`, and `TICKS_PER_CM`: encoder-to-distance conversion
- `K_P`, `K_I`, and `K_D`: differential wheel PID gains
- `restAngle` and `liftAngle`: open and raised servo positions
- `rotations`: jaw stepper opening/closing travel
- HuskyLens range and heading constants in `camera.ino`
- Sweep waypoints in `tme441-milestone-4.ino`

The starting orientation is considered zero radians. Positive heading and positive `rotateCCW` angles rotate counterclockwise.

Before a run:

1. Place the robot at the origin facing the positive Y direction.
2. Position the lift jaws in their rest position.
3. Set the HuskyLens to April-tag recognition mode.
4. Verify that the tag IDs in the arena are greater than zero.
5. Confirm that the arena size and drop-off logic match the physical course.
6. Run at low speed first and verify encoder direction and turning direction.

## Build and Upload

1. Open `tme441-milestone-4.ino` in the Arduino IDE.
2. Install the required libraries listed above.
3. Select the correct Arduino-compatible board and serial port.
4. Install the project files in the same sketch folder.
5. Compile and upload.
6. Open Serial Monitor at **115200 baud**.

Each `.ino` file in the sketch folder is compiled as part of the Arduino sketch. Keep the files together.

## Operation

On startup, the robot:

1. Initializes the motors, encoders, serial ports, and odometry.
2. Connects to the HuskyLens on `Serial3`.
3. Changes the HuskyLens to April-tag recognition mode.
4. Attaches the servo and sets up the initial position.
5. Begins an automated sweep:
   - Left lane from bottom to top
   - Middle lane from top to bottom
   - Right lane from bottom to top
6. Stops driving whenever a new tag is detected.
7. Aligns with the tag, approaches it, measures the final distance with ultrasound, and attempts to pick up the block.
8. Collects up to four unique blocks before returning to `(0, 0)`.

The default arena limits are `0 <= x <= 150` and `0 <= y <= 150`, in centimeters.

## Drop-Off Behavior

After a successful pickup, `dropOff()` chooses the nearest arena edge from the current odometry position. The robot turns toward that edge, drives outside the arena, lowers and opens the jaws, then reverses back to the previous location.

The commented alternative in `blocks.ino` instead carries the block to `(75, 5)` before opening the jaws.

## Serial Output

Typical status messages include:

- HuskyLens connection status
- Block detection and collection status
- Camera range and heading
- Current odometry position
- Ultrasonic measurements
- Sweep and return-home status

If `HuskyLens connection failed` is displayed, verify power, ground, serial wiring, and the 9600 baud serial configuration.

## Known Limitations

- Odometry is subject to wheel slip and encoder drift.
- The camera estimates range from tag height and heading from tag position, so lighting and angle affect accuracy.
- The ultrasonic fallback is only used while the robot is close to a block.
- The automatic drop-off edge is selected using odometry rather than a fixed drop-off landmark.
- The main loop enters an infinite loop after sweep completion or return to home.
- The limit-switch homing interrupt is present in `liftgrab.ino`, but the main program currently does not call `findStepperHome()`.

## Authors

- Noah
- Sarah
- Nick
- Camera and navigation helpers by Matthew Ford


