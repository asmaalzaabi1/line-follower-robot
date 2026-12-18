# Line-Following Robot with Obstacle Detection

An autonomous robot that follows a black line using a PD controller, stops for obstacles, and detects the start/finish line.

Built as a team project for the Embedded System Design course at UAE University (Fall 2026).

## Hardware
- Arduino Uno R3
- 5 analog line sensors (A0 to A4)
- Ultrasonic sensor for obstacle detection (TRIG pin 12, ECHO pin 11)
- MP6550 motor driver with 2 DC motors (PWM on pins 10 and 9)
- Status LED (pin 13)

## How it works
1. **Auto-calibration:** at startup, the robot sweeps over the line and sets a threshold for each sensor.
2. **Line following:** a weighted position error from the 5 sensors feeds a PD controller that sets each wheel's speed.
3. **Sharp turns:** the robot pivots on 90-degree corners, and searches toward the last seen side if it loses the line.
4. **Obstacle stop:** it stops when an object is closer than 7 cm and continues once the path is clear.
5. **Start/finish:** when all 5 sensors see black, it counts a crossing, and stops after the second one.

## Code
Written in C for the Arduino Uno: `ELEC562CODElinefollowerrobot.ino`

## Team
Asma Alzaabi and teammates, UAE University
