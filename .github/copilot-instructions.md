# Project instructions

This repository is for a ROS 2-controlled RC truck. Favor safe, incremental changes
that are easy to test in simulation before being used with physical hardware.
The project includes a docker container for development and testing, but the truck will be deployed on a raspberry pi 4.

## Project structure
- The `src` directory contains ROS 2 packages for the truck.
- `src/rc_car_control` contains the main drive controller node and related code.
- `src/include` contains header files for the drive controller and related code.

## ROS 2 development
- Check the repository and installed ROS 2 environment before assuming a
  distribution, language, package layout, or hardware interface.
- If running on hardware other than raspberry Pi, make sure there is a docker container available.
- Follow existing ROS 2, `ament`, and `colcon` conventions in the project.
- Keep nodes focused; use ROS topics, services, and actions according to their
  intended communication patterns.
- Add or update tests for behavior changes. Prefer unit tests and simulation
  over tests that require the physical truck.
- Document new packages, nodes, topics, parameters, and build/test steps.

## Physical safety
- Treat motor, steering, and other actuator commands as physical actions.
- Make simulation or another non-actuating mode the default when practical.
- Preserve or add a safe stop behavior for lost communications, stale commands,
  node failure, and shutdown. Do not invent hardware-specific safety guarantees.
- Never make a change that causes startup, reconnection, or test execution to
  move the truck unexpectedly.
- Clearly identify any steps that require testing with the wheels lifted or in
  a controlled area before driving.

## Changes and validation
- Make the smallest change that meets the request and follow nearby code patterns.
- Report the exact build and test commands run, along with any environment
  limitations or tests not run.

## hardware wiring
raspberry pi 4 is connected to a 5V battery.
encoder right channel is connected to GPIO 17, left channel is connected to GPIO 18. 
The encoder power and ground are connected to the 5V of the battery.
The IMU is connected via I2C to the raspberry pi. 
The IMU power and ground are connected to the battery 5V and GND pins, the imu provides a 3.3V regulator for the chip.
the motors are connected to a L298N driver board, which is connected to a PCA9685 board, raspberry pi is configured to read/write I2C via `/sys/class/pwm/pwmchip0/pwm/[channel]/duty_cycle` where channel can be a value from `0` through `15`. the duty cycle of the PWM signal is a finite normalized value in `[0, 1]`;

the motors are connected to the L298N driver board as follows:
REAR_MOTOR_CHANNEL = 1;
FRONT_MOTOR_CHANNEL = 0;
MOTOR_IN_A = 2;
MOTOR_IN_B = 3;

MOTOR_IN_A and MOTOR_IN_B dictate the direction of the motor, if MOTOR_IN_A is HIGH and MOTOR_IN_B is LOW the motor will rotate in one direction, if MOTOR_IN_A is LOW and MOTOR_IN_B is HIGH the motor will rotate in the opposite direction, if both are HIGH or LOW the motor will stop.

the steering servo is connected to the PCA9685 board as follows:
STEERING_CHANNEL = 4;