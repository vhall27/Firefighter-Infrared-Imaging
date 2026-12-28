# Firefighter Infrared Imaging

This project is an embedded systems prototype designed to help firefighters locate potential victims in low-visibility environments using infrared sensing and vibration feedback.

As a volunteer firefighter, I wanted to develop a device that could provide directional feedback without requiring firefighters to look at a screen.

## Hardware

- MLX90640 32 x 24 infrared camera
- GY-521 accelerometer and gyroscope
- RISC-V development board
- Three vibrating motors (two on each shoulder and one on the back)

## How It Works

The infrared camera collects pixel readings through I2C communication. The program identifies clusters of high-intensity pixels, filters outliers, and calculates the approximate angle of the heat source relative to the firefighter.

The gyroscope tracks changes in orientation between camera readings. This allows the program to adjust its directional feedback as the firefighter turns.

Three vibrating motors positioned on the left, right, and back of the firefighter provide different pulse patterns to communicate direction. Motor timing is non-blocking so that sensor measurements can continue during vibration feedback.

## Software

- main.c: Sensor initialization, gyroscope calibration, interrupt handling, and navigation logic.
- camera.c: I2C communication with the infrared camera.
- accelerometer.c: Accelerometer and gyroscope communication and data processing.
- simple_heat.c: Heat detection, pixel filtering, and angle calculation.
- vibratingmotor.c: GPIO control and vibration patterns.

## Limitations

The current implementation uses raw infrared sensor readings rather than calibrated temperatures. Heat sources are not necessarily human victims, and further testing is needed to improve detection accuracy and reliability.

This project is an experimental prototype.
