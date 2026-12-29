# Fast Robox line follower

An Arduino robot that follows a black line on a white track with 14 sensors, made for Fast Robox 1.0 at BUBT. Speed and steering are tuned on the robot itself, with a small screen and four buttons.

## What it does

- **Steers with PD control.** The 14 readings give the position of the line, and the error sets the speed of each wheel.
- **Crosses gaps.** If the line ends while the robot is near its middle, it drives straight on for up to 700 ms.
- **Takes sharp turns.** If the line was far to one side when it was lost, the robot spins that way until the middle sensors find it.
- **Stops at the finish.** It stops when all 14 sensors see black.
- **Remembers.** Calibration and settings stay in EEPROM after the power is off.

## Parts and pins

Written for an Arduino Nano or Uno.

| Part | Pins |
| --- | --- |
| 14 line sensors through a 16-channel multiplexer (channels 1 to 14) | S0 to S3: 2, 3, 8, 9. Signal: A0 |
| Right motor | PWM 10, direction 12 |
| Left motor | PWM 11, direction 13 |
| SSD1306 screen, 128 x 64, I2C address 0x3C | SDA A4, SCL A5 |
| Buttons, connected to GND | Left A1, Back A2, Right A3, Select 7 |
| Buzzer | 4 |

## How to use it

1. In the Arduino IDE, install **Adafruit SSD1306** and **Adafruit GFX Library**.
2. Open [`fast_robox_2026.ino`](fast_robox_2026.ino), choose your board and upload.
3. Put the robot on the line and run **CALIB**. It spins for 3.5 seconds, then shows how many of the 14 sensors are working.
4. Choose **START**. The Back button stops the robot.

| Setting | Default | What it changes |
| --- | --- | --- |
| SPEED | 90 | Base motor speed, from 20 to 250 |
| KP | 3.0 | How hard it steers back to the line |
| KD | 60 | How much it damps the wobble |
| GAP TIME | 700 ms | How long it drives straight when the line ends |
