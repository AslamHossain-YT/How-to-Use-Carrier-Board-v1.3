# How the code works

`14_Channel_LFR_CB1.3.ino` is the firmware for the "Carrier Board v1.3" line-follower robot: a 14-sensor IR array read through a 74HC4067 analog multiplexer, an OLED screen with a 3-button menu, and a PID line-follow algorithm. This is the same core architecture reused (with small variations) across most of this channel's line-follower repos.

## Hardware / pins
| Role | Pin(s) |
|---|---|
| Motor direction (left fwd/back, right fwd/back) | 3, 9 / 10, 11 |
| Motor speed (PWM) | 5 (left), 6 (right) |
| OLED (SSD1306, I2C) | via `U8glib` |
| Menu buttons (Up / Select / Down) | A2 / A0 / A1 |
| Multiplexer select lines (S0–S3) | 4, 7, 8, 12 |
| Multiplexer shared analog output | A7 |
| Status LED | 13 |

There are 14 IR sensors, but only one analog pin (A7) is used to read all of them: the 4 `S0–S3` pins are set to a binary pattern (0–13) by `selectChannel()`, which tells the multiplexer chip which one of its 14 inputs to connect through to A7 at that instant.

## Reading the sensors — `read_black_line()`
For each of the 14 channels:
1. `selectChannel(i)` picks that sensor.
2. `analogRead(SIG_PIN)` reads its raw value.
3. It's compared against a per-sensor `Reference_ADC[i]` (set during calibration) to decide if that sensor currently sees "black line" (`sensorDigital[i] = 1`) or "white floor" (`0`). The `inverseON` flag can flip this logic for tracks where line/background colors are swapped.
4. `sensorWight` accumulates `sensorDigital[i] * WeightValue[i]`, where `WeightValue` assigns each of the 14 sensors a position from 10 (far left) to 140 (far right), in steps of 10. `sumOnSensor` counts how many sensors currently see the line.

## Calculating position and steering — `PID_Controller()`
- `line_position = sensorWight / sumOnSensor` — essentially a weighted average of which sensors are on the line, giving a single number for "where is the line, left to right".
- `error = center_position (75) - line_position` — how far off-center the line is.
- `derivative = error - previous_error` — how fast that error is changing.
- `right_motor_correction = base_speed + (error*kp + derivative*kd)`, and the mirror image for the left motor.
This is a standard PID line-follow: `kp` reacts to how far off the robot is, `kd` reacts to how fast it's drifting, and `base_speed` is the forward speed to steer around.

## Calibration — `calibrateSensor()`
The robot spins in place in 4 alternating left/right sweeps while continuously sampling each sensor, tracking the highest (`Max_ADC`) and lowest (`Min_ADC`) values it ever saw per sensor. The midpoint of those two becomes `Reference_ADC[i]`, the per-sensor black/white threshold used by `read_black_line()`. These three arrays are saved into the Arduino's EEPROM (divided by 4, since EEPROM bytes only hold 0–255) so the calibration survives a power cycle — `LoadCalibration()` reads them back on boot.

## The OLED menu
`menu()` runs a simple state machine driven by the three buttons: Up/Down change which of the 5 items (`Line Follow`, `Calibration`, `Analog Value`, `Digital Value`, `Motor Test`) is highlighted, and Select launches it:
- **Line Follow** → `PID_Controller()` (the main autonomous mode).
- **Calibration** → `calibrateSensor()`, then shows the stored min/reference/max for a few sensors via `show_calibration()`.
- **Analog Value / Digital Value** → live readouts of the raw or thresholded sensor values on screen, useful for debugging sensor placement.
- **Motor Test** → spins both motors for 3 seconds to confirm wiring.

`motor(LPWM, RPWM)` is the shared low-level driver: it sets the direction pins based on the sign of each value, then writes the absolute (0–255, clamped) value as PWM speed.

## Setting it up for your own robot
- Re-run **Calibration** on your own track/lighting before using Line Follow — the stored reference values are specific to your floor and sensors.
- Adjust `base_speed`, `kp`, `kd` near the top of the file to tune how aggressively the robot corrects.
- If your sensors read "line = low" instead of "line = high" (or vice-versa), flip `inverseON`.

Needs the `U8glib` library (for the SSD1306 OLED) installed in the Arduino IDE.
