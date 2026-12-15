code1 is simple code without any interrupts and minimal failsafe mechanisms 
code2 is optimised which includes all interrupts as whenever it recieves inputs to avoid missing of signals it has optimised failsafe 

## 1. GPIO Pin Configuration

Update receiver input and output pins if the wiring differs from the current configuration.

| Parameter | Default GPIO |

| STEER | 34 |
| THROTTLE | 35 |
| MODE | 32 |
| ARM | 33 |
| GRIP | 25 |
| LEFT | 18 |
| RIGHT | 19 |
| LIFT | 21 |
| ARM_SERVO | 22 |
| GRIP_SERVO | 23 |

## 2. RC Configuration

Verify the following according to your transmitter and receiver:

- RC channel mapping (steering, throttle, mode, arm, gripper).
- Minimum, centre and maximum pulse widths.
- Mode switch threshold.
- Receiver signal voltage compatibility (ESP32 GPIO is 3.3 V).

## 3. Motor / ESC Tuning

Verify and tune:

- `ESC_MIN_US` – Minimum ESC pulse width.
- `ESC_MAX_US` – Maximum ESC pulse width.
- `STEER_MIX` – Steering sensitivity.
- `LIFT_FAN_WATER_US` – Lift fan speed in water mode.
- Motor rotation direction.
- ESC calibration and arming requirements.

## 4. Servo Calibration

Modify according to the mechanical limits of the arm and gripper:

- `ARM_MIN_US` / `ARM_MAX_US`
- `GRIP_OPEN_US` / `GRIP_CLOSED_US`
- Servo home positions.

Ensure servos do not exceed their mechanical limits.

## 5. for code2

If using the advanced version, also verify:

- `SIGNAL_TIMEOUT_MS` – Receiver signal-loss timeout.
- `DEADBAND_US` – Stick deadband.
- `ARM_THROTTLE_US` – Motor arming threshold.
- `PROP_RAMP_UP` – Rear motor acceleration rate.
- `LIFT_RAMP_PER_S` – Lift fan ramp rate.
- `SERVO_SPEED_US_PER_S` – Servo movement speed.

