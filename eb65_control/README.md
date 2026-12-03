# EB-65 joystick and coordinated commissioning

The Pi sends signed pulse increments for six rotary joints over USB CN1, 115200 baud, 8N1. The STM32 owns the seven STEP/DIR outputs. The wire order is fixed on branch `arm-ros-control`.

| ROS array order and name | Cabinet | Assigned motor | Driver |
|---|---|---|---|
| 1 `base_yaw` | J2 | 57BYGH76-3004, vertical base drive | DM542T |
| 2 `shoulder_pitch` | J3 and J5 | two 57BYGH76-3004, opposite sides | two DM542T |
| 3 `elbow_pitch` | J1 | 23HS32-4004S, visible at the upper pivot | DM556T, check case |
| 4 `forearm_roll` | J4 | 17HS24-2104S, 60 mm body | DM542T |
| 5 `wrist_bend` | J6 | 17HS13-0404S1, belt drive | DM320T |
| 6 `tool_roll` | J7 | 17HS13-0404S1, tool flange | DM320T |

These are assigned destinations. Trace as-built cables. J3 is left and J5 right in Payton's front photo with the tool flange facing the camera. The shoulder gets an equal pulse count on each channel on the same scheduler tick. Both drivers require matching effective pulses per joint revolution and independently verified signs. Trace the two wrist motors and confirm the wrist-bend belt is engaged.

## First Pi check

With motor power isolated, connect the Pi USB host to Nucleo CN1. The probe only reads the firmware version/status. On a Pi with Python 3 and pyserial installed:

```sh
ls -l /dev/serial/by-id/
python3 arm_ros.py --port /dev/ttyACM0 --probe
```

Use the actual ST-LINK port, preferably its by-id path. In bench mode expect `BENCH7 TOPDOWN IDLE` and a successful `VERSION` check against `ARM6 V1 TOPDOWN`. In control mode the probe accepts a disarmed ARM6 V1 status. The board boots in the existing bench mode. Use single-driver bench tests on uncoupled motors; an assembled shoulder needs the paired control path.

## Configure one joint first

Copy `profile.template.json` to a working file. For each selected axis, measure pulses per radian from actual DIP settings and reduction: motor full steps/rev × microsteps/full step × motor rev/joint rev ÷ (2π). Include any belt ratio. Record physical travel bounds in radians relative to a reproducible zero, a conservative allowed speed and acceleration, and the verified DIR sign (+1 or -1). Set the shoulder's second sign independently. Inspect actual joystick indices, signs, stick neutral and hold-to-run button in the ROS Joy topic. For a single-joint jog, fill only that joint and the button.

Support the arm against gravity. Verify the cutoff drops drive power and that releasing the E-stop alone cannot restore powered motion. The simple coil circuit can restore power on release. This firmware does not monitor the contactor. If motor power drops, terminate the session and establish the physical reference again before restoring control. Recheck J1's driver label and the motor current and microstep settings before connecting a load.

Supply a freshly observed reference in radians at each launch. The bridge never assumes the arm is at zero when it starts. On a Pi with a sourced ROS 2 environment, `rclpy`, `sensor_msgs`, `trajectory_msgs` and pyserial, the first jog invocation is:

```sh
python3 arm_ros.py --port /dev/ttyACM0 --mode jog --only tool_roll --config measured.json --ref "$TOOL_ANGLE_RAD"
```

Publish fresh stamped `sensor_msgs/msg/Joy` on `/joy` with the Pi's clock domain, preferably at 30–50 Hz. Release the hold-to-run button, center the sticks, then hold the button. Releasing it ends the session. Start with the motor uncoupled, then confirm direction and measured displacement on the supported mechanism. The bridge supports all six calibrated axes when `--only` is omitted and six fresh reference angles are supplied in the table order.

## Coordinated moves

Use `--mode trajectory` with all six references and the same live hold-to-run input. While armed, publish an immediate, position-only `trajectory_msgs/msg/JointTrajectory` on `/arm/trajectory`. Include all six joint names; incoming order may differ. Use an empty header and strictly increasing times on 50 ms boundaries, up to 30 seconds. The bridge validates all samples, speed, acceleration and final deceleration before sending the first segment. It interpolates positions linearly in each interval. Supply sufficiently fine points for smooth velocity changes. A rejection ends the session. This is a commissioning topic interface; a MoveIt FollowJointTrajectory action server, homing, encoder feedback and wheel outputs remain separate work.

## Raw protocol

One ASCII request per line. Await each reply. Send `CONTROL` from idle bench mode to enter streaming mode; reset returns to bench.

| Request | Behavior |
|---|---|
| `STATUS` | Returns `ARM6 V1 DISARMED <reason>` or `ARM6 V1 ARMED NEXT <seq>` in streaming mode. |
| `CFG axis low ref high rate sign mate` | Set signed integer joint pulse bounds and current reference, rate in pulses/s (20–200), primary DIR sign, and mate sign (axis 2 only, zero otherwise). Accepts only while disarmed. |
| `ARM` | Explicit enable after configuration. Sequence starts at 1. |
| `SEG seq d1 d2 d3 d4 d5 d6` | Signed pulse deltas over one 50 ms frame. Max per axis is floor(rate/20). Each axis uses distributed pulses. Up to one frame executing and one pending. BUSY does not accept or advance the sequence. |
| `STATE` | Returns validity bitmask (bit 0 = base) and six signed counts of issued steps. Counts are open-loop estimates. |
| `STOP` | Cancels queued pulses and clears reference validity. Drive holding power is controlled by the cabinet. |

The MCU expires arming 150 ms after the last accepted frame. With no new frames, at most the current frame and one queued frame can run. A bad sequence, serial fault or out-of-limit frame disarms the stream. After a timeout, STOP, power interruption or reset, re-establish physical reference. Loss of joystick or a missed host deadline stops the Pi session. A physical E-stop must remain independent of the Pi and the STM32.

## Checkout evidence

1. Driver power off: verify zero startup steps, selected pulse counts, signs, and simultaneous J3/J5 edges at the interface. Exercise STOP and unplug the USB data link with motor power still isolated.
2. Supported or uncoupled: verify motor-to-joint identity, especially J6 versus J7, identical shoulder scaling and compatible shoulder directions. Identify each motor's actual coil pairs and match driver current to motor.
3. After calibration: try a single wrist jog, then bounded coordinated motion away from limits. Record requested and observed joint angles. Treat commanded counts as estimates until measured feedback exists.

The arm scheduler currently caps each motor at 200 commanded pulses/s on a 50 ms frame average. Measured gearing and microstepping determine the corresponding joint speed. Wheel controller pin roles, input modes, polarity and feedback require a separate commissioning record.

[EB-65 team assembly manual](https://drive.google.com/file/d/1UPwCB6p9wCQrzl1BEWtojSfeH4qbf8yd/view) · [Physical STM32 pin map](../../firmware/CapstonemotorTest/Arm-Wiring-Paired.csv)
