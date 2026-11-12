# piper_teleop

`piper_teleop` is the application and algorithm layer above `piper_cpp`.
The existing CAN transport, Piper v2 protocol codec, feedback cache, joint
limits and `PiperInterfaceV2` API are reused unchanged.

## Current milestone

The first milestone implements single-arm gravity compensation:

```text
Piper joint + gripper feedback
        ↓
official piper_description URDF (arm + 0.5 kg parallel gripper)
        ↓
KDL ChainDynParam::JntToGravity
        ↓
gain / offset / sign / torque limits / low-pass filter
        ↓
six per-joint MIT torque commands
```

The default executable mode is an offline dry run. It loads the official URDF,
combines `gripper_base`, `link7` and `link8` into an equivalent link6 payload,
computes the gravity torque and exits without opening a CAN port.

## Layering

```text
include/piper_teleop/
├── algorithm/gravity_compensation/   Pure torque algorithm, no ROS/KDL dependency
├── infrastructure/dynamics/          KDL/URDF implementation of the model interface
└── application/                      Single-arm orchestration and piper_cpp integration
```

The algorithm owns gain, sign, offset, saturation and filtering. The
infrastructure layer owns URDF and KDL. The application layer owns hardware
lifecycle, feedback validation and command output.

## Build

From the ROS 2 workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select piper_description piper_teleop \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## Offline test

The default joint angles are zero. This does not open CAN:

```bash
ros2 run piper_teleop piper_gravity_compensation
```

Specify six joint angles in degrees:

```bash
ros2 run piper_teleop piper_gravity_compensation \
  --joint-deg 0,30,-40,0,-20,0 \
  --gripper-opening-mm 20
```

The output shows the raw KDL gravity torque and the filtered, clamped torque
that would be sent to each joint.

## Hardware test

Before enabling hardware output:

1. Support the arm mechanically or keep it close to a safe, low pose.
2. Keep the hardware emergency stop within reach.
3. Confirm the arm is configured as a normal motion-output arm, not the
   firmware teaching-input role.
4. Start with a small `--scale` and torque limit.
5. Do not start with a high `--scale` unless the sign and zero offsets have
   been validated for this arm.

Example:

```bash
ros2 run piper_teleop piper_gravity_compensation \
  --apply \
  --can can0 \
  --scale 0.15 \
  --max-torque 1.5 \
  --kd 0.5 \
  --rate-hz 100
```

`--apply` performs the following:

- reads six fresh joint feedback samples and the gripper opening
- enables the arm
- selects `CanCmd / MoveM / MIT`
- computes gravity torque every cycle
- sends one MIT command for each of the six joints
- stops on stale feedback, a CAN error, the requested duration or Ctrl-C

The application deliberately does not switch firmware master/slave roles and
does not disable the arm on exit. It sends a short MIT position-hold sequence
before exiting so the firmware does not continue executing the last gravity
compensation torque.

## Parameters and defaults

| Parameter | Default | Meaning |
|---|---:|---|
| `--can` | `can0` | SocketCAN interface |
| `--rate-hz` | `200` | Gravity compensation loop frequency |
| `--duration-s` | `0` | Run time; zero means until Ctrl-C |
| `--scale` | `1.0` | Global gravity-torque scale |
| `--joint-gain` | unset | Six per-joint gains; overrides `--scale` |
| `--max-torque` | `5.0` | Per-joint absolute output limit in N*m |
| `--joint-max-torque` | unset | Six per-joint limits; overrides `--max-torque` |
| `--filter-alpha` | `0.2` | Low-pass coefficient; 1.0 disables filtering |
| `--joint-sign` | `1,1,1,1,1,1` | Per-joint sign calibration |
| `--joint-offset` | `0,0,0,0,0,0` | Per-joint constant torque offset in N*m |
| `--joint-friction` | `0,0,0,0,0,0` | Per-joint directional friction compensation in N*m |
| `--friction-velocity-scale` | `0.05` | Velocity scale used for smooth friction compensation |
| `--gravity` | `0,0,-9.81` | Gravity vector in the URDF base frame |
| `--no-gripper` | disabled | Exclude the official gripper from the model |
| `--gripper-opening-mm` | `0` | Dry-run gripper opening; hardware mode reads feedback |
| `--kp` | `0.0` | MIT position gain for gravity compensation |
| `--kd` | `0.0` | MIT damping gain; zero gives the official torque-only control path |
| `--joint-kd` | unset | Six per-joint damping gains; overrides `--kd` |
| `--speed-pct` | `50` | Firmware MoveM speed percentage; matches the new pyAgxArm default |
| `--csv` | unset | Write per-cycle telemetry to a CSV file |

The current command uses the signed model torque directly. Per-joint sign and
zero-offset calibration should only be added after measuring the actual hardware
sign convention. The application defaults to conservative torque limiting.

## Firmware-specific MIT torque encoding

The CAN/MIT layer supports both legacy and current Piper firmware profiles:

| Firmware | Protocol profile | MIT encoding |
|---|---|---|
| `S-V1.8-2` and earlier | `DEFAULT` | 8-bit `t_ff`, CRC, divide by `b*c` |
| `S-V1.8-3` - `S-V1.8-7` | `V183` | 8-bit `t_ff`, CRC, divide by `c` |
| `S-V1.8-8`, `S-V1.8-9`, `S-V1.9-1` | `V188` | 12-bit `t_ff`, no CRC, divide by `c` |

The profile is selected automatically from the firmware version after connecting.

The official new `pyAgxArm` protocol encodes MIT feed-forward torque as:

```text
input_limit = 8 * b * c
wire_input  = clamp(t_ff, -input_limit, +input_limit) / (b * c)
t_ff_8bit   = map(wire_input, [-8, +8], [0, 255])
```

For the base Piper model:

| Joints | `b` | `c` | physical `t_ff` limit |
|---|---:|---:|---:|
| J1-J3 | 4.0 | 1.0 | +/-32.0 N*m |
| J4-J6 | 1.0 | 0.813252 | +/-6.506 N*m |

Do not use the old `[-18, +18] N*m -> [0, 255]` shortcut. It overdrives
J1-J3 and substantially underdrives J4-J6.

For `V188` and later, the physical `t_ff` limit is `16*c`; the encoded torque is
12-bit and occupies the low nibble of byte 6 plus byte 7 without CRC. The MIT
motion-mode code is also `0x06` instead of `0x04`.

The baseline gravity-compensation test follows the official torque-only
example: `p_des=0`, `v_des=0`, `kp=0`, `kd=0`, with only `t_ff` carrying the
model torque.

## Bilateral teleoperation

The `piper_bilateral_teleop` executable implements software-defined master/slave
control over two independent PiperInterfaceV2 objects:

```text
master CAN -> master joint feedback
                    |
                    v
          joint position mapper -> slave MIT position target
                    |
                    v
slave motor effort - slave gravity torque -> estimated external torque
                    |
          force gain / deadband / limit
                    v
          master gravity feed-forward + feedback torque
```

The arms do not need to be configured as firmware leader/follower. The role is
selected entirely by `--master-can` and `--slave-can`.

Absolute mapping is the default: the slave receives the master's current joint
positions. At startup the two arms must therefore be aligned within the
configured tolerance:

```text
max(abs(q_master - q_slave)) <= 1.5 degrees
```

Use `--alignment-tolerance-deg` to change the limit. If the arms intentionally
start in different poses, select relative mapping:

```bash
--joint-mapping relative
```

Relative mode preserves the starting-pose difference:

```text
q_slave_target = q_slave_start + sign * (q_master - q_master_start)
```

The slave will then not jump to the master pose when teleoperation starts.

### Read-only preflight

```bash
source /opt/ros/jazzy/setup.bash
source /home/ubuntu/PIPER/piper_ws/install/setup.bash

ros2 run piper_teleop piper_bilateral_teleop \
  --check \
  --master-can can0 \
  --slave-can can1
```

This opens both CAN interfaces and prints firmware, enabled state and joint
positions. It does not enable either arm and does not send torque.

The preflight also prints gripper position, enable state and
`homing_status`. Some S-V1.7/S-V1.8-2 grippers do not set the `homing_status`
bit even though direct position control works. The application therefore warns
but continues sending gripper commands.

### Prepare the grippers

Close both grippers to the desired zero position, then run:

```bash
piper_set_zero --can can0 --gripper
piper_set_zero --can can1 --gripper
```

The bilateral application never homes a gripper automatically because doing so
at the wrong jaw position would create an incorrect zero reference. Older Piper
firmware may continue to report `homing_status=false` after this command; this
does not prevent direct position control on those versions.

### First position-only test

Keep both arms supported and the emergency stop accessible. First verify that
the slave follows the master without force feedback:

```bash
ros2 run piper_teleop piper_bilateral_teleop \
  --apply \
  --master-can can0 \
  --slave-can can1 \
  --no-feedback \
  --rate-hz 200 \
  --master-kd 0,0,0,0,0,0 \
  --slave-kp 6 \
  --slave-kd 1,1,1,1,1,1 \
  --duration-s 20 \
  --csv /home/ubuntu/Documents/Codex/2026-10-27/home-ubuntu-piper-4/outputs/bilateral_position_only.csv
```

If a joint moves in the wrong direction, configure its master-to-slave mapping
sign. For example, to reverse J4 only:

```bash
--mapping-sign 1,1,1,-1,1,1
```

### Low-gain force-feedback test

After position tracking and mapping signs are correct:

```bash
ros2 run piper_teleop piper_bilateral_teleop \
  --apply \
  --master-can can0 \
  --slave-can can1 \
  --feedback-gain 0.1 \
  --tracking-force-gain 0.5 \
  --tracking-deadband-deg 0.25 \
  --tracking-force-filter-alpha 0.12 \
  --feedback-max 1.5,2.0,2.0,1.0,1.0,0.6 \
  --deadband 0.1,0.1,0.1,0.05,0.05,0.05 \
  --master-kd 0,0,0,0,0,0 \
  --slave-kp 20 \
  --slave-kd 1.2,1.2,1.2,1.0,1.0,0.8 \
  --duration-s 30 \
  --csv /home/ubuntu/Documents/Codex/2026-10-27/home-ubuntu-piper-4/outputs/bilateral_force_020.csv
```

The external torque estimate is:

```text
tau_external = tau_slave_gravity - tau_slave_measured + startup_bias
```

The estimator also uses slave position-tracking error as a second force source:

```text
tau_tracking = -scale * (kp_slave * deadband(q_des - q_slave)
                         + kd_slave * deadband(v_des - v_slave))
```

This term rises quickly when the slave is blocked, even if the current-based
estimate is noisy. `--tracking-force-gain` sets its strength and
`--tracking-deadband-deg` suppresses normal small tracking lag.

The first second is a static calibration interval. The slave must start without
contact force during this interval. If the felt direction is reversed for a
joint, change the corresponding `--feedback-sign` entry.

The initial force gain and limits are deliberately conservative. Increase them
only after confirming that the feedback direction is correct and that the master
does not oscillate.

Gripper follow is enabled by default and uses absolute opening mapping:

```text
slave_target = sign * master_opening + offset
```

The application keeps the master gripper position loop disabled while there is
no slave contact, so the jaws remain freely backdrivable. The master loop is
enabled only while contact force is detected. The slave remains in S-V1.9-1
width mode. Gripper commands run at 50 Hz independently of the 200 Hz arm loop.
At startup it also configures
the gripper travel range through `0x47D`; the default is 100% / 100 mm for the
large gripper reported by `0x47E`. Use 70 mm for the official small gripper.

The base force is 2 N. When the commanded opening is larger than the slave's
actual opening by at least 0.8 mm, the force limit ramps toward 5 N so static
friction does not leave the slave stuck half-open. It returns to 2 N after the
opening error falls below 0.3 mm. The force boost is applied only in the opening
direction; closing never increases the requested force automatically.

Both grippers should be closed or otherwise matched before starting. If their
reported zero offsets differ, use `--gripper-offset-mm` to compensate them.
Relative mode is still available when preserving the startup difference is more
important than matching absolute opening.

The direction and offset remain configurable:

```bash
--gripper-effort 2.0
--gripper-boost-effort 5.0
--gripper-rate-hz 50
--gripper-max-mm 100
--gripper-sign 1.0
--gripper-offset-mm 0
```

Use `--gripper-relative` for relative opening mapping, or
`--no-gripper-follow` to disable gripper following.

### Gripper force feedback

When the slave gripper reports grasp-direction contact force above 0.35 N, the master position
loop is enabled, its target is held at the current opening, and the resistance
is applied immediately according to:

```text
master_force = clamp(0.4 + 2.5 * (abs(slave_force) - 0.35), 0.4, 5.0) N
```

The resistance is one-sided. It is enabled only while the operator attempts to
close the master gripper. As soon as opening motion is detected, the master loop
is disabled and the target follows the current opening, so releasing the object
is free. The held target slowly follows closing motion at 4 mm/s, so the gripper
remains movable instead of becoming completely locked. When contact clears, the
master position loop is disabled.

The defaults can be adjusted with:

```bash
--gripper-force-feedback-gain 2.5
--gripper-force-feedback-max 5.0
--gripper-force-deadband 0.35
--gripper-force-filter-alpha 0.35
```

Use `--no-gripper-force-feedback` to restore fully free manual backdriving.

### Why the master moves when the slave is moved

This is expected in bilateral teleoperation. The master is torque-controlled
with `kp=0`; therefore the estimated slave external torque accelerates the
master in the corresponding direction. That motion is also how the operator
feels the force.

Optional `--master-kd` adds damping so the master moves less while still transmitting
force. A nonzero `--master-kp` anchors the master to its startup pose, making it
behave more like a spring-centered haptic joystick; zero keeps free dragging.
`--no-feedback` disables this coupling completely. A rigid position hold on the
master and perfect free dragging are mutually exclusive without an additional
operator-force sensor.
