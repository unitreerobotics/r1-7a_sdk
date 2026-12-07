<h1 align="center">r1-7a_sdk</h1>

<p align="center"><a href="README.md">简体中文</a> |  <a href="README_en.md">English</a></p>

<p align="center">R1 robotic arm low-level control SDK.</p>

### Prebuild environment
* OS  (Ubuntu 20.04 LTS or higher)
* CPU  (aarch64 and x86_64)
* Compiler  (gcc version 9.4.0)

### Environment Setup

Before building or running the SDK, ensure the following dependencies are installed:

- CMake (version 3.10 or higher)
- GCC (version 9.4.0)
- Make
- pthread

You can install the required packages on Ubuntu 20.04 with:

```bash
apt-get update
apt-get install -y cmake g++ build-essential
```

Serial access usually requires membership in the `dialout` group (or equivalent) for `/dev/ttyUSB*`.

<strong style="color: #cf222e">Calibration is required before first use and must be repeated after replacing the main controller!</strong>

### Build examples

The project provides `build.sh` to select the target architecture and link the matching prebuilt `motor_controller` library automatically.

```bash
# x86_64
./build.sh x86

# aarch64
./build.sh arm64
```

The script creates `build/`, runs CMake with the correct `MOTOR_CONTROLLER_LIB_DIR`, and builds the binaries.

If you prefer to run CMake manually, you must specify `MOTOR_CONTROLLER_LIB_DIR` for the target architecture:

```bash
mkdir build
cd build

# x86_64
cmake .. -DMOTOR_CONTROLLER_LIB_DIR=../thirdparty/motor_controller/lib/x86

# aarch64
cmake .. -DMOTOR_CONTROLLER_LIB_DIR=../thirdparty/motor_controller/lib/aarch64

make
```

Binaries are written to `bin/`:

- `test_arm_lowlevel` — low-level FOC / stop / home / goto commands
- `calibrate_joints_7_8` — mechanical stop calibration for motors 7 and 8
- `demo_arm_motion` — pre-programmed joint motion demo

### Usage

Run the following commands from `bin/`. All three tools require a side flag. Use `-r` / `--right` for `../config/joint_calib_right.txt` or `-l` / `--left` for `../config/joint_calib_left.txt`. The default baud rate is `6000000`. The default port is `/dev/ttyUSB0` for `test_arm_lowlevel` and `calibrate_joints_7_8`, and `/dev/ttyUSB3` for `demo_arm_motion`. Override these with `--port PATH` and `--baud N`.

#### Calibrate motors 7 and 8

```bash
cd bin
./calibrate_joints_7_8 -r --port /dev/ttyUSB0
```

The tool waits for feedback from all nine motors before enabling FOC. Motors 0–6 hold their starting positions while motors 7 and 8 seek their maximum stops together twice. Each then seeks its minimum stop and returns to confirm its maximum stop, motor 7 first. The tool confirms a mechanical stop when speed stays below the stall threshold for two seconds under drive.

`--dir7` and `--dir8` set the motor direction toward each maximum stop. Use `1` or `-1`, with both defaulting to `1`. `--travel F` sets the maximum motor travel per search, with a default of 20 rad.

On success, the tool maps each measured range to URDF `[0, span]`, keeps the existing `dir` and `scale`, and writes the new `offset` values for motors 7 and 8 to the selected calibration file.

#### range of motion
| Motor | URDF range of motion (rad) |
| --- | --- |
| j7 | `[0, 9]` |
| j8 | `[0, 8]` |

#### Low-level control

Select exactly one command per invocation of `test_arm_lowlevel`.

```bash
./test_arm_lowlevel --foc -r
./test_arm_lowlevel --home -r
./test_arm_lowlevel --goto -r --q 0 0 0 0 0 0 0 0 0
./test_arm_lowlevel --goto-hold -r --q 0 0 0 0 0 0 0 0 0
```

- `--foc` holds the current pose, and `--zero-torque` runs FOC with `kp=kd=tau=0`. Ctrl-C sends a stop command (`mode=0`) and exits either mode.
- `--home` moves to URDF zero, and `--goto` moves to the specified target. Both stop immediately after reaching the target by default. Use `--hold-ms N` to hold with FOC before stopping.
- `--goto-hold` holds the target until Ctrl-C, then stops and exits. Both `--goto` and `--goto-hold` require nine URDF position values in radians in motor ID order 0–8 after `--q`.
- `--stop` sends a stop command and exits. `--clear` (or `--clear-fault`) clears motor faults and exits. `--reset` resets the motors and exits.

| Option | Default | Purpose |
| --- | --- | --- |
| `--kp F` | 60 Nm/rad | Position gain for motors 0–6 |
| `--kp-78 F` | 100 Nm/rad | Position gain for motors 7 and 8 |
| `--kd F` | 5 Nm/(rad/s) | Damping gain for all motors |
| `--home-lead F` | 0.1 rad | Maximum command lead over measured position during moves for motors 0–6 |
| `--home-lead-78 F` | 0.6 rad | Maximum command lead over measured position during moves for motors 7 and 8 |
| `--rate N` | 50 Hz | Command rate |
| `--move-ms N` | 3000 ms | Home and target move timeout, extended automatically based on the largest displacement |

**Run the pre-programmed motion demo:**

```bash
cd bin
./demo_arm_motion -r --port /dev/ttyUSB3
```

The demo waits for feedback from all nine motors, enables FOC at the current pose, and then runs a fixed sequence of cosine-profile moves. Use `-r` / `-l` to select the hand, `--speed` and `--wrist-speed` to adjust joint velocities, `--kp` / `--kd` to tune gains, and `--rate` to change the control loop frequency (default 100 Hz). Ctrl-C stops all motors and exits.

### Notice

**Recovering after an unexpected exit**

If the control program exits unexpectedly and the motors receive no new commands within the timeout period, communication timeout protection triggers and the motors enter damping mode. To resume control, first switch the motors to Stop mode (`mode=0`), then re-enable FOC control.

This package drives a 7-DOF R1 arm over one serial bus via the vendored `thirdparty/motor_controller` (IM6014). Public `q` / `dq` / `tau` use the URDF frame; conversion happens at the `ArmMotorBus` edge.
