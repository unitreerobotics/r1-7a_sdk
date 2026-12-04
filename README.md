<h1 align="center">r1-7a_sdk</h1>

<p align="center"><a href="README.md">简体中文</a> | <a href="README_en.md">English</a></p>

<p align="center">R1 机械臂底层控制 SDK。</p>

### 预构建环境
* 操作系统  (Ubuntu 20.04 LTS 或更高版本)
* CPU  (aarch64 和 x86_64)
* 编译器  (gcc 9.4.0)

### 环境配置

在构建或运行 SDK 之前，请确保已安装以下依赖：

- CMake (3.10 或更高版本)
- GCC (9.4.0)
- Make
- pthread

在 Ubuntu 20.04 上，可通过以下命令安装所需软件包：

```bash
apt-get update
apt-get install -y cmake g++ build-essential
```

访问串口通常需要当前用户加入 `dialout` 组（或等效组），以便访问 `/dev/ttyUSB*`。

### 构建示例

本项目提供 `build.sh` 脚本，用于选择目标架构并自动链接对应的预编译 `motor_controller` 库。

```bash
# x86_64
./build.sh x86

# aarch64
./build.sh arm64
```

该脚本会创建 `build/` 目录，使用正确的 `MOTOR_CONTROLLER_LIB_DIR` 运行 CMake，并完成构建。

如果你希望手动运行 CMake，则必须为目标架构指定 `MOTOR_CONTROLLER_LIB_DIR`：

```bash
mkdir build
cd build

# x86_64
cmake .. -DMOTOR_CONTROLLER_LIB_DIR=../thirdparty/motor_controller/lib/x86

# aarch64
cmake .. -DMOTOR_CONTROLLER_LIB_DIR=../thirdparty/motor_controller/lib/aarch64

make
```

构建产物位于 `bin/` 目录：

- `test_arm_lowlevel` — 底层 FOC / 停止 / 回零 / 目标位置命令
- `calibrate_joints_7_8` — 7、8 号电机机械限位标定
- `demo_arm_motion` — 预设关节运动演示

### 使用说明

在 `bin/` 目录运行以下命令。三个工具均须用 `-r` / `--right` 或 `-l` / `--left` 选择一侧，分别使用 `../config/joint_calib_right.txt` 或 `../config/joint_calib_left.txt`。默认波特率为 `6000000`。`test_arm_lowlevel` 和 `calibrate_joints_7_8` 的默认串口为 `/dev/ttyUSB0`，`demo_arm_motion` 的默认串口为 `/dev/ttyUSB3`。可用 `--port PATH` 和 `--baud N` 覆盖。

#### 标定 7、8 号电机

> [!CAUTION]
> <strong style="color: #cf222e">第一次使用前必须标定，更换主控后也需要重新标定！</strong>

```bash
cd bin
./calibrate_joints_7_8 -r --port /dev/ttyUSB0
```

程序收到 9 个电机的反馈后启用 FOC。0–6 号电机保持起始位置，7、8 号电机先同时寻找最大端限位两次，再依次寻找各自的最小端限位并返回最大端复测。持续施加驱动且低速达 2 秒时，程序确认到达机械限位。

`--dir7` 和 `--dir8` 指定搜索最大端的电机方向，可填 `1` 或 `-1`，默认均为 `1`。`--travel F` 指定每次搜索的最大电机转角，默认 20 rad。

标定成功后，程序将两端映射到 URDF 的 `[0, span]`，保留原有 `dir` 和 `scale`，并将 7、8 号电机的新 `offset` 写回所选侧的标定文件。

| 电机 | URDF 活动范围（rad） |
| --- | --- |
| j7 | `[0, 9]` |
| j8 | `[0, 8]` |

#### 底层控制测试

每次运行 `test_arm_lowlevel` 必须选择一个命令。

```bash
./test_arm_lowlevel --foc -r
./test_arm_lowlevel --home -r
./test_arm_lowlevel --goto -r --q 0 0 0 0 0 0 0 0 0
./test_arm_lowlevel --goto-hold -r --q 0 0 0 0 0 0 0 0 0
```

- `--foc` 保持当前位置，`--zero-torque` 以 `kp=kd=tau=0` 运行。两者均在 Ctrl-C 后发送停止指令（`mode=0`）并退出。
- `--home` 移动到 URDF 零位，`--goto` 移动到指定位置。到达后默认立即停止，可通过 `--hold-ms N` 设置停止前的 FOC 保持时间。
- `--goto-hold` 到达目标后持续保持，按 Ctrl-C 停止并退出。`--goto` 和 `--goto-hold` 均要求 `--q` 按电机 ID 0–8 的顺序提供 9 个 URDF 位置值，单位为 rad。
- `--stop` 发送停止指令后退出，`--clear`（或 `--clear-fault`）清除故障后退出，`--reset` 复位电机后退出。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `--kp F` | 60 Nm/rad | 0–6 号电机的位置增益 |
| `--kp-78 F` | 100 Nm/rad | 7、8 号电机的位置增益 |
| `--kd F` | 5 Nm/(rad/s) | 所有电机的阻尼增益 |
| `--home-lead F` | 0.1 rad | 移动时 0–6 号电机的命令位置相对实测位置的最大偏差 |
| `--home-lead-78 F` | 0.6 rad | 移动时 7、8 号电机的命令位置相对实测位置的最大偏差 |
| `--rate N` | 50 Hz | 命令发送频率 |
| `--move-ms N` | 3000 ms | 回零和目标位置移动的超时设置，程序会按最大位移自动延长 |

**运行预设运动演示：**

```bash
cd bin
./demo_arm_motion -r --port /dev/ttyUSB3
```

演示程序会等待 9 个电机全部反馈到位，然后在当前位置启用 FOC，并执行一段固定的余弦轨迹运动。使用 `-r` / `-l` 选择手部，`--speed` 和 `--wrist-speed` 调整关节速度，`--kp` / `--kd` 调整增益，`--rate` 调整控制频率（默认 100 Hz）。按 Ctrl-C 可停止所有电机并退出。

### 说明

**异常退出后的恢复**

控制程序异常退出后，如果电机在超时时间内未收到新的控制指令，就会触发通信超时保护并进入阻尼模式。下次恢复控制前，必须先将电机切换到 Stop 模式（`mode=0`），再重新启用 FOC 控制。

本软件包通过 vendored 的 `thirdparty/motor_controller`（IM6014）以单串口总线驱动 7 自由度 R1 机械臂。对外公开的 `q` / `dq` / `tau` 使用 URDF 坐标系；坐标转换在 `ArmMotorBus` 层完成。
