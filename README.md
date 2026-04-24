# Alpha 1S — Open Robotics Stack

Reverse-engineered control stack for the **UBTECH Alpha 1S** humanoid robot, bridging
the original proprietary protocol to modern robotics tooling (ROS 2, Isaac Lab).

> **Sources:**
> - "Alpha1 Series Bluetooth Communication Protocol V20151215" (official PDF)
> - `Alpha1sPC_programming.exe` v2.2 (extracted & binary-analysed — Inno Setup / Delphi)
> - Community RE: [alpha-hacks/alpha-bluetooth](https://github.com/alpha-hacks/alpha-bluetooth),
>   [freedoom16/alpha-1s](https://github.com/freedoom16/alpha-1s),
>   [Super169/RobotControl](https://github.com/Super169/RobotControl)
>
> **No proprietary code is included.** Protocol knowledge comes from the published spec,
> binary analysis of exported symbols & data structures, and clean-room implementation.

## Architecture

```
┌──────────────────────────────────────────────────────────┐
│                    Isaac Lab (GPU sim)                     │
│  ┌──────────────┐  ┌──────────────┐  ┌────────────────┐  │
│  │  URDF Model  │  │  RL Env Cfg  │  │  RSL-RL / SB3  │  │
│  │  (16-DOF)    │  │  (Walk/Stand)│  │  Training Loop │  │
│  └──────┬───────┘  └──────┬───────┘  └───────┬────────┘  │
│         └─────────────────┴──────────────────┘            │
│                           │ trained policy                │
└───────────────────────────┼──────────────────────────────┘
                            │
                   deploy_policy.py
                            │
┌───────────────────────────┼──────────────────────────────┐
│                      ROS 2 Layer                          │
│  ┌─────────────────┐     │     ┌──────────────────────┐  │
│  │ alpha1s_driver   │◄────┘     │ robot_state_publisher│  │
│  │ (HW Interface)  │           │ (URDF → TF)          │  │
│  │                  │           └──────────────────────┘  │
│  │ /joint_states    │──────────────────►  RViz / MoveIt   │
│  │ /joint_commands  │◄──────────────────  Nav2 / custom   │
│  │ /battery_state   │                                     │
│  │ /go_home (srv)   │                                     │
│  │ /power_off (srv) │                                     │
│  └────────┬─────────┘                                     │
└───────────┼──────────────────────────────────────────────┘
            │
┌───────────┼──────────────────────────────────────────────┐
│      alpha1s_sdk (pure Python, no ROS dependency)         │
│  ┌────────┴─────────┐  ┌────────────────────────────┐    │
│  │  robot.py         │  │  protocol.py                │    │
│  │  Alpha1S class    │  │  Wire format, Cmd enum,     │    │
│  │  (high-level API) │  │  frame codec, servo mapping │    │
│  └────────┬─────────┘  └────────────────────────────┘    │
│  ┌────────┴─────────┐                                     │
│  │  transport.py     │                                     │
│  │  RFCOMM / BLE     │                                     │
│  └────────┬─────────┘                                     │
└───────────┼──────────────────────────────────────────────┘
            │ Bluetooth Classic RFCOMM (port 6)
            ▼
    ┌───────────────┐
    │  Alpha 1S     │
    │  STM32F103    │
    │  16× UBT-12HC│
    └───────────────┘
```

## Quick Start

### 1. SDK only (no ROS)

```bash
# Install
pip install -e ".[rfcomm]"              # classic BT
# or
pip install -e ".[ble]"                 # BLE (Alpha 1 Pro)
# also need
sudo apt install libbluetooth-dev       # Linux only (PyBluez dep)

# Scan for robots
python scripts/test_alpha1s.py --scan

# Connect and test
python scripts/test_alpha1s.py --address AA:BB:CC:DD:EE:FF

# Wave hello
python scripts/test_alpha1s.py --address AA:BB:CC:DD:EE:FF --wave
```

### 2. ROS 2

```bash
# Build
cd ros2_ws
colcon build --packages-select alpha1s_ros2
source install/setup.bash

# Launch (driver + robot_state_publisher + RViz)
ros2 launch alpha1s_ros2 alpha1s.launch.py bt_address:=AA:BB:CC:DD:EE:FF

# Send commands
ros2 topic pub /alpha1s/joint_group_command std_msgs/Float64MultiArray \
  "{data: [1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57, 1.57]}"

# Services
ros2 service call /alpha1s/go_home std_srvs/srv/Trigger
ros2 service call /alpha1s/power_off std_srvs/srv/Trigger
```

### 3. Isaac Lab (simulation + RL)

```bash
# Requires Isaac Sim + Isaac Lab installed
# See: https://isaac-sim.github.io/IsaacLab/

# Train walking policy
python scripts/train_alpha1s.py --task Alpha1S-Walk-v0 --num_envs 4096 --headless

# Train standing/balance policy
python scripts/train_alpha1s.py --task Alpha1S-Stand-v0 --num_envs 4096

# Deploy trained policy to real robot
python scripts/deploy_policy.py --address AA:BB:CC:DD:EE:FF --policy alpha1s_walk_policy.zip
```

## Wire Protocol Reference

All frames follow the format from the official Bluetooth protocol spec (V20151215):

```
Header(2B) + Length(1B) + Command(1B) + Params(nB) + CHECK(1B) + End(1B)

Header  = 0xFB 0xBF
Length   = total bytes (Header + Length + Cmd + Params + CHECK)
CHECK   = (Length + Cmd + sum(Params)) & 0xFF
End     = 0xED
```

Key commands:

| Cmd  | Name              | Direction | Description                           |
|------|-------------------|-----------|---------------------------------------|
| 0x01 | Handshake         | R         | Returns BT device name                |
| 0x08 | Heartbeat         | W         | Keepalive (echoed back)               |
| 0x0C | Servo power off   | W         | All servos go limp                    |
| 0x18 | Read battery      | R         | Voltage, charging state, capacity %   |
| 0x22 | Single servo      | W         | Move one servo (ID, angle, time)      |
| 0x23 | Multi servo       | W         | Move all 16 servos simultaneously     |
| 0x25 | Read all angles   | R         | Read-back all angles (servos off)     |

## Servo Map

| ID  | Joint           | Group      |
|-----|-----------------|------------|
| 1   | R shoulder      | Right arm  |
| 2   | R upper arm     | Right arm  |
| 3   | R lower arm     | Right arm  |
| 4   | R hip yaw       | Right leg  |
| 5   | R hip roll      | Right leg  |
| 6   | R hip pitch     | Right leg  |
| 7   | R knee          | Right leg  |
| 8   | R ankle         | Right leg  |
| 9   | L hip yaw       | Left leg   |
| 10  | L hip roll      | Left leg   |
| 11  | L hip pitch     | Left leg   |
| 12  | L knee          | Left leg   |
| 13  | L ankle         | Left leg   |
| 14  | L shoulder      | Left arm   |
| 15  | L upper arm     | Left arm   |
| 16  | L lower arm     | Left arm   |

## Hardware Notes

- **MCU:** STM32F103RDT6
- **Servos:** 16 × UBT-12HC (serial bus, 115200 baud, 0–180°, 8kg·cm @ 6.5V)
- **Bluetooth:** Classic RFCOMM port 6, device name "Alpha1_XXXX"
- **USB:** STM32 CDC Virtual COM Port (VID `0x0483`, PID `0x5740` or `0x5750`)
- **Battery:** 7.4V Li-Po, ~1 hour continuous operation
- **Dimensions:** 398mm tall, ~1.65 kg
- **Servo wiring:** 4 JST buses from controller (confirmed by teardown photos)
  - Centre pin: 7.5V power
  - One side: GND
  - Other side: 5V logic signal
- **3D model:** The PC software loads `humanoid.fbx` via `LibFBX.dll` for the 3D view

## Factory Default Pose

**The home pose is NOT all-90°.** Extracted from `default.abc` in the PC software:

| Servo | Joint         | Default | Note |
|-------|---------------|---------|------|
| 1     | R shoulder    | 90°     |      |
| 2     | R upper arm   | 90°     |      |
| 3     | R lower arm   | 90°     |      |
| 4     | R hip yaw     | 90°     |      |
| 5     | R hip roll    | 90°     |      |
| 6     | R hip pitch   | 90°     |      |
| 7     | R knee        | 90°     |      |
| 8     | R ankle       | **60°** | Offset |
| 9     | L hip yaw     | **76°** | Offset |
| 10    | L hip roll    | **110°**| Offset |
| 11    | L hip pitch   | 90°     |      |
| 12    | L knee        | 90°     |      |
| 13    | L ankle       | **120°**| Offset |
| 14    | L shoulder    | **104°**| Offset |
| 15    | L upper arm   | **70°** | Offset |
| 16    | L lower arm   | 90°     |      |

## USB Serial Connection

The robot also accepts the same wire protocol over USB (micro-USB port on the back).
This is what the official PC programming software uses.

```bash
# Auto-detect
python -c "from alpha1s_sdk import USBSerialTransport; print(USBSerialTransport.find_ports())"

# Or manually
robot = Alpha1S(USBSerialTransport())
await robot.connect("/dev/ttyACM0")  # Linux
await robot.connect("COM3")          # Windows
```

Identified from `UBXRobotController.dll`:
- USB VID/PID: `0x0483:0x5740` (Alpha 1S), `0x0483:0x5750` (Alpha 1 Pro)
- Driver: "STMicroelectronics Virtual COM Port"
- Baud: 115200 (primary)
- Firmware prefixes: `alpha1s_v`, `alpha1_v2.0`, `alpha1p_v`

## Action File Format (.abc)

The PC software stores animations as `.abc` files. We've fully reverse-engineered the format:

```python
from alpha1s_sdk import parse_abc, write_abc, create_action

# Read an existing action file
action = parse_abc("wave.abc")
for kf in action.keyframes:
    print(f"  Frame {kf.index}: {kf.angles_list()}")

# Create a new one programmatically
wave = create_action("my_wave", [
    {1: 90, 2: 90, 3: 90, **{i: 90 for i in range(4, 17)}},    # home
    {1: 150, 2: 60, 3: 45, **{i: 90 for i in range(4, 17)}},   # arm up
    {1: 90, 2: 90, 3: 90, **{i: 90 for i in range(4, 17)}},    # home
], durations_ms=[300, 500, 300])
write_abc(wave, "my_wave.abc")
```

File structure (from binary analysis of `UBXActionLib.dll` + `Alpha1sPC_programming.exe`):
- Header: 16B (file_size, num_groups, reserved, total_time_ms)
- Name: 48B UTF-16LE null-padded
- Padding: 12B + 4B keyframe count
- Per keyframe: 224B (timing, name, servo data as 16 × {id:u32, angle:u32})
- Footer: category string length + ASCII category name

## Findings from Binary Analysis

The following was extracted from exported symbols and data structures in the PC software DLLs (no decompilation — only string/symbol extraction and data structure analysis):

**DLL architecture** (from `D:\svn\AlphaRobot1S_V2.2_sunyu2`):

| DLL | Purpose |
|-----|---------|
| `UBXRobotComProtocol.dll` | Wire protocol framing (`CRobotCmd`, `IUBXRobotCmdProtocol`) |
| `UBXRobotController.dll` | Connection management (`CRobotController`, `CSerialPort`, `CMyHidClass`) |
| `UBXMotionEditor.dll` | Timeline/keyframe editor |
| `UBXActionLib.dll` | Action file I/O and library management |
| `UBXRobot3DView.dll` | 3D visualisation via FBX + OpenGL (freeglut/glew) |

**CRobotCmd methods** (USB serial command API, same frame format as BT):

| Method | Description |
|--------|-------------|
| `GetCmd_ConnectRobot` | Connection handshake |
| `GetCmd_MotorMove(id, angle)` | Single servo motion |
| `GetCmd_MotorGetAngle(id)` | Read servo angle |
| `GetCmd_MotorGetOffset(id)` | Read servo offset |
| `GetCmd_MotorSetOffset(id, offset)` | Write servo offset |
| `GetCmd_MotorSetID(old, new)` | Re-address a servo on the bus |
| `GetCmd_MotorVersion(id)` | Read servo firmware version |
| `GetCmd_MotorUpgrade{Prepare,Ing,End}` | Servo firmware update |
| `GetCmd_RobotDebug(__stMotorInfo*)` | Debug mode (all servos + timing) |
| `GetCmd_RobotReset(__stMotorInfo*)` | Reset to pose |
| `GetCmd_SwitchMode(mode)` | Switch between BT/USB modes |
| `GetCmd_DownloadBin{Prepare,Ing,End}` | Firmware download to main MCU |

## License

MIT — reverse-engineered protocol, no proprietary code.
Protocol spec was published by UBTECH on their website.
