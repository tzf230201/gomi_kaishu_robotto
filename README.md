# Gomi Kaishuu Robotto — myCobot 280 M5

Control a **myCobot 280 M5** (Elephant Robotics) collaborative arm over **USB** or **WiFi**, with keyboard teleoperation based on **inverse kinematics** (Cartesian control).

<p align="center">
  <img src="image_2.jpeg" alt="myCobot 280 M5 mounted on a mobile platform" width="420">
</p>
<p align="center"><em>myCobot 280 M5 — mobile-platform setup</em></p>



---

## Table of Contents
1. [Installing `test_cobot.py` dependencies](#1-installing-test_cobotpy-dependencies)
2. [Preparing the robot](#2-preparing-the-robot)
3. [File structure](#3-file-structure)
4. [USB connection](#4-usb-connection)
5. [WiFi connection](#5-wifi-connection)
6. [Control methods: forward vs. inverse kinematics](#6-control-methods-forward-vs-inverse-kinematics)
7. [Keyboard teleoperation](#7-keyboard-teleoperation)
8. [Troubleshooting](#8-troubleshooting)
9. [Safety](#9-safety)

---

## 1. Installing `test_cobot.py` dependencies

The `test_cobot.py` script requires **Python 3.8 or later** and one external package:

| Package | Purpose |
|---|---|
| `pymycobot` | Python SDK for controlling the myCobot 280 M5. It installs `pyserial` for COM-port communication. |

In PowerShell, open the project folder and run:

```powershell
cd .\gomi_kaishu_robotto
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install --upgrade pymycobot pyserial
```

If PowerShell blocks virtual-environment activation, run the following once for the current terminal session, then repeat the activation command:

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
```

Verify the installation:

```powershell
python -c "from pymycobot import MyCobot280; print('pymycobot is ready')"
```

Before testing, set `PORT` in `test_cobot.py` to the robot port shown in Device Manager (for example, `COM6`). Ensure the robot is powered by its DC adapter and the base display is in **Transponder** mode. Then run:

```powershell
python test_cobot.py
```

> `time` is a built-in Python module, so it does not need to be installed. Use `deactivate` to leave the virtual environment.

---

## 2. Preparing the robot


<p align="center">
  <img src="image.png" alt="myCobot 280 M5 installed on a laboratory table" width="420">
</p>
<p align="center"><em>myCobot 280 M5 — laboratory setup</em></p>


**Software:**
```powershell
pip install pymycobot --upgrade
```

- `pymycobot` (tested with **4.0.4**) and `pyserial` (installed automatically)
- Python 3.8+ on Windows (`msvcrt` is used for keyboard input and is Windows-specific)

**Robot firmware** (flash once through **myStudio**):

| Controller | Location | Firmware |
|---|---|---|
| **Basic** | M5Stack at the base (large display) | `minirobot` / `Transponder` |
| **Atom** | M5Atom at the arm head | `AtomMain` (factory) |

> The `minirobot` firmware provides a menu on the display with **Transponder** (USB) and **WLAN Server** (WiFi) options.

---

## 3. File structure

| File | Purpose |
|---|---|
| **`teleop_node.py`** ⭐ | Main script: Cartesian keyboard teleoperation (IK) with a two-thread architecture. Supports **USB and WiFi**. |
| `cartesian_trajectory.py` | Generates straight Cartesian trajectories with a **minimum-jerk polynomial** time profile. |
| `robot_pipeline.py` | Single I/O pipeline: real-time joint polling, status caching, and a control queue that prevents conflicting robot reads/writes. |
| `teleop_keyboard.py` | Single-loop Cartesian (IK) teleoperation over USB. |
| `keyboard_arm_control.py` | Simple per-joint teleoperation (forward kinematics) over USB. |
| `cobot_bridge.py` | HTTP server and real-time dashboard built on `robot_pipeline.py`. |
| `wifi_teleop_client.py` | Keyboard client that sends commands to `cobot_bridge.py` over WiFi. |
| `cobot_control.py` | Basic motion demonstration (home and joint movement). |
| `wifi_ping.py` | Quick WiFi connection test using `MyCobot280Socket`. |
| `test_cobot.py` / `test_cobot2.py` | USB connection tests (basic / with retry). |
| `test_cobot_com5.py` | Full diagnostic tool (raw serial + pymycobot; `--port --baud --led` arguments). |
| `poll_cobot_com5.py` | Polls until the robot responds. |
| `raw_test.py` / `no_reset_test.py` | Raw serial test / open the port without resetting the ESP32. |
| `led_test.py` | LED colour cycle with a warm-up loop. |

---

## 4. USB connection

The M5 robot is controlled through **USB Type-C** (CH9102 chip, shown as `COMx`, for example **COM6**).

**Steps:**

1. Connect the USB cable and the **DC power adapter**. USB alone cannot power joint motion.
2. On the M5Stack base display, use the physical buttons to select and **enter** **`Transponder`** mode. The screen must show **`Transponder`**, not the menu.
3. Check the port:
   ```powershell
   python -c "import serial.tools.list_ports as p; [print(x.device, x.description) for x in p.comports()]"
   ```
4. Test the connection:
   ```powershell
   python test_cobot2.py
   ```
   The test is successful when it returns a version (for example, `7.3`) and a list of six joint angles.

**Minimal USB example:**

```python
from pymycobot import MyCobot280
import time

mc = MyCobot280("COM6", 115200)
time.sleep(2)
print(mc.get_angles())
```

> ⚠️ **A warm-up loop is required.** After the port opens, the M5Stack may reboot and the first command often returns `-1`. Repeat `get_angles()` until a valid list is returned before sending movement commands. All scripts in this repository already do this.

---

## 5. WiFi connection

The M5Stack base has its own WiFi capability — **no cable and no USB-reset issue**. It is more stable than USB.

**Steps:**

1. Create a **2.4 GHz hotspot** (phone or Windows Mobile Hotspot) using the robot's default credentials:
   - SSID: **`MyCobotWiFi2.4G`**
   - Password: **`mycobot123`**
   > To use your own router, first configure the router SSID and password in the firmware with **UartAssist**.
2. On the M5Stack base display, use the physical buttons to select and enter **`WLAN Server`**.
3. Wait for the display to show **`WIFI Connected`**, with an **IP address** and **port** (default: **9000**), for example `192.168.137.140 : 9000`.
4. Test the connection. Edit the IP address in `wifi_ping.py` if necessary:
   ```powershell
   python wifi_ping.py
   ```

**Minimal WiFi example:**

```python
from pymycobot import MyCobot280Socket

mc = MyCobot280Socket("192.168.137.140", 9000)  # IP shown on the robot display
print(mc.get_angles())
```

> The `MyCobot280Socket` API is **identical** to `MyCobot280`; all commands below work over either USB or WiFi.

---

## 6. Control methods: forward vs. inverse kinematics

myCobot supports **two ways** to command motion. Robot firmware calculates the kinematics internally.

### a) Forward / joint control — `send_angles`

Specify all **six joint angles** directly in degrees. There is no IK solution; each joint moves directly to the given value.

```python
mc.send_angles([0, 0, 0, 0, 0, 0], 50)  # ([j1..j6 in degrees], speed 0-100)
print(mc.get_angles())                   # read the current joint angles
```

### b) Inverse kinematics / Cartesian control — `send_coords` ⭐

Specify the **position and orientation of the gripper tip** in 3D space. The **firmware solves inverse kinematics** to calculate each joint angle.

```python
# coords = [x, y, z, rx, ry, rz]
# x, y, z: tip position (mm) relative to the robot base
# rx, ry, rz: orientation (degrees, Euler angles)
mc.send_coords([200, 0, 200, 0, 0, 0], 50, 1)
#              ^coords                   ^speed ^mode
print(mc.get_coords())  # read the current Cartesian pose (forward kinematics)
```

**`mode` argument (IK trajectory interpolation):**

| Mode | Meaning | When to use it |
|---|---|---|
| `0` | **Angular** — interpolation in joint space | Fast motion; curved tip path |
| `1` | **Linear** — the tip moves in a **straight line** in Cartesian space | Precise, smooth motion (used by teleoperation) |

**Coordinate system and workspace limits (myCobot 280):**

| Axis | Safe range |
|---|---|
| x | −281.45 … 281.45 mm |
| y | −281.45 … 281.45 mm |
| z | −70 … 412.67 mm |
| rx, ry, rz | −180 … 180° |

> If the target is **outside the reachable workspace**, IK has no solution (`unsolvable`), so the arm will stay still or reject the command. Move the target closer or change its orientation.

**Gripper:**

```python
mc.set_gripper_state(0, 50)  # 0 = open, 1 = close; (state, speed)
```

### Complete IK example (simple pick)

```python
import time
from pymycobot import MyCobot280Socket

mc = MyCobot280Socket("192.168.137.140", 9000)

mc.send_coords([200, 0, 250, 180, 0, 0], 50, 1); time.sleep(3)  # above the object
mc.send_coords([200, 0, 120, 180, 0, 0], 30, 1); time.sleep(3)  # descend in a straight line (IK)
mc.set_gripper_state(1, 50);                       time.sleep(2)  # grasp
mc.send_coords([200, 0, 250, 180, 0, 0], 50, 1); time.sleep(3)  # lift
```

---

## 7. Keyboard teleoperation

Control the robot in real time with a keyboard. **`teleop_node.py`** is the main script: it provides **Cartesian (IK)** control, a two-thread architecture for responsive, low-lag input, and supports **USB or WiFi**.

**Run:**

```powershell
# USB mode (the display must be in Transponder mode)
python teleop_node.py

# WiFi mode (the display must be in WLAN Server / "WIFI Connected" mode)
python teleop_node.py 192.168.137.140
```

**Key map (following official `mycobot_ros`):**

| Key | Action | | Key | Action |
|---|---|---|---|---|
| `w` / `s` | X +/− | | `g` / `h` | open/close gripper |
| `a` / `d` | Y +/− | | `1` | initial pose `[0,0,0,0,0,0]` |
| `x` / `z` | Z +/− | | `2` | home pose `[0,8,-127,40,0,0]` |
| `u` / `j` | roll (RX) | | `3` | save the current pose as home |
| `i` / `k` | pitch (RY) | | `+` / `-` | step size: 1–20% |
| `o` / `l` | yaw (RZ) | | `space` | emergency stop / `q` quit |

> All teleoperation movement uses `send_coords` — **pure inverse kinematics**.
> In `teleop_node.py` and `wifi_teleop_client.py`, the Cartesian target is split into straight XYZ setpoints using the minimum-jerk profile `10t^3 - 15t^4 + 6t^5`. Each setpoint is still sent with `send_coords(..., mode=1)` so that firmware also performs linear interpolation.

**Architecture (similar to a ROS node):**

```
[keyboard thread] --target in memory--> [driver thread] --serial/WiFi--> robot
 (reads keys quickly,                   (sends send_coords,
  does not touch I/O)                    latest-wins, no backlog)
```

### Real-time pipeline: multi-client monitoring and control

For real-time joint monitoring and control from multiple programs, run `cobot_bridge.py` as the central robot I/O service. All `pymycobot` access is performed by one pipeline thread, preventing programs from conflicting when they read joint states and send commands.

USB:

```powershell
python cobot_bridge.py --mode usb --port COM6
```

WiFi directly to the robot:

```powershell
python cobot_bridge.py --mode wifi --ip 192.168.8.163
```

Then open the dashboard:

```text
http://<PC-IP>:8765/monitor
```

Teleoperate through the pipeline:

```powershell
python wifi_teleop_client.py 127.0.0.1
```

The dashboard reads inputs at **50 Hz**, and the pipeline sends the latest target slot at a target rate of **50 Hz** (`--control-hz 50`). This is not FIFO: unsent older targets are discarded so the robot does not chase a backlog. Serial feedback is separated into **20 Hz while idle** (`--poll-hz 20`) and **5 Hz during active control** (`--active-poll-hz 5`), because the M5 still uses 115200 baud and SDK calls block. `measured_control_hz` and `measured_hz` show the actual rates.

Held-key and joystick control use a real-time profile: `set_fresh_mode(1)` (latest command), velocity smoothing, a monotonic scheduler, and a deadman switch when the browser loses focus. **Send IK** uses a single-target profile: the pipeline switches to `set_fresh_mode(0)` and `send_coords(..., mode=1)` so firmware performs straight Cartesian interpolation. While moving, the pipeline reads angles only; coordinates are read at the start and once after streaming stops because `get_coords()` is much slower. **Control Only** is also available to disable feedback entirely when all serial bandwidth is needed for commands.

The dashboard provides three control modes: **Joint** for J1–J6, **IK** for X/Y/Z/RX/RY/RZ pose targets, and **CMD Vel** for base-frame Cartesian velocity, similar to `cmd_vel`. In CMD Vel, the left joystick sets Vx/Vy, the right joystick sets Vz/Wz, and axis buttons provide Wx/Wy and the remaining directions. Linear values use mm/s and rotation values use deg/s. When the tab opens, the GUI retrieves a fresh Cartesian pose before allowing motion; releasing input ramps velocity to zero, while a heartbeat missing for more than 250 ms triggers `stop()`.

Start CMD Vel testing with conservative sliders (for example, 20–30 mm/s and 10–20 deg/s), then hold a joystick or direction button. Use **ZERO VELOCITY** for a controlled soft stop or the red **STOP** button for an immediate stop. The integrator maintains internal precision without rounding every tick and prevents velocities that would move outside workspace limits.

Equivalent API example (repeat as a heartbeat while moving):

```json
POST /cmd_vel
{
  "linear": {"x": 20, "y": 0, "z": 0},
  "angular": {"rx": 0, "ry": 0, "rz": 0},
  "frame": "base"
}
```

Main endpoints: `GET /status` (cache), `GET /joints` (joint cache), `GET /stream` (real-time SSE), `POST /cmd_vel`, `POST /coords`, `POST /angles`, `POST /init`, `POST /home`, `POST /jog`, `POST /gripper`, `POST /color`, `POST /stop`, and `POST /polling`. For pose streaming, send `realtime: true`; without that flag, a command uses the one-shot/interpolation profile.

---

## 8. Troubleshooting

| Symptom | Cause and solution |
|---|---|
| Every USB command returns `-1` | The display is **not in Transponder mode**. Enter Transponder with the physical buttons. |
| `-1` followed by success after a few attempts | Normal: the M5Stack reboots when the port opens. Use a **warm-up loop** (already included in all scripts). |
| `PermissionError: Access is denied` on COMx | Another program is using the port (myStudio or another script). Close it first. |
| The robot does not move during teleoperation | The Cartesian target is **outside the IK workspace** (`unsolvable`). Press `1` to reset or move in another direction. |
| Teleoperation feels laggy | Use `teleop_node.py` (two-thread, no backlog) rather than the single-loop version. Reduce the step size with `-`. |
| WiFi does not connect | The hotspot must be **2.4 GHz** and the SSID/password must exactly match `MyCobotWiFi2.4G` / `mycobot123`. Check the IP address on the display. |
| WiFi client cannot reach the bridge | Open firewall port 8765: `New-NetFirewallRule -DisplayName "cobot 8765" -Direction Inbound -Action Allow -Protocol TCP -LocalPort 8765` (run as Administrator). |

---

## 9. Safety

- **Connect the power adapter** and secure the robot before moving it.
- **Clear the work area** — the arm moves physically when keys are pressed.
- **`space` = emergency brake** in all teleoperation scripts.
- Start with **small steps and low speed** when testing new movement.
- The scripts enforce joint and coordinate limits to prevent over-travel, but always supervise the robot while it is moving.

---

### References

- [pymycobot (GitHub)](https://github.com/elephantrobotics/pymycobot)
- [Elephant Robotics — TCP/IP Control](https://docs.elephantrobotics.com/docs/gitbook-en/7-ApplicationBasePython/7.6_TCPIP.html)
- [mycobot_ros — teleop_keyboard.py](https://github.com/elephantrobotics/mycobot_ros)
- [Support myCobot 280 M5](https://www.elephantrobotics.com/en/support-280-m5-en/)
