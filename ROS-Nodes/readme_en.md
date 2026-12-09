# ROS 2 and micro-ROS Setup and Execution Guide

This directory contains the two software subsystems responsible for distributed communication in the self-balancing motorcycle:

1. **micro-ROS Firmware (ESP32-S3 Zero):** Runs the onboard nodes (`balance_node` and `control_node`), the 1 kHz PID control loop, sensor acquisition, and motor actuation.
2. **Command Node (`selfbalance_command`):** Python ROS 2 package executed on the host computer (Ubuntu 22.04 LTS) for joystick teleoperation, PID gain updates, and telemetry monitoring.

## Prerequisites

- **Operating System (Host):** Ubuntu 22.04 LTS
- **ROS 2 Distribution:** ROS 2 Humble Hawksbill installed in `/opt/ros/humble`
- **Embedded IDE:** Arduino IDE (with ESP32 board support installed)
- **Hardware:** **ESP32-S3 Zero** board (selected as *ESP32S3 Dev Module* in Arduino IDE) and USB cable

## 1. Installing and Running the micro-ROS Agent (Host Computer)

To bridge the microcontroller's micro-ROS nodes with the computer's ROS 2 network over Wi-Fi (UDP), you must build and run the **micro-ROS Agent**.

1. Follow the official Vulcanexus / micro-ROS tutorial to set up the environment and build the agent on Linux:
   - 🔗 [Official micro-ROS Tutorial — First Application Linux](https://micro.vulcanexus.org/docs/tutorials/core/first_application_linux/)
2. Once the agent workspace is built, start the UDP server on port `8888`:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

> **Note:** Keep this terminal open throughout motorcycle operation.

## 2. Configuring and Flashing the micro-ROS Firmware (ESP32-S3 Zero)

Inside the micro-ROS firmware directory in this repository is the **`micro_ros_arduino` library precompiled for the ESP32-S3 Zero** (Xtensa LX7 architecture).

### Step 2.1 — Install the Library in Arduino

1. Locate the compiled `micro_ros_arduino` library folder inside the micro-ROS directory.
2. Copy that folder into your Arduino IDE libraries directory:

```bash
~/Arduino/libraries/
```

*(If the Arduino IDE is already open, restart it so the library is recognized).*

### Step 2.2 — Configure Wi-Fi Network and Host IP (`config.h`)

1. In an Ubuntu 22.04 LTS terminal, check your computer's local IP address on the Wi-Fi network by running:

```bash
ip a
```

*(Copy the IPv4 address of your wireless interface, for example `192.168.1.100`).*

2. Open the firmware project in the Arduino IDE, open **`config.h`**, and set your Wi-Fi credentials and the host computer's IP address:

```cpp
static char WIFI_SSID[] = "YOUR_WIFI_SSID";
static char WIFI_PASS[] = "YOUR_WIFI_PASSWORD";
static char AGENT_IP[]  = "192.168.1.100"; // Paste the IP obtained from 'ip a'
#define AGENT_PORT          8888
```

> **Important:** Both the host computer and the ESP32-S3 must be connected to the same Wi-Fi network (2.4 GHz).

### Step 2.3 — Compile and Flash to the Microcontroller

1. Connect the **ESP32-S3 Zero** to the computer's USB port.
2. In the Arduino IDE, select the **ESP32S3 Dev Module** board and the corresponding serial port (`/dev/ttyACM0` or `/dev/ttyUSB0`).
3. Compile and upload (*Upload*) the firmware to the microcontroller.
4. Once flashing completes, **press the RESET button** on the ESP32-S3 Zero.
5. Check the motorcycle's **OLED display**: it will show sensor data (roll angle, reaction wheel speed) and the ROS connection status (`ROS:OK`).

## 3. Building and Running the Command Node (`selfbalance_command`)

In a **new terminal** on Ubuntu 22.04 LTS, run the following steps to build and launch the host ROS 2 package:

```bash
# 1. Add the package to your ROS 2 workspace
cd ~/$your_workspace/src
unzip ~/Downloads/selfbalance_command.zip     # adjust the zip path or copy the folder directly

# 2. Build the package
cd ~/$your_workspace
source /opt/ros/humble/setup.bash
colcon build --packages-select selfbalance_command

# 3. Source the workspace and run the command node
source install/setup.bash
ros2 run selfbalance_command command_node
```

## 4. Interactive Terminal Commands

While `command_node` is running, you can control the motorcycle with the **joystick** or type commands directly into the console:

| Command | Description |
| :--- | :--- |
| `pid <kp> <ki> <kd>` | Sends new PID gains to the ESP32-S3 in real time (without rebooting the MCU). |
| `pid on` / `pid off` | Enables or disables the stability loop (equivalent to joystick button `308`). |
| `level <1-4>` | Sets the maximum traction limit in quarters: `1` (25%), `2` (50%), `3` (75%), `4` (100%). |
| `steer <-1..1>` | Commands handlebar steering from the terminal (negative values = left). |
| `trac <-1..1>` | Commands traction from the terminal (`+` = forward, `-` = reverse). |
| `stop` | Immediately zeroes steering and traction. |
| `joy` | Switches control back to the physical joystick. |
| `show` / `hide <balance\|control\|all>` | Shows or hides telemetry output in the terminal. |
| `status` | Displays current mode, joystick status, active gains, and last sent command. |
| `help` | Lists all available commands. |
| `quit` | Exits the node after sending a zero safety command to the motors. |