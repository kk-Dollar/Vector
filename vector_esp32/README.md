# Vector ESP32 - 2 Wheel Robot with micro-ROS

## Hardware Configuration

### L298N Motor Driver Connections
- **Motor A (Left Wheel)**
  - ENA (PWM) → GPIO 14
  - IN1 → GPIO 27
  - IN2 → GPIO 26

- **Motor B (Right Wheel)**
  - ENB (PWM) → GPIO 12
  - IN3 → GPIO 25
  - IN4 → GPIO 33

## WiFi Configuration

Edit `main/wifi_transport.c` to set your WiFi credentials:
```c
#define WIFI_SSID "Local"
#define WIFI_PASS "qwerty123456"
```

## Micro-ROS Agent Configuration

1. Configure agent IP using menuconfig:
```bash
idf.py menuconfig
```
Navigate to: `Component config` → `micro-ROS` → Set agent IP and port

Default: Port 8888

## Building and Flashing

```bash
# Build
idf.py build

# Flash and monitor
idf.py -p /dev/ttyUSB0 flash monitor
```

## Running the System

### 1. Start micro-ROS Agent on your PC
```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

### 2. Flash and run the ESP32
The robot will:
- Connect to WiFi
- Connect to the micro-ROS agent
- Subscribe to `/wheel_commands` topic
- Control motors at 50Hz based on commands

### 3. Send Commands from ROS2

**Move Forward:**
```bash
ros2 topic pub /wheel_commands std_msgs/msg/Float32MultiArray "{data: [1.0, 1.0]}"
```

**Move Backward:**
```bash
ros2 topic pub /wheel_commands std_msgs/msg/Float32MultiArray "{data: [-1.0, -1.0]}"
```

**Turn Left (spin in place):**
```bash
ros2 topic pub /wheel_commands std_msgs/msg/Float32MultiArray "{data: [-0.8, 0.8]}"
```

**Turn Right (spin in place):**
```bash
ros2 topic pub /wheel_commands std_msgs/msg/Float32MultiArray "{data: [0.8, -0.8]}"
```

**Stop:**
```bash
ros2 topic pub /wheel_commands std_msgs/msg/Float32MultiArray "{data: [0.0, 0.0]}"
```

## Command Format

Topic: `/wheel_commands`  
Type: `std_msgs/msg/Float32MultiArray`  
Data: `[left_wheel_rad_s, right_wheel_rad_s]`

- Values range: -1.0 to 1.0 (rad/s)
- Positive = forward, Negative = backward
- Commands timeout after 2 seconds (motors stop automatically)

## Troubleshooting

### Motors don't respond
1. Check motor power supply is connected
2. Verify GPIO connections
3. Check L298N driver wiring
4. Verify WiFi connection
5. Ensure micro-ROS agent is running

### Can't connect to agent
1. Check WiFi credentials
2. Verify agent IP in menuconfig
3. Ensure agent is running: `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888`
4. Check firewall settings

### Monitor Output
Use serial monitor to see:
- WiFi connection status
- micro-ROS connection status
- Received commands
- Motor control status

```bash
idf.py -p /dev/ttyUSB0 monitor
```

## System Architecture

```
ROS2 PC → WiFi → ESP32 → L298N → DC Motors
         (UDP)        (PWM)      (2 wheels)
```

- **Control Rate:** 50Hz
- **Command Timeout:** 2 seconds
- **ROS Node:** vector_esp32_node
