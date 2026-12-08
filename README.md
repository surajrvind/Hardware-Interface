# Hardware Interface: ros2_control to ESP32 for an RC car

Drives a real 1/10-scale RC car from ROS 2. A custom `ros2_control` hardware interface takes commands from a `bicycle_steering_controller`. It normalises them and sends them to an ESP32 running micro-ROS, which drives the motor H-bridge and steering servo.

**Stack:** ROS 2 · ros2_control · micro-ROS (PlatformIO, ESP32) · C++ · Python · NVIDIA Jetson Orin Nano

## Signal path
![Signal path from /cmd_vel down to physical actuation](https://github.com/surajrvind/Hardware-Interface/blob/main/assets/Square_control.png?raw=true)

## What's in here

| Path | What it does |
|---|---|
| `src/example_11/hardware/carlikebot_system.cpp` | Hardware interface. Its `write()` scales velocity by 0.5 m/s and steering by 0.6 rad, clamps both to ±1 and publishes them on `esp_commands`. It runs its own node and executor inside the plugin. |
| `src/example_11/bringup/launch/jetson.launch.py` | On-car bringup: controller manager, robot_state_publisher, controller spawners, twist bridge and gamepad publisher. |
| `microESP/` | ESP32 firmware (PlatformIO, micro-ROS Humble over serial). It subscribes to `esp_commands`, slew-limits throttle (2/s) and steering (5/s) at 100 Hz and publishes `esp_state` and a debug topic. |
| `src/twist_bridge/` | Converts `Twist` on `/cmd_vel` to `TwistStamped` for the steering controller, plus a gamepad publisher. |
| `controller_testing/` | Python gamepad → serial scripts for testing the motor and steering on the bench. |
| `src/main_pack.cpp`, `src/example_11/hardware/arduino_comms.cpp` | The earlier serial version: comma-separated commands over LibSerial, with a checksummed `@C,throttle,steering,sum` packet format. This was replaced by micro-ROS. |

## Micro-ROS on an ESP32

The first version sent text commands over USB serial to an Arduino. The hardware interface timed out, and I traced it to the Arduino's memory limits. Moving to an ESP32 running micro-ROS made the microcontroller a ROS 2 node in its own right. Commands and state now travel as typed topics, and there's no hand-written serial protocol to keep in sync.

## Build and flash

```bash
# ROS 2 side
colcon build --packages-select ros2_control_demo_example_11 twist_bridge
source install/setup.bash
ros2 launch ros2_control_demo_example_11 jetson.launch.py

# ESP32 side (PlatformIO)
cd microESP && pio run -t upload
# then start the micro-ROS agent on the Jetson, e.g.
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```
<!-- Check the package names, serial device and agent command against your setup. -->

## Credits

`src/example_11` and `src/ros2_control_demo_description` started from [ros2_control_demos example 11 (CarlikeBot)](https://github.com/ros-controls/ros2_control_demos). I rewrote the hardware layer to talk to the ESP32. `openslam_gmapping`, `slam_gmapping`, `rf2o_laser_odometry` and the YDLIDAR driver are third-party packages included as source.
