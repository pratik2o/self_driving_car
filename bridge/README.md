# ROS 2 Bridge (`bridge/`)

ROS 2 Jazzy node bridging the Raspberry Pi and Raspberry Pi Pico over USB serial.

## ROS 2 Topics

### Subscriptions
- `/cmd_vel` (`geometry_msgs/msg/Twist`): Converts velocity commands to JSON packets and sends them to the Pico.
- `/pico/steering_error` (`std_msgs/msg/Float32`): Sends normalized lane/steering error (-1.0 to +1.0) to Pico 50Hz PID loop.
- `/pico/estop` (`std_msgs/msg/Bool`): Emergency stop - stops motors, centers steering, and resets PID state.
- `/pico/pid/enable` (`std_msgs/msg/Bool`): Enables or disables continuous PID steering loop.
- `/pico/pid/config` (`std_msgs/msg/String`): Configures PID parameters (JSON or `kp=50,kd=5`).
- `/pico/servo` (`std_msgs/msg/Int32`): Sets steering servo angle; firmware enforces `servo_min_angle`..`servo_max_angle` (default $50^\circ$–$130^\circ$, default $90^\circ$).
- `/pico/led` (`std_msgs/msg/Bool`): Turns the Pico onboard LED on/off.
- `/pico/raw_cmd` (`std_msgs/msg/String`): Sends raw commands or JSON strings directly to the Pico.

### Publications
- `/imu/data_raw` (`sensor_msgs/msg/Imu`): 3-axis Accelerometer ($m/s^2$) and 3-axis Gyroscope ($rad/s$) from SparkFun ICM-20948 at 20 Hz.
- `/imu/mag` (`sensor_msgs/msg/MagneticField`): 3-axis Magnetometer ($Tesla$) from AK09916 at 20 Hz.
- `/pico/servo_angle` (`std_msgs/msg/Int32`): Current confirmed servo position, bounded to `servo_min_angle`..`servo_max_angle` (default $50^\circ$–$130^\circ$).
- `/pico/pid/output` (`std_msgs/msg/Float32`): Real-time PID steering output correction from Pico.
- `/pico/telemetry` (`std_msgs/msg/String`): System status & IMU online state.
- `/pico/status` (`std_msgs/msg/String`): Raw incoming serial responses.

## How to Run
```bash
# Using helper script:
../scripts/run_bridge.sh

# Or directly:
source /opt/ros/jazzy/setup.bash
python3 bridge.py
```
