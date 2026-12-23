# ip_ws

```
              /ip/cmd (duty -1..1)
ip_controller ---------------------> ip_sim (Gazebo)   or   ip_hardware (serial) --> ESP32
              <---------------------
              /ip/sensors/cart_encoder, /ip/sensors/pendulum_encoder (counts, 100 Hz)
```

- `ip_controller`: library `ip_control` (plain C++, no ROS) and the ROS node around it
- `ip_hardware`: serial link and the ESP32 firmware (`firmware/pendulum_ctrl`)
- `ip_sim`: Gazebo plant, `input_mode: identified` uses the fit of the real rig
- `ip_bringup`: launch files

## Run

```
ros2 launch ip_bringup sim.launch.xml
ros2 launch ip_bringup real.launch.xml
```

Real rig: upload the firmware (Arduino IDE, or `pio run -t upload` in `ip_hardware/firmware`), close the Serial Monitor, let the pendulum hang still with the
cart at rail center, then launch. The encoders are zeroed at launch.

```
ros2 service call /ip/controller/swing_up std_srvs/srv/Trigger
ros2 service call /ip/controller/balance  std_srvs/srv/Trigger    # then lift it by hand
ros2 service call /ip/controller/stop     std_srvs/srv/Trigger
ros2 service call /ip/controller/zero     std_srvs/srv/Trigger    # only while idle
ros2 topic pub --once /ip/controller/reference std_msgs/msg/Float64 "{data: 0.03}"
```

Record a run, same CSV columns as `log_serial.py` plus the disturbance `d_N`. The motor stops at the
end and on Ctrl+C:

```
ros2 run ip_bringup record_run.py data/run1.csv 45 "2:swing_up" "20:r 0.03" "32:r 0"
```

## Setpoint tracking

`/ip/controller/reference` takes the cart setpoint in meters. The controller turns it into a smooth
`/ip/controller/trajectory` (limits under `reference` in `controller.yaml`) and follows that.

```
ros2 run ip_bringup record_run.py data/sine.csv 60 "2:swing_up" "15:sine 0.03 8" "50:r 0"
ros2 run ip_bringup record_run.py data/square.csv 60 "2:swing_up" "15:square 0.02 12" "50:r 0"
```

## Disturbance observer

Set `estimator.type: disturbance` in `controller.yaml`. It estimates friction and motor error as a
force (`/ip/controller/disturbance`) and `lqr.disturbance_cancellation` sets how much is cancelled.

On the real rig start with cancellation 0.0, then 0.5, then 1.0. To retune, paste the output of

```
ros2 run ip_controller design_disturbance_observer.py --aggressiveness 0.01
```

into `controller.yaml`. If the cart buzzes, go lower.

## Add a controller

1. Write a class that implements `BalanceController` (`reset`, `computeForce`, `setAppliedForce`, `estimate`).
2. Add the file to `ip_control` in `CMakeLists.txt`.
3. Load its parameters under a new `balance.type` in `ControllerNode::createBalanceController`.

Swing up, catch, safety limits and deadzone compensation stay the same.
