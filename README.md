# KELO Tulip

This package contains the *KELO Tulip* software. This software takes a velocity vector for the overall platform and 
converts it to commands for the individual KELO Drives of the platform. 
It implements an EtherCAT master to communicate with the KELO Drives and provides a simple velocity controller that can be used on real robots as well as for simulation.

## KELO Drives and how to build a platform
The [KELO Drive](https://www.kelo-robotics.com/technologies/#kelo-drives) is the patent pending novel drive concept for mobile robots developed by KELO robotics. 
These wheels can be attached to any rigid platform in order to transform it into a mobile robot. 
It can even be used to [robotize a container](https://www.kelo-robotics.com/customized-designs/#robotized-material-container). A few screws are enough.

After mechanically connecting the KELO Drives to your platform, you only need to connect them to power via an XT-60 power connector and to your computer via an EtherCAT cable. 
For multiple wheels, you should either use a Beckhoff Ethernet Switch or one of the KELO power distribution boards. 
After the wheels are powered and connected to your computer via EtherCAT, the software in this repository will help you make your robot move. 

You can move your mobile platform via a joypad for test purposes or use any software that publishes ROS `geometry_msgs/Twist` messages to the `cmd_vel` topic. 
See the Interface section below. The software can also be used without ROS. Please contact the developers for that.

## System requirements

This software is compatible and tested on the following setup:

* Ubuntu 20.04 + ROS2 Foxy
* Ubuntu 22.04 + ROS2 Humble
* Ubuntu 24.04 + ROS2 Jazzy
* Ubuntu 26.04 + ROS2 Lyrical

For ROS1 version please read the documentation on the master branch.

For the ROS version it is enough to install the base system (e.g. for Humble ros-humble-ros-base).


## Installation

The package can be compiled like any ROS package. Clone or copy it into a ROS workspace source folder and run `colcon build` at the ROS workspace root directory.

~~~ sh
cd <WORKSPACE_DIR>/src
git clone -b ros2-develop https://github.com/kelo-robotics/kelo_tulip.git
cd ..
colcon build
~~~

## Usage
### Starting the program

The program can be started by running

```
ros2 launch kelo_tulip example.launch.py
```

or

```
ros2 launch kelo_tulip example_joypad.launch.py
```

### Parameters

The default launch file in `kelo_tulip/launch/example.launch.py` loads the YAML configuration from `config/example.yaml` and `config/wheel_models.yaml`. 
Feel free to change parameters directly in this config file, or to make a copy and adjust the launch file to load the new file.

#### Network interface

The following setting defines the network interface used by the driver:

```
platform_driver:
  ros__parameters:
    device: enp2s0
```

This setting must be adjusted to the network interface by which the KELO drives are connected via EtherCAT.

#### ROS loop rate

`ros_loop_rate` determines the loop frequency of the ROS wrapper. This affects the ROS topics subscribing and publishing rate.

```
platform_driver:
  ros__parameters:
    ros_loop_rate: 50.0
```

#### Modules

The following setting defines and configures the modules launched by kelo_tulip. 
The main module of the package is the `platform_driver`, but the package can also be extended for other devices such as grippers, power management unit, etc.
Another module included in the package is `robile_master_battery`. This module manages the communication between the main cpu with a robile master battery.

```
platform_driver:
  ros__parameters:
    modules:
      list: ["platform_driver"]
      platform_driver:
        type: platform_driver
        controller: velocity_platform_controller
```

A new module can be added to kelo_tulip by adding the module name to the list of modules in TulipMain.cpp.

#### Wheels

The controller needs to know the number of wheels and their location in the body fixed frame of the platform as well as the offset of their pivot encoder 
(the encoder value when the wheel is oriented forward). 
This information should be included in the YAML configuration file in the following manner:

```
platform_driver:
  ros__parameters:
    num_wheels: 4

    wheel0:
      model: KD105
      ethercat_number: 6
      x: 0.175
      y: 0.1605
      a: 3.14

    wheel1:
      ...
```

Please adjust the list of wheels with the correct number and location of the wheels on your platform.
Here is a brief explanation of the fields:

* `num_wheels` determines how many drives are being controlled.
* `wheel0` refers to the first wheel, starting counting with zero. 
* `model` refers to the type of KELO drive used on the platform. The supported models are KD105, KD108, KD165.
* `ethercat_number` is the EtherCAT slave number of that wheel. 
  The possible numbers can be seen from the output when kelo_tulip is launched. It will print out information about all slaves found on the EtherCAT bus.
* The values `x` and `y` are the coordinates of the wheels center according to the fixed frame of the platform in meters.
* `a` is the pivot encoder offset in rad. 

#### Controller

The controller parameters can be adjusted using these parameters:

```
platform_driver:
  ros__parameters:
    control:
      method: "pivot_steer"
      cmd_vel_timeout: 0.5
      null_space_gain: 0.3
      standstill_hold_gain: 1.0 
      
      limits:
        vel_max: [1.0, 1.0, 1.0]
        vel_min: [-1.0, -1.0, -1.0]
        acc_max: [0.5, 0.5, 0.5]
        dec_max: [1.0, 1.0, 1.0]
```
##### Method

There are two control methods supported by `method` parameter:

1. `pivot_steer`. When the driving direction changes sharply, the drive first re-orients itself before moving in the desired direction.
2. `kinematic_projection`. The drive immediately follows the ramped velocity without first adjusting its orientation.

##### Input command timeout

`cmd_vel_timeout` specifies the maximum duration for which the most recently received command from /cmd_vel or /joy remains valid.

##### Null space correction

Here are adjustable parameters for the null space correction:

* `null_space_gain` controls the strength of the internal-force correction by adjusting wheel velocities to reduce opposing forces between drive units.
* `standstill_hold_gain` controls the strength of the odometry-based position correction to compensate for unintended platform movement while stationary.

##### Limits

The velocity and acceleration limits of the controller can be set by using these parameters:

| Parameter | Format | Description                                          | Unit  |
| --------- | ------ | ---------------------------------------------------- | ----- |
| `vel_max` | `[vx, vy, va]` | Velocity limits in the positive `[x, y, yaw]` directions (positive values) | `[m/s, m/s, rad/s]`   |
| `vel_min` | `[vx, vy, va]` | Velocity limits in the negative `[x, y, yaw]` directions (negative values)  | `[m/s, m/s, rad/s]`   |
| `acc_max` | `[ax, ay, aa]` | Maximum acceleration along `[x, y, yaw]` (positive values) | `[m/s^2, m/s^2, rad/s^2]` |
| `dec_max` | `[dx, dy, da]` | Maximum deceleration (braking) along the `[x, y, yaw]` axes (positive values)  | `[m/s^2, m/s^2, rad/s^2]`  |

##### Legacy platform limits

The legacy velocity and acceleration limits remain fully supported to ensure backward compatibility for existing deployments,
though they have been superseded by the `control.limits.*` configuration above.

```
platform_driver:
  ros__parameters:
    vlin_max: 1.0
    va_max: 1.0
    vlin_acc_max: 0.5
    va_acc_max: 0.5
    vlin_dec_max: 1.0
    va_dec_max: 1.0
```

| Parameter | Description                      | Unit  |
| --------- | -------------------------------- | ----- |
| `vlin_max` | Maximum linear velocity | m/s   |
| `va_max` |  Maximum yaw velocity  | rad/s |
| `vlin_acc_max` | Maximum linear acceleration | m/s^2 |
| `va_acc_max` | Maximum yaw acceleration | rad/s^2  |
| `vlin_dec_max` | Maximum linear deceleration | m/s^2 |
| `va_dec_max` | Maximum yaw deceleration (braking) | rad/s^2  |


#### Odometry calculation methods (optional)

For the odometry calculation methods there are two parameters that can be set: 

1. `velocity_calculation_method`. Specifies how the platform velocity is calculated from the wheel velocities.
2. `pose_integration_method`. Specifies how the platform pose is calculated from the platform velocity.

```
platform_driver:
  ros__parameters:
    odometry:
      velocity_calculation_method: "weighted"
      pose_integration_method: "midpoint"
```

There are two supported velocity calculation methods:

1. `simple`. All drives are weighted equally when calculating the platform velocity.
2. `weighted`. Drives farther from the center of rotation are assigned greater weight when calculating the angular velocity.

There are two supported pose integration methods:

1. `midpoint`. Calculates displacement by integrating the platform velocities using the midpoint heading angle.
2. `arc`. Calculates displacement by estimating the arc traveled based on the platform velocities.

#### Recovery (optional)

Recovery behavior can be enabled / disabled by setting these parameters:

* `enable_ethercat_recovery`. Ethercat communication recovery by re-establishing the ethercat communication. The default value is set to false.
* `enable_wheel_recovery`. KELO drive fault recovery. By setting this parameter to true, the kelo_tulip will attempt to recover KELO drive(s) in a fault state.
  The default value is set to true.

```
platform_driver:
  ros__parameters:
    enable_ethercat_recovery: false
    enable_wheel_recovery: true
```

### ROS interfaces

The kelo_tulip software uses ROS as its middleware it has several subscribers and publishers.

#### Subscribers

Here is the list of subscribers:

##### /cmd_vel

This topic accepts [`geometry_msgs/Twist`](https://docs.ros2.org/foxy/api/geometry_msgs/msg/Twist.html) messages. 
Any motion software that creates a velocity vector for the platform and publishes `geometry_msgs/Twist` messages to the `cmd_vel` topic can be used. 
The ROS package [`Nav2`](https://github.com/ros-navigation/navigation2) is an example that conforms to that.

##### /joy

By sending messages to the `/joy` topic the platform can be moved by a joypad. 
The [`joy` ROS package](http://wiki.ros.org/joy) can be used to send these messages via joypad. 
In the function `joyCallback()` in `PlatformDriverROS.cpp` is a simple translation between joystick input and platform velocity command.

Note: For safety reasons joystick messages are only considered if the `RB` button on the joypad is pressed, resp. the joy button with index 5 is active. 
This makes it also possible to run it in parallel with other packages that already process joystick input, overriding their input as long as the `RB` button keeps being pressed.


##### /platform_driver/reset

This topic data type is [`std_msgs/Empty`](https://docs.ros2.org/foxy/api/std_msgs/msg/Empty.html).
It needs to be published to reset the error code published on /platform_driver/error topic and to recover the drives state machine from permanent failure state.

##### /platform_driver/wheels_enable

This topic can be used to manually enable or disable the drives. It is in the form of [`std_msgs/Int32MultiArray`](https://docs.ros2.org/foxy/api/std_msgs/msg/Int32MultiArray.html).
The dimension of the array must match the number of drives. Sending `1` will enable the drive while sending `0` will disable it.

#### Publishers

Here is the list of publishers:

##### /odom and /tf

On the topic `/odom` odometry data in form of [`nav_msgs/Odometry`](https://docs.ros2.org/foxy/api/nav_msgs/msg/Odometry.html) are published.
Each time the program is started, the position is reset to the origin.

The same odometry data is published also on the topic `/tf` in the form of tf transform from the frame `base_link` to `odom`.

##### /platform_driver/status

On this topic an integer representing status information about the controller is published periodically in form of [`std_msgs::Int32`](https://docs.ros2.org/foxy/api/std_msgs/msg/Int32.html) messages. 
The single bits of the number have the following meaning:

| Bit       | Description                                                                                                                             |
|-----------------------|-------------------------------------------------------------------------------------------------------------------------------------|
| 0x0001    | Status OK, EtherCAT communication and all drives are working properly.
| 0x0100    | An unspecified error occured.
| 0x0200    | Error detected in EtherCAT communcation because of wrong WKC value. Might be temporary communication loss or power off of one wheel.
| 0x0400    | Timestamp of one KELO Drive did not increase as expected, probably it stopped communicating.
| 0x0800    | One KELO Drive did not have the expected status bits set, probably it got deactivated for some reasons.

##### /platform_driver/error

This topic is in the form of [`std_msgs::Int32`](https://docs.ros2.org/foxy/api/std_msgs/msg/Int32.html).
It publishes the latest latched error status of the drive. When there is an error this topic will keep publishing until the /platform_driver/reset topic is received.


##### /platform_driver/wheels_input

This topic contains the raw sensor data of the drives using a custom ROS topic [`kelo_tulip/KeloDrivesInput`](https://github.com/kelo-robotics/kelo_tulip/blob/ros2-develop/msg/KeloDriveInput.msg).


### Velocity controller

kelo_tulip includes a simple velocity controller to demonstrate the general principle how to command wheel velocities. 
It considers velocity and acceleration limits for the platform. 
Being velocity based it does not allow for the compliant motion of the platform. 
It is rather meant as a guideline how own controllers can be developed. 
The controller itself is implemented as a C++ class and does not have any dependencies on ROS. 

The concept of this simple controller is as follows. 
For each drive a target velocity is computed that depends on the desired velocity for the whole platform and the mounting position of the drive on the platform. 
The velocity of the individual wheel determines which pivot angle it should have. 
This pivot angle must be achieved by rotating the wheel around its center. 
This can be done by moving the left and right hubwheel with the same speed in opposite directions; 
similar to like a robot with differential drive would rotate around its center. 
In addition the linear motion of the drive can be achieved by giving the left and right hubwheel the same speed in the same direction. 
Just overlaying both parts, speeds in opposite direction for pivot-rotation and speeds in same direction for linear motion, 
will lead to the desired overall motion of the platform.

The crucial part here is that each drive is handled on its own, separately from the others. 
This makes the whole approach very modular and does not cause any issues when more wheels are added or their mounting locations are changed. 
A flaw of this simple approach is the tendency to give already a forward motion if the wheels do not point yet into the correct orientation. 
If different wheels then start to move into different directions, the result on the platform can be very suboptimal. 
One possible solution is to delay giving forward velocities until all wheels are oriented more or less correctly. 
This can increase the stability of the motion, but also make maneuvers slower, and for the sake of simplicitiy was not done in the provided example controller.

The controller can be found in the file `src/VelocityPlatformController.cpp`. The main functions are the following:

#### VelocityPlatformController()

The constructor initializes several variables, there are in particular:

- `platform_target_vel_`: A struct with `x`, `y`, and `a` members to set the target values as requested by the external application
- `platform_ramped_vel_`: A struct with `x`, `y`, and `a` members to set velocities that acceleration limits into account
- `platform_limits_`: A struct with minimum and maximal settings for velocity, acceleration and deceleration

#### setPlatformTargetVelocity()

Called to set the desired platform velocity in x, y, and rotational direction.

#### initialise()

This function is called with a configuration setting for each wheel, in particular containing the location of each wheel in the platform's coordinate center.

#### calculatePlatformRampedVelocities()

This function ramps up or down the current velocity setpoints according to the acceleration limits and the platform's target velocities. 
Each dimension is considered separately from the others.


#### calculateWheelTargetVelocityPivotSteer()

This is the main function that computes the setpoint for the left and right hub wheels of each drive when control method is set to `pivot_steer`. 
It must be called once for each drive at each step. The computation consists of the following main steps:

1. Determine the center point between the left and right hub wheel relative to the platform center.
2. Calculate the target velocity at the center point.
3. Calculate the target pivot angle based on the target velocity at the center point.
4. Apply a simple P-controller to minimize the error between measured pivot angle and target pivot angle.
5. Calculate the resulting velocity of each hub wheel based on the pivot-controller result and the target velocity of the drive.

The result is the setpoints for the left and right hubwheel, which can then be sent to the real KELO drive.


#### calculateWheelTargetVelocityKinematicProjection()

This is the main function that computes the setpoint for the left and right hub wheels of each drive when control method is set to `kinematic_projection`. 
It must be called once for each drive at each step. The computation consists of the following main steps:

1. Calculate the target velocity at each drive's pivot position.
2. Decompose the target velocity into longitudinal and lateral components relative to the drive's pivot direction.
3. Apply damping to the lateral component.
4. Calculate the resulting velocity of each hub wheel based on the longitudinal and lateral components

The result is the setpoints for the left and right hubwheel, which can then be sent to the real KELO drive.












