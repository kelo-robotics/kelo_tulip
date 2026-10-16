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

The default launch file in `kelo_tulip/launch/example.launch.py` loads the YAML configuration from `config/example.yaml`. 
Feel free to change parameters directly in this config file, or to make a copy and adjust the launch file to load the new file.

#### Network interface

The following setting defines the network interface used by the driver:

```
platform_driver:
  ros__parameters:
    device: enp2s0
```

This setting must be adjusted to the network interface by which the KELO drives are connected via EtherCAT.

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

* `wheel0` refers to the first wheel, starting counting with zero. 
* `model` refers to the type of KELO drive used on the platform. The supported models are KD105, KD108, KD165.
* `ethercat_number` is the EtherCAT slave number of that wheel. 
  The possible numbers can be seen from the output when kelo_tulip is launched. It will print out information about all slaves found on the EtherCAT bus.
* The values `x` and `y` are the coordinates of the wheels center according to the fixed frame of the platform in meters.
* `a` is the pivot encoder offset in rad. 

#### Controller Limits

The velocity and acceleration limits of the controller can be set by using these parameters:

```
platform_driver:
  ros__parameters:
    control:
      limits:
        vel:
          max:
            x: 1.2
            y: 1.2
            a: 1.2
          min:
            x: -1.2
            y: -1.2
            a: -1.2
        acc:
          max:
            x: 0.5
            y: 0.5
            a: 0.5
        dec:
          max:
            x: -1.0
            y: -1.0
            a: -1.0
```

| Parameter   | Description                                          | Unit  |
| ----------- | ---------------------------------------------------- | ----- |
| `vel.max.x` | Maximum linear velocity in the positive x direction  | m/s   |
| `vel.max.y` | Maximum linear velocity in the positive y direction  | m/s   |
| `vel.max.a` | Maximum angular velocity in the positive direction about the z-axis | rad/s |
| `vel.min.x` | Maximum linear velocity in the negative x direction  | m/s   |
| `vel.min.y` | Maximum linear velocity in the negative y direction  | m/s   |
| `vel.min.a` | Maximum angular velocity in the negative direction about the z-axis | rad/s |
| ----------- | ---------------------------------------------------- | ----- |
| `acc.max.x` | Maximum linear acceleration along the x-axis         | m/s^2 |
| `acc.max.y` | Maximum linear acceleration along the y-axis         | m/s^2 |
| `acc.max.a` | Maximum angular acceleration about the z-axis        | rad/s^2 |
| ----------- | ---------------------------------------------------- | ----- |
| `dec.max.x` | Maximum linear deceleration along the x-axis         | m/s^2 |
| `dec.max.y` | Maximum linear deceleration along the y-axis         | m/s^2 |
| `dec.max.a` | Maximum angular deceleration about the z-axis        | rad/s^2 |

### ROS Interfaces

Currently the kelo_tulip software uses ROS as a middleware, subscribing resp. publishing to the following topics.

#### /cmd_vel

This topic accepts [`geometry_msgs/Twist`](https://docs.ros2.org/foxy/api/geometry_msgs/msg/Twist.html) messages. Any motion software that creates a velocity vector for the platform and publishes `geometry_msgs/Twist` messages to the `cmd_vel` topic can be used. The ROS package [`Nav2`](https://github.com/ros-navigation/navigation2) is an example that conforms to that.

#### /joy

By sending messages to the `/joy` topic the platform can be moved by a joypad. The [`joy` ROS package](http://wiki.ros.org/joy) can be used to send these messages via joypad. In the function `joyCallback()` in `PlatformDriverROS.cpp` is a simple translation between joystick input and platform velocity command.

Note: For safety reasons joystick messages are only considered if the `RB` button on the joypad is pressed, resp. the joy button with index 5 is active. This makes it also possible to run it in parallel with other packages that already process joystick input, overriding their input as long as the `RB` button keeps being pressed.

#### /odom and /tf

On the topic `/odom` odometry data in form of [`nav_msgs/Odometry`](https://docs.ros2.org/foxy/api/nav_msgs/msg/Odometry.html) are published. Each time the program is started, the position is reset to the origin.

The same odometry data is published also on the topic `/tf` in the form of tf transform from the frame `base_link` to `odom`.

#### /status

On this topic an integer representing status information about the controller is published periodically in form of [`std_msgs::Int32`](https://docs.ros2.org/foxy/api/std_msgs/msg/Int32.html) messages. The single bits of the number have the following meaning:

| Bit       | Description                                                                                                                             |
|-----------------------|-------------------------------------------------------------------------------------------------------------------------------------|
| 0x0001    | Status OK, EtherCAT communication and all drives are working properly.
| 0x0100    | An unspecified error occured.
| 0x0200    | Error detected in EtherCAT communcation because of wrong WKC value. Might be temporary communication loss or power off of one wheel.
| 0x0400    | Timestamp of one KELO Drive did not increase as expected, probably it stopped communicating.
| 0x0800    | One KELO Drive did not have the expected status bits set, probably it got deactivated for some reasons.


### Velocity controller

kelo_tulip includes a simple velocity controller to demonstrate the general principle how to command wheel velocities. It considers velocity and acceleration limits for the platform. Being velocity based it does not allow for the compliant motion of the platform. It is rather meant as a guideline how own controllers can be developed. The controller itself is implemented as a C++ class and does not have any dependencies on ROS. 

The concept of this simple controller is as follows. For each drive a target velocity is computed that depends on the desired velocity for the whole platform and the mounting position of the drive on the platform. The velocity of the individual wheel determines which pivot angle it should have. This pivot angle must be achieved by rotating the wheel around its center. This can be done by moving the left and right hubwheel with the same speed in opposite directions; similar to like a robot with differential drive would rotate around its center. In addition the linear motion of the drive can be achieved by giving the left and right hubwheel the same speed in the same direction. Just overlaying both parts, speeds in opposite direction for pivot-rotation and speeds in same direction for linear motion, will lead to the desired overall motion of the platform.

The crucial part here is that each drive is handled on its own, separately from the others. This makes the whole approach very modular and does not cause any issues when more wheels are added or their mounting locations are changed. A flaw of this simple approach is the tendency to give already a forward motion if the wheels do not point yet into the correct orientation. If different wheels then start to move into different directions, the result on the platform can be very suboptimal. One possible solution is to delay giving forward velocities until all wheels are oriented more or less correctly. This can increase the stability of the motion, but also make maneuvers slower, and for the sake of simplicitiy was not done in the provided example controller.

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

This function ramps up or down the current velocity setpoints according to the acceleration limits and the platform's target velocities. Each dimension is considered separately from the others.


#### calculateWheelTargetVelocity()

This is the main function that computes the setpoint for the left and right hub wheels of each drive. It must be called once for each drive at each step. The computation consists of the following main steps:

1. Determine the x and y position of each (left and right) hub wheel relative to the platform's center.
2. Calculate the velocity this wheel unit should have at its pivot position, i.e. between the left and right hub wheel.
3. Calculate the target pivot angle based on the wheel velocity.
4. Apply a simple P-controller to minimize the error between measured pivot angle and target pivot angle.
5. Calculate the single hubwheel velocity based on the pivot-controller result and the target velcoity of the drive.

The result is the setpoints for the left and right hubwheel, which can then be sent to the real KELO drive.

















