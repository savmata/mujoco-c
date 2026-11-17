# Readme for anything interbotix arm related

## Known Problems

### Gazebo Classic Crash

When trying to launch the arm with a gazebo classic simulation (as intended by interbotix, see: <https://docs.trossenrobotics.com/interbotix_xsarms_docs/ros2_packages/simulation_configuration.html>)
the launch may fail. This is due to the gazebo setup not being sourced. If this happens, try this in your workspace:

`. /usr/share/gazebo/setup.sh`

### Python Version mismatch

ROS2 galactic geochelone (the ros2 version required by the interbotix python-ros API) requires python version 3.8 (Source: <https://docs.ros.org/en/kilted/Releases/Release-Galactic-Geochelone.html#supported-platforms>). Currently no easy fix for this.

Problem aktuell: ROS2 galactic verlangt python 3.8. Interbotix ROS2 interface verlangt ROS2 galactic ODER humble (humble verlangt ubuntu linux 22.04. Humble hawksbill jedoch funktionert aber mit python 3.10.4 <https://docs.ros.org/en/kilted/Releases/Release-Humble-Hawksbill.html#supported-platforms> . Wechsel zu ubuntu 22.04 und ROS2 humble könnte aufwendig sein, möglicherweise neue fehler aufbringen, jedoch aber das python mismatch problem lösen, da ros2 humble und lingua franca mit python 3.10 laufen. Das würde theoretisch den workaround obsolet machen. Ubuntu auf dem jetson ist jedoch abhängig von dem jetpack(L4T r35.1 / JetPack 5.x). Kein einfaches upgrade, sondern ein kompletter reflash mit festplatten wipe -> aufwändig) (aktuell r35 -> r36.5.2 ,NVIDIA Jetson Linux 36.5.2 <https://developer.nvidia.com/embedded/jetson-linux-r3652>)

## Leader-follower controller

`TwoArmController.lf` runs two arms with a configurable leader:

```sh
lfc TwoArmController.lf -o gen
python3 gen/src-gen/TwoArmController/TwoArmController.py
```

The `leader_is_left` parameter selects which arm is the leader. The
`LeaderFollowerCoordinator` forwards the leader's measured joint positions,
not its planned goals, to the follower. The follower then plans toward those
sensor values for all six arm joints.

The leader is passive: LF only reads its `joint_states` and never publishes
commands to it, so it can be moved by hand or with `ros2 topic pub` without
being overwritten. An arm is passive if `arm_is_a == leader_is_a`.

The ROS2 bridge subscribes to `/<robot_name>/joint_states`. It receives
messages in a background thread (so the newest sample is always the one read),
accepts messages with no velocity array and normalizes namespaced joint names
such as `left/waist`. Each read also returns the sample's `seq`, `header.stamp`
and receive time.

## Virtual Object Controller

We want to have a virtual object that moves inside the robotic arms world space and publishes its position to a ROS2 topic. This should represent another robotic worker in the same workspace, which the robotic arm is tasked to follow (if its possible and not outside of the robotic arms reach).

The published position of the virtual object can then be subscribed to by the rclpy_bridge and used to generate motion goals for the robotic arm to follow. Another high level coordinator needs to be added for generating the motion goals based on absolute positions in the coordinate system of the robotic arm. Since the leader-follower controller only works with joint positions (since its purpose is to accurately mimic the leaders motion), this coordinator cannot simply be applied to this use case. 

TODO: 
- Add a high level coordinator that generates motion goals for the robotic arm based on the virtual objects position in the robotic arms world space. This coordinator should be able to generate motion goals for the robotic arm to follow the virtual object, while also considering the robotic arms reach.
- Add to the rlcpy_bridge the ability to subscribe to the virtual objects position and forward it to the high level coordinator for motion goal generation.
- Implement a trajectory for the virtual object as described in the `virtual_object.py` file. The trajectory should be adjustable by inputting a start location, end location and total travel time. The virtual object should then move along the generated trajectory and publish its position to the ROS2 topic.

## Useful Commands

For manually sending motion goals to a robot arm via ros2 topics (adjust the name parameter and the path in the ros2 call to the corresponding arm name):
ros2 topic pub --rate 10 /left/commands/joint_group interbotix_xs_msgs/msg/JointGroupCommand '{name: arm, cmd: [0.5, 0.0, 0.0, 0.0, 0.0, 0.0,0.0]}'

## Things to consider going forward

- Simulated arm is heavily constrained regarding the motion and control types. See "install/interbotix_xs_sdk/lib/interbotix_xs_sdk/xs_sdk_sim.py" docstrings. For example only profile type permitted is time-based. Default value for every motion is set to 2000ms per motion.
- Real hardware is constrained by latency timer settings for the used usb bus. See <https://docs.robotis.com/docs/parts/interface/u2d2/#usb-latency-setting> for reference.
