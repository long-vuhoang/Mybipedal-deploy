# Tutorials

## Module Data Flow

![data_pipe](data_pipe.png "data_pipe")

## Parameter Configuration

The [configuration file](/src/install/linux/bin/cfg/mybipedal_cfg.yaml) contains all the parameter configurations for AimRT and three modules.
For details, please refer to the [AimRT Configuration Guide](https://docs.aimrt.org/tutorials/index.html#id3) as well as the detailed descriptions of each module.

## Module Descriptions

- [Inference & Simulation - RL Control Module](rl_control_module/rl_control_module.md)

- [Joint Driver - Joint Driver Module](Joint_driver_module/joint_driver_module.md)

- [Joystick Control Driver - Joy Stick Module](Joy_stick_module/joy_stick_module.md)

## Communicate with Native ROS2

Communication with native ROS2 nodes is enabled by mounting ROS2-backend Channels/RPCs. Examples of the native ROS2 publisher and client are provided in the assistant directory. After launching the AimRT process, developers can observe communication between the publisher and client by starting an example process of a native ROS2 publisher or client.

Please note that before launching the AimRT process or the example processes of a native ROS2 publisher or client, please source the ROS2 protocol in the current command-line window:

```bash
source ./install/ros2_setup.sh
```

For details on the configuration and usage of ROS2 plugins, refer to [ROS2 Plugins](https://docs.aimrt.org/tutorials/plugins/ros2_plugin.html).
