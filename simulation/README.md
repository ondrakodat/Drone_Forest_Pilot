# ForestPilot simulation

## ROS 2 core in Gazebo

After building and sourcing the ROS 2 workspace, run the following in
separate terminals with the same ROS domain and namespace.

```bash
ros2 launch forestpilot_simulation core_world.launch.py
ros2 launch forestpilot_bringup core.launch.py profile:=simulation
```

The headless `forestpilot_core` world starts a stationary sensor rig with a
50 Hz IMU and 3D ground-truth odometry. Gazebo Harmonic supplies the clock
and samples, and `ros_gz_bridge` sends them to the ROS monitors. The rig
exercises the sensor and localization interfaces in a reproducible world.

```bash
ros2 topic list -t
ros2 topic echo --once /forestpilot/safety/status forestpilot_interfaces/msg/SafetyStatus
```

## PX4 X500 SITL

Use the X500 configuration from the repository root to start the upstream
PX4 model in the default Gazebo world.

```sh
docker run --rm -it --init --network none --env-file simulation/configs/x500.env --entrypoint px4-gazebo px4io/px4-sitl-gazebo:v1.18.0
```

The [development guide](../docs/development-environment.md#gazebo-and-px4-sitl)
has a bounded startup check for this model. Live telemetry between X500 SITL
and the ROS 2 adapter is a Phase 2 integration check.

- [PX4 Gazebo models and runtime settings](https://docs.px4.io/v1.18/en/simulation/px4_sitl_prebuilt_packages#configuration)
