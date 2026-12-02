# Hardware requirements

The first implementation and acceptance tests target simulation. Select
physical components after profiling simulated workloads and validating the
navigation and safety interfaces.

| Component | Evidence needed for selection |
| --- | --- |
| Flight controller | The Holybro Pixhawk 6C and 6X are candidates documented for PX4 v1.18. Match firmware, DDS message definitions and transport to the specific board revision. Verify link-loss behavior on the bench. |
| Companion computer | Run Ubuntu 24.04 and ROS 2 Jazzy. Profile sensor throughput, planner latency, cooling and memory under simultaneous camera, mapping and watchdog load. Select the computer after measuring that load. |
| Sensor interfaces | Use acquisition-stamped ROS 2 `Image` and `CameraInfo` for RGB/depth, `Imu` for inertial data, and `PointCloud2` for LiDAR. Record data rates, driver time bases, measured range, invalid returns and device transport for the selected models. |
| Power | Budget the continuous and peak loads of the autopilot, companion, sensors and radios. Check supply voltage and logic levels against board documentation. Measure voltage sag and brownout behavior at peak load. |
| Mounting | Measure the installed sensor transforms and vehicle envelope. Keep the field of view clear, secure cables, and evaluate vibration and cooling with the installed payload and centre of gravity. |
| Calibration | Record camera intrinsics and depth scale, sensor-to-body transforms, clock offsets and uncertainty. Recheck calibration and clock alignment after changing a sensor, mount or driver. |
| Manual override | Give the pilot a mode change independent of the companion computer. In hardware-in-the-loop, verify that override stops Offboard output and that the autopilot handles companion or radio link loss as configured. |

Validate time synchronization, calibration, loss-of-link behavior and manual
override with hardware-in-the-loop before controlled physical tests. The
deployed configuration must define its own response for each vehicle mode
and document the evidence from those tests.

The two boards are hardware candidates. ForestPilot's flight command profile
currently targets the isolated X500 simulation. Hardware bringup uses input
monitoring and remains a separate verification step.

- [PX4 Pixhawk 6C board guide](https://docs.px4.io/v1.18/en/flight_controller/pixhawk6c)
- [PX4 Pixhawk 6X board guide](https://docs.px4.io/v1.18/en/flight_controller/pixhawk6x)
- [PX4 companion integration and electrical interfaces](https://docs.px4.io/v1.18/en/companion_computer/pixhawk_companion)
