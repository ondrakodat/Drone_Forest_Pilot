# Hardware requirements

The first implementation and acceptance tests target simulation. Select
physical components after profiling simulated workloads and validating the
navigation and safety interfaces.

| Component | Evidence needed for selection |
| --- | --- |
| Flight controller | A supported PX4 board and firmware version, compatible transport, and documented failsafes and manual override. |
| Companion computer | Support for the selected ROS 2 environment, sensor bandwidth, and enough CPU, memory, power and thermal margin under measured load. |
| Camera or depth sensor | Measured range, field of view, invalid-return behavior, timestamp characteristics and calibration support. |
| IMU and optional LiDAR | Measured noise and timing, compatible drivers and known mounting transforms. |
| Airframe and power | Measured dimensions, payload, centre of gravity, power consumption and flight duration for the selected components. |

Validate time synchronization, calibration, loss-of-link behavior and manual
override with hardware-in-the-loop before controlled physical tests. The
deployed configuration must define its own response for each vehicle mode
and document the evidence from those tests.
