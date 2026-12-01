# ADR-004 · Odometry sources and transform ownership

**Status** — Accepted for the simulation baseline and estimator interface.

## Decision

Use Gazebo ground truth as the reference odometry during simulation. Keep
the localization monitor independent of Gazebo and estimator packages. One
configured provider supplies `nav_msgs/msg/Odometry` with a continuous pose
in `odom`, body twist in `base_link`, acquisition time in the active ROS
clock domain and meaningful covariance. A tracker that estimates the pose
of its optical or LiDAR frame must apply the calibrated sensor-to-body
transform and propagate its uncertainty before supplying body odometry.
[ROS Odometry message](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg)

In simulation the monitor owns `odom → base_link` and publishes it alongside
the accepted pose and odometry at the acquisition time. With a hardware
estimator that publishes TF, the estimator owns this edge and the monitor
relays the validated messages. A later SLAM or global estimator owns
`map → odom` when it provides loop closure or absolute corrections. Keep
those corrections outside the continuous `odom → base_link` estimate.
[ROS mobile platform frames](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)

Select the provider at launch using `odometry_topic`. For a wall-clock
estimator publishing the standard filtered odometry topic, use this launch
command on its ROS graph.

```bash
ros2 launch forestpilot_bringup core.launch.py profile:=hardware odometry_topic:=/odometry/filtered
```

Set `odom_frame`, `base_frame`, freshness bounds and `publish_tf` in the
chosen profile when an adapter requires different settings. The monitor
reports accepted acquisition age and invalid or missing input through
`health/localization`. Estimators must expose tracking loss by withholding
unusable odometry and can also publish their own diagnostics. A fresh stamp
indicates that the provider is publishing and that the message passed the
monitor's checks. Estimator accuracy and tracking confidence require
separate validation.

## Estimator integration points

| Source | Inputs and frame interface |
| --- | --- |
| Visual odometry | Consume images with camera calibration and a known optical-to-body transform. Convert metric visual odometry into continuous body odometry. A monocular source needs a metric scale reference. |
| Visual-inertial odometry | Time-align calibrated camera images and IMU acquisitions. Feed continuous body odometry with covariance through the same provider topic. |
| LiDAR-inertial odometry | Preserve raw scan timing and the calibrated LiDAR-to-IMU transform. Feed the deskewed continuous estimate as body odometry. |
| SLAM | Publish the continuous local estimate on the provider topic and place loop-closure corrections on `map → odom`. |
| `robot_localization` | Configure 3D EKF or UKF inputs with compatible covariances. Use `world_frame: odom` for local fusion and route its `odometry/filtered` stream to the monitor. |

## Candidate evaluation

| Candidate | Fit for the current stack |
| --- | --- |
| ORB-SLAM3 | Supports visual, visual-inertial and RGB-D modes. Upstream ROS examples target Melodic on Ubuntu 18.04. A Jazzy integration needs an adapter and calibrated inputs. The upstream library uses GPLv3. [Upstream project](https://github.com/UZ-SLAMLab/ORB_SLAM3) |
| RTAB-Map | Jazzy releases include odometry, synchronization and SLAM nodes. The existing camera streams have different sizes and fields of view. A camera trial needs calibrated, registered and synchronized RGB-D input. [Jazzy distribution](https://raw.githubusercontent.com/ros/rosdistro/master/jazzy/distribution.yaml) · [ROS integration](https://github.com/introlab/rtabmap_ros) |
| FAST-LIO2 | The upstream ROS 2 branch accepts LiDAR and IMU and documents the importance of per-point time for motion compensation. A trial needs compatible raw scan timing and measured extrinsics. The Phase 3 `sensors/points` contract carries XYZ and a scan stamp. [Upstream ROS 2 branch](https://github.com/hku-mars/FAST_LIO/tree/ROS2) |
| `robot_localization` | The Jazzy configuration supports 3D fusion of ROS pose, twist, IMU and odometry. It can fuse estimates from the candidates above when their stream conventions and covariances are defined. [Jazzy EKF configuration](https://github.com/cra-ros-pkg/robot_localization/blob/jazzy-devel/params/ekf.yaml) |

This comparison covers upstream interfaces and integration requirements.
Keep the ground-truth baseline until an estimator is evaluated on the same
trajectories. Compare position and heading error, tracking loss, time to
recover, covariance, and end-to-end delay under lighting, occlusion and
sensor dropout. Use the same acquisition timestamps for the estimate and
reference when scoring error. A stationary startup check establishes the
ROS wiring and visualization only.
