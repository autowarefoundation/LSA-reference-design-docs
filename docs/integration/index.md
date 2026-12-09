# Integration

This section describes how to deploy Autoware on the ECU of the campus shuttle and how to set up the sensors.

## Deployment workflow

<div class="aw-steps" markdown>

1. **[Getting started](getting-started/index.md):** prepare the base system.
2. **Configure the ECU:** [x86-64 ECUs](x86-64-ecu/index.md) for Intel and AMD systems, or [ARM ECUs](arm-ecu/index.md) for NVIDIA Jetson platforms.
3. **[Sensors](sensors/index.md):** set up the network interfaces, the LiDARs, the cameras, the CAN bus, the GNSS/IMU, and the time synchronization.
4. **Calibrate and map:** [calibrate the sensors](#sensor-calibration), and [make the maps](#maps) of the routes.
5. **[Middleware](../software/middleware/index.md):** set up the ROS 2 middleware.
6. **Safety island:** for driverless service, connect the [safety island](../platform/safety-island.md) between the HPC and the drive-by-wire system. Follow its [getting started guide](https://github.com/autowarefoundation/L4SafetyIsland_Implementation/blob/main/docs/getting-started.md).

</div>

You can install Autoware natively for the best performance, or in a container for a reproducible environment. Containers are recommended on ARM ECUs.

## Optional topics

- [Workflow customization](workflow-customization/index.md): customize the deployment with Ansible and Docker.
- [Debian package creation](package-creation/index.md): make Debian packages for an easy deployment.

## Sensor calibration

Calibrate the sensors after you mount them, and again after you move one. Record the results in the sensor kit description of the shuttle.

| Calibration         | Method                                                                                                                  |
| ------------------- | ----------------------------------------------------------------------------------------------------------------------- |
| LiDAR to the vehicle | [Ground and LiDAR calibration](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-vehicle-and-sensor-model/calibrating-sensors/ground-lidar-calibration/) for the height, the roll, and the pitch. Measure the other values. |
| LiDAR to LiDAR      | [Manual extrinsic calibration](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-vehicle-and-sensor-model/calibrating-sensors/extrinsic-manual-calibration/), then check the overlap of the point clouds |
| LiDAR to camera     | [LiDAR and camera calibration](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-vehicle-and-sensor-model/calibrating-sensors/lidar-camera-calibration/), after the intrinsic calibration of each camera |
| LiDAR to IMU        | [LiDAR and IMU calibration](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-vehicle-and-sensor-model/calibrating-sensors/lidar-imu-calibration/) |
| Vehicle actuation   | If the vehicle takes pedal commands, make the acceleration and brake maps with `accel_brake_map_calibrator`. |

## Time synchronization and timing budget

All sensors and computers use one clock:

- The GNSS receiver gives the time to the main ECU with its PPS signal.
- The main ECU is the PTP grandmaster for the LiDARs, the cameras, and the other computers, with `ptp4l` and `phc2sys`.
- Sensors without PTP get their time stamp from the driver on the ECU. Measure their delay and correct it.

The time from a sensor measurement to the command of the vehicle must stay below 200 ms:

{{ diagram("images/timing-budget.svg", "The timing budget from a sensor measurement to the vehicle command.") }}

The [stop margin](../software/index.md#parameters) of the obstacle stop includes the distance that the shuttle moves in this time.

With a [safety island](../platform/safety-island.md#timing), the island has its own, shorter budget: it detects a hung HPC in 30 ms or less and reacts in 70 ms or less. The safety island and the HPC must share the same time base, because the island rejects stale messages by their age.

## Maps

Each route needs a point cloud map and a Lanelet2 map:

1. Record the LiDAR, the IMU, and the GNSS data on the route.
2. Make the point cloud map with an [open-source SLAM](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-maps/open-source-slam/), and [preprocess it](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-maps/pointcloud-map-pre-processing/). Use the MGRS projection, or [convert a UTM map](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-maps/converting-utm-to-mgrs-map/).
3. [Draw the Lanelet2 map](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-maps/creating-vector-map/) on the point cloud map. Add the crosswalks, the stop lines, the traffic lights, the speed bumps, and the speed limits of the lanes.
4. Check the Lanelet2 map with `autoware_lanelet2_map_validator`, then drive the route in the planning simulation.

Update the maps when the campus changes, for example after construction. See the [creating maps](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-maps/) tutorial.

## Resources of each variant

| Variant | Minimum ECU                                         | Notes                                                                 |
| ------- | --------------------------------------------------- | --------------------------------------------------------------------- |
| A       | NVIDIA Jetson AGX Orin 32 GB, or an x86-64 ECU with an NVIDIA GPU of 8 GB | CenterPoint and the traffic light models run on the GPU with TensorRT. |
| B       | NVIDIA Jetson AGX Orin 64 GB, or an x86-64 ECU with an NVIDIA GPU of 12 GB | The Diffusion Planner and the rule-based planner run at the same time. The Diffusion Planner also runs on the GPU.                    |

These values are starting points. Measure the CPU, the GPU, the memory, and the power of each variant in the [evaluation](../evaluation/index.md).
