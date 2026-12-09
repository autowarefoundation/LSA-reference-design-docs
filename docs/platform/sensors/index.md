# Sensors

This section lists the sensors that the community tested on low-speed vehicles. It also gives the sensors of the [reference platform](../index.md#reference-platform) and their positions. For the setup of each sensor, see [Sensors](../../integration/sensors/index.md) in the Integration section.

## Sensors of the reference platform

| Role              | Sensor                                         | Connection       | Used by                          |
| ----------------- | ---------------------------------------------- | ---------------- | -------------------------------- |
| Main LiDAR        | A 360 degree LiDAR with 64 channels, for example the Ouster OS1-64 | Ethernet | Autoware: NDT and object detection |
| Near-range LiDARs | Two wide field-of-view LiDARs, at the front and the rear | Ethernet | Autoware: blind spots and driving backward |
| Cameras           | One front camera, and two optional side cameras | GMSL             | Autoware: traffic lights and road users |
| GNSS/IMU          | RTK GNSS with two antennas, and an IMU         | USB, serial, or Ethernet | Autoware: initial pose, and the EKF |
| Island sensors    | A forward camera, five ultrasonic sensors, and an IMU/GNSS | See [Safety island](../safety-island.md) | Safety island |

## Sensor positions

{{ diagram("../images/sensor-layout.svg", "The sensors of the reference platform and their fields of view, seen from above.") }}

| Sensor            | Position                                     | Field of view and purpose                                                              |
| ----------------- | -------------------------------------------- | -------------------------------------------------------------------------------------- |
| Main LiDAR        | The center of the roof                       | 360 degrees. Localization with NDT, and object detection up to 50 m or more.           |
| Near-range LiDARs | The front and the rear, about 0.5 to 1 m high | 180 degrees or more each. The area next to the shuttle, which the main LiDAR cannot see, and the area behind it. |
| Front camera      | Behind the windshield, at the top             | 60 to 90 degrees. Traffic lights and road users in front.                              |
| Side cameras      | The left and the right of the roof            | 120 degrees or more. Pedestrians and cyclists at the sides. Optional.                  |
| GNSS antennas     | The roof, 1 m or more apart                   | The position and the heading                                                           |
| IMU               | Near the center of the rear axle              | The angular velocity and the acceleration                                              |

Record the position of each sensor in the sensor kit description, and calibrate it. See [Integration](../../integration/index.md).

## How to select a sensor

- **ROS 2 driver.** Prefer a sensor that [Nebula](https://github.com/tier4/nebula) supports, because Autoware uses Nebula for its sample sensor kits.
- **Tested with Autoware.** [Sensors tested on low-speed vehicles](#sensors-tested-on-low-speed-vehicles) lists the sensors that community members tested with Autoware.
- **Time synchronization.** The sensor must support PTP, or the driver must give an accurate time stamp. See [Time synchronization and timing budget](../../integration/index.md#time-synchronization-and-timing-budget).
- **Field of view.** The main LiDAR needs 360 degrees for NDT. The near-range LiDARs need a wide vertical field of view, so that they see the ground next to the shuttle.
- **Operating domain.** Check the range, the temperature range, and the protection class (IP rating) against the [operating domain](../../operating-domain/index.md).

## Sensors tested on low-speed vehicles

These sensors run with Autoware on the [NTU golf cart](../ntu-golf-cart.md), with Autoware 1.5.0 on Jetson AGX Orin computers.

| Type          | Sensor                          | Connection                  | Notes from the NTU golf cart                                                          |
| ------------- | ------------------------------- | --------------------------- | ------------------------------------------------------------------------------------- |
| LiDAR         | Velodyne VLP-32C                | Ethernet                    | The main LiDAR, for NDT localization                                                  |
| LiDAR         | Seyond Falcon                   | Ethernet                    | Time synchronized with PTP. Give it its own network interface for `ptp4l` and `phc2sys`. |
| Camera        | TIER IV GMSL camera (imx390)    | GMSL2, to the camera inputs of the Jetson | Three cameras: left, right, and rear. Name each camera by its `/dev/v4l/by-path` path, so that the order does not change. |
| Stereo camera | Stereolabs ZED X                | GMSL2                       | Its built-in IMU replaces a standalone IMU.                                           |
| GNSS          | u-blox ZED-F9P                  | USB serial                  | RTK corrections over NTRIP are optional. Name the device with a udev link.            |

The Xsens MTi IMU on CAN did not work on the cart, so it is not in this table.

## Sensor catalog

The [reference hardware](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/reference-hw/) of the Autoware documentation lists the sensors that have a ROS 2 driver, for example the [LiDARs](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/reference-hw/lidars/), the cameras, the radars, and the GNSS/IMU.
