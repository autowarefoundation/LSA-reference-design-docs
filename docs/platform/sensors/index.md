# Sensors

This section lists the sensors that the community tested on low-speed vehicles. For the sensors of the reference platform and their positions, see [Platform](../index.md#reference-platform). For the setup of each sensor, see [Sensors](../../integration/sensors/index.md) in the Integration section.

## Sensors of the reference platform

| Role              | Sensor                                         | Connection       | Used by                          |
| ----------------- | ---------------------------------------------- | ---------------- | -------------------------------- |
| Main LiDAR        | A 360 degree LiDAR with 64 channels, for example the Ouster OS1-64 | Ethernet | Autoware: NDT and object detection |
| Near-range LiDARs | Two wide field-of-view LiDARs, at the front and the rear | Ethernet | Autoware: blind spots and driving backward |
| Cameras           | One front camera, and two optional side cameras | GMSL             | Autoware: traffic lights and road users |
| GNSS/IMU          | RTK GNSS with two antennas, and an IMU         | USB, serial, or Ethernet | Autoware: initial pose, and the EKF |
| Island sensors    | A forward camera, five ultrasonic sensors, and an IMU/GNSS | See [Safety island](../safety-island.md) | Safety island |

## How to select a sensor

- **ROS 2 driver.** Prefer a sensor that [Nebula](https://github.com/tier4/nebula) supports, because Autoware uses Nebula for its sample sensor kits.
- **Tested with Autoware.** The tables mark the sensors that community members tested with Autoware.
- **Time synchronization.** The sensor must support PTP, or the driver must give an accurate time stamp. See [Time synchronization and timing budget](../../integration/index.md#time-synchronization-and-timing-budget).
- **Field of view.** The main LiDAR needs 360 degrees for NDT. The near-range LiDARs need a wide vertical field of view, so that they see the ground next to the shuttle.
- **Operating domain.** Check the range, the temperature range, and the protection class (IP rating) against the [operating domain](../../operating-domain/index.md).

## Sensor catalog

The [reference hardware](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/reference-hw/) of the Autoware documentation lists the sensors that have a ROS 2 driver, for example the [LiDARs](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/reference-hw/lidars/), the cameras, the radars, and the GNSS/IMU.
