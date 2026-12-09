# Platform

This section describes the vehicle, the compute, the sensors, and the actuation of the campus shuttle.

## Reference platform

The reference platform is the campus configuration. It balances cost and capability for outdoor paved routes with pedestrians.

| Component  | Choice                         | Rationale                                       |
| ---------- | ------------------------------ | ----------------------------------------------- |
| Vehicle    | Reference chassis, 3.5 m long  | See [Vehicle](vehicle/index.md).                |
| ECU        | NVIDIA Jetson AGX Orin 32/64 GB | 275 TOPS, 15 to 60 W, proven Autoware support   |
| LiDAR      | Ouster OS1-64                  | 120 m range, 64 channels, reliable ROS 2 driver |
| Cameras    | 1 front camera, and 2 optional side cameras | Traffic lights, and the classification of road users |
| GNSS       | Dual-antenna RTK GNSS          | Centimeter-level position and heading           |
| IMU        | Integrated or standalone       | Motion estimation and sensor fusion             |
| Near-range LiDARs | 2 wide field-of-view LiDARs, at the front and the rear | Blind spots near the shuttle, and rear detection for driving backward |
| Drive-by-wire | Velocity and steering angle commands over CAN | See [Drive-by-wire](#drive-by-wire). |
| Safety island | NXP S32Z2, with a forward camera, 5 ultrasonic sensors, and an IMU/GNSS | Fallback when the HPC fails. Required for driverless service. See [Safety island](safety-island.md). |

Variant B uses the same platform. Its Diffusion Planner also needs the GPU of the ECU.

## Sensor positions

{{ diagram("images/sensor-layout.svg", "The sensors of the reference platform and their fields of view, seen from above.") }}

| Sensor            | Position                                     | Field of view and purpose                                                              |
| ----------------- | -------------------------------------------- | -------------------------------------------------------------------------------------- |
| Main LiDAR        | The center of the roof                       | 360 degrees. Localization with NDT, and object detection up to 50 m or more.           |
| Near-range LiDARs | The front and the rear, about 0.5 to 1 m high | 180 degrees or more each. The area next to the shuttle, which the main LiDAR cannot see, and the area behind it. |
| Front camera      | Behind the windshield, at the top             | 60 to 90 degrees. Traffic lights and road users in front.                              |
| Side cameras      | The left and the right of the roof            | 120 degrees or more. Pedestrians and cyclists at the sides. Optional.                  |
| GNSS antennas     | The roof, 1 m or more apart                   | The position and the heading                                                           |
| IMU               | Near the center of the rear axle              | The angular velocity and the acceleration                                              |

Record the position of each sensor in the sensor kit description, and calibrate it. See [Integration](../integration/index.md).

## Drive-by-wire

Autoware sends its commands to the vehicle through a vehicle interface package. For how to make one, see [Creating a vehicle interface](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-vehicle-interface-package/vehicle-interface/). The campus shuttle uses the type A interface: the drive-by-wire system takes a target velocity or acceleration and a target steering angle.

| Requirement             | Value                                                                                                 |
| ----------------------- | ----------------------------------------------------------------------------------------------------- |
| Bus                     | CAN, with [`ros2_socketcan`](https://github.com/autowarefoundation/ros2_socketcan). CAN FD when a [safety island](safety-island.md) sends the commands. |
| Longitudinal command    | Target velocity and acceleration, from 0 to the maximum speed. The shuttle can also hold a stop.      |
| Lateral command         | Target steering tire angle, and optionally the steering rate                                          |
| Other commands          | Gear (drive, reverse, park), turn indicators, hazard lights, and doors                                |
| Status reports          | Velocity, steering tire angle, gear, control mode (manual or autonomous), turn indicators, hazard lights, and doors, at 50 Hz or more |
| Command rate            | 30 Hz or more. The control of Autoware runs at 30 Hz by default.                                       |
| Command timeout         | The vehicle stops safely when it gets no command for 0.5 s.                                           |
| Manual override         | The brake pedal, the steering wheel, and the emergency stop button override Autoware at any time. The control mode report changes to manual. |
| Limits                  | The drive-by-wire system limits the speed, the acceleration, the steering angle, and the steering rate. It does not depend on Autoware for these limits. |

Find the limits of the vehicle before you tune the controllers: the lowest speed that it can hold, the delay of the brake, and the steering range on each side. The [NTU golf cart](../software/index.md#reference-implementation-ntu-golf-cart) shows why: its vehicle control unit does not drive slower than 0.8 m/s, and its right steering stops at about 22 degrees.

## Electrical and electronic architecture

{{ diagram("images/eea.svg", "The electrical and electronic architecture of the campus shuttle.") }}

For the links and the buses, see [Vehicle](vehicle/index.md#electrical-and-electronic-architecture).

## Safety island

The [safety island](safety-island.md) is a separate safety controller between Autoware and the drive-by-wire system. It checks the commands of Autoware, and it takes the control when Autoware fails. The campus shuttle uses the Least-Cost branch of the [L4 Safety Island for Autoware](https://github.com/autowarefoundation/L4SafetyIsland_Implementation), on an NXP S32Z2.

## Vehicle

The [reference chassis](vehicle/index.md) is 3.5 m long and 1.5 m wide, and carries a payload of 500 to 1000 kg. Its maximum speed is below 20 km/h. The page also shows the electrical and electronic architecture.

## Compute

Choose the ECU type by the needs of the variant:

- ARM ECUs: high power efficiency, integrated GPU and DLA accelerators, and a compact size. See [ARM ECUs](compute/arm/index.md).
- x86-64 ECUs: more compute for perception, and easier software compatibility. See [x86-64 ECUs](compute/x86-64/index.md).

For the x86-64 ECUs, these configurations are typical:

| Configuration    | CPU                                   | RAM           | GPU                    | Storage              |
| ---------------- | ------------------------------------- | ------------- | ---------------------- | -------------------- |
| High performance | Intel Core i9-13900K or AMD Ryzen 9 7950X | 64 GB DDR5 | NVIDIA RTX 4090 or RTX A6000 | 1 TB NVMe SSD |
| Standard         | Intel Core i7-12700K or AMD Ryzen 7 7700X | 32 GB      | NVIDIA RTX 3080 or RTX A4000 | 512 GB NVMe SSD |
| Minimum          | Intel Core i5-12600K or AMD Ryzen 5 5600X | 16 GB DDR4 | NVIDIA RTX 3060 or T1000     | 256 GB SSD    |

For a vehicle, use an industrial or vehicle-grade computer, for example the Neousys Nuvo-8108GC, the Advantech MIC-770, or the Crystal Group RS363S.

## Sensors

The [Sensors](sensors/index.md) page lists the sensors that the community tested for low-speed vehicles. For the setup of each sensor, see [Sensors](../integration/sensors/index.md) in the Integration section.

## Other platform options

For the high-performance, budget, and compact configurations, and for the selection tables of ECUs, LiDARs, and localization methods, see [Platform options](options.md).
