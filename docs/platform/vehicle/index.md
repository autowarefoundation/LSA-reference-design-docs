# Vehicle

This page describes the reference chassis of the campus shuttle, and the requirements of its drive-by-wire system.

## Specification

* Dimension:

|                  | Reference Design  |               |
| ---------------- | ----------------- |-------------- |
|                  | Wheel base (mm)   | Dimension (mm)|
| Length           | 2500              | 3500          |
| Height           |                   | 2500          |
| Width            |                   | 1500          |

* Power Train

|                  | Reference Design  |
| ---------------- | ----------------- |
| Battery Capacity | 22 kWh            |
| Range            | 200 km            |
| Voltage          | 96 V              |

* Steering (two-wheel steering, with four-wheel steering as an option)

|                  | Reference Design  |
| ---------------- | ----------------- |
| 2 Wheel          | V                 |
| 4 Wheel          | Optional          |

* Others

|                  | Reference Design  |
| ---------------- | ----------------- |
| Speed            | Less than 20 km/h. Autoware limits it to 15 km/h. |
| Payload          | 500 to 1000 kg    |
| Turn radius      | 4 m or more       |
| Slope            | 20 degrees        |

## Drive-by-wire

Autoware sends its commands to the vehicle through a vehicle interface package. For how to make one, see [Creating a vehicle interface](https://autowarefoundation.github.io/autoware-documentation/main/tutorials/integrating-autoware/creating-vehicle-interface-package/vehicle-interface/). The campus shuttle uses the type A interface: the drive-by-wire system takes a target velocity or acceleration and a target steering angle.

| Requirement             | Value                                                                                                 |
| ----------------------- | ----------------------------------------------------------------------------------------------------- |
| Bus                     | CAN, with [`ros2_socketcan`](https://github.com/autowarefoundation/ros2_socketcan). CAN FD when a [safety island](../safety-island.md) sends the commands. |
| Longitudinal command    | Target velocity and acceleration, from 0 to the maximum speed. The shuttle can also hold a stop.      |
| Lateral command         | Target steering tire angle, and optionally the steering rate                                          |
| Other commands          | Gear (drive, reverse, park), turn indicators, hazard lights, and doors                                |
| Status reports          | Velocity, steering tire angle, gear, control mode (manual or autonomous), turn indicators, hazard lights, and doors, at 50 Hz or more |
| Command rate            | 30 Hz or more. The control of Autoware runs at 30 Hz by default.                                       |
| Command timeout         | The vehicle stops safely when it gets no command for 0.5 s.                                           |
| Manual override         | The brake pedal, the steering wheel, and the emergency stop button override Autoware at any time. The control mode report changes to manual. |
| Limits                  | The drive-by-wire system limits the speed, the acceleration, the steering angle, and the steering rate. It does not depend on Autoware for these limits. |

Find the limits of the vehicle before you tune the controllers: the lowest speed that it can hold, the delay of the brake, and the steering range on each side. The [NTU golf cart](../ntu-golf-cart.md#vehicle-control-unit) shows why: its vehicle control unit does not drive slower than 0.8 m/s, and its right steering stops at about 22 degrees.

For how the drive-by-wire system connects to the ECUs, see [Electrical and electronic architecture](../index.md#electrical-and-electronic-architecture).

## Reference

* [AWF Reference Design Discussion (Excel)](https://github.com/autowarefoundation/LSA-reference-design-docs/blob/main/docs/platform/vehicle/AWFRefDesignWG_Chassis.xlsx)
* [Reference Drawing (PDF)](ReferenceDrawingV2.pdf)
