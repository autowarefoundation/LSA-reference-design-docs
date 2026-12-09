# Vehicle

This page describes the reference chassis of the campus shuttle.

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

## Electrical and electronic architecture

The electrical and electronic architecture (EEA) separates the autonomy from the vehicle. Autoware runs on the HPC, and the [safety island](../safety-island.md) is the only autonomy node on the vehicle bus.

{{ diagram("../images/eea.svg", "The electrical and electronic architecture of the campus shuttle.") }}

| Link                         | Bus                                   | Notes                                                                |
| ---------------------------- | ------------------------------------- | -------------------------------------------------------------------- |
| LiDARs to the HPC            | Ethernet                              | Time synchronized with PTP                                           |
| Cameras to the HPC           | GMSL                                  | Hardware trigger, or PTP time stamps                                 |
| GNSS/IMU to the HPC          | USB, serial, or Ethernet              | PPS to the HPC for the time                                          |
| HPC to the safety island     | Ethernet, with E2E protection         | Trajectory, heartbeat at 100 Hz, and capabilities                    |
| Safety island to the vehicle | CAN FD                                | Commands to the drive-by-wire, and the status of the vehicle         |
| Emergency stop button        | Hardwired                             | Acts on the brake without any ECU                                    |

The HPC has no direct connection to the vehicle bus. It gets the status of the vehicle from the safety island. The HPC also has 5G and V2X for the remote operator and for the traffic lights of the campus.

## Reference

* [AWF Reference Design Discussion (Excel)](https://github.com/autowarefoundation/LSA-reference-design-docs/blob/main/docs/platform/vehicle/AWFRefDesignWG_Chassis.xlsx)
* [Reference Drawing (PDF)](ReferenceDrawingV2.pdf)
