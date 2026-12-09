# Platform

This section describes the hardware of the campus shuttle: the vehicle, the compute, the sensors, and the safety island. This page gives the reference platform and how its parts connect. The other pages give the details.

| Page                                                  | Contents                                                                                 |
| ----------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| [Vehicle](vehicle/index.md)                           | The reference chassis, and the requirements of the drive-by-wire system                  |
| [Compute](compute/index.md)                           | The selection of the ECU, and the ARM and x86-64 ECUs that the community tested           |
| [Sensors](sensors/index.md)                           | The sensors of the reference platform, their positions, and the sensors tested on low-speed vehicles |
| [Safety island](safety-island.md)                     | The fallback controller between Autoware and the vehicle                                  |
| [NTU golf cart](ntu-golf-cart.md)                     | The hardware of the reference implementation, and its lessons for the platform           |
| [Platform options](options.md)                        | Other configurations, and the selection of the components                                |

## Reference platform

The reference platform is the campus configuration. It balances cost and capability for outdoor paved routes with pedestrians.

| Component  | Choice                         | Rationale                                       |
| ---------- | ------------------------------ | ----------------------------------------------- |
| Vehicle    | Reference chassis, 3.5 m long  | See [Vehicle](vehicle/index.md).                |
| ECU        | NVIDIA Jetson AGX Orin 32/64 GB | 275 TOPS, 15 to 60 W, proven Autoware support. See [Compute](compute/index.md). |
| LiDAR      | Ouster OS1-64                  | 120 m range, 64 channels, reliable ROS 2 driver. See [Sensors](sensors/index.md). |
| Cameras    | 1 front camera, and 2 optional side cameras | Traffic lights, and the classification of road users |
| GNSS       | Dual-antenna RTK GNSS          | Centimeter-level position and heading           |
| IMU        | Integrated or standalone       | Motion estimation and sensor fusion             |
| Near-range LiDARs | 2 wide field-of-view LiDARs, at the front and the rear | Blind spots near the shuttle, and rear detection for driving backward |
| Drive-by-wire | Velocity and steering angle commands over CAN | See [Drive-by-wire](vehicle/index.md#drive-by-wire). |
| Safety island | NXP S32Z2, with a forward camera, 5 ultrasonic sensors, and an IMU/GNSS | Fallback when the HPC fails. Required for driverless service. See [Safety island](safety-island.md). |

Variant B uses the same platform. Its Diffusion Planner also needs the GPU of the ECU.

The [NTU golf cart](ntu-golf-cart.md) runs Autoware on a platform near this one. See [Differences from the reference platform](ntu-golf-cart.md#differences-from-the-reference-platform).

## Electrical and electronic architecture

The electrical and electronic architecture (EEA) of the campus shuttle is based on the [NTU golf cart](ntu-golf-cart.md). Two ECUs share the work: the main ECU runs Autoware and most sensors, and the sub ECU runs the stereo camera and the vehicle interface. Only the sub ECU is on the vehicle bus.

{{ diagram("images/eea.svg", "The electrical and electronic architecture of the campus shuttle, based on the NTU golf cart. The main ECU runs Autoware. The sub ECU runs the stereo camera and the vehicle interface on CAN.") }}

| Link                            | Bus                                    | Notes                                                                          |
| ------------------------------- | -------------------------------------- | ------------------------------------------------------------------------------ |
| LiDARs to the main ECU          | Ethernet, one network interface for each LiDAR | The Seyond Falcon is time synchronized with PTP on its interface.     |
| Cameras to the main ECU         | GMSL2, to the camera inputs of the Jetson | Three cameras: left, right, and rear                                        |
| GNSS to the main ECU            | USB serial                             | RTK corrections over NTRIP, through the 4G router, are optional.               |
| Stereo camera to the sub ECU    | GMSL2                                  | The IMU of the ZED X is the IMU of the vehicle.                                |
| Main ECU to the sub ECU         | Ethernet LAN, 100 Mbit/s               | A bridge in ROS domain 10 copies a short list of topics: the vehicle commands down, and the vehicle status up. The main ECU serves the time with chrony. |
| Sub ECU to the vehicle          | CAN, 500 kbit/s                        | Commands to the VCU, and the reports of the VCU. When the commands stop, the vehicle interface brakes after 500 ms. |
| VCU to the actuators            | Inside the vehicle                     | The motor, the steering, and the brake                                         |
| Dashboard to the VCU            | Hardwired                              | The driver sets the AUTO mode. Nothing over CAN changes the mode.             |
| Main ECU to the storage         | USB or SATA                            | An external SSD for the rosbags                                                |
| LAN to the internet             | 4G router                              | DHCP reservations give the ECUs fixed addresses.                               |

The main ECU has no direct connection to the vehicle bus. It gets the status of the vehicle from the sub ECU. For the hardware of each part, see [NTU golf cart](ntu-golf-cart.md).
