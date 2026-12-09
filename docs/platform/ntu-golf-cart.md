# Reference implementation: NTU golf cart

NEWSLab at National Taiwan University runs Autoware on an [electric golf cart](https://github.com/NEWSLabNTU/2026-ntu-lsa). Its hardware is described in the [hardware page](https://github.com/NEWSLabNTU/2026-ntu-lsa/blob/main/docs/hardware.md) of its repository. For its software, see [Software](../software/index.md#reference-implementation-ntu-golf-cart). This page describes its hardware, and compares it with the [reference platform](index.md#reference-platform).

The [electrical and electronic architecture](index.md#electrical-and-electronic-architecture) of the campus shuttle is based on this cart. It shows how the parts below connect.

## Computers

The cart has two computers on one LAN. Their host names are `master` and `orin`. The EEA calls them the main ECU and the sub ECU. Both run JetPack 6.2, Ubuntu 22.04, and ROS 2 Humble.

| Computer | Hardware                                                   | Storage                                       | Role                                                    |
| -------- | ---------------------------------------------------------- | --------------------------------------------- | ------------------------------------------------------- |
| master   | Advantech AFE-R750, with a Jetson AGX Orin module           | eMMC of 54 GB, and an external SSD for the rosbags | Autoware 1.5.0, and all sensors except the ZED X        |
| orin     | NVIDIA Jetson AGX Orin developer kit                        | NVMe SSD of about 900 GB                      | The ZED X stereo camera, and the vehicle interface on CAN |

The two computers work as follows:

- Each computer runs its stack in its own ROS domain: 50 on the master, and 60 on the orin. A bridge node copies a short list of topics between them in ROS domain 10.
- The master sends the vehicle commands to the orin, and the orin sends the vehicle status back. When the link drops, the commands stop, and the vehicle interface brakes after 500 ms.
- The master serves the time to the orin with chrony.
- The master starts and stops the stack of the orin. When the orin loses the master for about 42 s, it stops its stack.
- A 4G router serves the LAN. It gives each computer a fixed address with a DHCP reservation.

## Sensors

| Sensor                         | Computer | Connection                           | Notes                                                           |
| ------------------------------ | -------- | ------------------------------------ | --------------------------------------------------------------- |
| Velodyne VLP-32C LiDAR          | master   | Ethernet, on its own network interface | The main LiDAR. NDT localization uses it.                     |
| Seyond Falcon LiDAR             | master   | Ethernet, on its own network interface | Time synchronized with PTP (`ptp4l` and `phc2sys` on its interface) |
| u-blox ZED-F9P GNSS             | master   | USB serial                           | RTK corrections over NTRIP are optional.                        |
| 3 TIER IV GMSL cameras (imx390) | master   | GMSL2, to the camera inputs of the Jetson | Left, right, and rear                                       |
| ZED X stereo camera             | orin     | GMSL2                                | Its built-in IMU is the IMU of the cart.                        |
| Xsens MTi IMU                   | master   | CAN                                  | Does not work. It publishes nothing.                            |

## Vehicle control unit

A Turing Drive vehicle control unit (VCU) drives the motor, the steering, and the brake. The vehicle interface on the orin talks to it over CAN at 500 kbit/s. The driver sets the AUTO mode on the dashboard: the driver holds the brake pedal and presses the AUTO button. Nothing over CAN changes the mode.

| Limit of the VCU                    | Effect                                                                          |
| ----------------------------------- | ------------------------------------------------------------------------------- |
| Speed from 0.8 m/s to 2.5 m/s       | When the cart moves, it moves at 0.8 m/s or more, whatever the planner asks.    |
| Speed reports in whole km/h         | The speed report is coarse.                                                     |
| Steering report reads 0 for left turns | A bug of the VCU. The steering status of Autoware is wrong for left turns.   |
| Right steering stops at about 22 degrees | The steering range is smaller on the right than on the left.               |

## Differences from the reference platform

| Component         | Reference platform                          | NTU golf cart                                                       |
| ----------------- | ------------------------------------------- | ------------------------------------------------------------------- |
| ECU               | One Jetson AGX Orin                         | Two Jetson AGX Orin computers on one LAN                            |
| Main LiDAR        | Ouster OS1-64                               | Velodyne VLP-32C                                                    |
| Other LiDARs      | 2 near-range LiDARs, at the front and the rear | A Seyond Falcon. No near-range LiDARs.                           |
| Cameras           | 1 front camera, and 2 optional side cameras  | 3 TIER IV GMSL cameras (left, right, and rear), and a ZED X stereo camera |
| GNSS              | Dual-antenna RTK GNSS                       | u-blox ZED-F9P, with optional RTK over NTRIP                        |
| IMU               | Integrated or standalone                    | The IMU of the ZED X                                                |
| Drive-by-wire     | Velocity and steering angle commands over CAN | Turing Drive VCU over CAN. The AUTO mode is set on the dashboard. |
| Safety island     | NXP S32Z2                                   | In development for this cart. See [Safety island](safety-island.md). |

The cart has a driver on board, who detects the obstacles. Without near-range LiDARs, it does not see the area next to it and behind it. So a campus shuttle without a driver needs the sensors of the reference platform.

## Lessons for the platform

- **Storage for the recording.** The eMMC of the master is small, and it is almost full. Record the rosbags to an external SSD or an NVMe SSD, not to the system disk.
- **A second IMU source.** The standalone IMU on CAN does not work, so the cart uses the IMU of the ZED X. Check that each sensor publishes data before the first drive, and know which other sensor can replace it.
- **Links between computers.** The LAN between the two computers runs at only 100 Mbit/s. Check the speed of each link, and send only a short list of topics between the computers. Do not send point clouds or images over a slow link.
- **Fixed names and addresses.** The cart names its devices with stable paths: the cameras with `/dev/v4l/by-path`, and the GNSS with a udev link. The addresses of the computers come from DHCP reservations in the 4G router, and they are not in the repository. Keep the addresses in the configuration of the vehicle, so that a new router does not break the links.
- **Time synchronization.** The LiDAR with PTP uses its own network interface for `ptp4l`. When there are two computers, one of them serves the time to the other.
- **Limits of the vehicle.** Find the speed range, the steering range, and the errors of the status reports before you tune the controllers. See [Drive-by-wire](vehicle/index.md#drive-by-wire).
