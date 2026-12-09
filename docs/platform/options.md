# Platform options

The [reference platform](index.md#reference-platform) is the campus configuration. This page lists other configurations and helps you select the components. These configurations are not variants of the reference design, and they are not evaluated.

## Configuration overview

| Configuration                                            | ECU                 | Primary LiDAR   | Localization       |
| -------------------------------------------------------- | ------------------- | --------------- | ------------------ |
| [Campus](index.md#reference-platform)                    | AGX Orin 32/64 GB   | Ouster OS1-64   | NDT, GNSS initial pose |
| [High performance](#high-performance-configuration)      | x86 and RTX 4090    | OS2 and OSDome  | NDT and RTK GNSS   |
| [Budget](#budget-configuration)                          | Orin NX 16 GB       | Ouster OS0-32   | NDT, GNSS initial pose |
| [Compact](#compact-configuration)                        | Orin Nano or NX     | Ouster OSDome   | NDT, or YabLoc     |

## High-performance configuration

This configuration gives the most capability, for research and complex scenarios.

| Component    | Choice                         | Benefit                         |
| ------------ | ------------------------------ | ------------------------------- |
| ECU          | x86 Xeon or Core and RTX 4090  | The most compute, 24 GB VRAM    |
| LiDAR        | Ouster OS2 (200 m) and OSDome  | Long range and wide coverage    |
| Cameras      | 6 to 8 surround cameras        | 360 degree visual coverage      |
| GNSS         | Multi-constellation RTK        | The highest accuracy            |
| Localization | NDT, fused with RTK GNSS in the EKF | The highest robustness     |

Target scenarios: LSA-CAM-0001 to LSA-CAM-0082. The cost, the power (150 to 450 W), and the complexity are higher.

## Budget configuration

This configuration lowers the cost and reduces the capability.

| Component | Choice                   | Trade-off against the campus configuration |
| --------- | ------------------------ | ------------------------------------------ |
| ECU       | Jetson Orin NX 16 GB     | Less compute headroom                      |
| LiDAR     | Ouster OS0-32 or OS1-32  | Shorter range (35 to 90 m), fewer channels |
| Cameras   | 1 or 2 cameras           | Less coverage                              |
| GNSS      | Single antenna           | Lower heading accuracy                     |

Target scenarios: LSA-CAM-0001 to LSA-CAM-0020. Use it for simple fixed routes with little traffic.

## Compact configuration

This configuration is for small vehicles with limits on space and weight.

| Component    | Choice              | Rationale                       |
| ------------ | ------------------- | ------------------------------- |
| ECU          | Orin Nano or NX     | Small size, 7 to 25 W           |
| LiDAR        | Ouster OSDome       | Compact, wide field of view     |
| Carrier      | Integrated board    | Less size and cabling           |
| Cameras      | 1 or 2 compact modules | Essential coverage           |
| Localization | NDT, or YabLoc with the cameras and the Lanelet2 map | Works with a small LiDAR or none |

Use it for small vehicles, for example sidewalk delivery robots.

## Component selection

### ECU

| Criterion                 | Recommendation            |
| ------------------------- | ------------------------- |
| Balanced cost and performance | AGX Orin 32 GB        |
| Lowest cost               | Orin NX 16 GB             |
| Most compute              | x86 and RTX 4090          |
| Smallest size and power   | Orin Nano                 |
| Industrial environment    | Neousys 9160-GC           |
| Wide temperature range    | Crystal Rugged AVC series |

For the full specifications, see [ARM ECUs](compute/arm/index.md) and [x86-64 ECUs](compute/x86-64/index.md).

### LiDAR

| Application        | Recommendation | Range | Channels           |
| ------------------ | -------------- | ----- | ------------------ |
| Outdoor campus     | Ouster OS1-64  | 90 m  | 64                 |
| Long-range outdoor | Ouster OS2-128 | 200 m | 128                |
| Budget outdoor     | Ouster OS0-32  | 35 m  | 32                 |
| Compact vehicles   | Ouster OSDome  | 20 m  | 128                |

For more sensors, see [Sensors](sensors/index.md).

### Localization method

| Environment            | Primary method     | Backup or enhancement   |
| ---------------------- | ------------------ | ----------------------- |
| Campus, with a point cloud map | NDT (`pose_source:=ndt`) | GNSS for the initial pose |
| Open areas with few features   | NDT, fused with RTK GNSS | Eagleye (`pose_source:=eagleye`) |
| Near tall buildings            | NDT                | GNSS only after a check of its accuracy |
| No LiDAR                       | Eagleye with RTK GNSS | YabLoc (`pose_source:=yabloc`) |
