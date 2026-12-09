# Compute

This section lists the ECUs that community members tested for low-speed vehicles. They have enough compute for the campus shuttle, without too much headroom. The [reference platform](../index.md#reference-platform) uses the NVIDIA Jetson AGX Orin.

## Select the ECU type

Choose the ECU type by the needs of the variant:

- ARM ECUs: high power efficiency, integrated GPU and DLA accelerators, and a compact size. See [ARM ECUs](arm/index.md).
- x86-64 ECUs: more compute for perception, and easier software compatibility. See [x86-64 ECUs](x86-64/index.md).

For the x86-64 ECUs, these configurations are typical:

| Configuration    | CPU                                   | RAM           | GPU                    | Storage              |
| ---------------- | ------------------------------------- | ------------- | ---------------------- | -------------------- |
| High performance | Intel Core i9-13900K or AMD Ryzen 9 7950X | 64 GB DDR5 | NVIDIA RTX 4090 or RTX A6000 | 1 TB NVMe SSD |
| Standard         | Intel Core i7-12700K or AMD Ryzen 7 7700X | 32 GB      | NVIDIA RTX 3080 or RTX A4000 | 512 GB NVMe SSD |
| Minimum          | Intel Core i5-12600K or AMD Ryzen 5 5600X | 16 GB DDR4 | NVIDIA RTX 3060 or T1000     | 256 GB SSD    |

For a vehicle, use an industrial or vehicle-grade computer, for example the Neousys Nuvo-8108GC, the Advantech MIC-770, or the Crystal Group RS363S.

For the resources that each variant needs, see [Resources of each variant](../../integration/index.md#resources-of-each-variant).

## Two computers

The [NTU golf cart](../ntu-golf-cart.md) uses two Jetson AGX Orin computers on one LAN. An Advantech AFE-R750 runs Autoware and most sensors, and a Jetson AGX Orin developer kit runs the stereo camera and the vehicle interface. When you split the stack between two computers, check the speed of the link between them, and send only a short list of topics over it.

## Safety island

The [safety island](../safety-island.md) runs on its own controller, the NXP S32Z2. It is not one of these ECUs.
