# Campus shuttle reference design

This guideline describes the campus shuttle, the first reference design of the [low-speed shuttle family](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/families/low-speed-shuttle/). A campus shuttle carries passengers on fixed routes in a campus, at low speed.

A reference design combines a deployment profile with a reference software stack. The deployment profile sets the target: the vehicle platform, the operating conditions, and the use case. The reference software stack supplies the software. For the terms, see [Reference design concepts](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/concepts/).

{{ diagram("images/campus-shuttle-reference-design.svg", "The deployment profile and a reference software stack make a variant of the campus shuttle reference design.") }}

| Field                    | Value                                                     |
| ------------------------ | --------------------------------------------------------- |
| Family                   | Low-speed shuttle                                         |
| Reference design         | Campus shuttle                                            |
| Deployment profile       | Campus shuttle platform and operating target              |
| Reference software stack | One stack for each variant. See [Variants](#variants).    |
| Status                   | Proposed                                                  |
| Maintainers              | Autoware Foundation Reference Design Working Group        |

## Deployment profile

| Part                 | Target                                                                                 |
| -------------------- | -------------------------------------------------------------------------------------- |
| Vehicle platform     | A shuttle with LiDARs, cameras, a GNSS/IMU, and a [safety island](platform/safety-island.md). See [Platform](platform/index.md). |
| Operating conditions | Paved campus routes, daylight, dry weather, 15 km/h or less. See [Operating domain](operating-domain/index.md). |
| Use case             | Passenger transport on fixed campus routes. See [Purpose](purpose/index.md).           |

## Variants

One deployment profile supports several defined software configurations. Each variant records its version, its integration requirements, and its evaluation scope.

The campus shuttle has two variants. Variant A comes first. Variant B starts when variant A passes its evaluation.

| Variant | Reference software stack                                   | Platform           | Status |
| ------- | ---------------------------------------------------------- | ------------------ | ------ |
| **A**   | Rule-based Planning, the baseline                          | Reference platform | <span class="lsa-status">Proposed</span> |
| **B**   | Hybrid: the Diffusion Planner and the rule-based planner, with a selector | Reference platform | <span class="lsa-status lsa-status--planned">Planned</span> |

For the software of each variant, see [Software](software/index.md).

## Sections

The guideline follows the six sections of the [reference design template](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/template/).

<div class="grid cards" markdown>

- :material-bullseye-arrow: **[Purpose](purpose/index.md)**

    ---

    The use case, the automation target, the human roles, and the minimal risk condition.

- :material-map-marker-radius: **[Operating domain](operating-domain/index.md)**

    ---

    The conditions, the boundaries, the 82 campus scenarios, and the risk assessment.

- :material-van-utility: **[Platform](platform/index.md)**

    ---

    The vehicle, the drive-by-wire system, the ECU, the sensors, and the safety island.

- :material-layers-triple: **[Software](software/index.md)**

    ---

    The Rule-based Planning stack of variant A, its module settings, and the Hybrid stack of variant B.

- :material-tools: **[Integration](integration/index.md)**

    ---

    The deployment on the ECU, the calibration, the time synchronization, and the maps.

- :material-check-decagram: **[Evaluation](evaluation/index.md)**

    ---

    The method in four steps, the criteria, and the known limitations.

</div>

## Related deployments

These deployments use a campus shuttle or a similar low-speed vehicle with Autoware. They are not evaluated as variants of this reference design.

| Deployment          | Organization                     | Platform                           | Notes                                                                                     |
| ------------------- | -------------------------------- | ---------------------------------- | ----------------------------------------------------------------------------------------- |
| iseAuto             | TalTech, Estonia                 | Custom electric shuttle            | Regular campus service, private 5G network. [Project](https://autolab.taltech.ee/portfolio/iseauto/), [Autoware Foundation](https://autoware.org/autowareio/taltech/) |
| Aggie Auto          | NC A&T State University, USA     | GEM e6 with AutonomouStuff PACMod  | Public pilot from the campus to downtown Greensboro. [Project](https://www.aggieauto.com/about) |
| KingWayTek Micro LSV | KingWayTek, Taiwan              | Micro EV, 15 km/h or less          | Passenger and cargo transport. [Introduction (PDF)](assets/deployments/Kingway_LSV_introduction_ENG_0729AWF_v1.pdf) |
| NTU golf cart       | NEWSLab, National Taiwan University | Electric golf cart with a CAN vehicle control unit | Supervised drives with Autoware 1.5.0. See [Software](software/index.md#reference-implementation-ntu-golf-cart). [Repository](https://github.com/NEWSLabNTU/2026-ntu-lsa) |

## See also

For the working group, see the [Reference Design WG wiki](https://github.com/autowarefoundation/RefDesignWG/wiki/).
