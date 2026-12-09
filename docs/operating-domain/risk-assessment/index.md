# Risk assessment

This section gives the risk assessment of the campus shuttle. It has two parts:

- The [ASIL assessment](ASIL/index.md) looks at hazards from faults of the hardware and the software, with the Hazard Analysis and Risk Assessment (HARA) of ISO 26262.
- The [SOTIF assessment](SOTIF/index.md) looks at hazards from limits of the intended function, for example a pedestrian that the perception does not detect, with ISO 21448.

|                 | ASIL assessment (ISO 26262)                                  | SOTIF assessment (ISO 21448)                                          |
| --------------- | ------------------------------------------------------------ | --------------------------------------------------------------------- |
| Goal            | Prevent hazards from faults of the system                    | Prevent hazards from limits of the intended function                  |
| Source of hazards | A failed component, for example a brake sensor             | A limit of a function, for example the detection of a small animal    |
| Methods         | HARA, fault tree analysis (FTA), and failure mode and effects analysis (FMEA) | Scenario analysis and the analysis of triggering conditions |
| Output          | Safety goals with an ASIL                                    | Triggering conditions, measures, and acceptance criteria               |

[ISO 22737](https://www.iso.org/standard/73767.html) gives the requirements for low-speed automated driving systems on predefined routes. The campus shuttle follows its requirements for the operating domain, the minimal risk condition, and the remote support.

Both assessments are preliminary. A deployment must review them for its vehicle, its campus, and its routes.
