# 12-joint quadruped prototype

A personal mechanical and embedded-systems project built around 12 DM996 servos, a split printed chassis, and a first-leg print and a servo horn fit check. Revision G uses an open service frame, lightened leg links, and separate mounts for electronics and wiring.

![Generated CAD of the open-frame Revision G quadruped](docs/quadruped-cad.jpg)

[Engineering report](docs/engineering-report.pdf) · [LaTeX source](docs/engineering-report.tex) · [Editable geometry](cad/source/) · [Printable parts](cad/print-parts/) · [Reproduce the CAD](#reproduce-the-cad)

## Reproduce the CAD

Use a Python 3 virtual environment, then run these commands from the repository root.

```sh
python3 -m pip install -r cad/source/requirements.txt
python3 cad/source/build_speed_robot.py
python3 cad/verify_exports.py
```

The exporter writes to `cad/Regenerated/`. The [verification script](cad/verify_exports.py) compares the filenames, coordinate bounds and enclosed volumes of its 37 default print meshes with the released STLs. See the [archived verification result](results/Portable_source_check.json). For a first hardware fit check, start with the five `Front_right_*` pieces in [the print files](cad/print-parts/).

## What I verified

| Check | Result |
| --- | --- |
| First-leg fabrication | I printed the first leg parts on November 23, 2026. The photo shows the parts on the print bed. |
| Horn coupon | I verified the hole spacing on the stock servo horn with a printed fit coupon. |
| Model and export checks | The geometry package contains 37 default print files. I regenerated all 37 files from the editable source and matched their bounds and enclosed volumes against the released exports. |
| Slicer comparison | The same PLA profile estimated 663 g for covered Rev F and 523 g for open Rev G. The ~140 g reduction is a slicer estimate. |
| Whole-robot validation | Assembly fit, electrical load, gait performance, and endurance remain open. The assembled mass estimate is 2.08 kg. |

![The first leg parts on the printer bed before support removal](docs/first-leg-print.jpg)

## Design decisions

- **Chassis.** Longitudinal channels and diagonal webs carry the frame between retained mounting lugs. The front and rear sections print separately.
- **Legs.** The 108 mm upper and 116 mm lower links retain material around the joint and horn seats. Rounded openings reduce material through the midspans.
- **Service.** The open frame leaves electronics and routing accessible. The top guards are optional.
- **Control plan.** A Raspberry Pi, ESP32, and PCA9685 separate high-level control from PWM distribution. The design has two six-servo power banks. Combined load has yet to be verified.

```mermaid
flowchart LR
    Pi["Raspberry Pi 4B"] -->|"Planned USB link"| MCU["ESP32"]
    MCU -->|"I²C"| PWM["PCA9685"]
    PWM -->|"12 PWM commands"| Servos["Four legs with three joints each"]
    Power["Planned 3S supply"] --> BankA["Servo bank A"]
    Power --> BankB["Servo bank B"]
    BankA -->|"Six servo feeds"| Servos
    BankB -->|"Six servo feeds"| Servos
```

The diagram is a planned architecture. It omits wire sizing, fusing, connector selection and commissioning checks.

## Project files

| Directory | Contents |
| --- | --- |
| [cad/source](cad/source/) | Original Python geometry and export scripts for the Rev G mechanical package |
| [cad/print-parts](cad/print-parts/) | Individual STLs for the open chassis and four legs. Start with the five `Front_right_*` pieces. |
| [cad/optional-covers](cad/optional-covers/) | Optional printed front and rear top guards |
| [cad/reference](cad/reference/) | Assembly meshes for visual inspection, including modeled component envelopes |
| [results](results/) | Geometry and collision screens, estimated mass, and actuator sizing assumptions |

SpotMicroAI V1.00 supplied initial overall envelope measurements. The published chassis, leg geometry and component envelopes are generated from parameters.

Use the reference assemblies for visual fit inspection. Check the real hardware interfaces and joint clearance before printing all four legs.
