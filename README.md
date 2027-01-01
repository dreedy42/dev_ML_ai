# dev_ML_ai

Hardware integrated machine-learning and computer-vision projects 

## Projects

| Project | What it is | Status |
|---|---|---|
| [follow-drone](follow-drone/) | A 7-inch quadcopter that finds a target with an onboard camera and follows it | Flies by hand. The follow code runs on a PC and in the ArduPilot simulator, not yet on the flying drone. |
| [loiter-drone](loiter-drone/) | A larger, more efficient second drone for longer flights | First sizing only. Nothing bought or built. |

## Follow drone

[![CAD model of the follow drone, revision 6](follow-drone/docs/images/render.png)](follow-drone/)

A Raspberry Pi 5 on the drone reads a camera, finds the target, and sends velocity commands to an ArduPilot flight controller. The pilot keeps a mode switch on the radio that takes control back at any time.

- **Vision code** ([follow-drone/vision](follow-drone/vision/)): camera, detectors, multi-target tracker, controller, MAVLink output and a closed-loop simulation in Python. 73 tests, no hardware needed to run them. A [code guide](follow-drone/CODE_GUIDE.md) explains it in plain English.
- **CAD model** ([follow-drone/cad](follow-drone/cad/)): the whole aircraft as Python code (CadQuery), exported to STEP. Checked against 31 published and measured dimensions, the maker's 8 product photos and photos of the real frame.
- **Printed parts** ([follow-drone/printed-parts](follow-drone/printed-parts/)): GPS bracket and the Pi deck with camera and radar nose, designed against the model and checked layer by layer for printing.
- **Method** ([CAD modelling guide](follow-drone/docs/CAD_modeling_guide.md)): how the model was built from published specs and photos, written so it can be reused on other projects.

Start with the [project README](follow-drone/README.md).
