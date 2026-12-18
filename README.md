# dev_ML_ai

Hardware integrated machine-learning and computer-vision projects 

## Projects

| Project | What it is | Status |
|---|---|---|
| [follow-drone](follow-drone/) | A 7-inch quadcopter that finds a target with an onboard camera and follows it | Vision code runs on a PC. Airframe modelled and checked in CAD. Not flown yet. |

## Follow drone

[![CAD model of the follow drone, revision 4](follow-drone/docs/images/render.png)](follow-drone/)

A Raspberry Pi 5 on the drone reads a camera, finds the target, and sends velocity commands to an ArduPilot flight controller. The pilot keeps a mode switch on the radio that takes control back at any time.

- **Vision code** ([follow-drone/vision](follow-drone/vision/)): camera, detectors, multi-target tracker, controller, MAVLink output and a closed-loop simulation in Python. 69 tests, no hardware needed to run them.
- **CAD model** ([follow-drone/cad](follow-drone/cad/)): the whole aircraft as Python code (CadQuery), exported to STEP. Checked against 24 published dimensions and 8 product photos.
- **Method** ([CAD modelling guide](follow-drone/docs/CAD_modeling_guide.md)): how the model was built from published specs and photos, written so it can be reused on other projects.

Start with the [project README](follow-drone/README.md).
