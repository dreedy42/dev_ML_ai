# One design for every criterion

29 December 2026. Paper study: four separate design studies (airframe, equipment, dock, other aircraft types), combined, then checked by an independent reviewer. Nothing has been weighed, bought or flown.

## Answer

**No design found meets everything.** The closest carries all the equipment and can land after a motor failure, but hovers about 1 h 40 min and costs about $2,900, plus about $1,270 for the dock. Two hours, all the equipment and $1,500 do not fit together.

## The closest design

| | |
|---|---|
| Layout | Eight motors in a flat ring, 16-inch propellers, 1.52 m tip to tip |
| Weight | About 4.5 kg (4.35 to 4.75) |
| Motors | Hobbywing M4006 Light, $55 each |
| Battery | 36 Molicel M65A cells as two 6S3P packs |
| Time hovering | About 99 min (88 to 117) |
| Time circling slowly at 5 m/s | About 108 min (92 to 125) |
| Cost before tax and shipping | About $2,900 (2,750 to 3,250). Electronics and equipment are about $1,255 of that |
| Motor failure | 16 of 16 gentle landings in ArduPilot's simulator, at 4.3 kg in still air and 5.0 kg in wind |

The figures include the reviewer's corrections: 150 g for a canopy, battery cover and GPS mast, charging to 4.15 V per cell, and a smaller saving from circling. They land with 10% left and add 20% to bench power. Landing with 20% left cuts hovering to about 88 min, and worn packs to about 79.

## Criterion by criterion

| # | Criterion | On paper | How |
|---|---|---|---|
| 1 | Onboard mission computer | Met | Pi Zero 2 W. Little spare power |
| 2 | Onboard person detection | Met, untested | OpenMV N6 AI camera |
| 3 | Local video | Met | Recorded aboard and at the dock |
| 4 | Land after a motor failure | Met in simulation | Flat eight |
| 5 | Two battery packs | Marginal | Two packs. The power-sharing circuit is not designed |
| 6 | Night faces and plates | Marginal | 12 MP infrared-sensitive camera and pulsed infrared light. Faces to about 7 m, stopped plates to about 10 m. Not moving cars |
| 7 | White spotlight | Met | 1,000 lumen LED, 30 to 60 s at a time |
| 8 | Precision landing in a dock | Marginal | Tilting camera reads a tag; four legs drop into four cones. Untested in wind |
| 9 | Automatic charging | Met, untested | Contacts rise after landing. About 3 h or more |
| 10 | Weather-sealed dock, all weather | Dock met, aircraft not | Light rain and moderate wind only. No ice, storms or heavy rain |
| 11 | Backup link | Met | ELRS on 2.4 GHz and telemetry on 915 MHz |
| 12 | 11 to 15 min, raised to 2 hours | 15 min met, **2 hours missed by about 20 min** | |
| 13 | Remote ID and strobe | Met | FAA acceptance of the module still to be confirmed |
| 14 | Open flight software | Met | ArduPilot |
| 15 | Under $1,500 | **Missed by about $1,400** | Dock not counted |
| 16 | Flight-tested | **Not yet** | |
| 17 | Sub-metre position | Met with corrections | RTK GPS. [Florida's correction network is free](https://www.fdot.gov/Geospatial/fprnfaq.shtm) but needs an internet link on the ground |

## Which criteria conflict

- **Money is the main conflict, not weight.** The equipment weighs under 300 g and costs only a few minutes, but about $1,255.
- **Two hours needs a much bigger aircraft.** On paper, 22-inch propellers and 48 cells give about 111 min hovering and 121 circling, at 6.1 kg, 2.1 m across and about $3,800. Its propeller efficiency is an estimate, because no bench data was found.
- **Under $1,500 with every item was not found.** The cheapest long-flight version was about $1,650, for 69 min before the reviewer's corrections, with a weaker person detector and both radios on 2.4 GHz.

## Other aircraft considered

| Idea | Why not |
|---|---|
| Winged VTOL with eight lift motors | About 2 hours when cruising, about 40 min when hovering. 2.1 m wing, cannot stand still over a person cheaply, hard to dock |
| Two or three drones taking turns | Continuous cover, but $2,900 or more for the lighter version, and [one pilot may not fly two at once](https://www.ecfr.gov/current/title-14/chapter-I/subchapter-F/part-107/subpart-B/section-107.35) |
| Powered tether | Cannot follow a person; needs about 400 V |
| Landing on a perch to watch | Worth adding later: about 2 hours on watch, about 89 min of it flying (before the reviewer's corrections) |
| Better batteries | The affordable semi-solid pack in stock is worse than these cells |

## Dock

A fixed-roof box, about 1.9 m square, with a tray that rolls out on the ground. The roof never moves, so it needs no moving seal. Four cones centre the aircraft within about 15 cm. Parts are in [`design-study/dock_parts.csv`](design-study/dock_parts.csv); most prices are estimates. Keep it away from buildings, because it cannot stop a battery fire. Charge only above 5 °C.

## Risks to settle first

1. **Real power.** Build one arm, weigh it, and measure watts at 450 to 600 g of thrust.
2. **Power sharing between the packs.** Either pack must be able to feed all eight motors.
3. **Cells.** The M65A was sold out at both shops checked.
4. **Outputs.** The flight controller uses 12 of 13 outputs. Confirm the speed controllers' current rating.
5. **Cost of one mistake.** Fly the aircraft with basic electronics before fitting the expensive equipment.

## Build in stages

1. One arm on a test stand.
2. Aircraft with basic electronics, flown by hand, then one motor stopped on purpose, low over grass.
3. RTK, AI camera and following.
4. Night camera and lights.
5. Dock, landing first, charging last.

Files: [`design-study/`](design-study/) has the airframe model, equipment list and final figures. Run `python final.py` there. Prices were read from web pages, some of them saved copies, and stock is mostly unconfirmed.

Main sources: [Hobbywing M4006 Light](https://www.hobbywing.com/en/products/m4006ul), [price](https://www.hobbywingdirect.com/products/xrotor-m-4006-motors-ul), [Molicel M65A](https://18650battery.com/products/molicel-m65a-21700-6500mah-26a-battery), [OpenMV N6](https://openmv.io/products/openmv-n6), [UM980 GPS](https://gnss.store/products/elt0271), [915 MHz radio](https://www.sparkfun.com/products/19032), [Remote ID](https://www.dronenerds.com/collections/dronetag/products/dronetag-bs-remote-id-solution-for-fpv), [face pixel density](https://whitepapers.axis.com/en/pixel-density-based-on-iec-62676-4-2025), [slow-flight saving](https://arxiv.org/pdf/2109.04741), [ArduPilot precision landing](https://ardupilot.org/copter/docs/precision-landing-and-loiter.html).
