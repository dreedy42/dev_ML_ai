# Loiter drone

A second, larger drone, built to stay in the air longer on less power. It starts from the [follow drone](../follow-drone/) and is measured against the 17 requirements in the "Requirements" tab of the Guard Dog Drone sheet.

**Status: first sizing only, 28 December 2026. Nothing is drawn, bought or flown.** Weights marked "est" in the script are guesses to replace with scale readings.

## Recommended layout

Four motors, 14-inch propellers, two 6S packs.

| | Follow drone (7-inch) | Quad, 14-inch | Hex, 13-inch |
|---|---|---|---|
| All-up weight | 1.21 kg | 2.29 kg | 2.83 kg |
| Hover power, motors | 225 W | 195 W | 250 W |
| Weight lifted per watt | 5.4 g | 11.7 g | 11.3 g |
| Loiter, two of the 6S 2000 mAh packs already owned | one pack, about 8 min hover | 17 min (14 worn) | 14 min (11 worn) |
| Loiter, two 6S 5000 mAh Li-ion packs | not sized | 37 min (29 worn) | 30 min (24 worn) |
| Thrust to weight | not compared | 3.4 | 3.5 |
| Survives a motor failure | No | No | Possibly. 2.3 thrust to weight on four motors |
| Rough parts cost, batteries owned | $1,197 of parts bought, ground gear included | about $1,500 | about $1,800 |

Follow drone figures are the calculated ones in `follow-drone/cad/facts.json` and its README. The new loiter figures land with 20% left and include 15% extra motor power for wind and turning, and 25 W for the computer, radios and lights. "Worn" is a pack at 80% capacity. If everything comes out 14% heavier, the quad still loiters about 15 minutes on new packs.

Run `python sizing/size.py` to repeat it. Output is in [`sizing/results.txt`](sizing/results.txt).

## Requirements

The sheet's David column ticks 12 of 17. Six of those do not match the follow drone as built: 6, 7, 8, 9, 12 and 17. They are treated here as targets for this drone.

| # | Requirement | Follow drone today | This drone, quad | How |
|---|---|---|---|---|
| 1 | Onboard mission computer | Partly: follow code simulated, no launch-to-dock mission | Target | Pi 5, new mission layer over the follow code |
| 2 | Onboard AI detection | Runs on the Pi, not yet flown | Target | AI HAT+ 2, same detector |
| 3 | Local video, no cloud | Yes | Target | Same live view |
| 4 | Survives a motor failure | No | **No** | Needs six motors |
| 5 | Two battery packs | No | Target | Two packs through a power-sharing board |
| 6 | Night face and plate capture | No: daylight camera, no infrared light | Target | No-IR-filter camera, 850 nm light |
| 7 | White-light deterrent | No light fitted | Target | Switched spotlight |
| 8 | Precision landing in a dock | No dock; feature off | Target | Down camera, AprilTags, height sensor |
| 9 | Automatic charging | No | Target | Contacts on the legs. Reuse the Mini's dock design |
| 10 | Weather-sealed dock | No | **Later** | Separate dock project |
| 11 | Backup radio link | No | Target | 915 MHz telemetry beside the ELRS radio |
| 12 | 11 to 15 minute loiter | No: about 8 min hover, calculated | Target | See sizing |
| 13 | Remote ID and night strobe | Remote ID module only | Target | Add a 3-mile strobe |
| 14 | Open flight software | Yes | Target | ArduPilot |
| 15 | Under $1,500 core hardware | Yes | **Borderline** | About $1,500 before tax and shipping |
| 16 | Flight-tested | Hand-flown only | After the build | |
| 17 | Sub-meter position in flight | No: ordinary GPS | **Conflicts with 15** | Needs an RTK GPS pair, not in the $1,500 |

The hex adds requirement 4 and loses 15. Hexes are not guaranteed to survive a motor failure either: [ArduPilot users report both safe landings and crashes](https://discuss.ardupilot.org/t/hexacopter-redundancy/72447).

## What carries over

- **Software:** `follow-drone/vision` is used as it is, not copied. This drone gets its own config file when its camera is chosen.
- **Methods:** the [CAD guide](../follow-drone/docs/CAD_modeling_guide.md) and [printing guide](../follow-drone/printed-parts/HOW_TO_PRINT.md).
- **Lessons:** set the motor minimums before trying altitude hold, check the compass direction before Loiter, keep the compass away from battery wires, and use short, thick wire from the regulator to the Pi.

## Sources

- Motor and propeller data: [T-Motor MN4006 KV380](https://store.tmotor.com/product/mn4006-kv380-motor-antigravity-type.html), $149.90 a pair; [Hobbywing M4006 Light](https://www.hobbywing.com/en/products/m4006ul), [$54.99](https://www.hobbywingdirect.com/products/xrotor-m-4006-motors-ul)
- Quad frame: [Tarot Iron Man 650](https://ca.robotshop.com/products/tarot-iron-man-650-folding-carbon-fiber-quadcopter-frame), 476 g, 199.94 CAD. Stock not confirmed; [another seller](https://rcdrone.top/products/tarot-iron-man-650-quadcopter-drone-frame-tl65b01) is sold out and lists 12 to 14-inch propellers
- Hex frame: [Tarot 680 Pro](https://www.robotshop.com/products/tarot-680-pro-folding-hexacopter-frame), $173.24, [810 g](https://rcdrone.top/products/tarot-680-pro-hexacopter-frame-kit-tl68p00). Stock not confirmed
- Li-ion pack: [Lumenier NAV 6S 5000 mAh](https://www.getfpv.com/lumenier-nav-5000mah-6s-21700-lithium-ion-battery-xt60.html), 499 g, $95.99

## Next steps

1. Choose four or six motors.
2. Weigh the parts already owned that will be repeated, and replace the estimates.
3. Price the full parts list, then order one motor and propeller and measure thrust and power before buying the rest.
4. Draw the airframe.
