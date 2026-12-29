# Loiter drone

A second, larger drone, built to stay in the air longer on less power. It starts from the [follow drone](../follow-drone/) and is measured against the 17 requirements in the "Requirements" tab of the Guard Dog Drone sheet.

**Status: first sizing only, 29 December 2026. Nothing is drawn, bought or flown.** Weights marked "est" in the script are guesses to replace with scale readings.

> **Latest: [One design for every criterion](ALL_CRITERIA.md).** It replaces the layouts below, which are kept to show how the design got here. Its frame weights are more careful, so the 105 minutes quoted below for the light flat eight is optimistic: about 98 minutes on the same basis.

## Target: 2 hours in the air

Set by David on 29 December: about 2 hours, very light, big propellers. He also wants it to land after a motor failure. Together these replace the X8 recommendation below, which carries all the security equipment and flies 12 to 26 minutes.

**Recommended: a flat eight.** Eight motors around one ring, 16-inch propellers, 18 Li-ion cells, small AI camera. About 2.6 kg and 1.5 m across, propeller tip to tip.

| Layout, small AI camera, 18 cells | Weight | Expected minutes | At the maker's bench figures | Lands after a motor failure, simulated |
|---|---|---|---|---|
| Quad, 17-inch | 2.1 kg | 117 | 139 | No |
| **Flat eight, 16-inch** | 2.6 kg | 105 | 125 | Yes, 16 of 16 |
| Stacked eight, 17-inch | 2.5 kg | 88 | 105 | Yes, by the X8 test below |

"Expected" adds 20% to the bench power, because [one logged 3.6 kg quad](https://discuss.ardupilot.org/t/endurance-of-drone/117451) drew about 28% more than its motor maker's table. All figures land with 10% left. Full table: `python sizing/endurance.py`, saved in [`sizing/endurance.txt`](sizing/endurance.txt).

**Why more propellers barely cost time.** Hover power depends on how much air the propellers cover. Eight side by side cover more than four, which pays back most of the extra weight. Stacking them does not.

**What has to come off.** The Pi 5 and AI HAT+ 2 cost about 11 minutes on the flat eight. A Pi Zero 2 W with the [Pi AI Camera, $70](https://www.raspberrypi.com/news/raspberry-pi-ai-camera/), which runs the detector inside the camera, replaces them; the follow code would need a new detector for it. The spotlight, infrared light, second battery pack, docking gear and backup radio also come off. That gives up requirements 5, 6, 7, 8, 9 and 11.

**Two cells?** Flight time comes from the weight of cells, not how they are wired. The same cells wired as 2S weigh the same as 6S but carry three times the current, and the efficient motors above are made for 6S. So: 6S, three cells in parallel. A 2S pack does suit a tiny drone: an [ArduPilot builder's 233 g quad](https://discuss.ardupilot.org/t/how-to-build-a-1-hour-250g-ardupilot-quadcopter/115400) on two cells is quoted at about an hour, with no AI.

**Has anyone done 2 hours?** Yes, on bigger propellers: [over 2 hours at 3.5 kg on 26-inch](https://hackaday.com/2024/11/24/modular-multi-rotor-flies-up-to-two-hours), and [3 h 31 min on 40-inch](https://dronexl.co/2026/02/10/luke-maximo-bell-endurance-drone).

**Rough cost:** about $1,450 for the flat eight, $1,100 for the quad. Most prices are estimates. The [Molicel M65A cells](https://18650battery.com/products/molicel-m65a-21700-6500mah-26a-battery) were $11.99 each and sold out at that shop.

**Weak points:** a light drone with big propellers is pushed around by wind, the frame has to be custom, and every extra 100 g costs a few minutes. Build and weigh one arm before buying eight.

Motor data: [Hobbywing M4006](https://www.hobbywing.com/en/products/hm40061).

## Earlier layout, with all the security equipment

Eight motors in four stacked pairs (an "X8") on the 14-inch quad frame, two 6S packs. One 4-in-1 speed controller drives the four upper motors and a second drives the four lower ones.

This replaces the first recommendation, a plain quad. On 28 December David added a rule: the drone must be able to land after a motor failure. A quad cannot do that.

| | Follow drone (7-inch) | Quad, 14-inch | Hex, 13-inch | X8, 14-inch |
|---|---|---|---|---|
| All-up weight | 1.21 kg | 2.29 kg | 2.83 kg | 2.74 kg |
| Hover power, motors | 225 W | 195 W | 250 W | 293 W |
| Weight lifted per watt | 5.4 g | 11.7 g | 11.3 g | 9.4 g |
| Loiter, the two 6S 2000 mAh packs already owned | one pack, about 8 min hover | 17 min (14 worn) | 14 min (11 worn) | 12 min (9 worn) |
| Loiter, two 6S 5000 mAh Li-ion packs, $192 | not sized | 37 min (29 worn) | 30 min (24 worn) | 26 min (21 worn) |
| Thrust to weight, all motors | not compared | 3.4 | 3.5 | 4.9 |
| Thrust to weight, one motor dead, level and not turning | none | none | 2.3 | 3.7 |
| Rough parts cost, batteries owned | $1,197 of parts bought, ground gear included | about $1,500 | about $1,800 | about $1,950 |

Follow drone figures are the calculated ones in `follow-drone/cad/facts.json` and its README. The new loiter figures land with 20% left and include 15% extra motor power for wind and turning, and 25 W for the computer, radios and lights. "Worn" is a pack at 80% capacity. The X8 figures assume stacked propellers lose 20% efficiency and 15% thrust, which is an estimate to check on a test stand.

Run `python sizing/size.py` to repeat it. Output is in [`sizing/results.txt`](sizing/results.txt).

## Losing a motor

Tested in ArduPilot's own simulator (ArduCopter 4.7.3): climb to 12 m, kill one motor, command a landing two seconds later. Each motor was killed once in a still hover and once flying at 6 m/s in a 7 m/s wind. The hex and X8 windy runs were also 15% overweight.

| Layout | Result |
|---|---|
| Quad | 8 of 8 crashed, hitting the ground at 10 to 11 m/s |
| Hex | 8 of 12 touched down gently. The other 4 were moving sideways at 2.6 to 9.6 m/s near the ground, and one of those was shut down in the air by the crash check. All four were the two side motors |
| X8 | 16 of 16 landed gently |
| X8, one whole speed controller dead (four motors) | 4 of 4 landed gently |

In several hex runs the autopilot did not notice it had landed, so the pilot would need the motor stop switch.

Limits: this is a simulation with estimated inertia and stock tuning. It does not model a thrown propeller hitting something, a frame break or a battery sagging hard. The first real test is one motor shut off by software, low, over grass, with nobody near. Script and raw results are in [`motor-failure/`](motor-failure/).

What still ends the flight: loss of the flight controller, both packs, or the frame.

## Early warning

Worth fitting on any layout, but it does not replace the extra motors.

| Can be caught first | Comes without warning |
|---|---|
| Chipped or unbalanced propeller, wearing bearing, hot motor or speed controller, weak battery | Speed controller burning out, broken wire or solder joint, propeller strike |

- **Speed controllers with telemetry.** They report each motor's speed, current and temperature. [ArduPilot logs this](https://ardupilot.org/copter/docs/common-esc-telemetry.html), but its page describes no automatic landing based on it, so the Pi would have to watch the numbers and warn the pilot.
- **Vibration.** [A Berkeley study](https://hiperlab.berkeley.edu/wp-content/uploads/2019/10/2019-Real-time-vibration-based-propeller-fault-diagnosis-for-multicopters.pdf) found a damaged propeller from the ordinary motion sensor, in about 15 seconds on a small quad and longer on larger craft. That suits gradual damage, not a sudden stop.
- **Check before takeoff.** Spin up, compare all motors, and refuse the flight if one is off.

## Requirements

This table is for the earlier, fully equipped layout. The 2-hour version gives up 5, 6, 7, 8, 9 and 11.

The sheet's David column ticks 12 of 17. Six of those do not match the follow drone as built: 6, 7, 8, 9, 12 and 17. They are treated here as targets for this drone.

| # | Requirement | Follow drone today | This drone, X8 | How |
|---|---|---|---|---|
| 1 | Onboard mission computer | Partly: follow code simulated, no launch-to-dock mission | Target | Pi 5, new mission layer over the follow code |
| 2 | Onboard AI detection | Runs on the Pi, not yet flown | Target | AI HAT+ 2, same detector |
| 3 | Local video, no cloud | Yes | Target | Same live view |
| 4 | Survives a motor failure | No | Target | X8 layout. Lands in simulation |
| 5 | Two battery packs | No | Target | Two packs through a power-sharing board, so either can feed both speed controllers |
| 6 | Night face and plate capture | No: daylight camera, no infrared light | Target | No-IR-filter camera, 850 nm light |
| 7 | White-light deterrent | No light fitted | Target | Switched spotlight |
| 8 | Precision landing in a dock | No dock; feature off | Target | Down camera, AprilTags, height sensor |
| 9 | Automatic charging | No | Target | Contacts on the legs. Reuse the Mini's dock design |
| 10 | Weather-sealed dock | No | **Later** | Separate dock project |
| 11 | Backup radio link | No | Target | 915 MHz telemetry beside the ELRS radio |
| 12 | 11 to 15 minute loiter | No: about 8 min hover, calculated | Target | See sizing |
| 13 | Remote ID and night strobe | Remote ID module only | Target | Add a 3-mile strobe |
| 14 | Open flight software | Yes | Target | ArduPilot |
| 15 | Under $1,500 core hardware | Yes | **No** | About $1,950 before tax and shipping |
| 16 | Flight-tested | Hand-flown only | After the build | |
| 17 | Sub-meter position in flight | No: ordinary GPS | **Later** | Needs an RTK GPS pair, not in the $1,950 |

Requirements 4 and 15 pull against each other: surviving a motor failure costs about $450 more than the quad. On owned packs the X8 only just meets requirement 12, and worn packs miss it. The Li-ion packs fix that.

The hex result matches real reports: [ArduPilot users describe both safe landings and crashes](https://discuss.ardupilot.org/t/hexacopter-redundancy/72447).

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

1. Choose between the 2-hour version and the fully equipped one.
2. Weigh the parts already owned that will be repeated, and replace the estimates.
3. Price the full parts list, then order one motor and propeller and measure thrust and power before buying the rest.
4. Draw the airframe.
