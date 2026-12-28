# Follow drone: CAD model

The whole aircraft as code. `model.py` builds every part with [CadQuery](https://github.com/CadQuery/cadquery), and the other scripts check the result and export it. This is revision 6, last updated on 23 December 2026 to match the parts on the drone.

The method behind it is written up in the [CAD modelling guide](../docs/CAD_modeling_guide.md). The parts designed to be 3D-printed have their own folder: [`../printed-parts`](../printed-parts/).

## Files to open

| File | What it is |
|---|---|
| [`step/FollowDrone_7in_v6_grouped.step`](step/FollowDrone_7in_v6_grouped.step) | The full drone. Opens in SolidWorks, Fusion, FreeCAD or Onshape with part names and colours, in five groups that can each be hidden. 19 MB. |
| [`step/Chimera7_ECO_frame_only_v6.step`](step/Chimera7_ECO_frame_only_v6.step) | The frame alone, for designing parts that mount on it. 9 MB. |
| [`step/printed_parts_v6/`](step/printed_parts_v6/) | Each printed part on its own: nose option 4G and GPS bracket D3, the two on the model. The ones they replaced are in its `superseded/` folder (nose options 4, 4C and 9, the solid nose, GPS bracket C flush). Each sits where it goes on the drone, on the same origin as the full model, so an older one can be dropped into an assembly to compare. |
| [`viewer/FollowDrone_v6_3D_viewer.html`](viewer/FollowDrone_v6_3D_viewer.html) | The same model in one web page. Download it and open it in a browser; it works offline. 5 MB. |

The five groups in the STEP file: frame, motors and propellers, electronics and sensors, battery and straps, printed parts.

## What changed on 23 December

- **Nose option 4G** replaces 4C. The camera slides into two side grooves with no screws, sits 5 mm lower and the right way up, and its ribbon leaves through a slot at the bottom. The radar's M3×30 bolt and nut are drawn too.
- **GPS bracket D3** replaces C flush, which cracked. The GPS sits in the bracket's one-way rim, so the foam pad under it is gone.
- **Pi power.** The regulator is a Matek BEC12S-PRO, now drawn at its real size (35 × 24 × 5.5 mm). It feeds the Pi through a USB-C cable instead of a lead to the header pins.
- **The nose comes closer to a propeller:** 8.7 mm from the front-left one, where option 4 left 13.5 mm. Its face is longer on that side to hold the radar bolt.

## What changed in revision 6

- **The printed parts are in the model.** The nose replaces the revision 5 Pi deck, nose camera mount and deck spacers. The nose and the GPS bracket are built by the scripts in `../printed-parts`, so the model and the printed files cannot drift apart.
- **The front screws are where the photos put them.** The two front posts and the two nose posts now sit at the positions measured on David's top and front photos: front pair at x 46.1 mm, 19.8 mm apart; nose pair at x 80.6 mm, 36.0 mm apart (the averages of the two photos). The camera plates, nose tip and slots moved back 5.1 mm with the nose posts.
- **The Pi stack moved back 2.7 mm**, because the printed deck sits on the real screws. The battery moved back the same amount, so the gap between them stays 1.7 mm.
- **Four M3×12 deck screws** are drawn in the posts, and the camera cable is routed to the Pi's camera socket from the board edge, clear of the fan.
- **New numbers in `facts.json`:** hover power and flight time, camera tilt, and a check that nothing on the drone is inside the camera's view.

## Check results

| Check | Result | Script | Output |
|---|---|---|---|
| Published and measured dimensions | 31 of 31 within tolerance | `verify.py` | [`results/verify.txt`](results/verify.txt) |
| Frame outline against the maker's 8 product photos | Overlap 0.86 to 0.91 | `match.py` | [`results/match.txt`](results/match.txt) |
| Frame against David's 4 photos of his own frame | Overlap 0.58 to 0.77 (frame and motors only; loose wires, props and background left out) | `match_own_photos.py` | [`results/match_own_photos.txt`](results/match_own_photos.txt) |
| Collisions | 170 placed parts, 332 pairs tested, 29 share more than 1 mm³. Four are meant to (the deck screws threading into their posts). The other 25 are soft parts and wires: straps, the rubber battery pad, and motor, power, serial, GPS and camera leads. None is between two rigid parts. | `clash.py` | [`results/clash.txt`](results/clash.txt) |
| Printed nose options on this frame | 15 of 15 pass: no overlap, screw shanks clear, nothing in the camera's view, nothing printed in mid-air | `../printed-parts/pi-deck-and-nose/check_opts.py` | [`../printed-parts/pi-deck-and-nose/results/options_checks.json`](../printed-parts/pi-deck-and-nose/results/options_checks.json) |

`verify.py` also prints propeller clearances, cable and strap lengths, mass, balance and flight time, and saves them to `facts.json`. The figures and the viewer read their numbers from that file. The main ones:

| | Revision 6 |
|---|---|
| Size (length × width × height) | 340 × 417 × 107 mm |
| Mass without battery / with battery | 873 g / 1212 g |
| Centre of mass | 12.8 mm ahead of the centre of thrust |
| Nearest thing to a propeller | the nose, 8.7 mm from the front-left propeller |
| Camera | 15° below level; nothing on the drone in its view |
| Hover power / flight time on 6S 2000 mAh | 240 W / 7.8 to 8.9 min of hovering, from EMAX's thrust table. Plan on 6 to 7 min flights. |

The photo overlap on David's photos is lower than on the maker's because his are phone photos of a bare frame on a table, with wires loose and the battery standing on its edge. They were used to place things and to measure the four front screws, not to measure the outline. The side-on photo fits worst (0.58): from that angle a small error in the camera fit moves the outline a lot.

## How the model is organised

- **Axes:** x forward, y left, z up, in millimetres. The origin is the centre of the stack bay on the underside of the bottom plate. The STEP files are rotated to SolidWorks axes (Y up).
- **`PARTS`** maps a part name to a solid and a colour. **`ASSY`** maps an assembly name to a list of placed parts. 106 unique parts, 170 placed.
- **Named constants** hold every important height and position, built from the published numbers. Parts that sit on other parts take their position from those constants.
- **The frame's flat outlines** (arms, battery pad, slots) come from `ref/trace.json`, traced from the maker's top-view photo and scaled to the published 327 mm wheelbase.
- **Bought parts** are simple blocks at their published sizes, with the features that decide fit: mounting holes, connectors, tall components.
- **Orange parts** are the ones to print: the Pi deck with its camera and radar nose, and the GPS bracket.
- **The printed parts are imported** from `../printed-parts`. The deck is built where its design puts it and then slid back by `PART_DX` (−2.7 mm) to sit on the measured screws. `NOSE_OPTION` in `model.py` picks which nose is shown, and `CURRENT` in `../printed-parts/gps-bracket/gps_mast_v2.py` picks the GPS bracket.

## Run it

```
pip install -r requirements.txt
python verify.py            # dimension table, clearances, mass; writes facts.json
python clash.py             # collision check
python export_grouped.py    # writes the two STEP files into step/
python check_grouped.py step/FollowDrone_7in_v6_grouped.step step/Chimera7_ECO_frame_only_v6.step
python export_printed_parts.py   # one STEP file per printed part, in step/printed_parts_v6/
python export.py            # writes mesh.pkl for the renderer, and an ungrouped STEP file
python share_viewer.py      # the one-page 3D viewer in viewer/
python viewer_pictures.py   # the main picture and the exploded view, taken from the viewer with Edge, Chrome or Chromium
python figs.py              # the five labelled pictures (needs mesh.pkl from export.py)
```

The pictures go to `../docs/images/`. The iFLIGHT lettering on the frame is drawn with a font from the PC the script runs on, so those letters differ a little between Windows and Linux. Nothing else does.

Three scripts need files that are not in this repository:

- **`match.py`** needs the maker's eight product photos, saved as `photos/img1.png` to `photos/img8.png` (or set `FRAME_PHOTOS` to their folder). They are the maker's, so download them from the product page. The fitted camera for each photo is kept in `match_cams.json`; `python match.py fit` fits them again.
- **`match_own_photos.py`** needs David's photos of his frame in `own_photos/` (or set `OWN_PHOTOS`). The fitted cameras are kept in `results/own_photo_cameras.json`, which the printed-parts scripts use to measure screw positions.
- **`share_viewer.py`** inlines three.js r128 into the viewer page. Get `build/three.min.js` from `npm install three@0.128.0` and put it in `vendor/`, or set `THREE_JS` to its path.

`trace3.py` is kept to show how `ref/trace.json` was made. It needs the top-view product photo and does not need to be run again.

## Still estimates

Measure these on the real frame before printing or buying anything that depends on them:

- **The four front screws.** Revision 6 uses positions measured in two photos. The two photos agree to within about 2 mm, so take the averages as about ±1 mm. The printed noses have slots to take up the difference. Calipers across the screw centres would settle it.
- **Camera plates.** The side-on photo suggests the two camera plates may reach a few millimetres further forward than in the model. They are not used by the printed nose, but check them before designing anything that goes near them.
- **Nose to the front-left propeller.** 8.7 mm in the model. Turn the propeller by hand past the nose before the first flight with it on.
- **The regulator's place.** Its size is the maker's; where it sits in the rear bay is a guess.
- **The inside of the GPS.** The heights of its board and parts are estimates. Set straight on the D3 platform, its board reaches only 0.6 mm below the top of the rim, so any tape under it has to be thin.
- **Battery to Pi deck.** 1.7 mm in the model. The battery moved back 2.7 mm with the Pi in revision 6; if it rubs on the real drone, slide it back a little more.
- **Bay width at the ESC.** 44.2 mm in the model against a 44.0 mm board. The 0.2 mm of spare room comes from photos.
- **Rear battery-strap slot.** Traces at 14 mm long; the strap is drawn 20 mm wide.
- **Battery pad thickness.** 2 mm in the model. The printed deck rests on it.
- **Camera and radar mass.** 6 g and 4 g are estimates; weigh them.
- **Flight time.** Worked out from EMAX's thrust table for these motors and propellers. Wind, fast flying and an older battery all shorten it.
- **Hidden or small detail.** Exact arm-bolt positions, bumper thickness, and the slot lengths under the battery pad.

The frame's published 21 mm stack height does not agree with its published plate thicknesses, which leave 20 mm. The model uses 20.

## Notes

- The frame is iFlight's Chimera7 ECO. This model of it was built independently from published dimensions and product photos, to check fit. It is not iFlight's CAD and it is not exact.
- The viewer page includes three.js r128 (MIT licence, notice kept in the file).
