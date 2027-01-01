# Printed parts

Parts designed for this drone and printed on a Sovol SV08 MAX: the first ones in PLA, the ones on the drone in ASA, which is tougher and stands more heat. Each is built as code (CadQuery) against the drone model in [`../cad`](../cad/), checked against that model, and checked layer by layer for printing before it goes to the printer.

New to the printer? See [HOW_TO_PRINT.md](HOW_TO_PRINT.md).

## Status

"Printed" means the part exists. "Fitted" means it has been bolted on the real frame. Up to date on 23 December 2026.

| Part | State | File to print | Fasteners |
|---|---|---|---|
| **GPS bracket D3, keyed** | Printed in ASA and fitted. On the CAD model. | [`gps-bracket/stl/GPS bracket D3 keyed.stl`](gps-bracket/stl/) | The frame's rear-left top-plate screw. Zip ties round the arm for the GPS lead and the receiver antenna. |
| **GPS holder, two screws (E1)** | Designed to replace D3, not printed yet. Print the fit test first. Not on the CAD model. | [`GPS holder fit test two screws.stl`, then `GPS holder E1 two screws.stl`](gps-bracket/stl/) | Both rear top-plate screws, each with a 7 mm M3 washer. |
| **Pi deck with camera and radar nose, option 4G** | Printed in ASA on 23 December. The camera has not been tried in it yet. On the CAD model. | [`pi-deck-and-nose/stl/Option 4G.stl`](pi-deck-and-nose/stl/) | 4 × M3×12 in place of the four front top-plate screws. One M3×30 bolt and nut for the radar. No camera screws. |
| Camera fit test for 4G (grooves 25.9, 26.1 and 26.4 mm wide) | Drawn, not printed | [`pi-deck-and-nose/stl/Option 4G camera fit test x3.stl`](pi-deck-and-nose/stl/) | None |

### Replaced parts

Kept for reference in the `superseded/` folders ([GPS bracket](gps-bracket/stl/superseded/), [nose](pi-deck-and-nose/stl/superseded/)). Don't print these for the drone.

| Part | Why it was replaced |
|---|---|
| GPS bracket, first print (76 mm) | Its foot pressed on the battery pad. |
| GPS bracket, C flush | It cracked. Its arm was two rails of only about 2.8 × 5 mm. |
| Nose, solid | Heavy (22.5 g) and bulky, and drawn before the real screw positions were measured. |
| Nose options 4 and 9 | Lighter, but the radar needed a zip tie (4) or had no place (9), and the camera needed four tiny screws. |
| Nose option 4C | The camera still needed its screws. |
| Nose option 4D | The camera slid in without screws, but jammed in its grooves. |
| Nose option 4E | The camera was loose, and its cable had to fold hard over the deck. |
| Nose option 4F | The camera spread the grooves, and with the camera the right way up its cable hit the mount. |
| GPS bracket options A, B and C, nose options 1 to 3, 5 to 8 and 10 | Drawn to compare, never printed. |

## GPS bracket

![The D3 bracket on the drone](images/gps_bracket_d3_keyed.jpg)

The GPS has to sit high and away from the motor wires and the Pi. The bracket stands on the rear-left top-plate screw and holds the 20 × 20 mm GPS on a small platform. It prints lying on its side.

**D3 is the one on the drone.** Its arm is solid and 6.5 mm thick, and its platform is 3.5 mm thick. A 3 mm rim holds the GPS on three sides. The fourth side is open for the cable and points at the nose, and so does an arrow on the rim.

**Fitting the GPS:** put it in with its own arrow towards the nose and its cable out of the open side, then zip-tie the cable down the arm. The compass is inside the GPS, so a GPS that is turned round makes the drone fly the wrong way in Loiter. Calibrate the compass again whenever the GPS or anything near it has moved.

| | First print | C flush | D3 keyed |
|---|---|---|---|
| Platform height above the top plate | 76.2 mm | 63.5 mm | 63.5 mm |
| Mass (slicer) | 9.1 g, PLA | 4.7 g, PLA | 8.1 g, ASA |
| Gap to the battery pad | overlaps it by 24 mm³ | 2.4 mm | 2.4 mm |
| Clearance to the rear-left propeller | 12.6 mm | 16.8 mm | 15.3 mm |
| Stiffness of the shape, side to side / fore and aft | 100 % / 100 % | 21 % / 47 % | 88 % / 74 % |

All three clear every other part of the drone (except the first one's foot on the battery pad) and leave room for the screw head and for a 5 mm hex driver straight down onto the screw. Numbers from [`v2_checks_D3.json`](gps-bracket/results/v2_checks_D3.json) and [`v2_checks_C2.json`](gps-bracket/results/v2_checks_C2.json).

The three slimmer options that were drawn after the first print, before C flush and D3:

![The three slimmer options next to the first print](images/gps_bracket_options.jpg)

### Two-screw holder (E1 and E2), 28 December

D3 stands on one screw, so it turns unless the screw is very tight, and then its foot cracks. This one is a centred A-frame on both rear screws that goes up and back. It prints lying on its back face without supports, so the layers run along the legs and feet. The battery plug passes between the legs.

| | D3 | E1 | E2, taller |
|---|---|---|---|
| Platform height above the top plate | 63.5 mm | 63.5 mm | 76.2 mm |
| Mass, solid ASA | 8.1 g | 12.8 g | 15.6 g |
| Peak stress, 10 N sideways | 8.5 MPa | 2.2 MPa | 2.2 MPa |
| Peak stress, 10 N forward / back | 10.1 / 8.3 MPa | 5.4 / 5.8 MPa | 6.3 / 7.1 MPa |

The stresses come from a finite element model and compare the shapes; nothing has been load tested. The rear screw spacing is not measured: photos put it at 24.6 to 27.5 mm, and the slots take 24 to 28 mm. Calibrate the compass again after changing the holder.

`python gps_twin.py` writes the STLs; `python check_twin.py E1` checks fit and strength (needs `trimesh`, `shapely` and `networkx`; `pypardiso` makes it faster).

## Pi deck with camera and radar nose

![Option 4G on the drone](images/slide_both_4G.jpg)

One part carries the Raspberry Pi 5, the camera and the radar. It is held only by the four screws on the front of the top plate, which get 4 mm longer (M3×12) to go through it. It replaces the kit's camera mount and a separate Pi deck.

- **Camera.** The Arducam IMX219 board slides down into two side grooves and needs no screws. It is aimed **15° down**, which is what the follow code expects (`config/pi5.yaml`). Nothing on the drone is inside its 62 × 46° view.
- **Camera ribbon.** With the camera the right way up, its connector is at the bottom. The ribbon leaves through a slot under the camera and comes up behind the face to the Pi. Thread the ribbon through the slot first, then clip it into the camera, then slide the camera down. The camera also fits upside down.
- **Radar.** The HLK-LD2450 (44 × 15 mm) slides in from the left end with its top edge in a groove and its bottom edge in a groove with a sloped front wall, until it meets the end stop by the camera. The front is open, so nothing covers the antennas. From option 4C on, the board stands 5 mm in front of the face, which leaves room for the parts and connector on its back (the cable leaves at the open end) and keeps both rails joined to the face along their length; an earlier cut of 4C left the face open behind the radar, and the bottom rail then hung in mid-air, which OrcaSlicer flagged as a floating cantilever. An M3×30 bolt runs down through both rails just past the board's end, with a nut underneath, so it can't slide out. Its mounting holes are not in the maker's drawing, so it slides in instead of being screwed on.
- **Fixed 18 Dec:** until then the script that builds the options also cut away everything on the face's front, so the rails and lips that should hold the radar were missing from the printed options 1 to 5.
- **Deck.** The Pi's four M2.5 holes, with the deck top at the same height as before. The rear of the deck rests on the battery pad.

### From option 4 to 4G

| Option | What changed | What the print showed |
|---|---|---|
| 4C | The radar slides in and an M3 bolt holds it, instead of a zip tie | The camera was still held by four tiny screws |
| 4D | The camera slides in too, no camera screws | The camera jammed: the parts on its back were wider than the opening |
| 4E | Face open behind the whole camera board, looser grooves | The camera was loose, and the ribbon had to fold hard over the deck |
| 4F | Camera 5 mm lower, an opening for the ribbon, snugger grooves, a radar groove that prints cleaner | The board spread the grooves, and the ribbon hit the mount with the camera the right way up |
| **4G** | Grooves 26.4 mm wide for the 25 mm board, a ribbon slot under the camera, and a 3 mm bar under the slot so the sides can't flex | Not tried with the camera yet |

Option 4G weighs 20.6 g in the slicer. Its face is longer on the drone's left to hold the radar bolt, so it passes 8.7 mm from the front-left propeller in the model (13.5 mm for option 4). Turn that propeller by hand past the nose before the first flight with it on.

### After 4G broke: 4H, 4I and 4K

The 4G print broke on 24 December: the bottom corner beside the camera snapped as the camera went in. These three are redrawn for strength. All have 26.65 mm grooves for the 25 mm camera board. The drone model still shows 4G.

| Option | What changed | Plastic | Files |
|---|---|---|---|
| 4H | A plate with pockets instead of the thin X, thicker camera rails and bar | 23.7 cm³ | [`stl/Option 4H.stl`](pi-deck-and-nose/stl/), [picture](images/slide_both_4H.jpg), `check_opts.py 4H` |
| 4I | Deck shape from a topology optimisation, bigger pads at the front screws, gussets in the corners that snapped | 23.1 cm³ | [`stl/Option 4I.stl`](pi-deck-and-nose/stl/), [picture](images/slide_both_4I.jpg), `make_4I.py` |
| 4K | The 4I deck with a ribbed camera holder and a web beside the radar | 24.4 cm³ | [`stl/Option 4K.stl`](pi-deck-and-nose/stl/), [picture](images/slide_both_4K.jpg), `make_4K.py` |

In the same simulation the 4I deck came out about 2.4 to 2.6 times as stiff as 4G's, and 4H's 0.9 to 1.5 times ([chart](images/option_4I_deck_stiffness.png)). 4K was not in that comparison.

### Lighter versions

The first version was solid. It weighs 22.5 g and looked bulky on the drone, so ten lighter ones were drawn. All ten use the same screws and passed the same checks.

![Ten lighter options](images/pi_deck_nose_10_options.jpg)

| # | What changes | Mass (estimate) | Radar | Face width |
|---|---|---|---|---|
| 1 | Same shape, pockets in the deck | 14.1 g | yes | 74 mm |
| 2 | Ladder deck | 12.4 g | yes | 74 mm |
| 3 | Ladder deck, less face under the radar | 12.0 g | yes | 74 mm |
| **4** | **X deck, less face under the radar** | **14.7 g (slicer)** | yes | 74 mm |
| 5 | Thin ladder (2.4 mm), less face | 10.7 g | yes | 74 mm |
| 6 | Camera only, pockets in the deck | 10.9 g | no | 31 mm |
| 7 | Camera only, ladder deck | 9.1 g | no | 31 mm |
| 8 | Camera centred, ladder deck | 9.8 g | no | 40 mm |
| **9** | **Camera centred, X deck** | **12.1 g (slicer)** | no | 40 mm |
| 10 | Camera centred, thin ladder | 8.8 g | no | 40 mm |

The estimates assume the same density as the solid version. The slicer weighs thin bars about 3 g heavier, because they are mostly outer wall. Options 4 and 9 were printed, and option 4 grew into 4G.

### Matching the real screws

The drone model used to take the screw positions from the maker's drawing. Measured in David's photos of his own frame (with the cameras fitted by [`../cad/match_own_photos.py`](../cad/match_own_photos.py)), they differ a little:

| | Top photo | Front photo | Maker's drawing | Model, revision 6 |
|---|---|---|---|---|
| Front pair, apart | 19.9 mm | 19.5 mm | 20.4 mm | 19.8 mm |
| Nose pair, apart | 36.4 mm | 35.5 mm | 36.6 mm | 36.0 mm |
| Front pair to nose pair, along the drone | 33.8 mm | 35.1 mm | 36.9 mm | 34.5 mm |

So the ten options have looser holes than the solid version. The front holes are slots that allow ±0.55 mm across the drone. The nose slots run 7 mm along the drone (80 to 87 mm), so they take a nose pair anywhere from 31 to 38 mm in front of the front pair. The picture lays option 4 over the photos at the measured screws:

![Option 4 over David's photos, holes on his screws](images/option_4_on_the_real_screws.jpg)

Revision 6 of the drone model uses the photo averages, so the printed parts sit 2.7 mm further back on it than they were drawn. All fifteen options (1 to 10 and 4C to 4G) are checked there and all pass: no overlap with the drone, screw shanks clear of the part, nothing in the camera's view, nothing printed in mid-air. The nearest propeller is 8.7 mm away for 4C to 4G, 17.1 mm for the camera-centred ones and 13.5 mm for the rest.

The current parts and the main replaced ones are also saved as STEP files, placed where they sit on the drone, in [`../cad/step/printed_parts_v6/`](../cad/step/printed_parts_v6/).

The solid version was printed before this check, with round front holes 20.4 mm apart. If both of its front screws will not go in, drill those two holes out to 4 mm.

## How the parts were checked

Each script prints its results and saves them in `results/`:

| Check | What it measures | Script |
|---|---|---|
| Fit | Overlap with every other part of the drone model (0 for every part here), gaps to the camera plates and posts, room for the screws and the screw thread left in the standoffs | `check_deck_nose.py`, `check_opts.py`, `gps-bracket/check_v2.py` |
| Camera view | Every part of the drone and the propeller discs, tested against the camera's measured 103 × 75° view out to 1 m | `check_deck_nose.py`, `check_opts.py` |
| Propellers | Clearance from the part to each propeller disc, in plan view at propeller height | same |
| Printing | The part is sliced the way the printer will slice it (0.2 mm layers, a 0.1 mm grid). Every region of a layer with nothing under it in the layer below is listed. All the parts here have none. Overhangs steeper than about 50° are listed too: on these parts they are short bridges over windows. | `pi-deck-and-nose/island_check.py` |
| Screws in photos | Screw heads found in the photos and traced back to the frame along the fitted camera rays | `pi-deck-and-nose/photo_measure.py`, `overlay_screws.py` |

## Run the scripts

They use the drone model in `../cad`, so install its requirements first (`pip install -r ../cad/requirements.txt`). Then run each script from its own folder:

```
cd pi-deck-and-nose
python check_opts.py 4G        # the current nose: checks, then writes its STL to stl/ (no name: every option, the old ones to stl/superseded/)
python figs_slide_both_4G.py   # its picture in ../images/
python check_deck_nose.py      # the first, solid version
python figs_opts.py            # the sheet of ten options in ../images/
```

```
cd gps-bracket
python check_v2.py D3          # the current GPS bracket: checks, then writes its STL to stl/
python figs_d3.py              # its picture in ../images/
```

`photo_measure.py`, `overlay_screws.py` and `../cad/match_own_photos.py` need David's photos of the frame, which are not kept here. Put them in `../cad/own_photos/` or set `OWN_PHOTOS` to their folder.

Print settings and the step-by-step for the printer are in [HOW_TO_PRINT.md](HOW_TO_PRINT.md).
