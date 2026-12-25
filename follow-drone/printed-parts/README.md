# Printed parts

Parts designed for this drone and printed in PLA on a Sovol SV08 MAX. Each is built as code (CadQuery) against the drone model in [`../cad`](../cad/), checked against that model, and checked layer by layer for printing before it goes to the printer.

New to the printer? See [HOW_TO_PRINT.md](HOW_TO_PRINT.md).

## Status

**None of these has flown.** "Printed" means the part exists. "Fitted" means it has been bolted on the real frame.

| Part | State | File to print | Fasteners |
|---|---|---|---|
| GPS bracket, C flush | Printed. Not fitted yet. Replaces the first 76 mm version, which fitted but pressed on the battery pad. | [`gps-bracket/stl/GPS bracket C flush (printed).stl`](gps-bracket/stl/) | The frame's rear-left top-plate screw. Zip ties for the GPS lead and the receiver antenna. |
| Pi deck with camera and radar nose (solid) | Printed, for a first test fit | [`pi-deck-and-nose/stl/Pi deck with camera and radar nose (solid).stl`](pi-deck-and-nose/stl/) | 4 × M3×12 in place of the four front top-plate screws. 4 × M2×8 self-tapping for the camera. One 2.5 mm zip tie for the radar. |
| X deck, option 4 (camera and radar) | Printed. Not fitted yet. | [`pi-deck-and-nose/stl/Option 4.stl`](pi-deck-and-nose/stl/) | As above |
| X deck, option 4C (radar slides in, open front, held by an M3 bolt and nut) | Designed and checked; first print started 18 Dec. This is the nose now shown on the CAD model. | [`pi-deck-and-nose/stl/Option 4C.stl`](pi-deck-and-nose/stl/) | As above, with one M3×30 bolt and nut down through both rails past the radar's end in place of the zip tie |
| X deck, option 9 (camera on the centre line, no radar) | Printed. Not fitted yet. | [`pi-deck-and-nose/stl/Option 9.stl`](pi-deck-and-nose/stl/) | As above, without the zip tie |

## GPS bracket

![The three slimmer options next to the first print](images/gps_bracket_options.jpg)

The GPS has to sit high and away from the motor wires and the Pi. The bracket stands on the rear-left top-plate screw and holds the 20 × 20 mm GPS on a small platform, with zip-tie slots for its lead and for the receiver antenna. It prints lying on its side.

The first version (76 mm tall) fitted, but its foot pressed on the battery pad and it was heavier than it needed to be. Three slimmer options came next, 12.7 mm shorter. The chosen one, **C flush**, has an open frame and an outer face flush with the edge of the top plate.

| | First print | C flush |
|---|---|---|
| Platform height above the top plate | 76.2 mm | 63.5 mm |
| Mass | 9.1 g (slicer) | 3.8 g (estimate) |
| Gap to the battery pad | overlaps it by 24 mm³ | 2.4 mm |
| Clearance to the rear-left propeller | 12.6 mm | 16.8 mm |
| Stiffness, side to side / fore and aft | 100 % / 100 % | 21 % / 47 % |

Every option passed: no overlap with any other part of the drone, room for the screw head and for a 5 mm hex driver straight down onto the screw. Numbers from [`gps-bracket/results/v2_checks_C2.json`](gps-bracket/results/v2_checks_C2.json).

![C flush on the drone](images/gps_bracket_c_flush.jpg)

## Pi deck with camera and radar nose

![The solid version on the drone](images/pi_deck_nose_solid.jpg)

One part carries the Raspberry Pi 5, the camera and the radar. It is held only by the four screws on the front of the top plate, which get 4 mm longer (M3×12) to go through it. It replaces the kit's camera mount and a separate Pi deck.

- **Camera.** The Arducam IMX219 board screws onto the face with four M2×8 self-tapping screws, aimed **15° down**, which is what the follow code expects (`config/pi5.yaml`). Nothing on the drone is inside its 62 × 46° view.
- **Radar.** The HLK-LD2450 (44 × 15 mm) slides in from the left end with its top edge in a groove and its bottom edge in a groove with a sloped front wall, until it meets the end stop by the camera. The front is open, so nothing covers the antennas. In option 4C the board stands 5 mm in front of the face, which leaves room for the parts and connector on its back (the cable leaves at the open end) and keeps both rails joined to the face along their length; an earlier cut of 4C left the face open behind the radar, and the bottom rail then hung in mid-air, which OrcaSlicer flagged as a floating cantilever. An M3×30 bolt runs down through both rails just past the board's end, with a nut underneath, so it can't slide out. Its mounting holes are not in the maker's drawing, so it slides in instead of being screwed on.
- **Fixed 18 Dec:** until then the script that builds the options also cut away everything on the face's front, so the rails and lips that should hold the radar were missing from the printed options 1 to 5.
- **Deck.** The Pi's four M2.5 holes, with the deck top at the same height as before. The rear of the deck rests on the battery pad.

### Lighter versions

The solid version weighs 22.5 g and looked bulky on the drone, so ten lighter ones were drawn. All ten use the same screws and passed the same checks.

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

The estimates assume the same density as the solid version. The slicer weighs thin bars about 3 g heavier, because they are mostly outer wall. Options 4 and 9 were printed.

### Matching the real screws

The drone model used to take the screw positions from the maker's drawing. Measured in David's photos of his own frame (with the cameras fitted by [`../cad/match_own_photos.py`](../cad/match_own_photos.py)), they differ a little:

| | Top photo | Front photo | Maker's drawing | Model, revision 6 |
|---|---|---|---|---|
| Front pair, apart | 19.9 mm | 19.5 mm | 20.4 mm | 19.8 mm |
| Nose pair, apart | 36.4 mm | 35.5 mm | 36.6 mm | 36.0 mm |
| Front pair to nose pair, along the drone | 33.8 mm | 35.1 mm | 36.9 mm | 34.5 mm |

So the ten options have looser holes than the solid version. The front holes are slots that allow ±0.55 mm across the drone. The nose slots run 7 mm along the drone (80 to 87 mm), so they take a nose pair anywhere from 31 to 38 mm in front of the front pair. The picture lays option 4 over the photos at the measured screws:

![Option 4 over David's photos, holes on his screws](images/option_4_on_the_real_screws.jpg)

Revision 6 of the drone model uses the photo averages, so the printed parts sit 2.7 mm further back on it than they were drawn. All ten options were checked again there and all ten pass: no overlap with the drone, screw shanks clear of the part, nothing in the camera's view, nothing printed in mid-air. The nearest propeller is 13.5 mm away for the options with radar and 17.1 mm for the camera-centred ones.

Each printed version is also saved as its own STEP file, placed where it sits on the drone, in [`../cad/step/printed_parts_v6/`](../cad/step/printed_parts_v6/).

The solid version was printed before this check, with round front holes 20.4 mm apart. If both of its front screws will not go in, drill those two holes out to 4 mm.

## How the parts were checked

Each script prints its results and saves them in `results/`:

| Check | What it measures | Script |
|---|---|---|
| Fit | Overlap with every other part of the drone model (0 for every part here), gaps to the camera plates and posts, room for the screws and the screw thread left in the standoffs | `check_deck_nose.py`, `check_opts.py`, `gps-bracket/check_v2.py` |
| Camera view | Every part of the drone and the propeller discs, tested against the camera's 62.1 × 46.5° view out to 1 m | `check_deck_nose.py`, `check_opts.py` |
| Propellers | Clearance from the part to each propeller disc, in plan view at propeller height | same |
| Printing | The part is sliced the way the printer will slice it (0.2 mm layers, a 0.1 mm grid). Every region of a layer with nothing under it in the layer below is listed. All the parts here have none. Overhangs steeper than about 50° are listed too: on these parts they are short bridges over windows. | `pi-deck-and-nose/island_check.py` |
| Screws in photos | Screw heads found in the photos and traced back to the frame along the fitted camera rays | `pi-deck-and-nose/photo_measure.py`, `overlay_screws.py` |

## Run the scripts

They use the drone model in `../cad`, so install its requirements first (`pip install -r ../cad/requirements.txt`). Then run each script from its own folder:

```
cd pi-deck-and-nose
python check_deck_nose.py      # the solid version: checks, then writes its STL to stl/
python check_opts.py           # all ten options (or: python check_opts.py 4 9)
python figs_opts.py            # the sheet of options in ../images/
```

`photo_measure.py`, `overlay_screws.py` and `../cad/match_own_photos.py` need David's photos of the frame, which are not kept here. Put them in `../cad/own_photos/` or set `OWN_PHOTOS` to their folder.

Print settings and the step-by-step for the printer are in [HOW_TO_PRINT.md](HOW_TO_PRINT.md).
