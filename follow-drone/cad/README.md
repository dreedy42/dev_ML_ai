# Follow drone: CAD model

The whole aircraft as code. `model.py` builds every part with [CadQuery](https://github.com/CadQuery/cadquery), and the other scripts check the result and export it. This is revision 5.

The method behind it is written up in the [CAD modelling guide](../docs/CAD_modeling_guide.md). The parts designed to be 3D-printed have their own folder: [`../printed-parts`](../printed-parts/).

## Files to open

| File | What it is |
|---|---|
| [`step/FollowDrone_7in_v5_grouped.step`](step/FollowDrone_7in_v5_grouped.step) | The full drone. Opens in SolidWorks, Fusion, FreeCAD or Onshape with part names and colours, in five groups that can each be hidden. 18 MB. |
| [`step/Chimera7_ECO_frame_only_v5.step`](step/Chimera7_ECO_frame_only_v5.step) | The frame alone, for designing parts that mount on it. 9 MB. |
| [`viewer/FollowDrone_v5_3D_viewer.html`](viewer/FollowDrone_v5_3D_viewer.html) | The same model in one web page. Download it and open it in a browser; it works offline. 5 MB. |

The five groups in the STEP file: frame, motors and propellers, electronics and sensors, battery and straps, printed parts.

## What changed in revision 5

Revision 4 was built from the maker's numbers and product photos. Revision 5 adds what David's five photos of his own frame showed:

- The kit's TPU side panels and its antenna mast are not fitted on his frame, so they are left out.
- The GPS and the receiver antenna sit on a printed bracket (`gps_bracket.py`, the first version printed) at the rear left.
- The camera is the Arducam 8 MP IMX219 autofocus module (B0393), not the Pi Camera V2.
- The battery lies flat on the top plate, between the GPS bracket and the Pi deck.
- `match_own_photos.py` lays the model over his photos, and `cadkit.py` holds the shared export, collision, rendering and photo-matching code.

The Pi deck and nose camera mount in this model are the revision 5 versions. They have since been replaced by the designs in [`../printed-parts`](../printed-parts/), which will go into the model once they are fitted on the real frame.

## Check results

| Check | Result | Script | Output |
|---|---|---|---|
| Published dimensions | 27 of 27 within tolerance | `verify.py` | [`results/verify.txt`](results/verify.txt) |
| Frame outline against the maker's 8 product photos | Overlap 0.86 to 0.91 | `match.py` | [`results/match.txt`](results/match.txt) |
| Frame against David's 4 photos of his own frame | Overlap 0.67 to 0.77 (frame and motors only; loose wires, props and background left out) | `match_own_photos.py` | [`results/own_photo_cameras.json`](results/own_photo_cameras.json) |
| Collisions | 174 placed parts, 314 pairs tested, 29 share more than 1 mm³. Two are meant to (the deck screws threading into the front posts). The other 27 are soft parts and wires: straps, the rubber battery pad, motor wires, power, serial and camera leads. None is between two rigid parts. | `clash.py` | [`results/clash.txt`](results/clash.txt) |

`verify.py` also prints propeller clearances, cable and strap lengths, mass and balance, and saves them to `facts.json`. The figures and the viewer read their numbers from that file.

Photo overlap is lower on David's photos than on the maker's because his are phone photos of a bare frame on a table, with wires loose and the battery standing on its edge. They were used to place things (which panels are fitted, where the battery and screws are), not to measure the outline.

## How the model is organised

- **Axes:** x forward, y left, z up, in millimetres. The origin is the centre of the stack bay on the underside of the bottom plate. The STEP files are rotated to SolidWorks axes (Y up).
- **`PARTS`** maps a part name to a solid and a colour. **`ASSY`** maps an assembly name to a list of placed parts. 108 unique parts, 174 placed.
- **Named constants** hold every important height and position, built from the published numbers. Parts that sit on other parts take their position from those constants.
- **The frame's flat outlines** (arms, battery pad, slots) come from `ref/trace.json`, traced from the maker's top-view photo and scaled to the published 327 mm wheelbase.
- **Bought parts** are simple blocks at their published sizes, with the features that decide fit: mounting holes, connectors, tall components.
- **Orange parts** are the ones to print: the Pi deck, the nose camera mount and the GPS bracket.

## Run it

```
pip install -r requirements.txt
python verify.py            # dimension table, clearances, mass; writes facts.json
python clash.py             # collision check
python export_grouped.py    # writes the two STEP files into step/
python check_grouped.py step/FollowDrone_7in_v5_grouped.step step/Chimera7_ECO_frame_only_v5.step
python export.py            # writes mesh.pkl for the renderer, and an ungrouped STEP file
python figs.py              # redraws the five annotated pictures in ../docs/images/ (these are still the revision 4 ones)
```

Three scripts need files that are not in this repository:

- **`match.py`** needs the maker's eight product photos, saved as `photos/img1.png` to `photos/img8.png` (or set `FRAME_PHOTOS` to their folder). They are the maker's, so download them from the product page. The fitted camera for each photo is kept in `match_cams.json`; `python match.py fit` fits them again.
- **`match_own_photos.py`** needs David's photos of his frame in `own_photos/` (or set `OWN_PHOTOS`). The fitted cameras are kept in `results/own_photo_cameras.json`, which the printed-parts scripts use to measure screw positions.
- **`share_viewer.py`** inlines three.js r128 into the viewer page. Get `build/three.min.js` from `npm install three@0.128.0` and put it in `vendor/`, or set `THREE_JS` to its path.

`trace3.py` is kept to show how `ref/trace.json` was made. It needs the top-view product photo and does not need to be run again.

## Still estimates

Measure these on the real frame before printing or buying anything that depends on them:

- **Bay width at the ESC.** 44.2 mm in the model against a 44.0 mm board. The 0.2 mm of spare room comes from photos.
- **Rear battery-strap slot.** Traces at 14 mm long; the strap is drawn 20 mm wide.
- **Battery to Pi deck.** 1.7 mm in the model.
- **Front screw positions.** David's photos put the front pair 19.5 to 19.9 mm apart (the model has 20.4) and the nose pair 2 to 3 mm further back. The printed parts have slots to take this up; see [`../printed-parts`](../printed-parts/).
- **Battery pad thickness.** 2 mm in the model. The printed deck rests on it.
- **Hidden or small detail.** Exact arm-bolt positions, bumper thickness, and the slot lengths under the battery pad.

The frame's published 21 mm stack height does not agree with its published plate thicknesses, which leave 20 mm. The model uses 20.

## Notes

- The frame is iFlight's Chimera7 ECO. This model of it was built independently from published dimensions and product photos, to check fit. It is not iFlight's CAD and it is not exact.
- The viewer page includes three.js r128 (MIT licence, notice kept in the file).
