# Follow drone: CAD model

The whole aircraft as code. `model.py` builds every part with [CadQuery](https://github.com/CadQuery/cadquery), and the other scripts check the result and export it. This is revision 4.

The method behind it is written up in the [CAD modelling guide](../docs/CAD_modeling_guide.md).

## Files to open

| File | What it is |
|---|---|
| [`step/FollowDrone_7in_v4_grouped.step`](step/FollowDrone_7in_v4_grouped.step) | The full drone. Opens in SolidWorks, Fusion, FreeCAD or Onshape with part names and colours, in five groups that can each be hidden. 19 MB. |
| [`step/Chimera7_ECO_frame_only_v4.step`](step/Chimera7_ECO_frame_only_v4.step) | The frame alone, for designing parts that mount on it. 10 MB. |
| [`viewer/FollowDrone_v4_3D_viewer.html`](viewer/FollowDrone_v4_3D_viewer.html) | The same model in one web page. Download it and open it in a browser; it works offline. 5 MB. |

The five groups in the STEP file: frame, motors and propellers, electronics and sensors, battery and straps, printed parts.

## Check results

| Check | Result | Script | Output |
|---|---|---|---|
| Published dimensions | 24 of 24 within tolerance | `verify.py` | [`results/verify.txt`](results/verify.txt) |
| Frame outline against 8 product photos | Overlap 0.89 to 0.93 | `match.py` | [`results/match.txt`](results/match.txt) |
| Collisions | 182 placed parts, 367 pairs tested, 44 share more than 1 mm3, none of them two rigid parts | `clash.py` | [`results/clash.txt`](results/clash.txt) |

`verify.py` also prints propeller clearances, cable and strap lengths, mass and balance, and saves them to `facts.json`. The figures and the viewer read their numbers from that file.

## How the model is organised

- **Axes:** x forward, y left, z up, in millimetres. The origin is the centre of the stack bay on the underside of the bottom plate. The STEP files are rotated to SolidWorks axes (Y up).
- **`PARTS`** maps a part name to a solid and a colour. **`ASSY`** maps an assembly name to a list of placed parts. 112 unique parts, 182 placed.
- **Named constants** hold every important height and position, built from the published numbers. Parts that sit on other parts take their position from those constants.
- **The frame's flat outlines** (arms, battery pad, slots) come from `ref/trace.json`, traced from the maker's top-view photo and scaled to the published 327 mm wheelbase.
- **Bought parts** are simple blocks at their published sizes, with the features that decide fit: mounting holes, connectors, tall components.
- **Orange parts** are the two to print: the Pi deck and the nose camera mount.

## Run it

```
pip install -r requirements.txt
python verify.py            # dimension table, clearances, mass; writes facts.json
python clash.py             # collision check
python export_grouped.py    # writes the two STEP files into step/
python check_grouped.py step/FollowDrone_7in_v4_grouped.step step/Chimera7_ECO_frame_only_v4.step
python export.py            # writes mesh.pkl for the renderer, and an ungrouped STEP file
python figs.py              # redraws the five annotated pictures in ../docs/images/
```

Two scripts need files that are not in this repository:

- **`match.py`** needs the maker's eight product photos, saved as `photos/img1.png` to `photos/img8.png` (or set `FRAME_PHOTOS` to their folder). They are the maker's, so download them from the product page. The fitted camera for each photo is kept in `match_cams.json`; `python match.py fit` fits them again.
- **`share_viewer.py`** inlines three.js r128 into the viewer page. Get `build/three.min.js` from `npm install three@0.128.0` and put it in `vendor/`, or set `THREE_JS` to its path.

`trace3.py` is kept to show how `ref/trace.json` was made. It needs the top-view product photo and does not need to be run again.

## Still estimates

Measure these on the real frame before printing or buying anything that depends on them:

- **Bay width at the ESC.** 44.2 mm in the model against a 44.0 mm board. The 0.2 mm of spare room comes from photos.
- **Rear battery-strap slot.** Traces at 14 mm long; the strap is drawn 20 mm wide.
- **Battery to Pi stack.** 1.7 mm in the model.
- **Hidden or small detail.** Side-panel surface detail, exact arm-bolt positions, bumper thickness, and the slot lengths under the battery pad.

The frame's published 21 mm stack height does not agree with its published plate thicknesses, which leave 20 mm. The model uses 20.

## Notes

- The frame is iFlight's Chimera7 ECO. This model of it was built independently from published dimensions and product photos, to check fit. It is not iFlight's CAD and it is not exact.
- The viewer page includes three.js r128 (MIT licence, notice kept in the file).
