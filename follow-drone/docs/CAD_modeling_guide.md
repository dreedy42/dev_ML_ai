# Building an accurate CAD model from specs and photos

A general method, with the 7-inch follow drone as the worked example.
Written 2026-11-28.

## What this guide covers

This is the method used to build the follow-drone model. It works for any engineered object where you have **published dimensions and a few photos**: a frame, an enclosure, a bracket, a mechanism, or an assembly of bought parts plus parts you design yourself.

- **It produces:** a 3D CAD assembly written as code (Python + CadQuery), exported as a STEP file that SolidWorks or any other CAD program opens with part names, colours and groups.
- **It does not produce:** a dimensioned 2D drawing. That is a later step, made from the finished model inside the CAD program.
- **If you are designing a part from scratch** (no photos exist), skip steps 3 and 5. Everything else still applies.

## The method on one page

1. **Collect the numbers first.** Every published dimension, with where it came from.
2. **Fix one coordinate frame** and write every key position as a named constant.
3. **Trace flat outlines** from a straight-on photo and scale them to one published dimension.
4. **Build every part as a named, coloured solid** and place the parts in a named assembly tree.
5. **Check the shape against photos.** Fit a camera to each photo, draw the model from that camera, compare, fix, repeat.
6. **Check the numbers.** A script compares the model with every published dimension and computes clearances, cable lengths, mass and balance.
7. **Check for collisions.** A script intersects every pair of neighbouring parts.
8. **Export from code.** STEP with names, colours and hideable groups, then read the file back to confirm it.
9. **Make figures and documents only from the checked numbers.**
10. **Keep every revision and keep a list of what is still a guess.**

## Why this gives an accurate model

- **Sources are ranked.** A published number beats a photo, a photo beats memory, and a guess is labelled as a guess.
- **The model is code.** Each dimension lives in one place. Change it once and every part that depends on it moves.
- **Every check is a script.** Re-running the checks after a change takes minutes, not an afternoon, so they get run every time.
- **Shape is scored with a number.** "Looks right" is replaced by the percentage of overlap between the model's outline and the photo's outline.
- **Nothing is reported that a script did not print.** Sizes, gaps and weights in the write-up are read from the check output, never typed by hand.

---

## Step by step

Each step says what to do on any project, then what it looked like on the drone.

### 1. Collect the numbers first

Before drawing anything, list every dimension the maker publishes: overall size, plate thicknesses, hole patterns, maximum heights, weights. Keep the source next to each one.

Do the same for every bought part that goes into the assembly. Board sizes and mounting-hole patterns matter most, because they decide whether things fit.

**When two published numbers disagree, record both and build to the safer one.**

> Drone: 24 published dimensions are checked (wheelbase 327 mm, plates 3 / 6 / 3 / 2 mm, body height 34 mm, motor 33.9 x 34 mm, Pi 5 board 85 x 56 mm, and so on). The frame's published 21 mm stack height did not agree with its published plate thicknesses, which leave 20 mm. The model uses 20.

### 2. One coordinate frame, named constants

Pick the origin, the axes and the units once, and write them at the top of the model file. Then define every important height and position as a named constant built from the published numbers.

```python
# Build frame: x = forward, y = left, z = up. Millimetres.
T_BOT, T_ARM, T_MID, T_TOP = 3.0, 6.0, 3.0, 2.0   # published plate thicknesses
Z_ARM = T_BOT                # arms sit on the bottom plate
Z_MID = Z_ARM + T_ARM        # underside of the upper plate
Z_DECK = Z_MID + T_MID       # floor of the stack bay
```

**Rule: no coordinate is typed twice.** A part that sits on another part gets its position from that part's constants. When the frame was rebuilt, the battery, the computer deck, the power connector and the GPS all had to move; the ones tied to constants moved by themselves.

### 3. Trace flat outlines from a straight-on photo

Flat parts (plates, arms, panels, gaskets) can be traced from a photo taken square-on.

1. Find two points in the photo whose real distance is published (two hole centres, two motor centres).
2. Scale = published distance in mm / distance in pixels.
3. Threshold the image so the part is one solid blob.
4. If the part is symmetric, mirror its cleaner half.
5. Take the outline, simplify it slightly, convert to mm and save it to a file the model reads.

```python
S = 327.0 / diag_px                      # mm per pixel, from the published wheelbase
c = cv2.approxPolyDP(contour, 0.8, True)[:, 0, :].astype(float)
outline_mm = [[(y - Y0) * S, (x - cx) * S] for x, y in c]
```

Always save a picture of the traced outlines drawn back over the photo, and look at it.

Limits: this only works for flat parts seen square-on. A "top view" product render usually has a little perspective in it, so heights must come from published numbers, not from the trace.

> Drone: the arms, the battery pad and its slots came from iFlight's top-view photo (`trace3.py`, output `ref/trace.json`).

### 4. Build parts and the assembly

Every part goes into one registry with a name and a colour. Every placement goes into an assembly list with an instance name.

```python
PARTS = {}   # part name -> (solid, (r, g, b))
ASSY = {}    # assembly name -> [(instance name, part-or-assembly name, Location), ...]

def part(name, color, *objs):
    PARTS[name] = (shape_of(*objs), color)
    return name
```

Guidelines:

- **Bought parts** are simple blocks at their published sizes, plus only the features that affect fit: mounting holes, connectors, tall components.
- **Parts you will make** get one loud colour so they stand out everywhere.
- **Wires, cables and straps** are drawn as round runs through a list of points. That lets a script measure how long each one needs to be.
- **Repeated units** (a motor, a fastener) are built once and placed many times.
- **Names are for people.** "Camera plate L" is useful in SolidWorks; "Part47" is not.

> Drone: 112 unique parts, 182 placements.

### 5. Check the shape against photos

This is the step that made the frame accurate. It needs photos where the object's outline can be separated from the background. `match.py` reads the outline from a transparent background; for photos on a plain white background, threshold them into an outline first.

For each photo:

1. **Guess the camera** roughly: which side it looks from and how high.
2. **Fit the camera.** A search adjusts seven numbers (direction, height, roll, distance, zoom, and position in the picture) until the model's outline overlaps the photo's outline as much as possible.
3. **Draw the model from that camera** and put three tiles side by side: photo, model, and the model's edges drawn over the photo.
4. **Look for differences, fix the geometry, run it again.**

The score is overlap = shared area / combined area. 1.00 would be a perfect match.

```python
def cost(p):                                  # p = the seven camera numbers
    s = silhouette(model_triangles, p)        # the model's outline from this camera
    inter = np.logical_and(s, photo_mask).sum()
    union = np.logical_or(s, photo_mask).sum()
    return 1.0 - inter / union
```

Things that made it work:

- **Parts already traced from a photo pin the camera down**, even while the rest of the model is still wrong. Fit the camera first, then trust it to show you what is wrong.
- **Start the search from several guesses** (18 here: three directions, three heights, two distances) and keep the best. One starting point can settle on a wrong answer.
- **Leave tiny parts out of the fit** (screws, logos). They add time and no information.
- **Zoom crops matter.** Whole-object tiles hide small errors; cropped tiles of one region show them.
- **Check every feature in at least two photos** before modelling it. One photo can be misread.
- **Let the score guide thickness you cannot see.** When a part got thinner and the overlap rose, thinner was right.

> Drone: eight product photos, final overlaps 0.89 to 0.93 (`match.py`). The comparison sheets are written to `cmp/`; they are not kept in the repository because they contain the maker's photos.

### 6. Check the numbers

One script rebuilds the model and prints a table: each published dimension, what the model measures, the tolerance, the source, and ok or FAIL.

```python
def chk(label, got, want, tol=0.3, src=""):
    ok = all(abs(a - b) <= tol for a, b in zip(got, want))
    rows.append((ok, label, got, want, src))

chk("Pi 5 board", dim("Pi 5 board"), (85.0, 56.0, 1.4), src="Raspberry Pi: 85 x 56")
```

The script measures the built solid, not the constant that was used to build it. That catches mistakes in the building code. On the drone, a bay width that was reported from constants hid a real overlap until it was measured from the built panel.

The same script computes everything a write-up will quote, and saves it to one file (`facts.json`):

- overall size and lowest point
- clearances between moving and fixed parts
- how long each cable and strap has to be, against what is on the parts list
- mass and centre of gravity, with published weights marked as published and the rest as estimates

> Drone: 24 of 24 dimension checks pass (`verify.py`).

### 7. Check for collisions

A script places every part, finds each pair whose bounding boxes overlap, intersects the two solids and lists every pair that shares volume.

```python
v = shape_a.intersect(shape_b).Volume()      # mm3 shared by the two parts
```

Read the list in three groups:

- **Meant to overlap:** a screw drawn inside the post it threads into.
- **Soft parts and wires:** a cable drawn through a panel, a strap wider than its slot. These are drawing shortcuts, but each one is worth a glance.
- **Hard parts:** these are real. Fix the model, or flag the fit as something to measure.

Run this after every geometry change. A photo match cannot see inside the object; this check can.

> Drone: `clash.py`. See "Status of the drone model" below for what it found.

### 8. Export from code

The STEP file is written by a script, never by hand, so it always matches the checked model.

- Part names, instance names and colours are written into the file.
- The model is rotated once at the top level into the target program's axes (SolidWorks: Y up), with a one-line check that the rotation did what was intended.
- The top level is split into a few groups that can each be hidden in one click (frame, motors and propellers, electronics, battery, parts you make).
- A second file holds one sub-assembly alone when that is useful (frame only).
- **Read the file back** and print its tree and overall size. If the size or the part count is wrong, the export is wrong.

> Drone: `export.py`, `export_grouped.py`, `check_grouped.py`.

### 9. Figures, viewer and documents

- Annotated pictures are drawn by a script from the same meshes, and every number on them is read from `facts.json`.
- After drawing, look at every figure. Label arrows can end up pointing at the wrong part when geometry moves.
- A browser 3D viewer is built from the same meshes for people without CAD software.
- No number is typed into a caption or a document by hand. A typed number goes stale the next time the model changes.

### 10. Revisions and the honesty list

- Keep each revision (as `model_v1.py`, `model_v2.py`, ... or as commits in version control). Never overwrite the last good one.
- Keep a short list of what is still estimated, and put it in the write-up. A reader should be able to tell a measured fact from a guess.

---

## What went wrong on the drone, and the fix

| Problem | Cause | Fix that became a rule |
|---|---|---|
| A black slotted part was modelled as the top plate. It was the battery pad lying on the plate. | One low-resolution photo was misread. | Get full-resolution originals. Confirm each feature in two views. |
| One part took four attempts to get right. | Whole-object comparison tiles hid the detail. | Make zoomed comparison crops for each tricky region. |
| Parts overlapped after the frame was rebuilt. | Photo matching cannot see collisions. | Run the collision check after every geometry change. |
| The 3D viewer showed old part counts. | The text was typed into the page. | Generate text from the checked numbers. |
| Labels in figures pointed at the wrong place. | Label anchors used a part's bounding-box centre, which moved. | Anchor labels to a visible point on the part, and look at every figure. |
| Two published numbers disagreed. | The maker's spec sheet. | Record both, build to the safer one, say so. |
| A reported clearance was wrong. | It was calculated from constants, not measured from the built parts. | Measure every reported number from the built solids. |
| A bought part's mounting holes were at the wrong end of its board. | The part is not symmetric and was drawn from memory. | Check the orientation of every asymmetric bought part against the maker's drawing. |
| "No parts overlap" was reported and was wrong. | An early check covered only some parts. | Run the collision check on every part, and report its count, not a summary. |

## Limits of the method

- **Photos show outlines, not insides.** Anything hidden is an estimate until measured.
- **An overlap of 0.9 is not 1.0.** Product photos are often renders with their own simplifications.
- **It is not a substitute for calipers.** Before making a part that must fit a real object, measure the real object.
- **It suits rigid, hard-edged objects.** Organic shapes and soft parts need a different approach.
- **Tolerances and fits are not covered.** The model is nominal size.

---

## Worked example: status of the drone model (revision 4)

| Check | Result |
|---|---|
| Published dimensions | 24 of 24 within tolerance |
| Shape against 8 product photos | overlap 0.89 to 0.93 |
| Overall size | 340 x 417 x 94 mm |
| Collision check | 182 placed parts, 367 neighbouring pairs tested, 44 pairs share more than 1 mm3 |

None of the 44 is two rigid bought or made parts colliding. Each one involves a wire, cable, strap, foam pad or surface marking, or is a screw inside the post or mount it fastens.

Revision 4 fixed the three hard-part overlaps that revision 3 had:

1. **Nose camera mount.** It now has an open-topped notch for the camera's ribbon connector and four 2.2 mm camera screw holes. The camera's hole pattern was also at the wrong end of its board and is corrected.
2. **Battery and Pi 5.** The Pi stack moved 3 mm forward on its deck. The gap to the battery is now 1.7 mm.
3. **ESC and side panels.** The side fins now stand upright beside the ESC before leaning in. The clear width at the ESC, measured from the built panel, is 44.2 mm against a 44.0 mm board.

Still to measure on the real parts:

- **Bay width at the ESC.** 0.2 mm of spare room is an estimate from photos, not a measurement.
- **Rear strap slot.** The rear battery strap is drawn 20 mm wide, and the slot it passes through traces at 14 mm long. Measure the slot before buying straps.
- Side-panel surface detail, exact arm-bolt positions, bumper thickness, and the other slot lengths hidden under the battery pad.

## Using this on a new project

Checklist of what to gather:

- [ ] The maker's specification list for the main object
- [ ] Every product photo, at full resolution, with the page they came from
- [ ] One straight-on view (top, front or side) for tracing
- [ ] Size and mounting-hole data for every bought part
- [ ] The weight of each part, where published
- [ ] Which CAD program the result should open in

A request that sets the method going:

> Build a CAD model of [object] using the method in CAD_modeling_guide.md. Here are the specification list, the product photos and the parts that mount on it. Collect the published numbers first, trace what can be traced, check the shape against every photo, run the dimension and collision checks, and export a grouped STEP file. Tell me what is still estimated.

## Files in this repository

The scripts are in [`../cad/`](../cad/).

| File | What it does | On a new project |
|---|---|---|
| `render.py`, `annot.py` | Software renderer and label drawing | Use as they are |
| `check_grouped.py` | Reads a STEP file back and prints its tree and size | Use as it is |
| `clash.py` | Collision check | Change the top assembly name and the list of units to skip |
| `export.py`, `export_grouped.py` | STEP export with names, colours and groups | Change the names and the grouping rules |
| `match.py` | Camera fit and photo comparison sheets | Change the photo folder, first guesses and zoom regions |
| `verify.py` | Dimension table, clearances, facts | Keep the pattern, write new checks |
| `trace3.py` | Outline tracing from the top-view photo | Keep the pattern, new thresholds |
| `figs.py` | The five annotated figures | Keep the pattern, new views and labels |
| `share_viewer.py`, `share_template.html` | Self-contained browser 3D viewer | Change the group names and the card text |
| `model.py` | The drone itself, revision 4 | Reference only |
| `ref/trace.json`, `match_cams.json`, `facts.json`, `results/` | Saved outputs of the steps above | Reference only |

The product photos are not in the repository. They belong to the maker; download them again from the product page.

Order to run, from the `cad` folder: `python trace3.py` (needs the top-view photo), `python match.py fit` (needs the product photos), `python verify.py`, `python clash.py`, `python export_grouped.py`, `python check_grouped.py step/FollowDrone_7in_v4_grouped.step`, `python export.py`, `python figs.py`, `python share_viewer.py` (needs three.js).

Software used: Python 3.13, CadQuery 2.8.0 (OCP 7.9.3), NumPy 2.5, Numba 0.68, SciPy 1.18, OpenCV 5.0, Pillow 12.3, three.js r128 for the viewer.
