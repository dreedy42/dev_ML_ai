# Follow drone revision 7: whole drone with wiring

A redesign of the printed parts, the layout and the wiring as one set. The frame, motors and electronics stay the same. **Not built yet.** The rear bay and side covers are closed angular panels in the style of GPS holder E1, with narrow slits for air. The front body is A3 Shard: a base that holds the Pi, camera and radar, a clamp for the two sensors, and a faceted cover.

## Files to open

| File | What it is |
|---|---|
| [`Follow Drone rev 7 drawings.pdf`](Follow%20Drone%20rev%207%20drawings.pdf) | Thirteen A3 sheets: whole drone, exploded view with parts list, wiring diagram, wire routes and lengths, pin tables, and one sheet for each printed part |
| [`stl/`](stl/) | The rear parts, clips and mast clip, in the position they print in. The A3 Shard files (rev H, camera upside down) come from the cover design |
| [`BRIEF.md`](BRIEF.md) | The shared rules: style, clearances, where each wire may run |

## What the model says

| Check | Result |
|---|---|
| Collisions | 774 neighbouring pairs tested. The only shared volumes are screws in their threads, plugs in their sockets, the camera ribbon in its connector, and the ridges that grip the camera board (0.8 mm³). The CAD kernel also reports the antenna tube inside a battery lead; measured, they are 4.6 mm apart |
| Closest new part to a propeller | 9.7 mm (A3 Shard cover). Rear parts: 17 mm |
| Closest wire to a propeller | 9.5 mm: the Pi's USB-C cable, above the front right propeller, if it is tied down. The rest: 14 mm or more |
| Weight ready to fly | about 1320 g. Rev 6 was 1212 g |
| Balance point | 18 mm ahead of the centre of the four motors. Rev 6: 13 mm |

Estimates to measure before printing: wire diameters, camera lens size, the size of the straight USB-C plug and the radar's plug position. The weight uses published, sliced and typical values, not a scale.

## Scripts

Set `V7_OUT` to a folder that holds `parts/A3 Shard body/` (the front body, designed separately) and `V7_CACHE` to any scratch folder.

| Command | What it does |
|---|---|
| `python3 kit.py` | Rebuilds the cached kept hardware. Run it after a change to `base.py` |
| `python3 assemble.py step OUTDIR` | Whole-drone STEP and `wires.json` (the centre line of every wire) |
| `python3 check.py i n` | Collision check, share `i` of `n` |
| `python3 export_parts.py OUTDIR` | STEP and STL of each printed part |
| `python3 make_drawings.py OUTDIR [sheets]` | The drawings, as PDF and DXF |
| `python3 massprops.py` | Weight and balance point |
| `python3 magnetics.py` | Estimate of the field the battery wiring makes at the compass. It explains only about a third of what the flight logs show |

`base.py` is the kept hardware; `nose.py`, `bay.py` and `harness.py` are the new parts and wires; `drawings.py` and `dwg_*.py` make the drawings.
